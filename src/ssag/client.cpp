#include "ssag/client.hpp"

#include "ssag/fits.hpp"
#include "ssag/mqtt.hpp"

#include <ixwebsocket/IXHttpClient.h>
#include <ixwebsocket/IXNetSystem.h>
#include <ixwebsocket/IXWebSocket.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <random>

namespace ssag {
namespace {

using json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using Lock = std::unique_lock<std::mutex>;

const std::string kSettings = "staraid/settings/";
const std::string kImageRoot = "/tmp/apex/";
constexpr std::int64_t kExposureToleranceUs = 60; // the SSAG rounds down to whole sensor lines

double seconds(Clock::time_point t) { return std::chrono::duration<double>(t.time_since_epoch()).count(); }
std::chrono::milliseconds micros(std::int64_t us) { return std::chrono::milliseconds(us / 1000 + 1); }

// 64-bit numbers arrive as strings, smaller ones as numbers.
std::optional<double> number(const json& j, const char* key) {
    const auto it = j.find(key);
    if (it == j.end()) return std::nullopt;
    if (it->is_number()) return it->get<double>();
    if (!it->is_string()) return std::nullopt;
    const auto& s = it->get_ref<const std::string&>();
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    return end != s.c_str() && *end == '\0' ? std::optional(v) : std::nullopt;
}

std::string requestId() {
    static thread_local std::mt19937_64 rng{std::random_device{}()};
    std::string s = "xxxxxxxx-xxxx-4xxx-axxx-xxxxxxxxxxxx";
    for (auto& c : s)
        if (c == 'x') c = "0123456789abcdef"[rng() & 15];
    return s;
}

struct FrameNotice {
    std::string path;
    double endedAt = 0; // SSAG uptime in seconds when the exposure ended
    bool raw = false;
};

bool isBusyMode(const std::string& mode) { return !mode.empty() && mode != "IDLE" && mode != "LIVEVIEW"; }

} // namespace

struct Client::Impl {
    explicit Impl(ClientOptions o) : options(std::move(o)) {}

    const ClientOptions options;
    std::mutex operation; // held for a whole connect, capture or disconnect

    std::mutex mutex; // guards everything below
    std::condition_variable_any changed;
    mqtt::Decoder decoder;
    bool accepted = false, refused = false, lost = false, ready = false;
    std::string lostReason;
    Clock::time_point lastMessage{};
    std::map<std::string, json> settings; // latest value of each, by "group/name"
    std::map<std::string, bool> replies;  // by response topic
    std::deque<FrameNotice> notices;
    std::optional<double> uptimeOffset;   // local clock minus SSAG uptime, in seconds
    double lastUptime = 0;

    bool restore = false;
    std::int64_t savedExposure = 0;
    int savedGain = 0;
    bool savedAuto = true;

    std::unique_ptr<ix::WebSocket> socket; // last, so it stops before the state it uses goes away

    // ---- Incoming messages (library thread) ----

    void onSocket(const ix::WebSocketMessagePtr& m) {
        switch (m->type) {
        case ix::WebSocketMessageType::Open:
            socket->sendBinary(mqtt::encodeConnect({"ssag-alpaca-" + requestId(), options.user, options.password}));
            break;
        case ix::WebSocketMessageType::Message: {
            std::lock_guard lock(mutex);
            try {
                decoder.feed(m->str);
                while (auto p = decoder.next()) onPacket(*p);
                lastMessage = Clock::now();
            } catch (const mqtt::ProtocolError& e) {
                fail(std::string("unexpected data from the SSAG: ") + e.what());
            }
            changed.notify_all();
            break;
        }
        case ix::WebSocketMessageType::Close: {
            std::lock_guard lock(mutex);
            fail("the SSAG closed the connection");
            break;
        }
        case ix::WebSocketMessageType::Error: {
            std::lock_guard lock(mutex);
            fail("cannot reach the SSAG: " + m->errorInfo.reason);
            break;
        }
        default: break;
        }
    }

    void fail(const std::string& why) {
        if (!lost) lostReason = why;
        lost = true;
        changed.notify_all();
    }

    void onPacket(const mqtt::Packet& p) {
        if (p.type == mqtt::Type::ConnAck) {
            if (mqtt::parseConnAck(p) != 0) {
                refused = true;
                return fail("the SSAG refused the login");
            }
            accepted = true;
        } else if (p.type == mqtt::Type::Publish) {
            const auto m = mqtt::parsePublish(p);
            const auto j = json::parse(m.payload, nullptr, false);
            if (j.is_object()) onMessage(m, j);
        }
    }

    void onMessage(const mqtt::Publish& m, const json& j) {
        if (m.topic == "staraid/core") {
            if (const auto ms = number(j, "timestamp"); ms && !m.retain) onUptime(*ms / 1000);
        } else if (m.topic == "staraid/liveview/stream") {
            const auto ms = number(j, "timestamp");
            const auto path = j.find("path");
            if (m.retain || !ms || path == j.end() || !path->is_string()) return;
            const auto raw = j.find("raw");
            notices.push_back({path->get<std::string>(), *ms / 1000, raw != j.end() && raw->is_boolean() && raw->get<bool>()});
            if (notices.size() > 64) notices.pop_front();
        } else if (m.topic.ends_with("/response")) {
            const auto ok = j.find("accepted");
            if (const auto it = replies.find(m.topic); it != replies.end())
                it->second = ok != j.end() && ok->is_boolean() && ok->get<bool>(), answered.push_back(m.topic);
        } else if (m.topic.starts_with(kSettings)) {
            const auto name = m.topic.substr(kSettings.size());
            // Each payload has one member named after its type; deeper topics are other clients' requests.
            if (std::count(name.begin(), name.end(), '/') == 1 && !j.empty() && j.begin()->is_object()) {
                const bool known = settings.contains(name);
                const int before = gain();
                settings[name] = *j.begin();
                if (name == "sensorcontrol/gain" && (!known || gain() != before)) gainChangedAt = Clock::now();
            }
        }
    }
    std::vector<std::string> answered;
    Clock::time_point gainChangedAt{}, autoOffAt{};

    void onUptime(double uptime) {
        const double offset = seconds(Clock::now()) - uptime;
        // Network delay only ever adds to the offset, so the smallest is the most accurate.
        // Uptime going backwards means the SSAG restarted.
        if (!uptimeOffset || uptime < lastUptime) uptimeOffset = offset;
        // Let it rise very slowly, in case the two clocks drift apart over a night.
        else uptimeOffset = std::min(*uptimeOffset + 0.0001, offset);
        lastUptime = uptime;
    }

    // ---- Waiting ----

    void check(std::stop_token& stop) {
        if (stop.stop_requested()) throw Error(ErrorKind::Aborted, "stopped");
        if (lost) throw Error(ErrorKind::Connection, lostReason);
        if (ready && Clock::now() - lastMessage > options.heartbeatTimeout) {
            fail("the SSAG stopped responding");
            throw Error(ErrorKind::Connection, lostReason);
        }
    }

    // Waits for a condition. Returns false on timeout, throws if stopped or disconnected.
    template <class F>
    bool waitUntil(Lock& lock, std::stop_token& stop, Clock::time_point deadline, F condition) {
        while (true) {
            check(stop);
            if (condition()) return true;
            const auto now = Clock::now();
            if (now >= deadline) return false;
            // Wakes as soon as a message makes the condition true; the limit is for noticing silence.
            changed.wait_until(lock, stop, std::min(deadline, now + std::chrono::milliseconds(250)),
                               [&] { return lost || condition(); });
        }
    }
    template <class F>
    bool waitFor(Lock& lock, std::stop_token& stop, std::chrono::milliseconds d, F condition) {
        return waitUntil(lock, stop, Clock::now() + d, condition);
    }

    // ---- Settings ----

    void send(Lock& lock, const std::string& name, const std::string& id, const json& message) {
        const auto packet = mqtt::encodePublish({kSettings + name + "/" + id, message.dump(), false});
        lock.unlock(); // the library may call back into us while sending
        const bool ok = socket->sendBinary(packet).success;
        lock.lock();
        if (!ok) {
            fail("the connection to the SSAG was lost");
            throw Error(ErrorKind::Connection, lostReason);
        }
    }

    void set(Lock& lock, std::stop_token& stop, const std::string& name, const json& message) {
        for (int i = 0; i < options.replyAttempts; ++i) {
            const auto id = requestId();
            const auto topic = kSettings + name + "/" + id + "/response";
            replies[topic] = false;
            struct Forget {
                Impl& self;
                const std::string& topic;
                ~Forget() {
                    self.replies.erase(topic);
                    std::erase(self.answered, topic);
                }
            } forget{*this, topic};
            send(lock, name, id, message);
            const auto got = [&] { return std::find(answered.begin(), answered.end(), topic) != answered.end(); };
            if (!waitFor(lock, stop, options.replyTimeout, got)) continue;
            if (!replies[topic]) throw Error(ErrorKind::Rejected, "the SSAG refused to change " + name);
            return;
        }
        throw Error(ErrorKind::Timeout, "the SSAG did not answer a change to " + name);
    }

    void setMode(Lock& l, std::stop_token& s, const char* mode) {
        set(l, s, "mode/operation", {{"OperatingMode", {{"mode", mode}}}});
    }
    void setAuto(Lock& l, std::stop_token& s, bool on) {
        set(l, s, "sensorcontrol/autoexposure", {{"SensorAutoExposure", {{"enabled", on}}}});
    }
    void setExposure(Lock& l, std::stop_token& s, std::int64_t us) {
        set(l, s, "sensorcontrol/exposure", {{"SensorExposureTime", {{"exposure_us", us}}}});
    }
    void setGain(Lock& l, std::stop_token& s, int gain) {
        set(l, s, "sensorcontrol/gain", {{"SensorGain", {{"gain", gain}}}});
        gainChangedAt = Clock::now();
    }

    std::string mode() const {
        const auto it = settings.find("mode/operation");
        if (it == settings.end()) return {};
        const auto m = it->second.find("mode");
        return m != it->second.end() && m->is_string() ? m->get<std::string>() : std::string{};
    }
    bool autoExposure() const {
        const auto it = settings.find("sensorcontrol/autoexposure");
        if (it == settings.end()) return true;
        const auto e = it->second.find("enabled"); // left out when false
        return e != it->second.end() && e->is_boolean() && e->get<bool>();
    }
    std::int64_t value(const char* name, const char* key) const {
        const auto it = settings.find(name);
        return it == settings.end() ? 0 : static_cast<std::int64_t>(number(it->second, key).value_or(0));
    }
    std::int64_t exposure() const { return value("sensorcontrol/exposure", "exposure_us"); }
    int gain() const { return static_cast<int>(value("sensorcontrol/gain", "gain")); }

    static bool sameExposure(std::int64_t a, std::int64_t b) { return std::abs(a - b) <= kExposureToleranceUs; }

    void refuseIfBusy() const {
        if (isBusyMode(mode()))
            throw Error(ErrorKind::Busy, "the SSAG is in use (" + mode() + "); stop guiding before using it as a camera");
    }

    // Live View, with automatic exposure off.
    void takeControl(Lock& lock, std::stop_token& stop) {
        refuseIfBusy();
        if (mode() != "LIVEVIEW") {
            setMode(lock, stop, "LIVEVIEW");
            waitFor(lock, stop, options.replyTimeout, [&] { return mode() == "LIVEVIEW"; });
        }
        if (autoExposure()) {
            setAuto(lock, stop, false);
            autoOffAt = Clock::now();
            waitFor(lock, stop, options.replyTimeout, [&] { return !autoExposure(); });
        }
    }

    // Brings the SSAG to the wanted state. Cheap when it already is; repairs changes made by others.
    void applySettings(Lock& lock, std::stop_token& stop, std::int64_t us, int g) {
        takeControl(lock, stop);
        waitUntil(lock, stop, autoOffAt + options.autoExposureSettle, [] { return false; });
        if (gain() != g) setGain(lock, stop, g);
        if (!sameExposure(exposure(), us)) setExposure(lock, stop, us);
    }

    // ---- Operations ----

    // Logs in and reads the settings, on a new connection. Changes nothing on the SSAG.
    void logIn(std::stop_token stop) {
        closeSocket();
        {
            std::lock_guard lock(mutex);
            decoder = {};
            accepted = refused = lost = ready = false;
            settings.clear();
            notices.clear();
            uptimeOffset.reset();
            gainChangedAt = autoOffAt = {};
        }
        socket = std::make_unique<ix::WebSocket>();
        socket->setUrl("ws://" + options.host + ":" + std::to_string(options.port) + "/streamapi");
        socket->addSubProtocol("mqtt");
        socket->disablePerMessageDeflate();
        socket->disableAutomaticReconnection();
        socket->setHandshakeTimeout(static_cast<int>(std::max<long long>(1, (options.connectTimeout.count() + 999) / 1000)));
        socket->setOnMessageCallback([this](const ix::WebSocketMessagePtr& m) { onSocket(m); });
        socket->start();

        Lock lock(mutex);
        const auto deadline = Clock::now() + options.connectTimeout;
        if (!waitUntil(lock, stop, deadline, [&] { return accepted; }))
            throw Error(ErrorKind::Connection, "the SSAG did not answer at " + options.host);
        lock.unlock();
        socket->sendBinary(mqtt::encodeSubscribe({1,
            {"staraid/core", "staraid/liveview/stream", kSettings + "mode/operation", kSettings + "sensorcontrol/+",
             kSettings + "+/+/+/response"}}));
        lock.lock();
        const auto complete = [&] {
            return uptimeOffset && settings.contains("mode/operation") && settings.contains("sensorcontrol/exposure") &&
                   settings.contains("sensorcontrol/gain") && settings.contains("sensorcontrol/autoexposure");
        };
        if (!waitUntil(lock, stop, deadline, complete))
            throw Error(ErrorKind::Connection, "the SSAG connected but did not report its settings");
    }

    void open(std::stop_token stop, int tries) {
        for (int n = 1;; ++n) {
            try {
                logIn(stop);
                break;
            } catch (const Error& e) {
                if (e.kind != ErrorKind::Connection) throw;
                if (options.onConnectFailure) options.onConnectFailure(n, e.what());
                Lock lock(mutex);
                if (refused) throw; // the answer would be the same
                if (n >= tries) throw Error(e.kind, e.what() + (n > 1 ? " (tried " + std::to_string(n) + " times)" : std::string()));
                changed.wait_for(lock, stop, options.connectPause, [] { return false; });
                if (stop.stop_requested()) throw Error(ErrorKind::Aborted, "stopped");
            }
        }
        Lock lock(mutex);
        check(stop);
        ready = true;
        refuseIfBusy();
        savedExposure = exposure();
        savedGain = gain();
        savedAuto = autoExposure();
        restore = true;
        takeControl(lock, stop); // now, so that the settling time has usually passed by the first exposure
    }

    void close() noexcept {
        if (restore) {
            restore = false;
            try {
                Lock lock(mutex);
                std::stop_token never;
                // If someone has started guiding since, leave everything alone.
                if (ready && !lost && !isBusyMode(mode())) {
                    setGain(lock, never, savedGain);
                    setExposure(lock, never, savedExposure);
                    if (savedAuto) setAuto(lock, never, true);
                    setMode(lock, never, "IDLE");
                }
            } catch (...) {
                // Nothing more can be done: it is unreachable or refusing.
            }
        }
        closeSocket();
    }

    void closeSocket() noexcept {
        try {
            if (socket) socket->stop();
        } catch (...) {
        }
        socket.reset();
        std::lock_guard lock(mutex);
        ready = false;
    }

    std::string download(const std::string& path) {
        if (!path.starts_with(kImageRoot) || path.find("..") != std::string::npos)
            throw Error(ErrorKind::BadFrame, "unexpected image path from the SSAG");
        ix::HttpClient http;
        auto args = http.createRequest();
        args->connectTimeout = 3;
        args->transferTimeout = 10;
        args->compress = false;
        args->followRedirects = false;
        const auto r = http.get("http://" + options.host + ":" + std::to_string(options.port) + "/static/" + path.substr(kImageRoot.size()), args);
        if (r->errorCode != ix::HttpErrorCode::Ok || r->statusCode != 200)
            throw Error(ErrorKind::BadFrame, "could not download a frame (" +
                (r->errorCode != ix::HttpErrorCode::Ok ? r->errorMsg : "HTTP " + std::to_string(r->statusCode)) + ")");
        return std::move(r->body);
    }

    static Frame crop(const FitsImage& f) {
        // The file's own VALID_W/H include the empty right and bottom border, so use measured values.
        const int x0 = static_cast<int>(f.number("VALID_X")), y0 = static_cast<int>(f.number("VALID_Y"));
        if (x0 < 0 || y0 < 0 || x0 + kFrameWidth > f.width || y0 + kFrameHeight > f.height)
            throw FitsError("unexpected frame size " + std::to_string(f.width) + "x" + std::to_string(f.height));
        Frame out;
        out.width = kFrameWidth;
        out.height = kFrameHeight;
        out.pixels.resize(static_cast<std::size_t>(kFrameWidth) * kFrameHeight);
        for (int y = 0; y < kFrameHeight; ++y) {
            const auto* row = f.pixels.data() + static_cast<std::size_t>(y0 + y) * static_cast<std::size_t>(f.width) + x0;
            std::copy_n(row, kFrameWidth, out.pixels.data() + static_cast<std::size_t>(y) * kFrameWidth);
        }
        out.exposureUs = static_cast<std::int64_t>(f.number("SENSOR_EXPOSURE_TIME"));
        out.gain = static_cast<int>(f.number("SENSOR_GAIN"));
        return out;
    }

    Frame capture(const CaptureRequest& req, std::stop_token stop) {
        Lock lock(mutex);
        if (!ready) throw Error(ErrorKind::Connection, lost ? lostReason : "not connected");
        check(stop);
        const double requested = seconds(Clock::now()) - *uptimeOffset;
        // A frame that starts by this time is not usable. With a margin, because the moment an
        // exposure starts is worked out from when it ended.
        const double fresh = requested + std::chrono::duration<double>(options.freshMargin).count();
        // A new exposure time can take two of the old exposures to appear.
        const auto deadline = Clock::now() + options.captureMargin + 3 * micros(std::max(exposure(), req.exposureUs)) + 3 * micros(req.exposureUs);
        std::string why = "the SSAG sent none";
        bool damaged = false; // whether the last frame received could not be read
        const auto late = [&] { return Error(damaged ? ErrorKind::BadFrame : ErrorKind::Timeout, "no usable frame in time: " + why); };

        notices.clear();
        bool waitForBoundary = req.fresh;
        for (int attempts = 0;;) {
            applySettings(lock, stop, req.exposureUs, req.gain);
            // Just after a gain change, a frame can have the old gain although its header says the new one.
            const double settled = seconds(gainChangedAt + options.gainSettle) - *uptimeOffset;
            const double notBefore = req.fresh ? std::max(fresh, settled) : settled;
            if (waitForBoundary || seconds(Clock::now()) - *uptimeOffset < settled) {
                // A raw request returns the frame in progress. Wait until that one has ended.
                const auto ended = [&] {
                    return std::any_of(notices.begin(), notices.end(), [&](const FrameNotice& n) { return n.endedAt >= notBefore; });
                };
                // If none arrives, carry on: the start time of the raw frame is checked anyway.
                waitUntil(lock, stop, std::min(deadline, Clock::now() + 2 * micros(std::max(exposure(), req.exposureUs)) + options.captureMargin / 4), ended);
                waitForBoundary = false;
            }
            notices.clear();
            // remove_raw deletes earlier raw frames, which would otherwise fill the SSAG's memory.
            send(lock, "liveview/control", requestId(),
                 {{"CaptureControl", {{"control", "RAW"}, {"capture_raw", true}, {"capture_full", true}, {"remove_raw", true}}}});
            const auto isRaw = [](const FrameNotice& n) { return n.raw; };
            const auto perTry = std::min(deadline, Clock::now() + 2 * micros(std::max(exposure(), req.exposureUs)) + options.captureMargin / 4);
            const bool got = waitUntil(lock, stop, perTry, [&] { return std::any_of(notices.begin(), notices.end(), isRaw); });
            if (!got) {
                if (Clock::now() >= deadline) throw late();
                continue; // ask again
            }
            const auto notice = *std::find_if(notices.begin(), notices.end(), isRaw);
            lock.unlock();
            ++attempts;
            std::optional<Frame> frame;
            try {
                frame = crop(decodeFits(download(notice.path)));
            } catch (const FitsError& e) {
                why = e.what();
            } catch (const Error& e) {
                why = e.what();
            }
            lock.lock();
            check(stop);
            damaged = !frame;
            if (frame) {
                const double started = notice.endedAt - static_cast<double>(frame->exposureUs) / 1e6;
                frame->startedAfterRequest = started - requested;
                frame->attempts = attempts;
                const bool settingsMatch = sameExposure(frame->exposureUs, req.exposureUs) && frame->gain == req.gain;
                if (settingsMatch && started >= notBefore) return std::move(*frame);
                why = settingsMatch ? "frames started too early" : "frames had other exposure settings";
            }
            if (Clock::now() >= deadline) throw late();
        }
    }
};

Client::Client(ClientOptions options) : impl_(std::make_unique<Impl>(std::move(options))) {
    static const bool network = ix::initNetSystem(); // needed once per process on Windows
    (void)network;
}

Client::~Client() { disconnect(); }

void Client::connect(std::stop_token stop, int tries) {
    std::lock_guard op(impl_->operation);
    if (connected()) return;
    try {
        impl_->open(stop, tries);
    } catch (...) {
        impl_->close();
        throw;
    }
}

void Client::disconnect() noexcept {
    std::lock_guard op(impl_->operation);
    impl_->close();
}

bool Client::connected() const {
    std::lock_guard lock(impl_->mutex);
    return impl_->ready && !impl_->lost && Clock::now() - impl_->lastMessage <= impl_->options.heartbeatTimeout;
}

Frame Client::capture(const CaptureRequest& r, std::stop_token stop) {
    if (r.exposureUs < kMinExposureUs || r.exposureUs > kMaxExposureUs)
        throw Error(ErrorKind::Rejected, "exposure must be 0.0002 to 5 seconds");
    if (r.gain < kMinGain || r.gain > kMaxGain) throw Error(ErrorKind::Rejected, "gain must be 0 to 200");
    std::unique_lock op(impl_->operation, std::try_to_lock);
    if (!op) throw Error(ErrorKind::Busy, "another capture is running");
    return impl_->capture(r, stop);
}

} // namespace ssag
