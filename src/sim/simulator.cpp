#include "sim/simulator.hpp"

#include "ssag/fits.hpp"
#include "ssag/mqtt.hpp"

#include <ixwebsocket/IXHttpServer.h>
#include <ixwebsocket/IXNetSystem.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <map>
#include <mutex>
#include <random>
#include <stdexcept>
#include <thread>

namespace ssag::sim {
namespace {

using json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using std::chrono::microseconds;

constexpr int kFullWidth = 1928, kFullHeight = 1096, kBorder = 32; // empty border on every side
constexpr double kLineUs = 29.6;                                   // exposure is a whole number of lines
constexpr int kAutoExposureUs = 105'879, kAutoGain = 37;
constexpr double kOffset = 960, kReadNoise = 48;
const std::string kSettings = "staraid/settings/";

// Rounding an already rounded value leaves it alone: the +1 makes up for the fraction cut off before.
std::int64_t roundExposure(std::int64_t us) {
    return static_cast<std::int64_t>(std::floor(static_cast<double>(us + 1) / kLineUs) * kLineUs);
}

std::int64_t asInt(const json& j, const char* key) {
    const auto it = j.find(key);
    return it != j.end() && it->is_number() ? it->get<std::int64_t>() : 0;
}
bool asBool(const json& j, const char* key) {
    const auto it = j.find(key);
    return it != j.end() && it->is_boolean() && it->get<bool>();
}

} // namespace

struct Simulator::Impl {
    explicit Impl(Options o) : options(std::move(o)), server(options.port, options.host), random(options.seed) {}

    const Options options;
    ix::HttpServer server;
    const Clock::time_point boot = Clock::now();

    struct Session {
        mqtt::Decoder decoder;
        bool loggedIn = false;
        std::vector<std::string> filters;
    };
    struct SensorSettings { std::int64_t exposureUs; int gain; int shownGain = 0; }; // shownGain: what the header says

    mutable std::mutex mutex;
    std::condition_variable wake; // sensor and event threads
    bool running = false;
    std::map<ix::WebSocket*, std::shared_ptr<Session>> sessions;
    std::map<std::string, std::string> retained;
    std::multimap<Clock::time_point, std::function<void()>> events; // run without the lock held
    std::map<std::string, std::string> rawFiles;

    std::string mode = "IDLE";
    bool autoExposure = true;
    SensorSettings wanted{102'948, 7}, inUse{102'948, 7};
    int oldGain = 7;                   // in use until gainLag after gainChangedAt
    Clock::time_point gainChangedAt{};
    bool rawRequested = false, rawFull = false;
    int loginCount = 0, ignoreLogin = 0;
    int ignore = 0, refuse = 0, lose = 0, corrupt = 0;
    bool silent = false;

    std::vector<Star> stars{{400, 300, 60000}, {1500, 200, 25000}, {930, 520, 120000}, {300, 850, 15000}, {1450, 800, 40000}};
    double shiftX = 0, shiftY = 0;
    std::mt19937 random; // event thread only

    std::thread sensor, eventLoop;

    std::int64_t uptimeMs(Clock::time_point t = Clock::now()) const {
        return std::chrono::duration_cast<std::chrono::milliseconds>(t - boot).count() + 60'000;
    }

    // ---- Messages. Call without the lock held. ----

    void publish(const std::string& topic, const json& message, bool retain) {
        const auto text = message.dump(1);
        const auto packet = mqtt::encodePublish({topic, text, false});
        std::vector<std::shared_ptr<ix::WebSocket>> to;
        const auto connected = server.getClients();
        {
            std::lock_guard lock(mutex);
            if (retain) retained[topic] = text;
            if (silent) return;
            for (const auto& c : connected) {
                const auto s = sessions.find(c.get());
                if (s == sessions.end()) continue;
                const auto& f = s->second->filters;
                if (std::any_of(f.begin(), f.end(), [&](const auto& x) { return mqtt::matches(x, topic); })) to.push_back(c);
            }
        }
        for (const auto& c : to) c->sendBinary(packet);
    }

    void publishMode() {
        std::string m;
        { std::lock_guard lock(mutex); m = mode; }
        publish(kSettings + "mode/operation", {{"OperatingMode", {{"mode", m}, {"pamode", "PAMETHOD_NONE"}}}}, true);
    }
    void publishSensor() {
        SensorSettings s{};
        bool a = false;
        { std::lock_guard lock(mutex); s = wanted; a = autoExposure; }
        publish(kSettings + "sensorcontrol/exposure", {{"SensorExposureTime", {{"exposure_us", s.exposureUs}, {"locked", false}}}}, true);
        publish(kSettings + "sensorcontrol/gain", {{"SensorGain", {{"gain", s.gain}, {"locked", false}}}}, true);
        publish(kSettings + "sensorcontrol/autoexposure", {{"SensorAutoExposure", {{"enabled", a}}}}, true);
    }

    void onClient(ix::WebSocket& socket, const ix::WebSocketMessagePtr& m) {
        if (m->type == ix::WebSocketMessageType::Close || m->type == ix::WebSocketMessageType::Error) {
            std::lock_guard lock(mutex);
            sessions.erase(&socket);
            return;
        }
        if (m->type != ix::WebSocketMessageType::Message) return;
        std::shared_ptr<Session> session;
        {
            std::lock_guard lock(mutex);
            auto& s = sessions[&socket];
            if (!s) s = std::make_shared<Session>();
            session = s;
        }
        try {
            session->decoder.feed(m->str); // each connection has its own thread
            while (auto p = session->decoder.next()) onPacket(socket, *session, *p);
        } catch (const mqtt::ProtocolError&) {
            socket.close();
        }
    }

    void onPacket(ix::WebSocket& socket, Session& session, const mqtt::Packet& p) {
        if (p.type == mqtt::Type::Connect) {
            const auto c = mqtt::parseConnect(p);
            {
                std::lock_guard lock(mutex);
                ++loginCount;
                if (ignoreLogin > 0) { --ignoreLogin; return; }
            }
            session.loggedIn = c.user == options.user && c.password == options.password;
            socket.sendBinary(mqtt::encodeConnAck(session.loggedIn ? 0 : 5));
        } else if (!session.loggedIn) {
            socket.close();
        } else if (p.type == mqtt::Type::Subscribe) {
            const auto s = mqtt::parseSubscribe(p);
            std::vector<std::string> packets{mqtt::encodeSubAck(s.id, s.filters.size())};
            {
                std::lock_guard lock(mutex);
                session.filters.insert(session.filters.end(), s.filters.begin(), s.filters.end());
                for (const auto& [topic, text] : retained)
                    if (std::any_of(s.filters.begin(), s.filters.end(), [&](const auto& f) { return mqtt::matches(f, topic); }))
                        packets.push_back(mqtt::encodePublish({topic, text, true}));
            }
            for (const auto& x : packets) socket.sendBinary(x);
        } else if (p.type == mqtt::Type::Publish) {
            onRequest(mqtt::parsePublish(p));
        } else if (p.type == mqtt::Type::PingReq) {
            socket.sendBinary(mqtt::encodeEmpty(mqtt::Type::PingResp));
        }
    }

    // staraid/settings/<group>/<name>/<id>
    void onRequest(const mqtt::Publish& m) {
        if (!m.topic.starts_with(kSettings)) return;
        const auto id = m.topic.rfind('/');
        const auto name = m.topic.substr(kSettings.size(), id <= kSettings.size() ? 0 : id - kSettings.size());
        if (std::count(name.begin(), name.end(), '/') != 1) return;
        const auto j = json::parse(m.payload, nullptr, false);
        if (!j.is_object() || j.empty() || !j.begin()->is_object()) return;
        const json& v = *j.begin();
        bool ok = true, sensorChanged = false, modeChanged = false;
        {
            std::lock_guard lock(mutex);
            if (ignore > 0) { --ignore; return; }
            if (refuse > 0) {
                --refuse;
                ok = false;
            } else if (name == "mode/operation") {
                const auto want = v.value("mode", "");
                ok = want == "IDLE" || want == "LIVEVIEW";
                if (ok) mode = want, modeChanged = true;
            } else if (name == "sensorcontrol/autoexposure") {
                const bool on = asBool(v, "enabled");
                if (autoExposure && !on)
                    events.emplace(Clock::now() + options.autoExposureLag, [this] { applyAutomatic(); });
                autoExposure = on;
                sensorChanged = true;
            } else if (name == "sensorcontrol/exposure") {
                wanted.exposureUs = std::clamp<std::int64_t>(asInt(v, "exposure_us"), 200, 5'000'000);
                sensorChanged = true;
            } else if (name == "sensorcontrol/gain") {
                want(wanted.exposureUs, static_cast<int>(std::clamp<std::int64_t>(asInt(v, "gain"), 0, 200)));
                sensorChanged = true;
            } else if (name == "liveview/control") {
                const auto kind = v.value("control", "");
                if (kind == "RAW" && mode == "LIVEVIEW") {
                    rawRequested = true;
                    rawFull = asBool(v, "capture_full");
                    if (asBool(v, "remove_raw")) rawFiles.clear();
                }
            } else {
                ok = false;
            }
        }
        wake.notify_all();
        if (modeChanged) publishMode();
        if (sensorChanged) publishSensor();
        publish(m.topic + "/response", {{"accepted", ok}}, false);
    }

    void applyAutomatic() {
        { std::lock_guard lock(mutex); want(kAutoExposureUs, kAutoGain); }
        publishSensor();
    }

    int gainNow() const { return Clock::now() - gainChangedAt < options.gainLag ? oldGain : wanted.gain; }

    void want(std::int64_t us, int gain) { // lock held
        if (gain != wanted.gain) {
            oldGain = gainNow();
            gainChangedAt = Clock::now();
        }
        wanted = {us, gain};
    }

    // ---- Threads ----

    void later(std::chrono::milliseconds d, std::function<void()> f) { // lock held
        events.emplace(Clock::now() + d, std::move(f));
        wake.notify_all();
    }

    void beat() {
        const auto up = uptimeMs();
        publish("staraid/core", {{"online", true}, {"timestamp", up}, {"epoch", up / 1000}}, true);
        std::lock_guard lock(mutex);
        later(options.heartbeat, [this] { beat(); });
    }

    void runEvents() {
        std::unique_lock lock(mutex);
        while (running) {
            if (events.empty()) { wake.wait(lock); continue; }
            const auto first = events.begin();
            if (Clock::now() < first->first) { wake.wait_until(lock, Clock::time_point(first->first)); continue; }
            const auto f = std::move(first->second);
            events.erase(first);
            lock.unlock();
            f();
            lock.lock();
        }
    }

    // Exposes back to back whenever Live View is on, whether or not anyone wants a frame.
    void runSensor() {
        std::unique_lock lock(mutex);
        while (running) {
            if (mode != "LIVEVIEW") { wake.wait(lock); continue; }
            if (autoExposure) want(kAutoExposureUs, kAutoGain);
            auto now = inUse; // settings changed now take effect in the frame after this one
            now.gain = gainNow(); // the new gain takes a moment to act, but the header shows it at once
            inUse = {roundExposure(wanted.exposureUs), wanted.gain};
            const bool rounded = inUse.exposureUs != wanted.exposureUs;
            if (rounded) {
                wanted.exposureUs = inUse.exposureUs;
                later(std::chrono::milliseconds(0), [this] { publishSensor(); });
            }
            const auto end = Clock::now() + microseconds(now.exposureUs);
            if (wake.wait_until(lock, end, [&] { return !running || mode != "LIVEVIEW"; })) continue;
            const auto endMs = uptimeMs(end);
            now.shownGain = wanted.gain;
            if (rawRequested) {
                rawRequested = false;
                if (lose > 0) --lose;
                else {
                    const double x = shiftX, y = shiftY; // where the stars were at the end of this exposure
                    later(options.rawDelay, [=, this, full = rawFull] { deliverRaw(now, endMs, full, x, y); });
                }
            } else {
                later(options.previewDelay, [=, this] { announce("subframe_" + std::to_string(endMs) + ".jpg", endMs, false); });
            }
            const auto next = end + options.deadTime;
            wake.wait_until(lock, next, [&] { return !running; });
        }
    }

    void announce(const std::string& file, std::int64_t endMs, bool raw) {
        // Like the real one, the 64-bit timestamp is sent as text, and raw notices leave the size at 0.
        publish("staraid/liveview/stream",
                {{"path", "/tmp/apex/images/" + file}, {"timestamp", std::to_string(endMs)}, {"lifetime", raw ? 0 : 3},
                 {"width", raw ? 0 : 1024}, {"height", raw ? 0 : 768}, {"raw", raw}}, false);
    }

    void deliverRaw(SensorSettings s, std::int64_t endMs, bool full, double x, double y) {
        auto file = render(s, endMs, full, x, y);
        const auto name = (full ? "fullframe_" : "subframe_") + std::to_string(endMs) + ".fits";
        {
            std::lock_guard lock(mutex);
            if (corrupt > 0) { --corrupt; file.resize(file.size() / 2); }
            rawFiles[name] = std::move(file);
        }
        announce(name, endMs, true);
    }

    std::string render(SensorSettings s, std::int64_t endMs, bool full, double dx, double dy) {
        const double amplify = std::pow(10.0, s.gain * 0.3 / 20); // gain steps are about 0.3 dB
        const double secs = static_cast<double>(s.exposureUs) / 1e6;
        std::vector<Star> sky;
        { std::lock_guard lock(mutex); sky = stars; }
        std::vector<float> light(static_cast<std::size_t>(kFullWidth) * kFullHeight, static_cast<float>(300 * secs));
        for (const auto& st : sky) {
            constexpr double sigma = 1.6;
            const double cx = st.x + dx + kBorder, cy = st.y + dy + kBorder;
            for (int y = static_cast<int>(cy) - 8; y <= static_cast<int>(cy) + 8; ++y)
                for (int x = static_cast<int>(cx) - 8; x <= static_cast<int>(cx) + 8; ++x) {
                    if (x < 0 || y < 0 || x >= kFullWidth || y >= kFullHeight) continue;
                    const double r2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
                    light[static_cast<std::size_t>(y) * kFullWidth + static_cast<std::size_t>(x)] +=
                        static_cast<float>(st.flux * secs * std::exp(-r2 / (2 * sigma * sigma)) / (2 * 3.14159265 * sigma * sigma));
                }
        }
        // A table of noise read from a random place in each row: far quicker than fresh numbers per pixel.
        static const std::vector<float> noise = [] {
            std::mt19937 g(7);
            std::normal_distribution<float> n;
            std::vector<float> t(1 << 16);
            for (auto& v : t) v = n(g);
            return t;
        }();
        std::vector<std::uint16_t> px(light.size(), 0);
        for (int y = kBorder; y < kFullHeight - kBorder; ++y) {
            std::size_t n = random();
            for (int x = kBorder; x < kFullWidth - kBorder; ++x) {
                const auto i = static_cast<std::size_t>(y) * kFullWidth + static_cast<std::size_t>(x);
                const double v = kOffset + amplify * (light[i] + noise[++n & 0xffff] * std::sqrt(kReadNoise * kReadNoise + 16.0 * light[i]));
                px[i] = static_cast<std::uint16_t>(static_cast<int>(std::clamp(v, 0.0, 65520.0)) & ~15); // 12-bit data
            }
        }
        int w = kFullWidth, h = kFullHeight;
        if (!full) { // the default 1024x768 subframe
            std::vector<std::uint16_t> cut;
            for (int y = 0; y < 768; ++y) {
                const auto row = px.begin() + (y + 146 + kBorder) * kFullWidth + 400 + kBorder;
                cut.insert(cut.end(), row, row + 1024);
            }
            px = std::move(cut);
            w = 1024;
            h = 768;
        }
        return encodeFits(w, h, px, {
            {"SENSOR_EXPOSURE_TIME", std::to_string(s.exposureUs) + "."}, {"SENSOR_GAIN", std::to_string(s.shownGain)},
            {"EPOCH", std::to_string(endMs / 1000)}, {"WIDTH", std::to_string(w)}, {"HEIGHT", std::to_string(h)},
            {"VALID_X", "32"}, {"VALID_Y", "32"}, {"VALID_W", "1896"}, {"VALID_H", "1064"}}); // W and H are wrong on the real one too
    }

    ix::HttpResponsePtr onHttp(const ix::HttpRequestPtr& r) {
        const std::string root = "/static/images/";
        std::string body;
        bool found = false;
        if (r->uri.starts_with(root)) {
            std::lock_guard lock(mutex);
            if (const auto f = rawFiles.find(r->uri.substr(root.size())); f != rawFiles.end()) body = f->second, found = true;
        } else if (r->uri == "/") {
            body = "SSAG simulator\n";
            found = true;
        }
        return std::make_shared<ix::HttpResponse>(found ? 200 : 404, found ? "OK" : "Not Found", ix::HttpErrorCode::Ok,
                                                  ix::WebSocketHttpHeaders(), body);
    }
};

Simulator::Simulator(Options o) {
    static const bool network = ix::initNetSystem();
    (void)network;
    impl_ = std::make_unique<Impl>(std::move(o));
}
Simulator::~Simulator() { stop(); }

void Simulator::start() {
    auto& s = *impl_;
    s.server.disablePerMessageDeflate();
    s.server.setOnClientMessageCallback([&s](std::shared_ptr<ix::ConnectionState>, ix::WebSocket& w, const ix::WebSocketMessagePtr& m) { s.onClient(w, m); });
    s.server.setOnConnectionCallback([&s](ix::HttpRequestPtr r, std::shared_ptr<ix::ConnectionState>) { return s.onHttp(r); });
    s.publishMode();
    s.publishSensor();
    const auto [ok, why] = s.server.listen();
    if (!ok) throw std::runtime_error("cannot start the simulator: " + why);
    { std::lock_guard lock(s.mutex); s.running = true; }
    s.server.start();
    s.eventLoop = std::thread([&s] { s.runEvents(); });
    s.sensor = std::thread([&s] { s.runSensor(); });
    s.beat();
}

void Simulator::stop() {
    auto& s = *impl_;
    { std::lock_guard lock(s.mutex); if (!s.running) return; s.running = false; }
    s.wake.notify_all();
    s.sensor.join();
    s.eventLoop.join();
    s.server.stop();
}

int Simulator::port() const { return impl_->server.getPort(); }

void Simulator::setStars(std::vector<Star> v) { std::lock_guard l(impl_->mutex); impl_->stars = std::move(v); }
void Simulator::moveStars(double dx, double dy) { std::lock_guard l(impl_->mutex); impl_->shiftX += dx; impl_->shiftY += dy; }

std::string Simulator::mode() const { std::lock_guard l(impl_->mutex); return impl_->mode; }
bool Simulator::autoExposure() const { std::lock_guard l(impl_->mutex); return impl_->autoExposure; }
std::int64_t Simulator::exposureUs() const { std::lock_guard l(impl_->mutex); return impl_->wanted.exposureUs; }
int Simulator::gain() const { std::lock_guard l(impl_->mutex); return impl_->wanted.gain; }
int Simulator::storedRawFiles() const { std::lock_guard l(impl_->mutex); return static_cast<int>(impl_->rawFiles.size()); }
int Simulator::clients() const { std::lock_guard l(impl_->mutex); return static_cast<int>(impl_->sessions.size()); }

void Simulator::setMode(const std::string& m) {
    { std::lock_guard l(impl_->mutex); impl_->mode = m; }
    impl_->wake.notify_all();
    impl_->publishMode();
}
void Simulator::changeFromWebPage(std::int64_t us, int gain, bool automatic) {
    { std::lock_guard l(impl_->mutex); impl_->want(us, gain); impl_->autoExposure = automatic; }
    impl_->publishSensor();
}
void Simulator::ignoreCommands(int n) { std::lock_guard l(impl_->mutex); impl_->ignore = n; }
void Simulator::ignoreLogins(int n) { std::lock_guard l(impl_->mutex); impl_->ignoreLogin = n; }
int Simulator::logins() const { std::lock_guard l(impl_->mutex); return impl_->loginCount; }
void Simulator::refuseCommands(int n) { std::lock_guard l(impl_->mutex); impl_->refuse = n; }
void Simulator::loseRawFrames(int n) { std::lock_guard l(impl_->mutex); impl_->lose = n; }
void Simulator::corruptRawFrames(int n) { std::lock_guard l(impl_->mutex); impl_->corrupt = n; }
void Simulator::goSilent(bool v) { std::lock_guard l(impl_->mutex); impl_->silent = v; }
void Simulator::dropConnections() { for (const auto& c : impl_->server.getClients()) c->close(); }

} // namespace ssag::sim
