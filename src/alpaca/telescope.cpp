#include "alpaca/telescope.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace alpaca {

using namespace celestron;

namespace {

constexpr std::uint16_t kUsbVendor = 0x067B, kUsbProduct = 0x23A3;

std::string degrees(double d) {
    char s[32];
    std::snprintf(s, sizeof s, "%.0f°", d);
    return s;
}

struct Counted {
    explicit Counted(std::atomic<int>& c) : count(c) { ++count; }
    ~Counted() { --count; }
    std::atomic<int>& count;
};

} // namespace

std::unique_ptr<ByteStream> openMountPort(const std::string& port) {
    if (!port.empty()) return openSerial(port, 9600);
    const auto ports = findUsbSerial(kUsbVendor, kUsbProduct); // a common chip, so other cables can have it too
    if (ports.empty()) throw LinkError("no hand control was found: connect its USB cable, or give its port with --mount-port");
    if (ports.size() > 1) throw LinkError("more than one possible hand control was found: choose one with --mount-port");
    return openSerial(ports.front(), 9600);
}

Telescope::Telescope(TelescopeOptions o) : options_(std::move(o)), limits_(options_.limits) {
    if (!limits_.sensible()) limits_ = {};
}

Telescope::~Telescope() {
    connector_.wait();
    disconnect();
}

void Telescope::requireConnected() const {
    if (!connected_) throw DeviceError(kNotConnected, lostWhy_.empty() ? "the mount is not connected" : "the mount was lost: " + lostWhy_);
}
void Telescope::requireStill() const {
    if (busy()) throw DeviceError(kInvalidOperation, "the mount is still moving: stop it first");
}
void Telescope::note(const std::string& s) const {
    if (options_.log) options_.log("mount: " + s);
}
void Telescope::fail(const std::string& why) {
    error_ = notice_ = why;
    note(why);
}

// ---- Talking to the mount (io lock held) ----

void Telescope::openLink() {
    auto hand = std::make_unique<HandControl>(options_.open(), options_.replyTimeout);
    hand->synchronise();
    const auto version = hand->version();
    if (version < Version{4, 10}) throw DeviceError(kInvalidOperation, "the hand control's firmware is too old: version 4.10 or later is needed");
    if (const int m = hand->model(); m != 11 && m != 12)
        throw DeviceError(kInvalidOperation, "only the NexStar SE is supported so far, and this is mount model " + std::to_string(m));
    if (!hand->aligned()) throw DeviceError(kInvalidOperation, "the mount is not aligned. Align it on its hand control first, then connect");
    const auto mode = hand->tracking();
    if (mode == Tracking::EquatorialNorth || mode == Tracking::EquatorialSouth)
        throw DeviceError(kInvalidOperation, "the mount is set up for a wedge. Set its tracking mode to Alt-Az on the hand control");
    const auto site = hand->site();
    const auto clock = std::chrono::duration_cast<std::chrono::seconds>(hand->time() - std::chrono::system_clock::now());
    const auto position = hand->position();
    const auto direction = hand->direction();
    const bool going = hand->goingTo();
    hand_ = std::move(hand);

    std::lock_guard lock(mutex_);
    char v[32];
    std::snprintf(v, sizeof v, "%d.%02d", version.major, version.minor);
    firmware_ = v;
    site_ = site;
    clockError_ = clock;
    mode_ = mode;
    if (!busy()) tracking_ = mode != Tracking::Off;
    if (connected_) turned_ += wrapSigned(direction.azimuth - direction_.azimuth, 360); // back after a short loss
    position_ = position;
    direction_ = direction;
    goingSeen_ = going;
}

void Telescope::loseLink(const std::string& why) {
    hand_.reset();
    std::lock_guard lock(mutex_);
    if (!lostSince_) {
        lostSince_ = Clock::now();
        note("lost (" + why + "), trying to get it back");
    }
    lostWhy_ = why;
    if (speeds_[0] != 0 || speeds_[1] != 0) stopping_ = true; // it keeps turning by itself. A GoTo ends by itself.
}

// Brings the mount's tracking in line with what is wanted, after a move or a stop has disturbed it.
void Telescope::applyTracking() {
    bool on;
    {
        std::lock_guard lock(mutex_);
        on = tracking_;
    }
    const auto mode = on ? Tracking::AltAz : Tracking::Off;
    hand_->setTracking(mode);
    std::lock_guard lock(mutex_);
    mode_ = mode;
}

// In the east the sky rises, in the west it sets, wherever on Earth the mount is.
bool Telescope::leavingLimits() const {
    const bool rising = direction_.azimuth < 180;
    return rising ? direction_.altitude > limits_.highest : direction_.altitude < limits_.lowest;
}

void Telescope::keepWithinLimits() {
    const double altitude = direction_.altitude;
    if (stopping_) return;
    if (speeds_[0] != 0 || speeds_[1] != 0) {
        const double soon = altitude + speeds_[1]; // where it is in a second: the next look and the stop take time
        if (speeds_[1] > 0 && soon > limits_.highest) fail("stopped at the highest allowed altitude, " + degrees(limits_.highest));
        else if (speeds_[1] < 0 && soon < limits_.lowest) fail("stopped at the lowest allowed altitude, " + degrees(limits_.lowest));
        else if (std::abs(turned_) > options_.cable && turned_ * speeds_[0] > 0)
            fail("stopped after turning " + degrees(std::abs(turned_)) + " in one direction, to protect the cables");
        else return;
        stopping_ = hurry_ = true;
    } else if (going_ && altitude > limits_.highest + 3) {
        fail("stopped above the highest allowed altitude, " + degrees(limits_.highest));
        stopping_ = hurry_ = true;
    } else if (!busy() && tracking_ && leavingLimits()) {
        fail("tracking was switched off at " + degrees(altitude) + ", outside the allowed altitudes");
        error_.clear(); // no slew failed
        tracking_ = false;
        stopping_ = hurry_ = true; // also switches the tracking off
    }
}

void Telescope::poll() {
    bool stopping, wasBusy;
    int n;
    {
        std::lock_guard lock(mutex_);
        stopping = stopping_;
        wasBusy = busy();
        n = polls_++;
    }
    if (stopping) hand_->stop(); // again and again until it stands still
    else if (urgent_) return;
    if (n % 10 == 9 && !hand_->aligned()) throw DeviceError(kInvalidOperation, "the mount is no longer aligned");
    const bool going = hand_->goingTo(); // first, so that the position is at least as new
    if (!stopping && urgent_) return;
    const auto position = hand_->position();
    if (!stopping && urgent_) return;
    const auto direction = hand_->direction();
    std::optional<Tracking> mode;
    if (!wasBusy && !going) mode = hand_->tracking(); // it can be changed on the hand control

    bool settle = false;
    {
        std::lock_guard lock(mutex_);
        const auto before = direction_;
        const double turn = wrapSigned(direction.azimuth - before.azimuth, 360), climb = direction.altitude - before.altitude;
        const double shift = separation(position, position_);
        turned_ += turn;
        position_ = position;
        direction_ = direction;
        goingSeen_ = going;
        if (mode) {
            mode_ = *mode;
            tracking_ = mode_ != Tracking::Off;
        }
        if (shift > 0.005) lastMoved_ = Clock::now();
        if (stopping_ && !stopping) return; // asked for just now: the next round sees to it
        if (stopping) {
            // Tracking moves it by less than this between two looks, except close to the zenith.
            settle = !going && std::abs(turn * std::cos(direction.altitude * 0.01745)) < 0.02 && std::abs(climb) < 0.02;
        } else if (going_ && !going) {
            // Not at once: a short GoTo may not have begun yet, and the last answer may be older than the command.
            quiet_ = shift < 0.005 ? quiet_ + 1 : 0;
            const double off = separation(position, goal_);
            const bool there = off <= options_.arrived;
            if (quiet_ >= (there ? 2 : 8)) {
                if (!there) {
                    char s[160];
                    std::snprintf(s, sizeof s, "the GoTo ended %.1f degrees from its target. The hand control may have refused it: check its slew limits", off);
                    fail(s);
                }
                settle = true;
            }
        } else if (going_ && Clock::now() - lastMoved_ > options_.stall) {
            fail("the mount has stopped moving in the middle of a GoTo. Is something in its way?");
            stopping_ = hurry_ = true;
        } else {
            quiet_ = 0;
        }
        if (!settle) keepWithinLimits();
    }
    if (!settle) return;
    applyTracking();
    std::lock_guard lock(mutex_);
    going_ = stopping_ = false;
    speeds_[0] = speeds_[1] = 0;
    changed_.notify_all();
}

void Telescope::run(std::stop_token stop) {
    while (!stop.stop_requested()) {
        {
            std::unique_lock lock(mutex_);
            const auto pause = lostSince_ ? options_.retryPause : busy() ? options_.movingPoll : options_.idlePoll;
            wake_.wait_for(lock, stop, pause, [&] { return hurry_; });
            hurry_ = false;
        }
        if (stop.stop_requested()) return;
        std::lock_guard io(io_);
        try {
            if (!hand_) openLink();
            poll();
            std::lock_guard lock(mutex_);
            if (lostSince_) note("it is back");
            lostSince_.reset();
            lostWhy_.clear();
        } catch (const std::exception& e) {
            loseLink(e.what());
            std::lock_guard lock(mutex_);
            if (Clock::now() - *lostSince_ < options_.recovery) continue;
            notice_ = "the mount was lost: " + lostWhy_ + (stopping_ ? ". IT MAY STILL BE TURNING" : "");
            note("gave up" + std::string(stopping_ ? ". It may still be turning: use the hand control or switch it off" : ""));
            connected_ = going_ = goingSeen_ = stopping_ = false;
            speeds_[0] = speeds_[1] = 0;
            changed_.notify_all();
            return;
        }
    }
}

// ---- Connecting ----

void Telescope::connect() {
    std::lock_guard control(control_);
    {
        std::lock_guard lock(mutex_);
        if (connected_) return;
    }
    if (worker_.joinable()) worker_.join(); // it ended when the mount was lost
    std::lock_guard io(io_);
    try {
        openLink();
    } catch (const LinkError& e) {
        hand_.reset();
        throw DeviceError(kDriverError, e.what());
    }
    std::lock_guard lock(mutex_);
    connected_ = true;
    going_ = stopping_ = hurry_ = false;
    speeds_[0] = speeds_[1] = 0;
    tracking_ = mode_ != Tracking::Off;
    turned_ = 0;
    polls_ = quiet_ = 0;
    error_.clear();
    notice_.clear();
    lostWhy_.clear();
    lostSince_.reset();
    targetRa_.reset();
    targetDec_.reset();
    if (std::abs(clockError_.count()) > 60) note("the hand control's clock is " + std::to_string(clockError_.count()) + " s from this computer's");
    worker_ = std::jthread([this](std::stop_token s) { run(s); });
}

void Telescope::disconnect() {
    std::lock_guard control(control_);
    bool stopFirst;
    {
        std::lock_guard lock(mutex_);
        stopFirst = connected_ && (going_ || stopping_ || speeds_[0] != 0 || speeds_[1] != 0);
    }
    if (stopFirst) {
        try {
            stop();
        } catch (const DeviceError&) {
            // the background thread keeps trying
        }
        std::unique_lock lock(mutex_);
        if (!changed_.wait_for(lock, options_.stopWait, [&] { return !stopping_; })) note("disconnecting without a confirmed stop: check the mount");
    }
    worker_ = {};
    std::lock_guard io(io_);
    hand_.reset();
    std::lock_guard lock(mutex_);
    connected_ = going_ = goingSeen_ = stopping_ = false;
    speeds_[0] = speeds_[1] = 0;
    error_.clear();
    lostWhy_.clear();
    lostSince_.reset();
}

void Telescope::beginConnect() { connector_.connect(connected(), [this] { connect(); }); }
void Telescope::beginDisconnect() { connector_.disconnect(connected(), [this] { disconnect(); }); }
bool Telescope::connecting() const { return connector_.connecting(); }
bool Telescope::connected() const {
    std::lock_guard lock(mutex_);
    return connected_;
}

// ---- Reading ----

Equatorial Telescope::position() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return position_;
}
Horizontal Telescope::direction() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return direction_;
}
Site Telescope::site() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return site_;
}
std::chrono::system_clock::time_point Telescope::time() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return std::chrono::system_clock::now() + clockError_;
}
double Telescope::siderealTime() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return siderealHours(std::chrono::system_clock::now() + clockError_, site_.longitude);
}
bool Telescope::slewing() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!busy() && !error_.empty()) throw DeviceError(kDriverError, error_);
    return busy();
}
bool Telescope::tracking() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return tracking_;
}
double Telescope::turned() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return turned_;
}
std::string Telescope::firmware() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return firmware_;
}
std::string Telescope::notice() const {
    std::lock_guard lock(mutex_);
    return notice_;
}
Limits Telescope::limits() const {
    std::lock_guard lock(mutex_);
    return limits_;
}
void Telescope::setLimits(Limits l) {
    if (!l.sensible()) throw DeviceError(kInvalidValue, "the limits must lie between -10 and 90 degrees, at least 10 apart");
    std::lock_guard lock(mutex_);
    limits_ = l;
}

// ---- Targets ----

void Telescope::setTargetRa(double v) {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!(v >= 0 && v < 24)) throw DeviceError(kInvalidValue, "right ascension must be from 0 to below 24 hours");
    targetRa_ = v;
}
void Telescope::setTargetDec(double v) {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!(v >= -90 && v <= 90)) throw DeviceError(kInvalidValue, "declination must be -90 to 90 degrees");
    targetDec_ = v;
}
double Telescope::targetRa() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!targetRa_) throw DeviceError(kInvalidOperation, "no target has been set");
    return *targetRa_;
}
double Telescope::targetDec() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!targetDec_) throw DeviceError(kInvalidOperation, "no target has been set");
    return *targetDec_;
}
Equatorial Telescope::target() const { return {targetRa(), targetDec()}; }

// ---- Moving ----

void Telescope::checkTarget(Equatorial e) const {
    const auto to = toHorizontal(e, siderealHours(std::chrono::system_clock::now() + clockError_, site_.longitude), site_.latitude);
    if (to.altitude > limits_.highest)
        throw DeviceError(kInvalidOperation, "the target is at " + degrees(to.altitude) + ", above the highest allowed altitude of " + degrees(limits_.highest) + " (see the setup page)");
    if (to.altitude < limits_.lowest)
        throw DeviceError(kInvalidOperation, "the target is at " + degrees(to.altitude) + ", below the lowest allowed altitude of " + degrees(limits_.lowest) + " (see the setup page)");
    if (std::abs(turned_) > options_.cable) // the hand control chooses the direction, so it could wind up further
        throw DeviceError(kInvalidOperation, "the mount has turned " + degrees(std::abs(turned_)) + (turned_ > 0 ? " clockwise" : " anticlockwise") +
                                                 " since connecting. Turn it back with the arrow buttons first, to protect the cables");
}

void Telescope::goTo(Equatorial e) {
    setTargetRa(e.ra);
    setTargetDec(e.dec);
    const Counted urgent(urgent_);
    std::lock_guard io(io_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        if (!hand_) throw DeviceError(kDriverError, "the mount is not answering; trying to get it back");
        requireStill();
        if (!tracking_) throw DeviceError(kInvalidOperation, "switch tracking on before a GoTo");
        checkTarget(e);
        error_.clear();
        going_ = true; // before the command, so that nobody can see it as finished too early
        goal_ = e;
        quiet_ = 0;
        lastMoved_ = Clock::now();
    }
    try {
        hand_->goTo(e);
    } catch (const LinkError& x) {
        std::lock_guard lock(mutex_);
        stopping_ = hurry_ = true; // it may have started all the same
        wake_.notify_all();
        throw DeviceError(kDriverError, std::string("the mount did not confirm the GoTo, so it is being stopped: ") + x.what());
    }
    std::lock_guard lock(mutex_);
    hurry_ = true;
    wake_.notify_all();
}

void Telescope::goToAndWait(Equatorial e) {
    goTo(e);
    std::unique_lock lock(mutex_);
    if (!changed_.wait_for(lock, std::chrono::minutes(5), [&] { return !going_; })) throw DeviceError(kDriverError, "the GoTo is taking too long");
    requireConnected();
    if (!error_.empty()) throw DeviceError(kDriverError, error_);
    if (separation(position_, e) > options_.arrived) throw DeviceError(kInvalidOperation, "the GoTo was stopped");
}

void Telescope::sync(Equatorial e) {
    setTargetRa(e.ra);
    setTargetDec(e.dec);
    const Counted urgent(urgent_);
    std::lock_guard io(io_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        if (!hand_) throw DeviceError(kDriverError, "the mount is not answering; trying to get it back");
        requireStill();
        if (!tracking_) throw DeviceError(kInvalidOperation, "switch tracking on before a sync");
    }
    try {
        try {
            hand_->sync(e);
        } catch (const LinkError&) {
            hand_->sync(e); // the same sync twice does no harm
        }
        const auto position = hand_->position();
        std::lock_guard lock(mutex_);
        position_ = position;
    } catch (const LinkError& x) {
        throw DeviceError(kDriverError, std::string("the mount did not confirm the sync: ") + x.what());
    }
}

void Telescope::setTracking(bool on) {
    const Counted urgent(urgent_);
    std::lock_guard io(io_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        if (!hand_) throw DeviceError(kDriverError, "the mount is not answering; trying to get it back");
        if (busy()) { // takes effect when it stands still
            tracking_ = on;
            return;
        }
        if (on && leavingLimits())
            throw DeviceError(kInvalidOperation, "tracking would lead further outside the allowed altitudes, " + degrees(limits_.lowest) + " to " + degrees(limits_.highest) + " (see the setup page)");
    }
    const auto mode = on ? Tracking::AltAz : Tracking::Off;
    try {
        hand_->setTracking(mode);
    } catch (const LinkError& x) {
        throw DeviceError(kDriverError, std::string("the mount did not confirm the change of tracking: ") + x.what());
    }
    std::lock_guard lock(mutex_);
    tracking_ = on;
    mode_ = mode;
}

void Telescope::move(Axis axis, double rate) {
    const std::size_t a = axis == Axis::Azimuth ? 0 : 1;
    int step = 0;
    for (std::size_t i = 0; i < kSpeeds.size() && rate != 0; ++i)
        if (std::abs(std::abs(rate) / kSpeeds[i] - 1) < 0.001) step = static_cast<int>(i) + 1;
    if (step == 0 && rate != 0) throw DeviceError(kInvalidValue, "this is not one of the speeds in AxisRates");

    const Counted urgent(urgent_);
    if (rate != 0) { // the arrow may be pressed again before the last stop is confirmed
        std::unique_lock lock(mutex_);
        requireConnected();
        changed_.wait_for(lock, options_.stopWait, [&] { return !stopping_; });
    }
    std::lock_guard io(io_);
    bool suspend = false;
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        error_.clear();
        if (rate == 0) {
            if (speeds_[a] == 0) return;
            speeds_[a] = 0;
            if (speeds_[1 - a] == 0) stopping_ = true; // the background thread makes sure, then restores the tracking
        } else {
            if (!hand_) throw DeviceError(kDriverError, "the mount is not answering; trying to get it back");
            if (going_ || goingSeen_ || stopping_) requireStill();
            if (a == 1 && rate > 0 && direction_.altitude + rate > limits_.highest)
                throw DeviceError(kInvalidOperation, "the mount is at its highest allowed altitude, " + degrees(limits_.highest) + " (see the setup page)");
            if (a == 1 && rate < 0 && direction_.altitude + rate < limits_.lowest)
                throw DeviceError(kInvalidOperation, "the mount is at its lowest allowed altitude, " + degrees(limits_.lowest) + " (see the setup page)");
            if (a == 0 && std::abs(turned_) > options_.cable && turned_ * rate > 0)
                throw DeviceError(kInvalidOperation, "the mount has turned " + degrees(std::abs(turned_)) + " this way already. Turn it back first, to protect the cables");
            suspend = !busy() && mode_ != Tracking::Off; // Celestron: switch tracking off before a move
            speeds_[a] = rate;
        }
    }
    try {
        if (!hand_) throw LinkError("the mount is not answering");
        if (suspend) {
            hand_->setTracking(Tracking::Off);
            std::lock_guard lock(mutex_);
            mode_ = Tracking::Off;
        }
        hand_->move(axis, rate < 0 ? -step : step);
    } catch (const LinkError& x) {
        std::lock_guard lock(mutex_);
        stopping_ = hurry_ = true;
        wake_.notify_all();
        throw DeviceError(kDriverError, std::string("the mount did not confirm the ") + (rate == 0 ? "stop, still trying: " : "move, so it is being stopped: ") + x.what());
    }
    std::lock_guard lock(mutex_);
    hurry_ = true;
    wake_.notify_all();
}

void Telescope::stop() {
    const Counted urgent(urgent_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        error_.clear();
        stopping_ = true; // even if it seems to stand still. From here on the background thread repeats it as needed.
    }
    std::string why;
    {
        std::lock_guard io(io_);
        try {
            if (!hand_) throw LinkError("the mount is not answering");
            hand_->stop();
        } catch (const LinkError& e) {
            why = e.what();
        }
    }
    std::lock_guard lock(mutex_);
    hurry_ = true;
    wake_.notify_all();
    if (!why.empty()) throw DeviceError(kDriverError, "the stop is not confirmed yet, still trying: " + why);
}

} // namespace alpaca
