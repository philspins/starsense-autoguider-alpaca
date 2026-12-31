#include "alpaca/telescope.hpp"
#include "celestron/hand_control.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace alpaca {

using namespace celestron;

namespace {

constexpr std::uint16_t kUsbVendor = 0x067B, kUsbProduct = 0x23A3;
constexpr double kArrived = 0.002; // degrees: a GoTo is done when the telescope is this close, 7 arcseconds
// A fast GoTo of the motor ends roughly, and may first run 3.9 degrees too far (measured on a 6SE). So it is only used
// for longer ways, and aimed this many degrees short.
constexpr double kShort = 5, kSlowly = 8;
constexpr Axis kAxes[] = {Axis::Azimuth, Axis::Altitude};

std::string degrees(double d, int digits = 0) {
    char s[32];
    std::snprintf(s, sizeof s, "%.*f°", digits, d);
    return s;
}

double seconds(std::chrono::system_clock::duration d) { return std::chrono::duration<double>(d).count(); }

} // namespace

std::unique_ptr<ByteStream> openMountPort(const std::string& port) {
    if (!port.empty()) return openSerial(port, 9600);
    const auto ports = findUsbSerial(kUsbVendor, kUsbProduct); // a common chip, so other cables can have it too
    if (ports.empty()) throw LinkError("no hand control was found");
    if (ports.size() > 1) throw LinkError("more than one possible hand control was found: choose one with --mount-port");
    return openSerial(ports.front(), 9600);
}

std::unique_ptr<MotorLink> reachMotors(AuxPort& cable, const std::string& handControlPort) {
    std::string why;
    if (handControlPort.empty()) {
        try {
            auto link = cable.link(std::chrono::milliseconds(400), 3);
            link->send(Device::Azimuth, Command::GetVersion, {}, 2);
            return link;
        } catch (const LinkError& e) {
            why = std::string("through the focus motor's cable: ") + e.what() + "; ";
        }
    }
    try {
        auto hand = std::make_unique<HandControl>(openMountPort(handControlPort));
        hand->synchronise();
        hand->send(Device::Azimuth, Command::GetVersion, {}, 2);
        return hand;
    } catch (const LinkError& e) {
        throw LinkError("the mount did not answer (" + why + "through a hand control's cable: " + e.what() + ")");
    }
}

Telescope::Telescope(TelescopeOptions o) : options_(std::move(o)), remembered_(options_.turned), limits_(options_.limits), azimuth_(options_.turned) {
    if (!limits_.sensible()) limits_ = {};
    if (options_.site) setSite(*options_.site);
}

Telescope::~Telescope() {
    connector_.wait();
    disconnect();
}

void Telescope::requireConnected() const {
    if (!connected_) throw DeviceError(kNotConnected, lostWhy_.empty() ? "the mount is not connected" : "the mount was lost: " + lostWhy_);
}
void Telescope::requireIdle(bool byAlignment) const {
    if (byAlignment && alignStop_.stop_requested()) throw DeviceError(kInvalidOperation, "the alignment was stopped");
    if (aligning_ && !byAlignment) throw DeviceError(kInvalidOperation, "the alignment is running: wait for it or stop it first");
    if (busy()) throw DeviceError(kInvalidOperation, "the mount is still moving: stop it first");
}
void Telescope::requireMotors() const {
    if (!motors_) throw DeviceError(kDriverError, "the mount is not answering; trying to get it back");
}
void Telescope::note(const std::string& s) const {
    if (options_.log) options_.log("mount: " + s);
}
void Telescope::fail(const std::string& why) {
    error_ = notice_ = why;
    note(why);
}
void Telescope::hurry() {
    hurry_ = true;
    wake_.notify_all();
}

void Telescope::remember(double change) {
    double turned;
    {
        std::lock_guard lock(mutex_);
        turned = azimuth_;
    }
    if (!options_.onTurned || std::abs(turned - remembered_) <= change) return;
    remembered_ = turned;
    try {
        options_.onTurned(turned);
    } catch (const std::exception& e) {
        note(std::string("how far the mount has turned could not be saved: ") + e.what());
    }
}

void Telescope::take(Angles a, Time t) {
    azimuth_ += wrapSigned(a.azimuth - angles_.azimuth, 360);
    angles_ = a;
    read_ = t;
    position_ = alignment_.toSky(a, t);
    direction_ = alignment_.toSky(a);
}

double Telescope::cablePlan(double azimuth) const {
    const double near = azimuth_ + wrapSigned(azimuth - angles_.azimuth, 360);
    return near > limits_.rotation ? near - 360 : near < -limits_.rotation ? near + 360 : near;
}

// ---- Talking to the motors (io lock held) ----

void Telescope::stopMotors() {
    std::string why;
    for (const auto a : kAxes) try { // both, even if one fails
        motors_->stop(a);
    } catch (const LinkError& e) {
        why = e.what();
    }
    if (!why.empty()) throw LinkError(why);
}

void Telescope::openLink() {
    motors_.reset(); // closes the cable first
    auto motors = std::make_unique<Motors>(options_.open());
    const auto v = motors->version(Axis::Azimuth);
    motors->angles();
    motors_ = std::move(motors);
    std::lock_guard lock(mutex_);
    char s[32];
    std::snprintf(s, sizeof s, "%d.%02d", v.major, v.minor);
    firmware_ = s;
}

void Telescope::loseLink(const std::string& why) {
    motors_.reset();
    steered_.reset();
    std::lock_guard lock(mutex_);
    if (!lostSince_) {
        lostSince_ = Clock::now();
        note("lost (" + why + "), trying to get it back");
    }
    lostWhy_ = why;
    if (speeds_[0] != 0 || speeds_[1] != 0) stopping_ = true; // it keeps turning by itself. A GoTo ends by itself.
}

// Begins the next part of a GoTo.
void Telescope::launch() {
    double azimuth, altitude;
    bool azimuthFast, altitudeFast;
    const auto aim = [](double way, bool& fast) { // how far to go now
        fast = std::abs(way) > kSlowly;
        return fast ? way - std::copysign(kShort, way) : way;
    };
    {
        std::lock_guard lock(mutex_);
        const auto to = alignment_.toMotors(goal_, options_.now());
        double way = cablePlan(to.azimuth) - azimuth_;
        // The motor takes the shorter way round. If that is the wrong one, go there in parts.
        if (std::abs(way) > 150) way = std::copysign(120, way);
        way = aim(way, azimuthFast);
        legEnd_ = azimuth_ + way;
        legLength_ = std::abs(way);
        azimuth = angles_.azimuth + way;
        altitudeEnd_ = altitude = angles_.altitude + aim(to.altitude - angles_.altitude, altitudeFast);
        stage_ = Stage::Turning;
        waiting_ = 0;
    }
    motors_->goTo(Axis::Azimuth, azimuth, azimuthFast);
    motors_->goTo(Axis::Altitude, altitude, altitudeFast);
}

// Sets both motors to the speed at which the place moves, plus a little to make up for being ahead or behind.
bool Telescope::follow(Equatorial place) {
    Angles now, soon, ahead;
    Time t;
    {
        std::lock_guard lock(mutex_);
        t = read_;
        now = alignment_.toMotors(place, t);
        soon = alignment_.toMotors(place, t + std::chrono::seconds(10));
        ahead = {wrapSigned(now.azimuth - angles_.azimuth, 360), now.altitude - angles_.altitude};
    }
    const double pause = steered_ ? std::clamp(seconds(t - *steered_), 0.1, 10.0) : 1;
    steered_ = t;
    const auto speed = [&](double from, double to, double off) { return wrapSigned(to - from, 360) / 10 + std::clamp(off / (3 * pause), -0.5, 0.5); };
    motors_->turn(Axis::Azimuth, speed(now.azimuth, soon.azimuth, ahead.azimuth));
    motors_->turn(Axis::Altitude, speed(now.altitude, soon.altitude, ahead.altitude));
    return std::hypot(ahead.azimuth * std::cos(now.altitude * 0.01745), ahead.altitude) < kArrived;
}

// In the east the sky rises, in the west it sets, wherever on Earth the mount is.
bool Telescope::leavingLimits() const {
    // Low down there is nothing to hit, and it all begins with a level tube, so tracking may go a little lower.
    return direction_.azimuth < 180 ? direction_.altitude > limits_.highest : direction_.altitude < std::min(limits_.lowest, 0.0) - 3;
}

void Telescope::keepWithinLimits() {
    if (stopping_) return;
    const double altitude = direction_.altitude;
    if (speeds_[0] != 0 || speeds_[1] != 0) {
        const double soon = altitude + speeds_[1]; // where it is in a second: the next look and the stop take time
        if (speeds_[1] > 0 && soon > limits_.highest) fail("stopped at the highest allowed altitude, " + degrees(limits_.highest));
        else if (speeds_[1] < 0 && soon < limits_.lowest) fail("stopped at the lowest allowed altitude, " + degrees(limits_.lowest));
        else if (std::abs(azimuth_) > limits_.rotation && azimuth_ * speeds_[0] > 0)
            fail("stopped after turning " + degrees(std::abs(azimuth_)) + " in one direction, to protect the cables");
        else return;
    } else if (stage_ != Stage::None && altitude > limits_.highest + 3) {
        fail("stopped above the highest allowed altitude, " + degrees(limits_.highest));
    } else if (stage_ != Stage::None && std::abs(legEnd_ - azimuth_) > legLength_ + 10) {
        fail("the mount turned the wrong way round, so it was stopped to protect the cables");
    } else if (stage_ == Stage::Turning && Clock::now() - lastMoved_ > options_.stall) {
        fail("the mount has stopped moving in the middle of a GoTo. Is something in its way?");
    } else if (!busy() && tracking_ && (leavingLimits() || std::abs(azimuth_) > limits_.rotation + 60)) {
        fail(leavingLimits() ? "tracking was switched off at " + degrees(altitude) + ", outside the allowed altitudes" : "tracking was switched off to protect the cables");
        error_.clear(); // no slew failed
        tracking_ = false;
    } else return;
    stopping_ = hurry_ = true;
}

void Telescope::poll() {
    bool stopping;
    {
        std::lock_guard lock(mutex_);
        stopping = stopping_;
    }
    if (stopping) stopMotors(); // again and again until it stands still
    const auto a = motors_->angles();
    const auto t = options_.now();

    Stage stage;
    bool tracking, still;
    Equatorial place;
    {
        std::lock_guard lock(mutex_);
        const double turn = wrapSigned(a.azimuth - angles_.azimuth, 360), climb = a.altitude - angles_.altitude;
        if (std::hypot(wrapSigned(a.azimuth, 360), a.altitude) < 0.1 && std::hypot(turn, climb) > 2 + 6 * seconds(t - read_)) {
            known_ = false;
            throw DeviceError(kInvalidOperation, "the mount was switched off and on, so it has to be aligned again. Level the tube, point it north and connect");
        }
        // By the speed, because two readings in quick succession hardly differ while it is still running out.
        still = std::hypot(turn, climb) < 0.0001 + 0.05 * std::max(seconds(t - read_), 0.0);
        take(a, t);
        if (std::abs(turn) + std::abs(climb) > 0.005) lastMoved_ = Clock::now();
        if (stopping_ && !stopping) return; // asked for just now: the next round sees to it
        if (stopping && still) {
            stopping_ = false;
            stage_ = Stage::None;
            speeds_[0] = speeds_[1] = 0;
            hold_ = position_;
            steered_.reset();
            changed_.notify_all();
        }
        keepWithinLimits();
        if (stopping_ || speeds_[0] != 0 || speeds_[1] != 0) return;
        stage = stage_;
        tracking = tracking_;
        place = stage == Stage::None ? hold_ : goal_;
    }

    if (stage == Stage::None) {
        if (tracking) follow(place);
        return;
    }
    if (stage != Stage::Settling) {
        // The motors say that they are finished while they are still running out.
        if (!motors_->finished(Axis::Azimuth) || !motors_->finished(Axis::Altitude) || !still) {
            waiting_ = 0;
            return;
        }
        bool there, last;
        {
            std::lock_guard lock(mutex_);
            // Not at once: the angles may have been read just before it finished, or it may not have begun yet.
            there = std::abs(legEnd_ - azimuth_) < 2 && std::abs(altitudeEnd_ - angles_.altitude) < 2;
            if (!there && ++waiting_ >= 8) {
                fail("the GoTo ended far from its target");
                stopping_ = hurry_ = true;
            }
            const auto to = alignment_.toMotors(goal_, t);
            const double azimuth = std::abs(cablePlan(to.azimuth) - azimuth_), altitude = std::abs(to.altitude - angles_.altitude);
            last = azimuth < 0.03 && altitude < 0.03;
        }
        if (!there) return;
        if (!last && ++parts_ < 12) return launch();
        std::lock_guard lock(mutex_);
        stage_ = Stage::Settling;
        settling_ = 0;
        steered_.reset();
    }
    const bool exactly = follow(place);
    std::lock_guard lock(mutex_);
    if (stopping_) return;
    if (exactly) {
        stage_ = Stage::None;
        hold_ = goal_;
        changed_.notify_all();
    } else if (++settling_ > 80) {
        fail("the mount does not settle on its target");
        stopping_ = hurry_ = true;
    }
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
            if (!motors_) openLink();
            poll();
            remember(30);
            std::lock_guard lock(mutex_);
            if (lostSince_) note("it is back");
            lostSince_.reset();
            lostWhy_.clear();
        } catch (const std::exception& e) {
            loseLink(e.what());
            std::lock_guard lock(mutex_);
            if (known_ && Clock::now() - *lostSince_ < options_.recovery) continue;
            const bool turning = known_ && (tracking_ || busy());
            notice_ = "the mount was lost: " + lostWhy_ + (turning ? ". IT MAY STILL BE TURNING: switch it off" : "");
            note(turning ? "gave up. It may still be turning: switch it off" : "gave up");
            connected_ = stopping_ = tracking_ = false;
            stage_ = Stage::None;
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
        if (!site_) throw DeviceError(kInvalidOperation, "enter your location on the mount's setup page first");
    }
    if (worker_.joinable()) worker_.join(); // it ended when the mount was lost
    std::lock_guard io(io_);
    Angles a;
    try {
        openLink();
        stopMotors(); // an earlier program may have left it tracking
        a = motors_->angles();
    } catch (const LinkError& e) {
        motors_.reset();
        throw DeviceError(kDriverError, e.what());
    }
    bool cordwrap = false;
    try {
        cordwrap = motors_->cordwrap();
    } catch (const LinkError&) {
        // Other motors may not know the question. If the mount is gone, that shows at the next one.
    }
    std::lock_guard lock(mutex_);
    ownCordwrap_ = cordwrap;
    if (cordwrap) note("the mount's own cordwrap prevention is on, which can make long GoTos fail");
    if (!known_ || std::hypot(wrapSigned(a.azimuth - angles_.azimuth, 360), a.altitude - angles_.altitude) > 1) {
        if (alignment_.places() > 0) note("the mount has moved or was switched off since the last connection, so the alignment starts over");
        // The motors count from where they were switched on, also if this program was started again since.
        const bool justOn = std::hypot(wrapSigned(a.azimuth, 360), a.altitude) < 0.1;
        const bool sensible = a.altitude > -20 && a.altitude < 95; // else another program has set the counters
        if (!justOn) note(sensible ? "the mount was in use before, so where it was switched on is taken as level and north" : "the motors' angles make no sense, so the tube is taken to be level and pointing north now");
        alignment_.startOver(sensible ? Angles{} : a);
        alignStatus_.clear();
        azimuth_ = justOn ? 0 : azimuth_ + wrapSigned(a.azimuth - azimuth_, 360);
        angles_ = a;
        known_ = true;
    }
    take(a, options_.now());
    connected_ = true;
    stopping_ = hurry_ = tracking_ = false;
    stage_ = Stage::None;
    speeds_[0] = speeds_[1] = 0;
    error_.clear();
    notice_.clear();
    lostWhy_.clear();
    lostSince_.reset();
    targetRa_.reset();
    targetDec_.reset();
    worker_ = std::jthread([this](std::stop_token s) { run(s); });
}

void Telescope::disconnect() {
    std::lock_guard control(control_);
    stopAlignment();
    bool stopFirst;
    {
        std::lock_guard lock(mutex_);
        stopFirst = connected_;
        tracking_ = false;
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
    aligner_ = {};
    worker_ = {};
    std::lock_guard io(io_);
    motors_.reset();
    if (stopFirst) remember(0.1);
    std::lock_guard lock(mutex_);
    connected_ = stopping_ = false;
    stage_ = Stage::None;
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
std::chrono::system_clock::time_point Telescope::time() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return options_.now();
}
double Telescope::siderealTime() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return siderealHours(options_.now(), site_->longitude);
}
bool Telescope::slewing() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (busy() || aligning_) return true;
    if (!error_.empty()) throw DeviceError(kDriverError, error_);
    return false;
}
bool Telescope::tracking() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return tracking_;
}
double Telescope::turned() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return azimuth_;
}
std::string Telescope::firmware() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return firmware_;
}
bool Telescope::ownCordwrap() const {
    std::lock_guard lock(mutex_);
    return connected_ && ownCordwrap_;
}
std::string Telescope::notice() const {
    std::lock_guard lock(mutex_);
    return notice_;
}

// ---- Settings ----

std::optional<Site> Telescope::site() const {
    std::lock_guard lock(mutex_);
    return site_;
}
void Telescope::setSite(Site s) {
    if (!(std::abs(s.latitude) <= 90 && std::abs(s.longitude) <= 180)) throw DeviceError(kInvalidValue, "the latitude must be -90 to 90 and the longitude -180 to 180 degrees");
    std::lock_guard lock(mutex_);
    if (connected_) requireIdle(false);
    site_ = s;
    alignment_.setSite(s);
    if (connected_) take(angles_, read_);
    hold_ = position_;
}
Limits Telescope::limits() const {
    std::lock_guard lock(mutex_);
    return limits_;
}
void Telescope::setLimits(Limits l) {
    if (!l.sensible()) throw DeviceError(kInvalidValue, "the altitudes must lie between -10 and 90 degrees, at least 10 apart, and the rotation between 180 and 360");
    std::lock_guard lock(mutex_);
    limits_ = l;
}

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
    const auto to = toHorizontal(e, siderealHours(options_.now(), site_->longitude), site_->latitude);
    const bool high = to.altitude > limits_.highest;
    if (!high && to.altitude >= limits_.lowest) return;
    throw DeviceError(kInvalidOperation, "the target is at an altitude of " + degrees(to.altitude) + (high ? ", above the highest allowed, " : ", below the lowest allowed, ") +
                                             degrees(high ? limits_.highest : limits_.lowest) + " (see the setup page)");
}

void Telescope::goTo(Equatorial e) { goTo(e, false); }
void Telescope::goTo(Equatorial e, bool byAlignment) {
    setTargetRa(e.ra);
    setTargetDec(e.dec);
    std::lock_guard io(io_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        requireMotors();
        requireIdle(byAlignment);
        if (!tracking_) throw DeviceError(kInvalidOperation, "switch tracking on before a GoTo");
        checkTarget(e);
        error_.clear();
        stage_ = Stage::Turning; // before the command, so that nobody can see it as finished too early
        goal_ = e;
        lastMoved_ = Clock::now();
        parts_ = 0;
    }
    try {
        for (const auto a : kAxes) motors_->turn(a, 0); // tracking, or it would go on during the GoTo
        const auto a = motors_->angles();
        {
            std::lock_guard lock(mutex_);
            take(a, options_.now());
        }
        launch();
    } catch (const LinkError& x) {
        std::lock_guard lock(mutex_);
        stopping_ = true; // it may have started all the same
        hurry();
        throw DeviceError(kDriverError, std::string("the mount did not confirm the GoTo, so it is being stopped: ") + x.what());
    }
    std::lock_guard lock(mutex_);
    hurry();
}

void Telescope::goToAndWait(Equatorial e) {
    goTo(e);
    std::unique_lock lock(mutex_);
    if (!changed_.wait_for(lock, std::chrono::minutes(5), [&] { return stage_ == Stage::None; })) throw DeviceError(kDriverError, "the GoTo is taking too long");
    requireConnected();
    if (!error_.empty()) throw DeviceError(kDriverError, error_);
    if (separation(position_, e) > 0.1) throw DeviceError(kInvalidOperation, "the GoTo was stopped");
}

void Telescope::sync(Equatorial e) { sync(e, false); }
void Telescope::sync(Equatorial e, bool byAlignment) {
    setTargetRa(e.ra);
    setTargetDec(e.dec);
    std::lock_guard io(io_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        requireMotors();
        requireIdle(byAlignment);
        if (!tracking_) throw DeviceError(kInvalidOperation, "switch tracking on before a sync");
        if (toHorizontal(e, siderealHours(options_.now(), site_->longitude), site_->latitude).altitude < 0)
            throw DeviceError(kInvalidOperation, "that place is below the horizon. Check your location on the setup page and this computer's clock");
    }
    Angles a;
    try {
        a = motors_->angles();
    } catch (const LinkError& x) {
        throw DeviceError(kDriverError, std::string("the mount did not say where it points: ") + x.what());
    }
    std::lock_guard lock(mutex_);
    const auto t = options_.now();
    alignment_.add(a, e, t);
    take(a, t);
    hold_ = e; // it is there already, so nothing moves
}

void Telescope::setTracking(bool on) {
    std::lock_guard io(io_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        requireMotors();
        if (aligning_) throw DeviceError(kInvalidOperation, "the alignment is running: wait for it or stop it first");
        if (on && !busy() && leavingLimits())
            throw DeviceError(kInvalidOperation, "tracking would lead further outside the allowed altitudes, " + degrees(limits_.lowest) + " to " + degrees(limits_.highest) + " (see the setup page)");
        if (on == tracking_) return;
        tracking_ = on;
        if (busy()) return; // takes effect when it stands still
        if (!on) error_.clear();
    }
    try {
        if (!on) return stopMotors();
        const auto a = motors_->angles();
        std::lock_guard lock(mutex_);
        take(a, options_.now());
        hold_ = position_;
        steered_.reset();
        hurry();
    } catch (const LinkError& x) {
        std::lock_guard lock(mutex_);
        tracking_ = false;
        stopping_ = true;
        hurry();
        throw DeviceError(kDriverError, std::string("the mount did not confirm the change of tracking: ") + x.what());
    }
}

void Telescope::move(Axis axis, double rate) {
    const std::size_t a = axis == Axis::Azimuth ? 0 : 1;
    int step = 0;
    for (std::size_t i = 0; i < kSpeeds.size() && rate != 0; ++i)
        if (std::abs(std::abs(rate) / kSpeeds[i] - 1) < 0.001) step = static_cast<int>(i) + 1;
    if (step == 0 && rate != 0) throw DeviceError(kInvalidValue, "this is not one of the speeds in AxisRates");

    if (rate != 0) { // the arrow may be pressed again before the last stop is confirmed
        std::unique_lock lock(mutex_);
        requireConnected();
        changed_.wait_for(lock, options_.stopWait, [&] { return !stopping_; });
    }
    std::lock_guard io(io_);
    bool pause = false;
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        if (rate == 0) {
            if (speeds_[a] == 0) {
                if (!busy()) error_.clear();
                return;
            }
            error_.clear();
            speeds_[a] = 0;
            if (speeds_[1 - a] == 0) stopping_ = true; // the background thread makes sure, then tracking goes on
        } else {
            requireMotors();
            if (stage_ != Stage::None || stopping_ || aligning_) requireIdle(false);
            if (a == 1 && (rate > 0 ? direction_.altitude + rate > limits_.highest : direction_.altitude + rate < limits_.lowest))
                throw DeviceError(kInvalidOperation, std::string("the mount is at its ") + (rate > 0 ? "highest" : "lowest") + " allowed altitude, " +
                                                         degrees(rate > 0 ? limits_.highest : limits_.lowest) + " (see the setup page)");
            if (a == 0 && std::abs(azimuth_) > limits_.rotation && azimuth_ * rate > 0)
                throw DeviceError(kInvalidOperation, "the mount has turned " + degrees(std::abs(azimuth_)) + " this way already. Turn it back first, to protect the cables");
            error_.clear();
            pause = !busy() && tracking_;
            speeds_[a] = rate;
        }
    }
    try {
        if (!motors_) throw LinkError("the mount is not answering");
        if (pause)
            for (const auto x : kAxes) motors_->turn(x, 0);
        motors_->move(axis, rate < 0 ? -step : step);
    } catch (const LinkError& x) {
        std::lock_guard lock(mutex_);
        stopping_ = true;
        hurry();
        throw DeviceError(kDriverError, std::string("the mount did not confirm the ") + (rate == 0 ? "stop, still trying: " : "move, so it is being stopped: ") + x.what());
    }
    std::lock_guard lock(mutex_);
    hurry();
}

void Telescope::stop() {
    stopAlignment();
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
            if (!motors_) throw LinkError("the mount is not answering");
            stopMotors();
        } catch (const LinkError& e) {
            why = e.what();
        }
    }
    std::lock_guard lock(mutex_);
    hurry();
    if (!why.empty()) throw DeviceError(kDriverError, "the stop is not confirmed yet, still trying: " + why);
}

// ---- Aligning ----

void Telescope::stopAlignment() {
    std::stop_source source;
    {
        std::lock_guard lock(mutex_);
        source = alignStop_;
    }
    source.request_stop();
}

bool Telescope::aligning() const {
    std::lock_guard lock(mutex_);
    return aligning_;
}

std::string Telescope::alignment() const {
    std::lock_guard lock(mutex_);
    if (aligning_ || alignment_.places() == 0) return alignStatus_.empty() ? "not aligned yet" : alignStatus_;
    const auto n = alignment_.places();
    return "aligned from " + std::to_string(n) + (n == 1 ? " place" : " places, which agree to " + degrees(alignment_.error(), 2)) + ". The mount leans by about " +
           degrees(alignment_.tilt(), 1) + (alignStatus_.empty() ? "" : ". " + alignStatus_);
}

bool Telescope::aligned() const {
    std::lock_guard lock(mutex_);
    return alignment_.places() > 0;
}

void Telescope::startOver() {
    std::lock_guard lock(mutex_);
    requireConnected();
    requireIdle(false);
    alignment_.startOver(angles_);
    alignStatus_.clear();
    take(angles_, read_); // what the mount has turned so far still counts for the cables
    hold_ = position_;
}

void Telescope::align() {
    if (!options_.solve) throw DeviceError(kNotImplemented, "there is nothing here to solve pictures with");
    std::lock_guard control(control_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        requireIdle(false);
    }
    setTracking(true);
    aligner_ = {}; // an earlier one has ended
    std::lock_guard lock(mutex_);
    aligning_ = true;
    error_.clear();
    alignStatus_ = "starting";
    alignStop_ = {};
    aligner_ = std::jthread([this, token = alignStop_.get_token()] { runAlignment(token); });
}

void Telescope::runAlignment(std::stop_token stop) {
    // Four places on one turn, which the cables allow, then spare ones on the way back. Azimuth and part of the way up.
    constexpr std::pair<double, double> kPlaces[] = {{10, 0.7}, {90, 0.45}, {170, 0.8}, {250, 0.5}, {210, 0.65}, {130, 0.7}, {50, 0.5}, {330, 0.6}};
    constexpr int kWanted = 4, kEnough = 3;
    int solved = 0, tried = 0;
    std::string result;
    const auto say = [&](const std::string& s) {
        std::lock_guard lock(mutex_);
        alignStatus_ = "place " + std::to_string(tried) + ": " + s + " (" + std::to_string(solved) + " of " + std::to_string(kWanted) + " done)";
    };
    try {
        for (const auto& [azimuth, up] : kPlaces) {
            if (stop.stop_requested() || solved == kWanted) break;
            ++tried;
            say("turning");
            Equatorial to;
            {
                std::lock_guard lock(mutex_);
                requireConnected();
                const double altitude = limits_.lowest + up * (limits_.highest - limits_.lowest);
                to = toEquatorial({azimuth, altitude}, siderealHours(options_.now(), site_->longitude), site_->latitude);
            }
            goTo(to, true);
            {
                std::unique_lock lock(mutex_);
                changed_.wait(lock, stop, [&] { return !busy(); });
                if (stop.stop_requested()) break;
                requireConnected();
                if (!error_.empty()) throw DeviceError(kDriverError, error_);
                wake_.wait_for(lock, stop, options_.settle, [] { return false; });
            }
            if (stop.stop_requested()) break;
            say("taking and solving a picture");
            const auto found = options_.solve();
            if (stop.stop_requested()) break;
            // The first place shows how the mount stands. After that, a picture that says something quite different is wrong.
            if (!found || (solved > 0 && separation(*found, position()) > 10)) {
                note("alignment: the picture at place " + std::to_string(tried) + " could not be solved");
                continue;
            }
            sync(*found, true);
            ++solved;
        }
        if (stop.stop_requested()) result = "The alignment was stopped";
        else if (solved < kEnough) result = "Only " + std::to_string(solved) + " of " + std::to_string(tried) + " pictures could be solved. Is the sky clear and the camera in focus?";
        else if (solved < kWanted) result = "Not all pictures could be solved";
    } catch (const std::exception& e) {
        result = stop.stop_requested() ? "The alignment was stopped" : std::string("The alignment ended early: ") + e.what();
    }
    std::lock_guard lock(mutex_);
    aligning_ = false;
    alignStatus_ = result;
    if (!result.empty() && !stop.stop_requested()) notice_ = result; // stopping it is not a problem
    note(result.empty() ? "aligned" : result);
    changed_.notify_all();
}

} // namespace alpaca
