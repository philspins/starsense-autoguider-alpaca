#include "alpaca/focuser.hpp"

#include <algorithm>
#include <cstdlib>

namespace alpaca {

using celestron::Command;
using celestron::Device;
using celestron::LinkError;

namespace {

// Two readings this close together agree with each other.
constexpr int kAgreeStill = 50, kAgreeMoving = 2'000;

std::uint32_t number(const celestron::Bytes& b, std::size_t from, std::size_t count) {
    std::uint32_t v = 0;
    for (std::size_t i = from; i < from + count; ++i) v = v << 8 | b[i];
    return v;
}

} // namespace

std::unique_ptr<celestron::ByteStream> openFocuserPort(const std::string& port) {
    if (!port.empty()) return celestron::openSerial(port, 9600);
    const auto ports = celestron::findUsbSerial(kFocuserUsbVendor, kFocuserUsbProduct);
    if (ports.empty()) throw LinkError("no Celestron focus motor was found: connect its USB cable");
    if (ports.size() > 1) throw LinkError("more than one Celestron focus motor was found: choose one with --focuser-port");
    return celestron::openSerial(ports.front(), 9600);
}

Focuser::Focuser(FocuserOptions o) : options_(std::move(o)) {}

Focuser::~Focuser() {
    joinBackground();
    disconnect();
}

void Focuser::requireConnected() const {
    if (!connected_) throw DeviceError(kNotConnected, lostWhy_.empty() ? "the focus motor is not connected" : "the focus motor was lost: " + lostWhy_);
}

void Focuser::note(const std::string& s) const {
    if (options_.log) options_.log("focus motor: " + s);
}

// ---- Talking to the motor (io lock held) ----

void Focuser::openLink() {
    auto link = std::make_unique<celestron::AuxLink>(options_.open(), options_.replyTimeout, options_.tries);
    const auto version = link->send(Device::Focuser, Command::GetVersion, {}, 2);
    std::string firmware = std::to_string(version[0]) + "." + std::to_string(version[1]);
    if (version.size() >= 4) firmware += "." + std::to_string(number(version, 2, 2));
    const auto limits = link->send(Device::Focuser, Command::FocuserLimits, {}, 8);
    const auto low = number(limits, 0, 4), high = number(limits, 4, 4);
    if (high <= low || high > 0xFFFFFF)
        throw DeviceError(kInvalidOperation, "the focus motor has not been calibrated. Calibrate it once with the hand control, CPWI or Celestron's Focuser Utility");
    link_ = std::move(link);
    std::lock_guard lock(mutex_);
    firmware_ = firmware;
    low_ = static_cast<int>(low);
    high_ = static_cast<int>(high);
}

// Users of Celestron's own driver report wrong positions, which would send an autofocus run far away.
// So a reading that is not plausible only counts if the next one agrees with it.
int Focuser::readPosition(std::optional<int> last, int plausible) {
    const auto read = [&] { return static_cast<int>(number(link_->send(Device::Focuser, Command::GetPosition, {}, 3), 0, 3)); };
    int a = read();
    if (last && std::abs(a - *last) <= plausible) return a;
    for (int i = 0; i < 5; ++i) {
        const int b = read();
        if (std::abs(a - b) <= plausible) return b;
        a = b;
    }
    throw LinkError("its position readings contradict each other");
}

void Focuser::sendStop() { link_->send(Device::Focuser, Command::MovePositive, {0}); }

void Focuser::loseLink(const std::string& why) {
    link_.reset();
    std::lock_guard lock(mutex_);
    if (!lostSince_) {
        lostSince_ = Clock::now();
        note("lost (" + why + "), trying to get it back");
    }
    lostWhy_ = why;
}

void Focuser::fail(const std::string& why) {
    moveError_ = why;
    note(why);
}

void Focuser::poll() {
    bool moving, stopping;
    int last;
    {
        std::lock_guard lock(mutex_);
        moving = moving_;
        stopping = stopping_;
        last = raw_;
    }
    if (stopping) sendStop(); // again and again until it stands still
    const bool finished = moving && !stopping && link_->send(Device::Focuser, Command::SlewDone, {}, 1)[0] == 0xFF;
    const int raw = readPosition(last, moving ? kAgreeMoving : kAgreeStill);

    std::lock_guard lock(mutex_);
    const auto now = Clock::now();
    if (raw != raw_) lastChange_ = now;
    const bool still = raw == raw_;
    raw_ = raw;
    if (!moving_) return;
    if (stopping_) {
        if (still) moving_ = stopping_ = false;
    } else if (finished && std::abs(raw - target_) <= options_.arrived) {
        // Off by a few steps, wait and see: a short move may not have begun yet.
        settled_ = still ? settled_ + 1 : 0;
        if (raw == target_ || settled_ >= 2) moving_ = false;
    } else if (finished && ++offTarget_ >= 3) { // not at once: the flag may still be that of an earlier move
        moving_ = false;
        fail("it stopped at " + std::to_string(high_ - raw) + " instead of " + std::to_string(high_ - target_));
    } else if (std::abs(raw - target_) > startDistance_ + options_.wrongWay) {
        fail("it turned the wrong way, so it was stopped");
        stopping_ = hurry_ = true;
    } else if (now - lastChange_ > options_.stallTime) {
        fail("it stopped turning before it reached its target");
        stopping_ = hurry_ = true;
    }
    if (!moving_) changed_.notify_all();
}

void Focuser::run(std::stop_token stop) {
    while (!stop.stop_requested()) {
        {
            std::unique_lock lock(mutex_);
            const auto pause = lostSince_ ? options_.retryPause : moving_ ? options_.movingPoll : options_.idlePoll;
            wake_.wait_for(lock, stop, pause, [&] { return hurry_; });
            hurry_ = false;
        }
        if (stop.stop_requested()) return;
        std::lock_guard io(io_);
        try {
            if (!link_) openLink();
            poll();
            std::lock_guard lock(mutex_);
            if (lostSince_) note("it is back");
            lostSince_.reset();
            lostWhy_.clear();
        } catch (const std::exception& e) {
            loseLink(e.what());
            std::lock_guard lock(mutex_);
            if (Clock::now() - *lostSince_ < options_.recovery) continue;
            note("gave up");
            connected_ = moving_ = stopping_ = false;
            changed_.notify_all();
            return;
        }
    }
}

// ---- Connecting ----

void Focuser::connect() {
    std::lock_guard control(control_);
    {
        std::lock_guard lock(mutex_);
        if (connected_) return;
    }
    if (worker_.joinable()) worker_.join(); // it ended when the motor was lost
    std::lock_guard io(io_);
    int raw;
    try {
        openLink();
        raw = readPosition(std::nullopt, kAgreeStill);
    } catch (const LinkError& e) {
        link_.reset();
        throw DeviceError(kDriverError, e.what());
    }
    std::lock_guard lock(mutex_);
    raw_ = raw;
    connected_ = true;
    moving_ = stopping_ = hurry_ = false;
    moveError_.clear();
    lostWhy_.clear();
    lostSince_.reset();
    worker_ = std::jthread([this](std::stop_token s) { run(s); });
}

void Focuser::disconnect() {
    std::lock_guard control(control_);
    bool stopFirst;
    {
        std::lock_guard lock(mutex_);
        stopFirst = connected_ && moving_;
    }
    if (stopFirst) try {
        halt();
    } catch (const std::exception& e) {
        note(std::string("disconnecting without a confirmed stop: ") + e.what());
    }
    worker_ = {};
    std::lock_guard io(io_);
    link_.reset();
    std::lock_guard lock(mutex_);
    connected_ = moving_ = stopping_ = false;
    moveError_.clear();
    lostWhy_.clear();
    lostSince_.reset();
}

void Focuser::joinBackground() {
    if (background_.joinable()) background_.join();
}

void Focuser::beginConnect() {
    {
        std::lock_guard lock(mutex_);
        if (connecting_) return;
        connectError_.clear();
        if (connected_) return;
        connecting_ = true;
    }
    joinBackground();
    background_ = std::jthread([this] {
        std::string error;
        try {
            connect();
        } catch (const std::exception& e) {
            error = e.what();
        }
        std::lock_guard lock(mutex_);
        connectError_ = error;
        connecting_ = false;
    });
}

void Focuser::beginDisconnect() {
    {
        std::lock_guard lock(mutex_);
        if (connecting_) throw DeviceError(kInvalidOperation, "still connecting or disconnecting");
        connectError_.clear();
        if (!connected_) return;
        connecting_ = true;
    }
    joinBackground();
    background_ = std::jthread([this] {
        disconnect();
        std::lock_guard lock(mutex_);
        connecting_ = false;
    });
}

bool Focuser::connected() const {
    std::lock_guard lock(mutex_);
    return connected_;
}

bool Focuser::connecting() const {
    std::lock_guard lock(mutex_);
    if (!connectError_.empty()) throw DeviceError(kDriverError, connectError_);
    return connecting_;
}

// ---- Use ----

int Focuser::maxStep() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return high_ - low_;
}

int Focuser::position() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return high_ - raw_;
}

std::string Focuser::firmware() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    return firmware_;
}

bool Focuser::moving() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!moving_ && !moveError_.empty()) throw DeviceError(kDriverError, "the last move failed: " + moveError_);
    return moving_;
}

void Focuser::move(int position) {
    std::lock_guard io(io_);
    int raw;
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        if (!link_) throw DeviceError(kDriverError, "the focus motor is not answering; trying to get it back");
        if (stopping_) throw DeviceError(kInvalidOperation, "the focus motor is still stopping");
        raw = high_ - std::clamp(position, 0, high_ - low_);
        moveError_.clear();
        if (!moving_ && raw == raw_) return;
        moving_ = true; // before the command, so that nobody can see it as finished too early
        target_ = raw;
        startDistance_ = std::abs(raw - raw_);
        offTarget_ = settled_ = 0;
        lastChange_ = Clock::now();
    }
    try {
        link_->send(Device::Focuser, Command::GotoFast,
                    {static_cast<std::uint8_t>(raw >> 16), static_cast<std::uint8_t>(raw >> 8), static_cast<std::uint8_t>(raw)});
    } catch (const LinkError& e) {
        // It may have started all the same, so stop it as soon as it answers again.
        {
            std::lock_guard lock(mutex_);
            stopping_ = hurry_ = true;
        }
        loseLink(e.what());
        wake_.notify_all();
        throw DeviceError(kDriverError, std::string("the focus motor did not confirm the move: ") + e.what());
    }
    std::lock_guard lock(mutex_);
    hurry_ = true;
    wake_.notify_all();
}

void Focuser::halt() {
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        moveError_.clear();
        if (moving_) stopping_ = true; // from here on the background thread repeats the stop as needed
    }
    {
        std::lock_guard io(io_);
        if (link_) try {
            sendStop(); // even if it seems to stand still
        } catch (const LinkError& e) {
            loseLink(e.what());
        }
    }
    std::unique_lock lock(mutex_);
    hurry_ = true;
    wake_.notify_all();
    if (!changed_.wait_for(lock, options_.stopWait, [&] { return !moving_; }))
        throw DeviceError(kDriverError, "the focus motor has not confirmed the stop yet; still trying");
    requireConnected();
}

} // namespace alpaca
