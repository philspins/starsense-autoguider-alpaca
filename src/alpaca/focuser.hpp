// The Celestron focus motor, on its own USB cable, as an ASCOM focuser (IFocuserV4). Knows nothing about HTTP.
// The commands follow INDI's Celestron SCT focuser driver (Copyright 2019 Jasem Mutlaq and Chris Rowland,
// LGPL 2.1 or later).
#pragma once
#include "alpaca/connector.hpp"
#include "celestron/packet.hpp"

#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace alpaca {

inline constexpr std::uint16_t kFocuserUsbVendor = 0x15A2, kFocuserUsbProduct = 0xA50F;

// Opens the named port, or the only connected Celestron focus motor if the name is empty.
std::unique_ptr<celestron::ByteStream> openFocuserPort(const std::string& port);

struct FocuserOptions {
    std::shared_ptr<celestron::AuxPort> cable; // may be shared with the mount
    std::chrono::milliseconds replyTimeout{1'000};
    int tries = 3;
    std::chrono::milliseconds movingPoll{200}, idlePoll{1'000};
    std::chrono::milliseconds stallTime{5'000};  // no change for this long during a move: something is wrong
    std::chrono::milliseconds stopWait{2'000};   // how long halt() waits for the motor to stand still
    std::chrono::milliseconds recovery{15'000};  // after losing the motor, keep trying this long
    std::chrono::milliseconds retryPause{500};
    int arrived = 20;                            // steps from the target that still count as reached
    int wrongWay = 1'000;                        // stop if the target gets this much further away than at the start
    std::function<void(const std::string&)> log; // rare events only; called from several threads
};

// Positions count from 0 to maxStep(), the range found by the motor's own calibration, in the motor's own direction, so
// that they run the same way as in CPWI: 0 is the inward end, with the mirror at the back. INDI counts the other way.
// CPWI does not subtract the inward limit, so its numbers are higher by that.
class Focuser {
public:
    explicit Focuser(FocuserOptions options);
    ~Focuser();
    Focuser(const Focuser&) = delete;
    Focuser& operator=(const Focuser&) = delete;

    void connect();          // blocks until connected, or throws. Reads only: nothing moves.
    void disconnect();       // stops a move first
    void beginConnect();     // returns at once; watch connecting()
    void beginDisconnect();
    bool connected() const;
    bool connecting() const; // throws if the last beginConnect() failed

    int maxStep() const;
    int position() const;
    void move(int position); // returns once the motor has accepted it. Stays within 0 to maxStep().
    void halt();             // returns once the motor stands still, or throws and keeps trying
    bool moving() const;     // throws if the last move failed
    std::string firmware() const;

private:
    using Clock = std::chrono::steady_clock;
    void requireConnected() const; // state lock held
    void run(std::stop_token);
    void openLink();               // io lock held, as for the next three
    void poll();
    int readPosition(std::optional<int> last, int plausible);
    void sendStop();
    void loseLink(const std::string& why);
    void fail(const std::string& why);        // state lock held
    void note(const std::string&) const;

    const FocuserOptions options_;
    std::mutex control_; // serialises connect and disconnect
    std::mutex io_;      // one command at a time. Taken before mutex_.
    std::unique_ptr<celestron::MotorLink> link_; // null while the motor is lost

    mutable std::mutex mutex_; // everything below
    std::condition_variable_any wake_, changed_;
    bool connected_ = false, hurry_ = false;
    std::string lostWhy_, firmware_;
    std::optional<Clock::time_point> lostSince_;
    int low_ = 0, high_ = 0, raw_ = 0; // as the motor counts
    bool moving_ = false, stopping_ = false;
    int target_ = 0, startDistance_ = 0, offTarget_ = 0, settled_ = 0;
    Clock::time_point lastChange_{};
    std::string moveError_;

    Connector connector_;
    std::jthread worker_; // last, so it stops first
};

} // namespace alpaca
