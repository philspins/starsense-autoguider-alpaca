// A NexStar SE on its hand control's USB cable, as an ASCOM telescope (ITelescopeV4). Knows nothing about HTTP.
// The hand control does the pointing and tracking, so it must be aligned first. This adds limits, checks that
// GoTos arrive, and makes stopping certain.
#pragma once
#include "alpaca/connector.hpp"
#include "celestron/hand_control.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace alpaca {

// Opens the named port, or the only one with the usual hand control's USB chip if the name is empty.
std::unique_ptr<celestron::ByteStream> openMountPort(const std::string& port);

struct Limits {
    double lowest = 5, highest = 60; // altitude in degrees. A camera may hit the base when the tube points high.
    bool sensible() const { return lowest >= -10 && highest <= 90 && lowest + 10 <= highest; }
};

struct TelescopeOptions {
    std::function<std::unique_ptr<celestron::ByteStream>()> open;
    Limits limits;
    std::chrono::milliseconds replyTimeout{4'000};
    std::chrono::milliseconds movingPoll{250}, idlePoll{1'000};
    std::chrono::milliseconds recovery{20'000}; // after losing the mount, keep trying this long
    std::chrono::milliseconds retryPause{500};
    std::chrono::milliseconds stopWait{5'000};  // for a stop to be confirmed before the next move, or when disconnecting
    std::chrono::milliseconds stall{20'000};    // a GoTo that has not moved for this long is stuck
    double arrived = 0.5;                       // degrees from the target that still count as reached
    double cable = 360;                         // degrees in one direction before turning further is refused
    std::function<void(const std::string&)> log; // rare events only; called from several threads
};

class Telescope {
public:
    // The arrow-button speeds in the NexStar SE manual, in degrees per second. The fastest two are left out:
    // N.I.N.A. begins with the fastest that is offered.
    static constexpr double kSky = 15.041 / 3600;
    static constexpr std::array<double, 7> kSpeeds{0.5 * kSky, kSky, 4 * kSky, 8 * kSky, 16 * kSky, 64 * kSky, 1};

    explicit Telescope(TelescopeOptions options);
    ~Telescope();
    Telescope(const Telescope&) = delete;
    Telescope& operator=(const Telescope&) = delete;

    void connect();          // blocks until connected, or throws. Reads only: nothing moves.
    void disconnect();       // stops what this program started. Tracking stays as it is.
    void beginConnect();
    void beginDisconnect();
    bool connected() const;
    bool connecting() const;

    celestron::Equatorial position() const; // of date
    celestron::Horizontal direction() const;
    celestron::Site site() const;
    std::chrono::system_clock::time_point time() const; // the hand control's clock
    double siderealTime() const;
    bool slewing() const;    // throws if the last GoTo or move failed
    bool tracking() const;
    void setTracking(bool);

    void goTo(celestron::Equatorial);         // returns once the mount has accepted it
    void goToAndWait(celestron::Equatorial);
    void sync(celestron::Equatorial);
    void move(celestron::Axis, double degreesPerSecond); // one of kSpeeds, either sign, or 0 to stop
    void stop();                              // everything. slewing() stays true until the mount stands still.

    // Set by clients before "slew to target" and "sync to target", and by every GoTo and sync.
    void setTargetRa(double hours);
    void setTargetDec(double degrees);
    celestron::Equatorial target() const;     // throws if not set completely
    double targetRa() const;
    double targetDec() const;

    Limits limits() const;
    void setLimits(Limits);                   // throws if they make no sense
    double turned() const;                    // degrees of azimuth since connecting: how far cables may be wound
    std::string notice() const;               // the last thing that went wrong, or empty
    std::string firmware() const;

private:
    using Clock = std::chrono::steady_clock;
    void requireConnected() const;            // state lock held
    bool busy() const { return going_ || goingSeen_ || speeds_[0] != 0 || speeds_[1] != 0 || stopping_; } // state lock held
    void requireStill() const;                // state lock held
    void run(std::stop_token);
    void openLink();                          // io lock held, as for the next four
    void poll();
    void applyTracking();
    void keepWithinLimits();                  // both locks held
    bool leavingLimits() const;               // by tracking. State lock held.
    void loseLink(const std::string& why);
    void fail(const std::string& why);        // state lock held
    void note(const std::string&) const;
    void checkTarget(celestron::Equatorial) const; // state lock held

    const TelescopeOptions options_;
    std::mutex control_;                      // serialises connect and disconnect
    std::mutex io_;                           // one conversation at a time. Taken before mutex_.
    std::atomic<int> urgent_{0};              // somebody wants io_: the background thread cuts its questions short
    std::unique_ptr<celestron::HandControl> hand_; // null while the mount is lost

    mutable std::mutex mutex_;                // everything below
    std::condition_variable_any wake_, changed_;
    bool connected_ = false, hurry_ = false;
    std::string lostWhy_, firmware_, error_, notice_;
    std::optional<Clock::time_point> lostSince_;
    Limits limits_;
    celestron::Equatorial position_;
    celestron::Horizontal direction_;
    celestron::Site site_;
    std::chrono::seconds clockError_{0};
    celestron::Tracking mode_ = celestron::Tracking::Off; // what the mount was last known to do
    bool tracking_ = false;                   // what it should do when it is not being moved
    bool going_ = false;                      // a GoTo of ours
    bool goingSeen_ = false;                  // any GoTo, also one started on the hand control
    bool stopping_ = false;
    double speeds_[2] = {0, 0};               // of our moves: azimuth, altitude
    celestron::Equatorial goal_;
    int quiet_ = 0, polls_ = 0;
    Clock::time_point lastMoved_;
    double turned_ = 0;
    std::optional<double> targetRa_, targetDec_;

    Connector connector_;
    std::jthread worker_;                     // last, so it stops first
};

} // namespace alpaca
