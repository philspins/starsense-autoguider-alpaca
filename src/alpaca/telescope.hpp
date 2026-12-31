// A NexStar SE without its hand control, as an ASCOM telescope (ITelescopeV4). Knows nothing about HTTP.
// The mount's motors only know angles and speeds. This turns them into places in the sky, which it learns from
// plate-solved pictures: every sync adds one, and align() collects several by itself.
#pragma once
#include "alpaca/connector.hpp"
#include "celestron/alignment.hpp"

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

// Finds the mount's motors: through the focus motor's cable, or else through a hand control's cable.
// If handControlPort is given, only there. Throws LinkError.
std::unique_ptr<celestron::MotorLink> reachMotors(celestron::AuxPort& focusMotorCable, const std::string& handControlPort);

struct Limits {
    double lowest = 5, highest = 60; // altitude in degrees. A camera may hit the base when the tube points high.
    double rotation = 270;           // degrees that it may turn either way from where it was switched on, for the cables
    // Below 180 some directions could not be reached at all.
    bool sensible() const { return lowest >= -10 && highest <= 90 && lowest + 10 <= highest && rotation >= 180 && rotation <= 360; }
};

struct TelescopeOptions {
    using Time = std::chrono::system_clock::time_point;
    std::function<std::unique_ptr<celestron::MotorLink>()> open;
    std::function<Time()> now = [] { return std::chrono::system_clock::now(); };
    // Takes a picture and says where in the sky (of date) the telescope points. Empty if it could not be solved.
    std::function<std::optional<celestron::Equatorial>()> solve;
    std::optional<celestron::Site> site; // nothing works without it
    Limits limits;
    std::chrono::milliseconds movingPoll{250}, idlePoll{1'000};
    std::chrono::milliseconds recovery{60'000};  // after losing the mount, keep trying this long: nobody else can stop it
    std::chrono::milliseconds retryPause{500};
    std::chrono::milliseconds stall{10'000};     // a GoTo that has not moved for this long is stuck
    std::chrono::milliseconds stopWait{5'000};   // for a stop to be confirmed before the next move, or when disconnecting
    std::chrono::milliseconds settle{2'000};     // before a picture is taken for the alignment
    double turned = 0;                           // how far the cables were wound up when the program last ran
    std::function<void(double)> onTurned;        // to be remembered for the next time
    std::function<void(const std::string&)> log; // rare events only; called from several threads
};

class Telescope {
public:
    // The arrow-button speeds, in degrees per second, without the fastest two: N.I.N.A. begins with the fastest offered.
    static constexpr std::array<double, 7> kSpeeds = [] {
        std::array<double, 7> s{};
        for (std::size_t i = 0; i < s.size(); ++i) s[i] = celestron::Motors::kSpeeds[i];
        return s;
    }();

    explicit Telescope(TelescopeOptions options);
    ~Telescope();
    Telescope(const Telescope&) = delete;
    Telescope& operator=(const Telescope&) = delete;

    // Blocks until connected, or throws. Stops the motors; moves nothing. Without an alignment, the tube is taken to
    // have been level and pointing roughly north when the mount was switched on.
    void connect();
    void disconnect();       // stops everything, tracking too. The alignment is kept.
    void beginConnect();
    void beginDisconnect();
    bool connected() const;
    bool connecting() const;

    celestron::Equatorial position() const; // of date
    celestron::Horizontal direction() const;
    std::chrono::system_clock::time_point time() const;
    double siderealTime() const;
    bool slewing() const;    // also during an alignment. Throws if the last GoTo or move failed.
    bool tracking() const;
    void setTracking(bool);

    void goTo(celestron::Equatorial);         // returns once the motors have accepted it
    void goToAndWait(celestron::Equatorial);
    void sync(celestron::Equatorial);         // the telescope points there, as a solved picture shows
    void move(celestron::Axis, double degreesPerSecond); // one of kSpeeds, either sign, or 0 to stop
    void stop();                              // everything but tracking. slewing() stays true until the mount stands still.

    // Visits about four parts of the sky and solves a picture in each. Returns at once; stop() ends it.
    void align();
    bool canAlign() const { return static_cast<bool>(options_.solve); }
    bool aligning() const;
    void startOver();                         // forget the alignment: the tube is level and points roughly north now
    std::string alignment() const;            // in words
    bool aligned() const;                     // at least one solved picture: directions are true, not assumed

    // Set by clients before "slew to target" and "sync to target", and by every GoTo and sync.
    void setTargetRa(double hours);
    void setTargetDec(double degrees);
    celestron::Equatorial target() const;     // throws if not set completely
    double targetRa() const;
    double targetDec() const;

    std::optional<celestron::Site> site() const;
    void setSite(celestron::Site);            // may be called before connecting. Throws if it makes no sense.
    Limits limits() const;
    void setLimits(Limits);                   // throws if they make no sense
    double turned() const;                    // degrees of azimuth since the beginning: how far cables are wound
    std::string notice() const;               // the last thing that went wrong, or empty
    std::string firmware() const;
    bool ownCordwrap() const;                 // the mount's own is on, which can lead GoTos the wrong way round

private:
    using Clock = std::chrono::steady_clock;
    using Time = TelescopeOptions::Time;
    enum class Stage { None, Turning, Settling }; // of a GoTo

    void requireConnected() const;            // state lock held, as for the next group
    void requireIdle(bool byAlignment) const;
    void requireMotors() const;               // both locks held
    bool busy() const { return stage_ != Stage::None || speeds_[0] != 0 || speeds_[1] != 0 || stopping_; }
    void checkTarget(celestron::Equatorial) const;
    bool leavingLimits() const;               // by tracking
    void keepWithinLimits();
    void fail(const std::string& why);
    void take(celestron::Angles, Time);       // new readings
    double cablePlan(double azimuth) const;   // where to turn to, all turns counted, without winding up the cables
    void hurry();
    void remember(double change);             // no lock held but io: reports turned() if it changed by more than this

    void run(std::stop_token);
    void openLink();                          // io lock held, as for the next group
    void poll();
    void launch();
    bool follow(celestron::Equatorial);       // steers the motors. True when the telescope is exactly there.
    void stopMotors();
    void loseLink(const std::string& why);

    void goTo(celestron::Equatorial, bool byAlignment);
    void sync(celestron::Equatorial, bool byAlignment);
    void stopAlignment();
    void runAlignment(std::stop_token);
    void note(const std::string&) const;

    const TelescopeOptions options_;
    std::mutex control_;                      // serialises connect, disconnect and align
    std::mutex io_;                           // one conversation at a time. Taken before mutex_.
    std::unique_ptr<celestron::Motors> motors_; // null while the mount is lost
    std::optional<Time> steered_;             // when follow() last ran
    double remembered_;
    int parts_ = 0, settling_ = 0, waiting_ = 0; // of the current GoTo

    mutable std::mutex mutex_;                // everything below
    std::condition_variable_any wake_, changed_;
    bool connected_ = false, hurry_ = false, ownCordwrap_ = false;
    std::string lostWhy_, firmware_, error_, notice_;
    std::optional<Clock::time_point> lostSince_;
    Limits limits_;
    std::optional<celestron::Site> site_;
    celestron::Alignment alignment_;
    bool known_ = false;                      // the motors' zero has not changed since the alignment began
    celestron::Angles angles_;
    Time read_{};                             // when the angles were read
    double azimuth_;                          // the same, all turns counted, from 0 when the mount was switched on
    celestron::Equatorial position_;
    celestron::Horizontal direction_;
    bool tracking_ = false;                   // what it should do when it is not being moved
    celestron::Equatorial hold_;              // what it tracks
    Stage stage_ = Stage::None;
    celestron::Equatorial goal_;
    double legEnd_ = 0, legLength_ = 0, altitudeEnd_ = 0; // of the part of a GoTo that is being turned now
    Clock::time_point lastMoved_;
    bool stopping_ = false;
    double speeds_[2] = {0, 0};               // of our moves: azimuth, altitude
    std::optional<double> targetRa_, targetDec_;
    bool aligning_ = false;
    std::string alignStatus_;
    std::stop_source alignStop_;

    Connector connector_;
    std::jthread aligner_;
    std::jthread worker_;                     // last, so it stops first
};

} // namespace alpaca
