// A simulated NexStar 6SE with its hand control, at the level of the bytes on the USB cable.
// What Celestron's document leaves open is a guess, on the cautious side, until it is measured:
// how a move upsets tracking, and that a refused GoTo is answered like an accepted one.
#pragma once
#include "celestron/hand_control.hpp"

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

namespace celestron::sim {

class Mount {
public:
    struct Options {
        bool aligned = true;
        Site site{45, 0};
        std::chrono::system_clock::time_point time = std::chrono::system_clock::now(); // when it is switched on
        double timeScale = 1;          // everything happens this many times faster
        Horizontal direction{180, 40}; // where the tube points
        Equatorial pointingError;      // hours and degrees: what the hand control believes, minus the truth
        double goToSpeed = 5;          // degrees per second
        double lowest = -5, highest = 85; // GoTos outside this altitude are ignored
        Horizontal drift;              // error of the tracking, in degrees per second
        Version motors{5, 14};
    };
    struct Faults {
        int silent = 0;     // ignore this many commands
        int unanswered = 0; // carry out this many commands without answering
        int late = 0;       // answer this many commands late
        std::chrono::milliseconds lateBy{0};
        int damaged = 0;    // damage this many answers
        bool motorsGone = false; // the hand control answers, the motors do not
        bool stuck = false;
        bool unplugged = false;
    };

    explicit Mount(Options);

    std::unique_ptr<ByteStream> open(); // throws LinkError while unplugged
    void set(const Faults&);
    void forgetAlignment(); // as after switching it off and on

    // The truth, whatever the hand control says.
    Horizontal direction() const;
    Equatorial position() const;
    double azimuthTurned() const; // degrees since it was switched on, all turns counted: how far the cables are wound
    bool turning() const;         // by a GoTo or a move, not by tracking
    bool tracks() const;          // really follows the sky
    std::string received() const; // the first character of every command carried out

private:
    class Stream;
    Bytes answer(const Bytes& command); // lock held, as for the rest
    Bytes passThrough(const Bytes& command);
    void step() const;
    double sidereal() const;
    Horizontal actual() const { return {wrap(azimuth_, 360), altitude_}; }
    Equatorial believed() const;

    const Options options_;
    bool aligned_;
    mutable std::mutex mutex_;
    mutable std::chrono::steady_clock::time_point last_ = std::chrono::steady_clock::now();
    mutable double elapsed_ = 0; // simulated seconds
    mutable double azimuth_, altitude_;
    const double startAzimuth_;
    mutable bool goingTo_ = false;
    mutable bool upset_ = false; // tracking is on, but a move has disturbed it
    Equatorial goal_, offset_;
    Tracking tracking_;
    double speedAz_ = 0, speedAlt_ = 0; // degrees per second, from moves
    Faults faults_;
    std::string received_;
};

} // namespace celestron::sim
