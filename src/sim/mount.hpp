// A simulated NexStar 6SE whose tripod is neither level nor facing north, at the level of the bytes on its cables.
// Speeds, braking and how GoTos end were measured on a real 6SE. Still a guess: what a steady speed does during an
// arrow-button move (here: it waits, and carries on afterwards).
#pragma once
#include "celestron/hand_control.hpp"
#include "celestron/sky.hpp"

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace celestron::sim {

class Mount {
public:
    struct Options {
        Site site{45, 0};
        double timeScale = 1;          // the sky and the motors are this many times faster
        // How it stands, in degrees. The motors begin at 0, wherever the tube points.
        double azimuthZero = 12, altitudeZero = 2, tiltNorth = -0.6, tiltEast = 0.8, sideways = 0.2;
        double fast = 5, slow = 1;     // GoTo speeds in degrees per second
        double off = 0.01;             // slow GoTos end this many degrees beyond their target
        double brakes = 6;             // degrees per second, each second: from full speed it takes 2 degrees to stop
        // Every second fast GoTo runs this far past its target and comes back. All fast ones end roughly, and say that
        // they are finished while the mount is still running out.
        double overrun = 3.9, rough = 0.6;
        double slip = 0;               // steady speeds are wrong by this fraction
        Version motors{5, 14};
        bool knowsCordwrap = true;     // answers when asked for its own cordwrap prevention
    };
    struct Faults {
        int silent = 0;     // ignore this many commands
        int unanswered = 0; // carry out this many commands without answering
        int damaged = 0;    // damage this many answers
        int late = 0;       // hand control only: answer this many commands late
        std::chrono::milliseconds lateBy{0};
        bool motorsGone = false; // the cable works, the motors do not answer
        bool stuck = false;
        bool longWay = false;    // GoTos in azimuth turn the longer way round
        bool cordwrap = false;   // its own cordwrap prevention is on: GoTos do not cross 180 degrees, as after CPWI's "Enable Cordwrap Here" at 0
        bool unplugged = false;
    };

    explicit Mount(Options);

    std::unique_ptr<ByteStream> open();            // straight to the motors. Throws LinkError while unplugged.
    std::unique_ptr<ByteStream> openHandControl(); // the hand control's cable
    void receive(const Bytes& packet, Bytes& out); // from any cable that carries the motors' packets
    void set(const Faults&);
    void switchOffAndOn(); // the motors forget their angles
    void knock(double azimuth); // somebody bumps into the tripod
    void setSite(Site);

    // The truth, whatever any program believes.
    std::chrono::system_clock::time_point time() const; // simulated
    Horizontal direction() const;
    Equatorial position() const;
    double azimuthTurned() const; // degrees since the beginning, all turns counted: how far the cables are wound
    double speed() const;         // that the faster motor was told to keep, in degrees per second. It takes a moment to get there.
    int count(Command) const;     // how often it was carried out, by either motor

private:
    class Cable;
    class HandControlCable;
    struct Motor {
        double angle = 0, zero = 0; // degrees, all turns counted; the angle it reports as 0
        double steady = 0, move = 0;
        std::optional<double> target;
        double goSpeed = 0;
        std::optional<double> first; // where a fast GoTo that runs too far turns back
        double velocity = 0;
        bool finished = true;       // as the motor reports it
    };
    std::optional<Bytes> carryOut(std::uint8_t device, std::uint8_t command, const Bytes& data); // lock held, as for the rest
    void step() const;
    Horizontal pointing() const;

    const Options options_;
    mutable std::mutex mutex_;
    const std::chrono::system_clock::time_point begin_ = std::chrono::system_clock::now();
    mutable std::chrono::steady_clock::time_point last_ = std::chrono::steady_clock::now();
    mutable double elapsed_ = 0; // simulated seconds
    mutable Motor motors_[2];
    int fastOnes_ = 0;
    double knocked_ = 0;
    Site site_;
    Faults faults_;
    int counts_[256] = {};
};

} // namespace celestron::sim
