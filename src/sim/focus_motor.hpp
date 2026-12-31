// A simulated Celestron focus motor, at the level of the bytes on its USB cable.
// Its speed and small habits are guesses until they are measured on a real one.
#pragma once
#include "celestron/packet.hpp"

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>

namespace celestron::sim {

class Mount;

class FocusMotor {
public:
    struct Faults {
        int silent = 0;       // leave this many commands unanswered, and not carried out
        int unanswered = 0;   // carry out this many commands without answering
        int damaged = 0;      // damage this many answers
        int wildPositions = 0; // answer this many position requests with a wrong position
        bool echo = false;    // send every command back before the answer
        bool noise = false;   // send stray bytes before every answer
        bool stuck = false;   // accept moves, but do not turn
        bool backwards = false; // turn the wrong way
        bool unplugged = false;
        int overshoot = 0;    // not a fault: Celestron's manual says that inward moves go 500 steps too far, then come back
    };

    FocusMotor(std::uint32_t low, std::uint32_t high, std::uint32_t position, double stepsPerSecond);
    void plugInto(Mount& m) { mount_ = &m; } // the mount's motors can then be reached through this motor's cable. Do this first.

    std::unique_ptr<ByteStream> open(); // throws LinkError while unplugged
    void set(const Faults&);
    void setLimits(std::uint32_t low, std::uint32_t high);
    void turnTo(std::uint32_t position); // as with the buttons on the motor
    std::uint32_t position() const;
    bool moving() const;
    int count(Command) const; // how often a command was carried out

private:
    class Stream;
    void step() const; // lock held
    void receive(const Bytes&, Bytes& out);
    mutable std::mutex mutex_;
    mutable double position_;
    mutable std::chrono::steady_clock::time_point last_;
    mutable bool moving_ = false;
    std::uint32_t low_, high_;
    mutable std::uint32_t target_;
    mutable std::optional<std::uint32_t> returnTo_; // after an overshoot
    double speed_;
    Faults faults_;
    int counts_[256] = {};
    Mount* mount_ = nullptr;
};

} // namespace celestron::sim
