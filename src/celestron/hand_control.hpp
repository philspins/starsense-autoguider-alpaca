// The commands a NexStar hand control accepts over its USB or serial connection.
// From Celestron's "NexStar Communication Protocol", version 1.2, which covers the NexStar SE.
#pragma once
#include "celestron/serial.hpp"
#include "celestron/sky.hpp"

#include <optional>

namespace celestron {

enum class Tracking : std::uint8_t { Off = 0, AltAz = 1, EquatorialNorth = 2, EquatorialSouth = 3 };
enum class Axis : std::uint8_t { Azimuth = 16, Altitude = 17 };

// The hand control works, but the motor or other device behind it did not answer or does not know the command.
struct NoDevice : LinkError { using LinkError::LinkError; };

struct Version {
    int major = 0, minor = 0;
    auto operator<=>(const Version&) const = default;
};

// Not safe to use from two threads at once. Everything throws LinkError when the answer is missing or makes no sense.
// Questions are repeated once. Commands are not: after an error, ask the mount what it is doing.
class HandControl {
public:
    // Celestron: answers can take up to 3.5 s.
    explicit HandControl(std::unique_ptr<ByteStream> stream, std::chrono::milliseconds replyTimeout = std::chrono::milliseconds(4'000))
        : stream_(std::move(stream)), timeout_(replyTimeout) {}

    // Checks that a hand control is listening, and gets rid of answers to earlier commands.
    void synchronise();

    Version version();
    int model();                 // 12 is the NexStar 6/8 SE
    Version motorVersion(Axis);
    bool aligned();
    Tracking tracking();
    bool goingTo();              // a GoTo is in progress. Says nothing about move().
    Equatorial position();       // meaningless until aligned
    Horizontal direction();      // relative to where it was switched on, until aligned
    Site site();
    std::chrono::sys_seconds time(); // the hand control's clock, in UTC

    void setTracking(Tracking);
    void goTo(Equatorial);       // ignored by the mount unless aligned
    void sync(Equatorial);       // hand control 4.10 or later
    void cancelGoTo();
    // Turns one axis like the arrow buttons: speed 1 to 9, negative for the other way, 0 to stop.
    // Celestron: with alt-azimuth tracking on this upsets the tracking, so switch it off first and on again afterwards.
    void move(Axis, int speed);
    // Stops everything that can turn: a GoTo and both axes. Tries all of it even if one part fails, then reports that.
    void stop();

private:
    Bytes exchange(const Bytes& command, std::size_t answer);
    Bytes ask(const Bytes& command, std::size_t answer);
    Bytes passThrough(std::uint8_t device, std::uint8_t command, std::optional<std::uint8_t> data, std::uint8_t answer);
    Bytes read(std::size_t count);
    std::pair<double, double> angles(char command);
    std::unique_ptr<ByteStream> stream_;
    std::chrono::milliseconds timeout_;
    Bytes waiting_; // received but not used yet
    std::uint8_t mark_ = 0;
};

} // namespace celestron
