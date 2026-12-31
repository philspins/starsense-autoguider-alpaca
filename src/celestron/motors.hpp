// The mount's two motors. They know their own angles and speeds, and nothing about the sky.
// The commands follow the NexStar AUX command set (A. Paquette, 2003) and INDI's celestronaux driver
// (Copyright 2020 Pawel T. Jochym, Fabrizio Pollastri and Jasem Mutlaq, LGPL 2.1 or later).
#pragma once
#include "celestron/packet.hpp"

#include <array>

namespace celestron {

enum class Axis : std::uint8_t { Azimuth = 0, Altitude = 1 };

struct Version {
    int major = 0, minor = 0;
    auto operator<=>(const Version&) const = default;
};

// Degrees. Zero is where the motors were when the mount was switched on, unless a hand control or program has set
// something else. Azimuth is 0 to 360, clockwise seen from above; altitude is -180 to 180, upwards.
struct Angles { double azimuth = 0, altitude = 0; };

// Not safe to use from two threads at once. Everything throws LinkError if the motor does not confirm it. Every
// command may safely arrive twice.
class Motors {
public:
    explicit Motors(std::unique_ptr<MotorLink> link) : link_(std::move(link)) {}

    Version version(Axis);
    Angles angles();
    // Turns to an angle and stops there. Which way round is up to the motor, normally the shorter one.
    void goTo(Axis, double angle, bool fast);
    // Whether the mount's own cordwrap prevention is on: GoTos then never cross one direction. Set by hand controls and CPWI.
    bool cordwrap();
    bool finished(Axis);                       // with goTo
    void turn(Axis, double degreesPerSecond);  // steadily and precisely, for tracking. Up to 4 degrees per second.
    void move(Axis, int speed);                // like the arrow buttons: 1 to 9, negative for the other way
    void stop(Axis);                           // whatever it is doing
    // Degrees per second of the arrow buttons' speeds 1 to 9, from the NexStar SE manual.
    static constexpr double kSky = 15.041 / 3600;
    static constexpr std::array<double, 9> kSpeeds{0.5 * kSky, kSky, 4 * kSky, 8 * kSky, 16 * kSky, 64 * kSky, 1, 3, 5};

private:
    std::unique_ptr<MotorLink> link_;
};

} // namespace celestron
