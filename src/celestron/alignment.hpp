// How the mount stands: turns the motors' angles into directions in the sky and back.
// Learned from places in the sky that are known exactly, because a picture taken there was plate-solved. One place
// is enough to begin with if the tripod is about level; more also show the tilt.
#pragma once
#include "celestron/motors.hpp"
#include "celestron/sky.hpp"

#include <array>
#include <vector>

namespace celestron {

class Alignment {
public:
    using Time = std::chrono::system_clock::time_point;

    // Until the first place is known: level, and pointing north and level when the motors were at these angles.
    void startOver(Angles northAndLevel);
    void setSite(Site);

    // The motors were at these angles while the telescope pointed exactly there. From now on toSky() says so too.
    // Earlier places that contradict this one are not used, because the mount may have been knocked. They are used again if
    // a later place agrees with them: then this one was wrong.
    void add(Angles, Equatorial, Time);

    Horizontal toSky(Angles) const;
    Angles toMotors(Horizontal) const;
    Equatorial toSky(Angles a, Time t) const { return toEquatorial(toSky(a), siderealHours(t, site_.longitude), site_.latitude); }
    Angles toMotors(Equatorial e, Time t) const { return toMotors(toHorizontal(e, siderealHours(t, site_.longitude), site_.latitude)); }

    std::size_t places() const { return used_.size(); } // in use
    double error() const { return error_; } // typical distance between the known places and the calculation, in degrees
    double tilt() const;                    // of the mount's base, in degrees

private:
    struct Point { Angles motors; Equatorial sky; Time time; };
    // Degrees: turn of the base, zero of the altitude motor, tilt around the north and the east axis, and how far the
    // telescope looks to the side of where its altitude axis would point it.
    using Model = std::array<double, 5>;
    static Horizontal apply(const Model&, Angles);
    static Angles invert(const Model&, Horizontal);
    Horizontal known(const Point& p) const { return toHorizontal(p.sky, siderealHours(p.time, site_.longitude), site_.latitude); }
    Model fit() const;
    void learn();
    double nearLast(Angles) const;

    Site site_;
    Model start_{}, model_{};
    std::vector<Point> points_, used_; // all, and those that agree with the latest; the latest is last
    Angles last_, extra_; // what the calculation is off by at the latest place. Added there, less and less further away.
    double error_ = 0;
};

} // namespace celestron
