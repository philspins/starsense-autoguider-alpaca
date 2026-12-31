#include "celestron/sky.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace celestron {
namespace {

constexpr double kDegree = std::numbers::pi / 180;

} // namespace

double wrap(double v, double full) {
    v = std::fmod(v, full);
    if (v < 0) v += full;
    return v < full ? v : 0; // a tiny negative number can round up to full
}
double wrapSigned(double v, double full) {
    v = wrap(v, full);
    return v > full / 2 ? v - full : v;
}

double siderealHours(std::chrono::system_clock::time_point t, double longitude) {
    // Meeus, Astronomical Algorithms, 12.4
    const double days = std::chrono::duration<double, std::ratio<86400>>(t.time_since_epoch()).count() + 2440587.5 - 2451545.0;
    const double c = days / 36525;
    return wrap(280.46061837 + 360.98564736629 * days + 0.000387933 * c * c - c * c * c / 38710000 + longitude, 360) / 15;
}

Horizontal toHorizontal(Equatorial e, double sidereal, double latitude) {
    const double h = (sidereal - e.ra) * 15 * kDegree, d = e.dec * kDegree, l = latitude * kDegree;
    const double alt = std::asin(std::clamp(std::sin(l) * std::sin(d) + std::cos(l) * std::cos(d) * std::cos(h), -1.0, 1.0));
    const double az = std::atan2(-std::cos(d) * std::sin(h), std::sin(d) * std::cos(l) - std::cos(d) * std::cos(h) * std::sin(l));
    return {wrap(az / kDegree, 360), alt / kDegree};
}

Equatorial toEquatorial(Horizontal p, double sidereal, double latitude) {
    const double a = p.azimuth * kDegree, h = p.altitude * kDegree, l = latitude * kDegree;
    const double dec = std::asin(std::clamp(std::sin(l) * std::sin(h) + std::cos(l) * std::cos(h) * std::cos(a), -1.0, 1.0));
    const double hour = std::atan2(-std::cos(h) * std::sin(a), std::sin(h) * std::cos(l) - std::cos(h) * std::cos(a) * std::sin(l));
    return {wrap(sidereal - hour / kDegree / 15, 24), dec / kDegree};
}

double separation(Equatorial a, Equatorial b) {
    const double d1 = a.dec * kDegree, d2 = b.dec * kDegree, dr = (a.ra - b.ra) * 15 * kDegree;
    const double s = std::pow(std::sin((d1 - d2) / 2), 2) + std::cos(d1) * std::cos(d2) * std::pow(std::sin(dr / 2), 2);
    return 2 * std::asin(std::min(1.0, std::sqrt(s))) / kDegree;
}

} // namespace celestron
