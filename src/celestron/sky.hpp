// Where things are in the sky: right ascension and declination against azimuth and altitude.
// Without refraction or the fine corrections, so good to about an arcminute. Not for pointing the mount,
// which its hand control does, but for limits and simulation.
#pragma once
#include <chrono>

namespace celestron {

struct Equatorial { double ra = 0, dec = 0; };           // hours 0 to 24, degrees
struct Horizontal { double azimuth = 0, altitude = 0; }; // degrees; azimuth from north through east
struct Site { double latitude = 0, longitude = 0; };     // degrees, north and east positive

double wrap(double value, double full);   // into 0 to full
double wrapSigned(double value, double full); // into -full/2 to full/2

double siderealHours(std::chrono::system_clock::time_point, double longitude); // local mean sidereal time
Horizontal toHorizontal(Equatorial, double siderealHours, double latitude);
Equatorial toEquatorial(Horizontal, double siderealHours, double latitude);
double separation(Equatorial, Equatorial); // degrees

} // namespace celestron
