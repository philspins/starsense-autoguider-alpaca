#include "celestron/alignment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace celestron {
namespace {

constexpr double kDegree = std::numbers::pi / 180;
constexpr double kAgree = 0.5;    // degrees: known places that are further off than this contradict the others
constexpr double kSamePlace = 3;  // a new place this close to an old one replaces it
constexpr std::size_t kMost = 24; // places

// What is likely before anything is known, in degrees: any direction, a tube levelled by eye, a tripod levelled with a
// bubble. This decides what a single place says, and gives way as more places are known.
constexpr std::array<double, 5> kLikely{1e4, 5, 0.7, 0.7, 0.5};
constexpr double kMeasured = 0.03;

using Vector = std::array<double, 3>; // north, east, up

// The base is tilted around the north axis by n, after around the east axis by e.
Vector tilted(Vector v, double n, double e) {
    const double ce = std::cos(e * kDegree), se = std::sin(e * kDegree), cn = std::cos(n * kDegree), sn = std::sin(n * kDegree);
    v = {ce * v[0] + se * v[2], v[1], -se * v[0] + ce * v[2]};
    return {v[0], cn * v[1] - sn * v[2], sn * v[1] + cn * v[2]};
}
Vector untilted(Vector v, double n, double e) {
    const double ce = std::cos(e * kDegree), se = std::sin(e * kDegree), cn = std::cos(n * kDegree), sn = std::sin(n * kDegree);
    v = {v[0], cn * v[1] + sn * v[2], -sn * v[1] + cn * v[2]};
    return {ce * v[0] - se * v[2], v[1], se * v[0] + ce * v[2]};
}

Vector vector(Horizontal h) {
    const double a = h.azimuth * kDegree, e = h.altitude * kDegree;
    return {std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
}
double apart(Horizontal a, Horizontal b) {
    const auto p = vector(a), q = vector(b);
    return 2 * std::asin(std::min(1.0, std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) / 2)) / kDegree;
}

} // namespace

Horizontal Alignment::apply(const Model& m, Angles a) {
    const double az = (a.azimuth + m[0]) * kDegree, alt = (a.altitude + m[1]) * kDegree, side = m[4] * kDegree;
    const Vector v{std::cos(side) * std::cos(alt) * std::cos(az) - std::sin(side) * std::sin(az),
                   std::cos(side) * std::cos(alt) * std::sin(az) + std::sin(side) * std::cos(az), std::cos(side) * std::sin(alt)};
    const auto t = tilted(v, m[2], m[3]);
    return {wrap(std::atan2(t[1], t[0]) / kDegree, 360), std::asin(std::clamp(t[2], -1.0, 1.0)) / kDegree};
}

Angles Alignment::invert(const Model& m, Horizontal h) {
    const auto v = untilted(vector(h), m[2], m[3]);
    const double side = m[4] * kDegree;
    const double alt = std::asin(std::clamp(v[2] / std::cos(side), -1.0, 1.0));
    const double az = std::atan2(v[1], v[0]) - std::atan2(std::sin(side), std::cos(side) * std::cos(alt));
    return {wrap(az / kDegree - m[0], 360), wrapSigned(alt / kDegree - m[1], 360)};
}

// Least squares, by Gauss and Newton. What is likely counts like a measurement.
Alignment::Model Alignment::fit() const {
    Model m{};
    m[0] = wrapSigned(known(used_.back()).azimuth - used_.back().motors.azimuth, 360);
    std::vector<Vector> goals;
    for (const auto& p : used_) goals.push_back(vector(known(p)));
    for (int round = 0; round < 12; ++round) {
        double a[5][6] = {}; // normal equations, right-hand side in the last column
        for (std::size_t i = 0; i < used_.size(); ++i) {
            const auto at = vector(apply(m, used_[i].motors));
            Vector slope[5];
            for (std::size_t k = 0; k < 5; ++k) {
                Model n = m;
                n[k] += 0.001;
                const auto b = vector(apply(n, used_[i].motors));
                for (std::size_t c = 0; c < 3; ++c) slope[k][c] = (b[c] - at[c]) / 0.001;
            }
            const double weight = 1 / (kMeasured * kDegree * kMeasured * kDegree);
            for (std::size_t k = 0; k < 5; ++k)
                for (std::size_t c = 0; c < 3; ++c) {
                    for (std::size_t l = 0; l < 5; ++l) a[k][l] += weight * slope[k][c] * slope[l][c];
                    a[k][5] += weight * slope[k][c] * (goals[i][c] - at[c]);
                }
        }
        for (std::size_t k = 0; k < 5; ++k) {
            const double weight = 1 / (kLikely[k] * kLikely[k]);
            a[k][k] += weight;
            a[k][5] -= weight * m[k];
        }
        for (std::size_t k = 0; k < 5; ++k) // the matrix is positive definite, so no pivoting
            for (std::size_t r = 0; r < 5; ++r) {
                if (r == k) continue;
                const double f = a[r][k] / a[k][k];
                for (std::size_t c = k; c < 6; ++c) a[r][c] -= f * a[k][c];
            }
        double change = 0;
        for (std::size_t k = 0; k < 5; ++k) {
            const double step = std::clamp(a[k][5] / a[k][k], -20.0, 20.0);
            m[k] += step;
            change = std::max(change, std::abs(step));
        }
        if (change < 1e-8) break;
    }
    return m;
}

void Alignment::learn() {
    last_ = extra_ = {};
    error_ = 0;
    model_ = start_;
    used_.clear();
    if (points_.empty()) return;
    const auto agree = [this] { // fits the places in use
        model_ = fit();
        double worst = 0, sum = 0;
        for (const auto& p : used_) {
            const double d = apart(apply(model_, p.motors), known(p));
            worst = std::max(worst, d);
            sum += d * d;
        }
        error_ = std::sqrt(sum / static_cast<double>(used_.size()));
        return worst <= kAgree;
    };
    // A few places can seem to agree by a tilt that is not there.
    const auto believable = [this] {
        for (std::size_t k = 2; k < 5; ++k)
            if (std::abs(model_[k]) > 3 * kLikely[k]) return false;
        return true;
    };
    used_ = points_;
    bool good = agree() && (used_.size() > 2 || believable());
    // Some places may be wrong: leave out the one whose absence helps most, and again. The latest always stays.
    while (!good && used_.size() > 3) {
        const auto all = used_;
        double best = std::numeric_limits<double>::max();
        std::size_t out = 0;
        for (std::size_t i = 0; i + 1 < all.size(); ++i) {
            used_ = all;
            used_.erase(used_.begin() + static_cast<std::ptrdiff_t>(i));
            agree();
            if (error_ < best) {
                best = error_;
                out = i;
            }
        }
        used_ = all;
        used_.erase(used_.begin() + static_cast<std::ptrdiff_t>(out));
        good = agree() && believable();
    }
    // No three agree with the latest: the mount was moved, or the latest is wrong, which the next one will tell.
    // Until then the latest counts, with those before it that agree.
    if (!good) {
        std::size_t n = 1;
        for (; n < points_.size(); ++n) {
            used_.assign(points_.end() - static_cast<std::ptrdiff_t>(n + 1), points_.end());
            if (!agree() || !believable()) break;
        }
        used_.assign(points_.end() - static_cast<std::ptrdiff_t>(n), points_.end());
        agree();
    }
    last_ = points_.back().motors;
    const auto m = invert(model_, known(points_.back()));
    extra_ = {wrapSigned(last_.azimuth - m.azimuth, 360), wrapSigned(last_.altitude - m.altitude, 360)};
}

double Alignment::nearLast(Angles a) const {
    const double d = apart({a.azimuth, a.altitude}, {last_.azimuth, last_.altitude}) / 15;
    return std::exp(-d * d);
}

Horizontal Alignment::toSky(Angles a) const {
    const double n = nearLast(a);
    return apply(model_, {a.azimuth - n * extra_.azimuth, a.altitude - n * extra_.altitude});
}

Angles Alignment::toMotors(Horizontal h) const {
    const auto plain = invert(model_, h);
    Angles a = plain;
    for (int i = 0; i < 6; ++i) {
        const double n = nearLast(a);
        a = {wrap(plain.azimuth + n * extra_.azimuth, 360), wrapSigned(plain.altitude + n * extra_.altitude, 360)};
    }
    return a;
}

void Alignment::startOver(Angles northAndLevel) {
    points_.clear();
    start_ = {-northAndLevel.azimuth, -northAndLevel.altitude, 0, 0, 0};
    learn();
}

void Alignment::setSite(Site s) {
    site_ = s;
    learn();
}

void Alignment::add(Angles a, Equatorial e, Time t) {
    const Point p{a, e, t};
    std::erase_if(points_, [&](const Point& o) { return apart({o.motors.azimuth, o.motors.altitude}, {a.azimuth, a.altitude}) < kSamePlace; });
    if (points_.size() >= kMost) points_.erase(points_.begin());
    points_.push_back(p);
    learn();
}

double Alignment::tilt() const { return std::acos(std::cos(model_[2] * kDegree) * std::cos(model_[3] * kDegree)) / kDegree; }

} // namespace celestron
