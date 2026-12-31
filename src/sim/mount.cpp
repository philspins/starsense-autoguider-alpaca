#include "sim/mount.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <thread>

namespace celestron::sim {
namespace {

using Steady = std::chrono::steady_clock;

constexpr double kSidereal = 15.041 / 3600; // degrees per second
constexpr double kSpeeds[10] = {0, 0.5 * kSidereal, kSidereal, 4 * kSidereal, 8 * kSidereal, 16 * kSidereal, 64 * kSidereal, 1, 3, 5}; // from the manual

std::size_t lengthOf(std::uint8_t c) {
    switch (c) {
    case 'K': case 'T': return 2;
    case 'P': return 8;
    case 'R': case 'B': case 'S': return 10;
    case 'r': case 'b': case 's': return 18;
    case 'W': case 'H': return 9;
    default: return 1;
    }
}

Bytes text(const std::string& s) { return {s.begin(), s.end()}; }

Bytes angles(double a, double b, bool precise) {
    const auto part = [&](double degrees) {
        const auto v = static_cast<std::uint32_t>(std::llround(wrap(degrees, 360) / 360 * 16777216.0) & 0xFFFFFF);
        char out[12];
        precise ? std::snprintf(out, sizeof out, "%06X00", v) : std::snprintf(out, sizeof out, "%04X", v >> 8);
        return std::string(out);
    };
    return text(part(a) + "," + part(b) + "#");
}

// Degrees, degrees
std::pair<double, double> parse(const Bytes& c) {
    const std::string s(c.begin() + 1, c.end());
    const auto comma = s.find(',');
    const double full = std::pow(16.0, static_cast<double>(comma));
    return {std::stoul(s.substr(0, comma), nullptr, 16) / full * 360, wrapSigned(std::stoul(s.substr(comma + 1), nullptr, 16) / full * 360, 360)};
}

Bytes degreesMinutesSeconds(double v) {
    const auto s = std::lround(std::abs(v) * 3600);
    return {static_cast<std::uint8_t>(s / 3600), static_cast<std::uint8_t>(s / 60 % 60), static_cast<std::uint8_t>(s % 60), static_cast<std::uint8_t>(v < 0)};
}

} // namespace

class Mount::Stream : public ByteStream {
public:
    explicit Stream(Mount& m) : mount_(m) {}

    void write(const Bytes& data) override {
        std::lock_guard lock(mount_.mutex_);
        check();
        in_.insert(in_.end(), data.begin(), data.end());
        while (!in_.empty() && in_.size() >= lengthOf(in_[0])) {
            const auto end = in_.begin() + static_cast<std::ptrdiff_t>(lengthOf(in_[0]));
            const Bytes command(in_.begin(), end);
            in_.erase(in_.begin(), end);
            auto& f = mount_.faults_;
            if (f.silent > 0) {
                --f.silent;
                continue;
            }
            auto reply = mount_.answer(command);
            if (f.unanswered > 0) {
                --f.unanswered;
                continue;
            }
            if (f.damaged > 0 && !reply.empty()) {
                --f.damaged;
                reply[reply.size() / 2] ^= 0x40;
            }
            auto when = Steady::now();
            if (f.late > 0) {
                --f.late;
                when += f.lateBy;
            }
            if (!out_.empty()) when = std::max(when, out_.back().first); // answers keep their order
            for (const auto b : reply) out_.emplace_back(when, b);
        }
    }
    Bytes read(std::chrono::milliseconds timeout) override {
        for (const auto deadline = Steady::now() + timeout;; std::this_thread::sleep_for(std::chrono::milliseconds(1))) {
            {
                std::lock_guard lock(mount_.mutex_);
                check();
                Bytes part;
                while (!out_.empty() && out_.front().first <= Steady::now() && part.size() < 5) { // in small pieces
                    part.push_back(out_.front().second);
                    out_.pop_front();
                }
                if (!part.empty()) return part;
            }
            if (Steady::now() >= deadline) return {};
        }
    }
    void discardInput() override { // only what has arrived; a late answer still comes
        std::lock_guard lock(mount_.mutex_);
        while (!out_.empty() && out_.front().first <= Steady::now()) out_.pop_front();
    }

private:
    void check() const {
        if (mount_.faults_.unplugged) throw LinkError("the simulated hand control is unplugged");
    }
    Mount& mount_;
    Bytes in_;
    std::deque<std::pair<Steady::time_point, std::uint8_t>> out_;
};

Mount::Mount(Options o)
    : options_(o), aligned_(o.aligned), azimuth_(o.direction.azimuth), altitude_(o.direction.altitude), startAzimuth_(o.direction.azimuth), offset_(o.pointingError),
      tracking_(o.aligned ? Tracking::AltAz : Tracking::Off) {}

std::unique_ptr<ByteStream> Mount::open() {
    std::lock_guard lock(mutex_);
    if (faults_.unplugged) throw LinkError("the simulated hand control is unplugged");
    return std::make_unique<Stream>(*this);
}

void Mount::forgetAlignment() {
    std::lock_guard lock(mutex_);
    step();
    aligned_ = goingTo_ = false;
    tracking_ = Tracking::Off;
}
void Mount::set(const Faults& f) {
    std::lock_guard lock(mutex_);
    step();
    faults_ = f;
}
Horizontal Mount::direction() const {
    std::lock_guard lock(mutex_);
    step();
    return actual();
}
Equatorial Mount::position() const {
    std::lock_guard lock(mutex_);
    step();
    return toEquatorial(actual(), sidereal(), options_.site.latitude);
}
double Mount::azimuthTurned() const {
    std::lock_guard lock(mutex_);
    step();
    return azimuth_ - startAzimuth_;
}
bool Mount::turning() const {
    std::lock_guard lock(mutex_);
    step();
    return !faults_.stuck && (goingTo_ || speedAz_ != 0 || speedAlt_ != 0);
}
bool Mount::tracks() const {
    std::lock_guard lock(mutex_);
    step();
    return !faults_.stuck && !goingTo_ && speedAz_ == 0 && speedAlt_ == 0 && tracking_ == Tracking::AltAz && !upset_;
}
std::string Mount::received() const {
    std::lock_guard lock(mutex_);
    return received_;
}

double Mount::sidereal() const {
    return wrap(siderealHours(options_.time, options_.site.longitude) + elapsed_ / 3600 * 1.00273790935, 24);
}

Equatorial Mount::believed() const {
    const auto e = toEquatorial(actual(), sidereal(), options_.site.latitude);
    return {wrap(e.ra + offset_.ra, 24), std::clamp(e.dec + offset_.dec, -90.0, 90.0)};
}

// Moves everything on to the present, in one go if it can.
void Mount::step() const {
    const auto now = Steady::now();
    double dt = std::chrono::duration<double>(now - last_).count() * options_.timeScale;
    last_ = now;
    if (faults_.stuck) {
        elapsed_ += dt;
        return;
    }
    if (goingTo_) {
        const Equatorial real{wrap(goal_.ra - offset_.ra, 24), goal_.dec - offset_.dec};
        const auto to = toHorizontal(real, sidereal() + dt / 3600, options_.site.latitude);
        const double az = wrapSigned(to.azimuth - wrap(azimuth_, 360), 360), alt = to.altitude - altitude_, way = options_.goToSpeed * dt;
        azimuth_ += std::clamp(az, -way, way);
        altitude_ += std::clamp(alt, -way, way);
        elapsed_ += dt;
        if (std::max(std::abs(az), std::abs(alt)) > way) return;
        goingTo_ = false;
        return;
    }
    if (speedAz_ == 0 && speedAlt_ == 0 && tracking_ == Tracking::AltAz && !upset_) {
        const auto e = toEquatorial(actual(), sidereal(), options_.site.latitude);
        elapsed_ += dt;
        const auto to = toHorizontal(e, sidereal(), options_.site.latitude);
        azimuth_ += wrapSigned(to.azimuth - wrap(azimuth_, 360), 360) + options_.drift.azimuth * dt;
        altitude_ = std::clamp(to.altitude + options_.drift.altitude * dt, -90.0, 90.0);
        return;
    }
    elapsed_ += dt;
    azimuth_ += speedAz_ * dt;
    altitude_ = std::clamp(altitude_ + speedAlt_ * dt, -90.0, 90.0);
}

Bytes Mount::answer(const Bytes& c) {
    step();
    received_ += static_cast<char>(c[0]);
    const Bytes ok{'#'};
    switch (c[0]) {
    case 'K': return {c[1], '#'};
    case 'V': return {5, 31, '#'};
    case 'm': return {12, '#'};
    case 'J': return {static_cast<std::uint8_t>(aligned_), '#'};
    case 'L': return {static_cast<std::uint8_t>(goingTo_ ? '1' : '0'), '#'};
    case 't': return {static_cast<std::uint8_t>(tracking_), '#'};
    case 'E': case 'e': {
        const auto e = aligned_ ? believed() : Equatorial{azimuth_ / 15, altitude_}; // meaningless if not aligned
        return angles(e.ra * 15, e.dec, c[0] == 'e');
    }
    case 'Z': case 'z':
        return aligned_ ? angles(azimuth_, altitude_, c[0] == 'z')
                                : angles(azimuth_ - startAzimuth_, altitude_ - options_.direction.altitude, c[0] == 'z');
    case 'w': {
        auto b = degreesMinutesSeconds(options_.site.latitude);
        const auto lon = degreesMinutesSeconds(options_.site.longitude);
        b.insert(b.end(), lon.begin(), lon.end());
        b.push_back('#');
        return b;
    }
    case 'h': {
        using namespace std::chrono;
        const auto t = floor<seconds>(options_.time) + seconds(static_cast<long long>(elapsed_));
        const auto day = floor<days>(t);
        const year_month_day d(day);
        const hh_mm_ss h(t - day);
        return {static_cast<std::uint8_t>(h.hours().count()), static_cast<std::uint8_t>(h.minutes().count()), static_cast<std::uint8_t>(h.seconds().count()),
                static_cast<std::uint8_t>(static_cast<unsigned>(d.month())), static_cast<std::uint8_t>(static_cast<unsigned>(d.day())),
                static_cast<std::uint8_t>(static_cast<int>(d.year()) - 2000), 0, 0, '#'};
    }
    case 'T':
        tracking_ = static_cast<Tracking>(c[1] & 3);
        upset_ = false;
        return ok;
    case 'M':
        goingTo_ = false; // but not a move: that is the motors' business
        return ok;
    case 'R': case 'r': {
        const auto [ra, dec] = parse(c);
        const Equatorial wanted{ra / 15, dec};
        const auto to = toHorizontal({wrap(wanted.ra - offset_.ra, 24), wanted.dec - offset_.dec}, sidereal(), options_.site.latitude);
        if (!aligned_ || to.altitude < options_.lowest || to.altitude > options_.highest) return ok;
        goal_ = wanted;
        goingTo_ = true;
        upset_ = false;
        speedAz_ = speedAlt_ = 0;
        return ok;
    }
    case 'S': case 's': {
        if (!aligned_) return ok;
        const auto [ra, dec] = parse(c);
        const auto e = toEquatorial(actual(), sidereal(), options_.site.latitude);
        offset_ = {wrapSigned(ra / 15 - e.ra, 24), dec - e.dec};
        return ok;
    }
    case 'P': return passThrough(c);
    default: return {}; // a command we do not use
    }
}

Bytes Mount::passThrough(const Bytes& c) {
    const std::size_t wanted = c[7];
    const Bytes nobody = [&] { // garbage, one byte too many
        Bytes b(wanted + 1, 0);
        b.push_back('#');
        return b;
    }();
    if (faults_.motorsGone || (c[2] != 16 && c[2] != 17)) return nobody;
    switch (c[3]) {
    case 254: return {static_cast<std::uint8_t>(options_.motors.major), static_cast<std::uint8_t>(options_.motors.minor), '#'};
    case 36: case 37: {
        if (c[1] != 2 || c[4] > 9) return nobody;
        (c[2] == 16 ? speedAz_ : speedAlt_) = kSpeeds[c[4]] * (c[3] == 36 ? 1 : -1);
        if (c[4] != 0) {
            goingTo_ = false;
            upset_ = tracking_ == Tracking::AltAz;
        }
        return {'#'};
    }
    default: return nobody; // including guide pulses, which need motor firmware 6.12
    }
}

} // namespace celestron::sim
