#include "celestron/hand_control.hpp"

#include <cmath>
#include <cstdio>
#include <string>

namespace celestron {
namespace {

using Clock = std::chrono::steady_clock;

Bytes bytes(const std::string& s) { return {s.begin(), s.end()}; }

// Angles are sent as a fraction of a full turn, of which the upper 24 of 32 bits count.
std::string turns(double degrees) {
    const auto v = static_cast<std::uint32_t>(std::llround(wrap(degrees, 360) / 360 * 16777216.0) & 0xFFFFFF) << 8;
    char out[9];
    std::snprintf(out, sizeof out, "%08X", v);
    return out;
}

std::string pair(Equatorial e) {
    if (!(e.ra >= 0 && e.ra < 24 && e.dec >= -90 && e.dec <= 90)) throw std::invalid_argument("no such position in the sky");
    return turns(e.ra * 15) + "," + turns(e.dec);
}

} // namespace

Bytes HandControl::read(std::size_t count) {
    const auto deadline = Clock::now() + timeout_;
    while (waiting_.size() < count) {
        const auto left = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
        if (left.count() <= 0) throw LinkError("the hand control did not answer");
        const auto more = stream_->read(left);
        waiting_.insert(waiting_.end(), more.begin(), more.end());
    }
    const auto end = waiting_.begin() + static_cast<std::ptrdiff_t>(count);
    Bytes out(waiting_.begin(), end);
    waiting_.erase(waiting_.begin(), end);
    return out;
}

void HandControl::synchronise() {
    // It repeats any character after K. Whatever comes before our character is the answer to something older.
    for (int i = 0; i < 2; ++i) {
        mark_ = static_cast<std::uint8_t>('a' + (mark_ + 1) % 26);
        stream_->discardInput();
        waiting_.clear();
        stream_->write({'K', mark_});
        try {
            for (std::uint8_t last = 0, now = 0;; last = now)
                if (now = read(1)[0]; last == mark_ && now == '#') return;
        } catch (const LinkError&) {
            if (i == 1) throw;
        }
    }
}

// Sends a command and reads its answer without the closing '#'. Answers can contain that character, so they are counted.
Bytes HandControl::exchange(const Bytes& command, std::size_t answer) {
    try {
        stream_->discardInput();
        waiting_.clear();
        stream_->write(command);
        auto b = read(answer + 1);
        if (b.back() != '#') throw LinkError("the hand control gave an answer that makes no sense");
        b.pop_back();
        return b;
    } catch (const LinkError& e) {
        const std::string why = e.what(); // the answer may still come, and must not be taken for the next one
        synchronise();
        throw LinkError(why);
    }
}

Bytes HandControl::ask(const Bytes& command, std::size_t answer) {
    try {
        return exchange(command, answer);
    } catch (const LinkError&) {
        return exchange(command, answer);
    }
}

Bytes HandControl::passThrough(std::uint8_t device, std::uint8_t command, std::optional<std::uint8_t> data, std::uint8_t answer) {
    stream_->discardInput();
    waiting_.clear();
    stream_->write({'P', static_cast<std::uint8_t>(data ? 2 : 1), device, command, data.value_or(0), 0, 0, answer});
    bool failed = false;
    Bytes b;
    try {
        b = read(answer + 1u);
        failed = b.back() != '#'; // one byte more than expected means that the device did not answer
        if (failed && read(1)[0] != '#') throw LinkError("the hand control gave an answer that makes no sense");
    } catch (const LinkError& e) {
        const std::string why = e.what();
        synchronise();
        throw LinkError(why);
    }
    if (failed) throw NoDevice("the mount's motor control did not answer");
    b.pop_back();
    return b;
}

std::pair<double, double> HandControl::angles(char command) {
    for (int i = 0;; ++i) {
        const auto b = ask({static_cast<std::uint8_t>(command)}, 17);
        unsigned v[2] = {};
        bool good = b[8] == ',';
        for (std::size_t n = 0; n < 17 && good; ++n) {
            if (n == 8) continue;
            const int c = b[n];
            const int digit = c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
            good = digit >= 0;
            v[n > 8] = v[n > 8] << 4 | static_cast<unsigned>(digit & 15);
        }
        if (good) return {v[0] / 4294967296.0 * 360, wrapSigned(v[1] / 4294967296.0 * 360, 360)};
        if (i == 1) throw LinkError("the hand control gave a position that makes no sense");
    }
}

Version HandControl::version() {
    const auto b = ask({'V'}, 2);
    return {b[0], b[1]};
}
int HandControl::model() { return ask({'m'}, 1)[0]; }
Version HandControl::motorVersion(Axis a) {
    const auto b = passThrough(static_cast<std::uint8_t>(a), 254, std::nullopt, 2);
    return {b[0], b[1]};
}
bool HandControl::aligned() { return ask({'J'}, 1)[0] == 1; }
bool HandControl::goingTo() {
    const auto c = ask({'L'}, 1)[0];
    if (c != '0' && c != '1') throw LinkError("the hand control gave an answer that makes no sense");
    return c == '1';
}
Tracking HandControl::tracking() {
    const auto c = ask({'t'}, 1)[0];
    if (c > 3) throw LinkError("the hand control reports an unknown way of tracking");
    return static_cast<Tracking>(c);
}
Equatorial HandControl::position() {
    const auto [ra, dec] = angles('e');
    return {ra / 15, dec};
}
Horizontal HandControl::direction() {
    const auto [az, alt] = angles('z');
    return {az, alt};
}
Site HandControl::site() {
    const auto b = ask({'w'}, 8);
    const double lat = b[0] + b[1] / 60.0 + b[2] / 3600.0, lon = b[4] + b[5] / 60.0 + b[6] / 3600.0;
    if (lat > 90 || lon > 180) throw LinkError("the hand control's location makes no sense");
    return {b[3] ? -lat : lat, b[7] ? -lon : lon};
}
std::chrono::sys_seconds HandControl::time() {
    using namespace std::chrono;
    const auto b = ask({'h'}, 8);
    const year_month_day day{year(2000 + b[5]), month(b[3]), std::chrono::day(b[4])};
    if (!day.ok() || b[0] > 23 || b[1] > 59 || b[2] > 59) throw LinkError("the hand control's clock makes no sense");
    const int zone = b[6] > 127 ? b[6] - 256 : b[6];
    return sys_days(day) + hours(b[0] - zone - (b[7] ? 1 : 0)) + minutes(b[1]) + seconds(b[2]);
}

void HandControl::setTracking(Tracking t) { exchange({'T', static_cast<std::uint8_t>(t)}, 0); }
void HandControl::goTo(Equatorial e) { exchange(bytes("r" + pair(e)), 0); }
void HandControl::sync(Equatorial e) { exchange(bytes("s" + pair(e)), 0); }
void HandControl::cancelGoTo() { exchange({'M'}, 0); }
void HandControl::move(Axis a, int speed) {
    if (speed < -9 || speed > 9) throw std::invalid_argument("the speed must be -9 to 9");
    passThrough(static_cast<std::uint8_t>(a), speed < 0 ? 37 : 36, static_cast<std::uint8_t>(std::abs(speed)), 0);
}
void HandControl::stop() {
    std::string why;
    const auto attempt = [&](auto&& f) {
        for (int i = 0; i < 2; ++i) { // stopping twice does no harm
            try {
                f();
                return;
            } catch (const LinkError& e) {
                if (i == 1) why = e.what();
            }
        }
    };
    attempt([&] { cancelGoTo(); });
    attempt([&] { move(Axis::Azimuth, 0); });
    attempt([&] { move(Axis::Altitude, 0); });
    if (!why.empty()) throw LinkError("the stop was not confirmed: " + why);
}

} // namespace celestron
