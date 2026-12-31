#include "sim/mount.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <numbers>
#include <thread>

namespace celestron::sim {
namespace {

using Steady = std::chrono::steady_clock;

double rad(double degrees) { return degrees * std::numbers::pi / 180; }

} // namespace

class Mount::Cable : public ByteStream {
public:
    explicit Cable(Mount& m) : mount_(m) {}
    void write(const Bytes& data) override {
        check();
        parser_.add(data);
        while (const auto p = parser_.next()) mount_.receive(encode(*p), out_);
    }
    Bytes read(std::chrono::milliseconds timeout) override {
        check();
        if (out_.empty()) std::this_thread::sleep_for(timeout);
        Bytes all;
        all.swap(out_);
        return all;
    }
    void discardInput() override { out_.clear(); }

private:
    void check() const {
        std::lock_guard lock(mount_.mutex_);
        if (mount_.faults_.unplugged) throw LinkError("the simulated mount is unplugged");
    }
    Mount& mount_;
    Parser parser_;
    Bytes out_;
};

class Mount::HandControlCable : public ByteStream {
public:
    explicit HandControlCable(Mount& m) : mount_(m) {}
    void write(const Bytes& data) override {
        std::lock_guard lock(mount_.mutex_);
        check();
        in_.insert(in_.end(), data.begin(), data.end());
        const auto length = [&]() -> std::size_t { return in_[0] == 'K' ? 2 : in_[0] == 'P' ? 8 : 1; };
        while (!in_.empty() && in_.size() >= length()) {
            const auto end = in_.begin() + static_cast<std::ptrdiff_t>(length());
            const Bytes command(in_.begin(), end);
            in_.erase(in_.begin(), end);
            auto& f = mount_.faults_;
            if (f.silent > 0) {
                --f.silent;
                continue;
            }
            auto reply = answer(command);
            if (f.unanswered > 0) {
                --f.unanswered;
                continue;
            }
            if (f.damaged > 0 && !reply.empty()) {
                --f.damaged;
                reply.back() ^= 0x40;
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
                while (!out_.empty() && out_.front().first <= Steady::now() && part.size() < 2) { // in small pieces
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
    Bytes answer(const Bytes& c) {
        switch (c[0]) {
        case 'K': return {c[1], '#'};
        case 'V': return {5, 31, '#'};
        case 'm': return {12, '#'};
        case 'P': {
            const auto count = std::clamp<std::ptrdiff_t>(c[1] - 1, 0, 3);
            auto b = mount_.carryOut(c[2], c[3], Bytes(c.begin() + 4, c.begin() + 4 + count));
            if (!b) b = Bytes(c[7] + 1u, 0); // garbage, one byte too many
            b->push_back('#');
            return *b;
        }
        default: return {}; // a command we do not use
        }
    }
    void check() const {
        if (mount_.faults_.unplugged) throw LinkError("the simulated hand control is unplugged");
    }
    Mount& mount_;
    Bytes in_;
    std::deque<std::pair<Steady::time_point, std::uint8_t>> out_;
};

Mount::Mount(Options o) : options_(o), site_(o.site) {}

std::unique_ptr<ByteStream> Mount::open() {
    std::lock_guard lock(mutex_);
    if (faults_.unplugged) throw LinkError("the simulated mount is unplugged");
    return std::make_unique<Cable>(*this);
}
std::unique_ptr<ByteStream> Mount::openHandControl() {
    std::lock_guard lock(mutex_);
    if (faults_.unplugged) throw LinkError("the simulated hand control is unplugged");
    return std::make_unique<HandControlCable>(*this);
}

void Mount::receive(const Bytes& raw, Bytes& out) {
    std::lock_guard lock(mutex_);
    if (faults_.silent > 0) {
        --faults_.silent;
        return;
    }
    const auto answer = carryOut(raw[3], raw[4], Bytes(raw.begin() + 5, raw.end() - 1));
    if (!answer) return;
    if (faults_.unanswered > 0) {
        --faults_.unanswered;
        return;
    }
    auto reply = encode({raw[3], raw[2], raw[4], *answer});
    if (faults_.damaged > 0) {
        --faults_.damaged;
        reply[reply.size() / 2] ^= 0x40;
    }
    out.insert(out.end(), reply.begin(), reply.end());
}

void Mount::set(const Faults& f) {
    std::lock_guard lock(mutex_);
    step();
    faults_ = f;
}
void Mount::switchOffAndOn() {
    std::lock_guard lock(mutex_);
    step();
    for (auto& m : motors_) m = {.angle = m.angle, .zero = m.angle};
}
void Mount::knock(double azimuth) {
    std::lock_guard lock(mutex_);
    knocked_ += azimuth;
}

void Mount::setSite(Site s) {
    std::lock_guard lock(mutex_);
    site_ = s;
}

std::chrono::system_clock::time_point Mount::time() const {
    std::lock_guard lock(mutex_);
    step();
    return begin_ + std::chrono::duration_cast<std::chrono::system_clock::duration>(std::chrono::duration<double>(elapsed_));
}
Horizontal Mount::pointing() const {
    // The tube in the mount's own frame (north, east, up), looking a little to the right of where it should.
    const double alt = rad(motors_[1].angle + options_.altitudeZero), side = rad(options_.sideways);
    const double forward = std::cos(alt) * std::cos(side), right = std::sin(side);
    double up = std::sin(alt) * std::cos(side);
    const double az = rad(motors_[0].angle + options_.azimuthZero + knocked_);
    double north = forward * std::cos(az) - right * std::sin(az), east = forward * std::sin(az) + right * std::cos(az);
    // Then the whole mount leans: first around the north axis, then around the east axis.
    const double n = rad(options_.tiltNorth), e = rad(options_.tiltEast);
    const double east2 = east * std::cos(n) - up * std::sin(n), up2 = east * std::sin(n) + up * std::cos(n);
    const double north2 = north * std::cos(e) + up2 * std::sin(e);
    up = -north * std::sin(e) + up2 * std::cos(e);
    return {wrap(std::atan2(east2, north2) * 180 / std::numbers::pi, 360), std::asin(std::clamp(up, -1.0, 1.0)) * 180 / std::numbers::pi};
}
Horizontal Mount::direction() const {
    std::lock_guard lock(mutex_);
    step();
    return pointing();
}
Equatorial Mount::position() const {
    const auto t = time();
    std::lock_guard lock(mutex_);
    return toEquatorial(pointing(), siderealHours(t, site_.longitude), site_.latitude);
}
double Mount::azimuthTurned() const {
    std::lock_guard lock(mutex_);
    step();
    return motors_[0].angle;
}
double Mount::speed() const {
    std::lock_guard lock(mutex_);
    step();
    if (faults_.stuck) return 0;
    double fastest = 0;
    for (const auto& m : motors_) fastest = std::max(fastest, m.target ? m.goSpeed : std::abs(m.move != 0 ? m.move : m.steady));
    return fastest;
}
int Mount::count(Command c) const {
    std::lock_guard lock(mutex_);
    return counts_[static_cast<std::uint8_t>(c)];
}

void Mount::step() const {
    const auto now = Steady::now();
    const double dt = std::chrono::duration<double>(now - last_).count() * options_.timeScale;
    last_ = now;
    elapsed_ += dt;
    for (auto& m : motors_) {
        if (faults_.stuck) {
            m.velocity = 0;
            continue;
        }
        for (double rest = dt; rest > 0;) {
            double h = std::min(rest, 0.01), wanted = m.move != 0 ? m.move : m.steady * (1 + options_.slip);
            if (m.target) {
                const double left = (m.first ? *m.first : *m.target) - m.angle;
                if (std::abs(left) < 0.002 + std::abs(m.velocity) * h && std::abs(m.velocity) < 0.3) { // there
                    m.angle += left;
                    m.velocity = 0;
                    if (m.first) {
                        m.first.reset();
                        m.goSpeed = 3;
                    } else {
                        m.target.reset();
                        m.finished = true;
                    }
                    continue;
                }
                if (m.goSpeed > options_.slow && !m.first && std::abs(left) < 1) m.finished = true;
                wanted = std::copysign(std::min(m.goSpeed, 0.95 * std::sqrt(2 * options_.brakes * std::abs(left))), left);
            } else if (m.velocity == wanted) h = rest; // nothing changes any more
            const double before = m.velocity;
            m.velocity += std::clamp(wanted - m.velocity, -options_.brakes * h, options_.brakes * h);
            m.angle += (before + m.velocity) / 2 * h;
            rest -= h;
        }
    }
}

std::optional<Bytes> Mount::carryOut(std::uint8_t device, std::uint8_t command, const Bytes& data) {
    if (faults_.motorsGone || (device != 0x10 && device != 0x11)) return std::nullopt;
    step();
    ++counts_[command];
    auto& m = motors_[device - 0x10];
    const auto number = [&] { return static_cast<double>(data[0] << 16 | data[1] << 8 | data[2]); };
    switch (static_cast<Command>(command)) {
    case Command::GetVersion: return Bytes{static_cast<std::uint8_t>(options_.motors.major), static_cast<std::uint8_t>(options_.motors.minor)};
    case Command::GetPosition: {
        const auto v = static_cast<std::uint32_t>(std::llround(wrap(m.angle - m.zero, 360) / 360 * 16777216.0) & 0xFFFFFF);
        return Bytes{static_cast<std::uint8_t>(v >> 16), static_cast<std::uint8_t>(v >> 8), static_cast<std::uint8_t>(v)};
    }
    case Command::GotoFast: case Command::GotoSlow: {
        if (data.size() != 3) return std::nullopt;
        double way = wrapSigned(number() / 16777216.0 * 360 - (m.angle - m.zero), 360);
        if (faults_.cordwrap && device == 0x10) way = wrapSigned(number() / 16777216.0 * 360, 360) - wrapSigned(m.angle - m.zero, 360);
        if (faults_.longWay && device == 0x10) way -= std::copysign(360, way);
        const bool fast = command == static_cast<std::uint8_t>(Command::GotoFast), tooFar = fast && ++fastOnes_ % 2 == 0 && options_.overrun > 0;
        const double goal = m.angle + way;
        m.first.reset();
        if (tooFar) m.first = goal + std::copysign(options_.overrun, way);
        m.target = goal + (std::abs(way) > 0.1 ? std::copysign(fast ? options_.rough : options_.off, tooFar ? -way : way) : 0);
        m.goSpeed = fast ? options_.fast : options_.slow;
        m.finished = false;
        m.move = 0;
        return Bytes{};
    }
    case Command::PollCordwrap:
        if (device != 0x10 || !options_.knowsCordwrap) return std::nullopt;
        return Bytes{static_cast<std::uint8_t>(faults_.cordwrap ? 0xFF : 0)};
    case Command::SlewDone: return Bytes{static_cast<std::uint8_t>(m.finished ? 0xFF : 0)};
    case Command::PositiveRate: case Command::NegativeRate:
        if (data.size() != 3) return std::nullopt;
        m.steady = number() / 1024 / 3600 * (command == static_cast<std::uint8_t>(Command::PositiveRate) ? 1 : -1);
        return Bytes{};
    case Command::MovePositive: case Command::MoveNegative:
        if (data.size() != 1 || data[0] > 9) return std::nullopt;
        m.move = data[0] == 0 ? 0 : Motors::kSpeeds[data[0] - 1u] * (command == static_cast<std::uint8_t>(Command::MovePositive) ? 1 : -1);
        m.target.reset();
        m.first.reset();
        m.finished = true;
        return Bytes{};
    default: return std::nullopt;
    }
}

} // namespace celestron::sim
