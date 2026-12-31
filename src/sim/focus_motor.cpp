#include "sim/focus_motor.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

namespace celestron::sim {
namespace {

void put(Bytes& b, std::uint32_t v, int bytes) {
    for (int i = bytes - 1; i >= 0; --i) b.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
}

} // namespace

class FocusMotor::Stream : public ByteStream {
public:
    explicit Stream(FocusMotor& m) : motor_(m) {}
    void write(const Bytes& data) override {
        check();
        parser_.add(data);
        while (const auto p = parser_.next()) motor_.receive(encode(*p), out_);
    }
    Bytes read(std::chrono::milliseconds timeout) override {
        check();
        if (out_.empty()) {
            std::this_thread::sleep_for(timeout);
            return {};
        }
        // In small pieces, as a real port may deliver them.
        const auto n = static_cast<std::ptrdiff_t>(std::min<std::size_t>(out_.size(), 3));
        Bytes part(out_.begin(), out_.begin() + n);
        out_.erase(out_.begin(), out_.begin() + n);
        return part;
    }
    void discardInput() override { out_.clear(); }

private:
    void check() const {
        std::lock_guard lock(motor_.mutex_);
        if (motor_.faults_.unplugged) throw LinkError("the simulated focus motor is unplugged");
    }
    FocusMotor& motor_;
    Parser parser_;
    Bytes out_;
};

FocusMotor::FocusMotor(std::uint32_t low, std::uint32_t high, std::uint32_t position, double stepsPerSecond)
    : position_(position), last_(std::chrono::steady_clock::now()), low_(low), high_(high), target_(position), speed_(stepsPerSecond) {}

std::unique_ptr<ByteStream> FocusMotor::open() {
    std::lock_guard lock(mutex_);
    if (faults_.unplugged) throw LinkError("the simulated focus motor is unplugged");
    return std::make_unique<Stream>(*this);
}

void FocusMotor::set(const Faults& f) {
    std::lock_guard lock(mutex_);
    step();
    faults_ = f;
}
void FocusMotor::setLimits(std::uint32_t low, std::uint32_t high) {
    std::lock_guard lock(mutex_);
    low_ = low;
    high_ = high;
}
void FocusMotor::turnTo(std::uint32_t p) {
    std::lock_guard lock(mutex_);
    position_ = p;
    moving_ = false;
}
std::uint32_t FocusMotor::position() const {
    std::lock_guard lock(mutex_);
    step();
    return static_cast<std::uint32_t>(std::lround(position_));
}
bool FocusMotor::moving() const {
    std::lock_guard lock(mutex_);
    step();
    return moving_;
}
int FocusMotor::count(Command c) const {
    std::lock_guard lock(mutex_);
    return counts_[static_cast<std::uint8_t>(c)];
}

void FocusMotor::step() const {
    const auto now = std::chrono::steady_clock::now();
    const double way = speed_ * std::chrono::duration<double>(now - last_).count();
    last_ = now;
    if (!moving_ || faults_.stuck) return;
    const double left = target_ - position_;
    if (faults_.backwards) position_ = std::max(0.0, position_ - std::copysign(way, left));
    else if (std::abs(left) <= way) {
        position_ = target_;
        moving_ = returnTo_.has_value();
        if (moving_) target_ = *returnTo_;
        returnTo_.reset();
    } else position_ += std::copysign(way, left);
}

void FocusMotor::receive(const Bytes& raw, Bytes& out) {
    std::lock_guard lock(mutex_);
    step();
    if (raw[3] == static_cast<std::uint8_t>(Device::Azimuth) || raw[3] == static_cast<std::uint8_t>(Device::Altitude)) {
        // The mount's motors, on the same wires. Only questions so far.
        Bytes answer;
        if (raw[4] == static_cast<std::uint8_t>(Command::GetVersion)) answer = {5, 14};
        else if (raw[4] == static_cast<std::uint8_t>(Command::GetPosition)) answer = {0, 0, 0};
        else return;
        const auto reply = encode({raw[3], raw[2], raw[4], answer});
        out.insert(out.end(), reply.begin(), reply.end());
        return;
    }
    if (raw[3] != static_cast<std::uint8_t>(Device::Focuser)) return;
    if (faults_.echo) out.insert(out.end(), raw.begin(), raw.end());
    if (faults_.silent > 0) {
        --faults_.silent;
        return;
    }
    ++counts_[raw[4]];
    const Bytes data(raw.begin() + 5, raw.end() - 1);
    Bytes answer;
    switch (static_cast<Command>(raw[4])) {
    case Command::GetVersion: answer = {7, 20, 0, 50}; break;
    case Command::FocuserLimits:
        put(answer, low_, 4);
        put(answer, high_, 4);
        break;
    case Command::GetPosition:
        put(answer, faults_.wildPositions > 0 ? 0xF0F0F0u : static_cast<std::uint32_t>(std::lround(position_)), 3);
        if (faults_.wildPositions > 0) --faults_.wildPositions;
        break;
    case Command::GotoFast:
        if (data.size() != 3) return;
        target_ = static_cast<std::uint32_t>(data[0] << 16 | data[1] << 8 | data[2]);
        moving_ = std::abs(target_ - position_) >= 0.5;
        returnTo_.reset();
        if (faults_.overshoot > 0 && target_ < position_) {
            returnTo_ = target_;
            target_ -= std::min(target_, static_cast<std::uint32_t>(faults_.overshoot));
        }
        break;
    case Command::SlewDone: answer = {static_cast<std::uint8_t>(moving_ ? 0 : 0xFF)}; break;
    case Command::MovePositive:
        if (data.size() != 1 || data[0] != 0) return; // the driver only ever uses it to stop
        moving_ = false;
        break;
    default: return;
    }
    if (faults_.unanswered > 0) {
        --faults_.unanswered;
        return;
    }
    auto reply = encode({raw[3], raw[2], raw[4], answer});
    if (faults_.damaged > 0) {
        --faults_.damaged;
        reply.back() ^= 0x55;
    }
    if (faults_.noise) out.insert(out.end(), {0x00, 0x3B, 0xFF, 0x3B, 0x04});
    out.insert(out.end(), reply.begin(), reply.end());
}

} // namespace celestron::sim
