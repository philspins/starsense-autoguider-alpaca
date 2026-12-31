#include "celestron/motors.hpp"
#include "celestron/sky.hpp"

#include <cmath>
#include <cstdlib>

namespace celestron {
namespace {

Device device(Axis a) { return a == Axis::Azimuth ? Device::Azimuth : Device::Altitude; }

Bytes three(std::uint32_t v) { return {static_cast<std::uint8_t>(v >> 16), static_cast<std::uint8_t>(v >> 8), static_cast<std::uint8_t>(v)}; }

} // namespace

Version Motors::version(Axis a) {
    const auto b = link_->send(device(a), Command::GetVersion, {}, 2);
    return {b[0], b[1]};
}

Angles Motors::angles() {
    const auto read = [&](Axis a) {
        const auto b = link_->send(device(a), Command::GetPosition, {}, 3);
        return (b[0] << 16 | b[1] << 8 | b[2]) / 16777216.0 * 360;
    };
    const double azimuth = read(Axis::Azimuth);
    return {azimuth, wrapSigned(read(Axis::Altitude), 360)};
}

void Motors::goTo(Axis a, double angle, bool fast) {
    link_->send(device(a), fast ? Command::GotoFast : Command::GotoSlow, three(static_cast<std::uint32_t>(std::llround(wrap(angle, 360) / 360 * 16777216.0) & 0xFFFFFF)));
}

bool Motors::cordwrap() { return link_->send(Device::Azimuth, Command::PollCordwrap, {}, 1)[0] == 0xFF; }

bool Motors::finished(Axis a) { return link_->send(device(a), Command::SlewDone, {}, 1)[0] == 0xFF; }

void Motors::turn(Axis a, double speed) {
    const double rate = std::abs(speed) * 3600 * 1024;
    if (!(rate <= 0xFFFFFF)) throw std::invalid_argument("too fast");
    link_->send(device(a), speed < 0 ? Command::NegativeRate : Command::PositiveRate, three(static_cast<std::uint32_t>(std::llround(rate))));
}

void Motors::move(Axis a, int speed) {
    if (speed < -9 || speed > 9) throw std::invalid_argument("the speed must be -9 to 9");
    link_->send(device(a), speed < 0 ? Command::MoveNegative : Command::MovePositive, {static_cast<std::uint8_t>(std::abs(speed))});
}

void Motors::stop(Axis a) {
    std::string why;
    try {
        turn(a, 0);
    } catch (const LinkError& e) {
        why = e.what();
    }
    move(a, 0); // also ends a goTo
    if (!why.empty()) throw LinkError(why);
}

} // namespace celestron
