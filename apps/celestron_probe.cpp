// Reads what the mount and the focus motor report about themselves, over both USB cables. Moves and changes nothing.
#include "alpaca/focuser.hpp"
#include "alpaca/telescope.hpp"
#include "celestron/hand_control.hpp"
#include "sim/focus_motor.hpp"
#include "sim/mount.hpp"

#include <cstdio>
#include <iostream>
#include <string>

using namespace celestron;

namespace {

std::string text(Version v) {
    char s[32];
    std::snprintf(s, sizeof s, "%d.%02d", v.major, v.minor);
    return s;
}

// Prints one line, and carries on with the next if this one fails.
template <class F>
void line(const char* name, F&& f) {
    std::printf("  %-22s ", name);
    try {
        std::printf("%s\n", std::string(f()).c_str());
    } catch (const std::exception& e) {
        std::printf("failed: %s\n", e.what());
    }
    std::fflush(stdout);
}

void readMotors(std::unique_ptr<MotorLink> link) {
    Motors m(std::move(link));
    for (const auto a : {Axis::Azimuth, Axis::Altitude}) line(a == Axis::Azimuth ? "azimuth motor version" : "altitude motor version", [&] { return text(m.version(a)); });
    line("motor angles", [&] {
        const auto a = m.angles();
        char s[64];
        std::snprintf(s, sizeof s, "azimuth %.3f, altitude %.3f degrees", a.azimuth, a.altitude);
        return std::string(s);
    });
}

void readHandControl(std::unique_ptr<ByteStream> stream) {
    auto h = std::make_unique<HandControl>(std::move(stream));
    h->synchronise(); // throws if nothing there speaks this language
    line("hand control version", [&] { return text(h->version()); });
    line("mount", [&] { const int m = h->model(); return m == 12 ? std::string("NexStar 6/8 SE") : "model number " + std::to_string(m); });
    readMotors(std::move(h));
}

void readFocuser(alpaca::FocuserOptions o) {
    alpaca::Focuser f(std::move(o));
    f.connect();
    line("version", [&] { return f.firmware(); });
    line("range", [&] { return "0 to " + std::to_string(f.maxStep()) + " steps"; });
    line("position", [&] { return std::to_string(f.position()); });
}

} // namespace

int main(int argc, char** argv) {
    std::string mountPort, focuserPort;
    bool simulate = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--simulate") simulate = true;
        else if (a == "--mount-port" && i + 1 < argc) mountPort = argv[++i];
        else if (a == "--focuser-port" && i + 1 < argc) focuserPort = argv[++i];
        else {
            std::cerr << "usage: celestron-probe [--simulate] [--mount-port P] [--focuser-port P]\n"
                         "Reads the mount and the focus motor. Moves nothing. Close CPWI first.\n";
            return 2;
        }
    }
    const auto section = [&](const char* name, auto&& f) {
        std::cout << name << "\n";
        try {
            f();
        } catch (const std::exception& e) {
            std::cout << "  " << e.what() << "\n";
            return false;
        }
        return true;
    };
    sim::Mount mount({});
    sim::FocusMotor motor(1'000, 41'000, 21'000, 4'000);
    motor.plugInto(mount);
    const auto cable = std::make_shared<AuxPort>([&] { return simulate ? motor.open() : alpaca::openFocuserPort(focuserPort); });
    const bool direct = section(simulate ? "Mount through the focus motor's cable (simulated)" : "Mount through the focus motor's cable", [&] {
        readMotors(cable->link(std::chrono::milliseconds(1'000), 3));
    });
    const bool hand = section(simulate ? "Mount through the hand control (simulated)" : "Mount through the hand control (only needed if the above fails)", [&] {
        readHandControl(simulate ? mount.openHandControl() : alpaca::openMountPort(mountPort));
    });
    const bool focuser = section(simulate ? "Focus motor (simulated)" : "Focus motor", [&] {
        alpaca::FocuserOptions o;
        o.cable = cable;
        readFocuser(std::move(o));
    });
    return (direct || hand) && focuser ? 0 : 1; // one way to the mount is enough
}
