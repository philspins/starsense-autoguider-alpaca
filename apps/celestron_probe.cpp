// Reads what the mount and the focus motor report about themselves, over both USB cables. Moves and changes nothing.
#include "alpaca/focuser.hpp"
#include "alpaca/telescope.hpp"
#include "celestron/hand_control.hpp"
#include "celestron/packet.hpp"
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

void readMount(std::unique_ptr<ByteStream> stream) {
    HandControl h(std::move(stream));
    h.synchronise(); // throws if nothing there speaks this language
    line("hand control version", [&] { return text(h.version()); });
    line("mount", [&] { const int m = h.model(); return m == 12 ? std::string("NexStar 6/8 SE") : "model number " + std::to_string(m); });
    for (const auto a : {Axis::Azimuth, Axis::Altitude})
        line(a == Axis::Azimuth ? "azimuth motor version" : "altitude motor version", [&] {
            const auto v = h.motorVersion(a);
            return text(v) + (v >= Version{6, 12} ? " (new enough for guide pulses)" : " (too old for guide pulses)");
        });
    line("aligned", [&] { return h.aligned() ? "yes" : "no"; });
    line("tracking", [&] {
        const char* names[] = {"off", "alt-azimuth", "equatorial north", "equatorial south"};
        return names[static_cast<int>(h.tracking())];
    });
    line("GoTo in progress", [&] { return h.goingTo() ? "yes" : "no"; });
    line("clock", [&] {
        const auto s = std::chrono::duration_cast<std::chrono::seconds>(h.time() - std::chrono::system_clock::now()).count();
        return std::to_string(s) + " s from this computer's clock";
    });
    line("location", [&] { const auto s = h.site(); return s.latitude == 0 && s.longitude == 0 ? "not set" : "set (not shown)"; });
    line("azimuth, altitude", [&] {
        const auto d = h.direction();
        char s[64];
        std::snprintf(s, sizeof s, "%.3f, %.3f degrees", d.azimuth, d.altitude);
        return std::string(s);
    });
}

// The focus motor's USB cable also reaches the mount's motors, if the motor is plugged into the mount's AUX port.
void readMotors(std::unique_ptr<ByteStream> stream) {
    AuxLink link(std::move(stream), std::chrono::milliseconds(1'000), 3);
    for (const auto d : {Device::Azimuth, Device::Altitude}) {
        const bool azimuth = d == Device::Azimuth;
        line(azimuth ? "azimuth motor version" : "altitude motor version", [&] {
            const auto b = link.send(d, Command::GetVersion, {}, 2);
            return text({b[0], b[1]});
        });
        line(azimuth ? "azimuth motor angle" : "altitude motor angle", [&] {
            const auto b = link.send(d, Command::GetPosition, {}, 3);
            char s[32];
            std::snprintf(s, sizeof s, "%.3f degrees", (b[0] << 16 | b[1] << 8 | b[2]) / 16777216.0 * 360);
            return std::string(s);
        });
    }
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
    bool good = true;
    const auto section = [&](const char* name, auto&& f) {
        std::cout << name << "\n";
        try {
            f();
        } catch (const std::exception& e) {
            std::cout << "  " << e.what() << "\n";
            good = false;
        }
    };
    sim::Mount mount({});
    sim::FocusMotor motor(1'000, 41'000, 21'000, 4'000);
    section(simulate ? "Mount through the focus motor's cable (simulated)" : "Mount through the focus motor's cable", [&] {
        readMotors(simulate ? motor.open() : alpaca::openFocuserPort(focuserPort));
    });
    section(simulate ? "Mount through the hand control (simulated)" : "Mount through the hand control", [&] {
        readMount(simulate ? mount.open() : alpaca::openMountPort(mountPort));
    });
    section(simulate ? "Focus motor (simulated)" : "Focus motor", [&] {
        alpaca::FocuserOptions o;
        o.open = [&] { return simulate ? motor.open() : alpaca::openFocuserPort(focuserPort); };
        readFocuser(std::move(o));
    });
    return good ? 0 : 1;
}
