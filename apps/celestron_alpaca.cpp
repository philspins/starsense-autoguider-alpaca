// Celestron Alpaca: offers the SSAG as an Alpaca camera, the Celestron focus motor as a focuser and a NexStar SE as a telescope.
#include "alpaca/camera.hpp"
#include "alpaca/discovery.hpp"
#include "alpaca/focuser.hpp"
#include "alpaca/server.hpp"
#include "alpaca/telescope.hpp"
#include "sim/focus_motor.hpp"
#include "sim/mount.hpp"

#include <nlohmann/json.hpp>

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>

namespace {

namespace fs = std::filesystem;
std::atomic<bool> stopping{false};

const char* const kUsage =
    "usage: celestron-alpaca [options]\n"
    "  --port N        Alpaca port (default 11121)\n"
    "  --lan           also accept programs on other computers in your network\n"
    "  --log           print every request\n"
    "  --output F      write messages to this file instead of the screen, replacing it\n"
    "  --ssag-host H   default 169.254.54.1\n"
    "  --ssag-port N   default 80 (the simulator uses 8054)\n"
    "  --focuser-port P  the focus motor's port, such as COM6 (default: found by itself)\n"
    "  --simulate-focuser  offer a simulated focus motor instead of the real one\n"
    "  --mount-port P  reach the mount through the hand control on this port (default: through the focus\n"
    "                  motor's cable, or else a hand control found by itself)\n"
    "  --simulate-mount  offer a simulated NexStar 6SE, not aligned yet, instead of the real one\n"
    "  --settings F    settings file (default: in your user settings folder)\n";

// Of a program with this name.
fs::path settingsFileOf(const std::string& program) {
#ifdef _WIN32
    if (const char* p = std::getenv("APPDATA")) return fs::path(p) / program / "settings.json";
#else
    if (const char* p = std::getenv("XDG_CONFIG_HOME")) return fs::path(p) / program / "settings.json";
    if (const char* p = std::getenv("HOME")) return fs::path(p) / ".config" / program / "settings.json";
#endif
    return program + "-settings.json";
}

// This program was called ssag-alpaca at first. Takes over its settings, so that other programs recognise the devices.
fs::path defaultSettingsFile() {
    const auto file = settingsFileOf("celestron-alpaca"), old = settingsFileOf("ssag-alpaca");
    if (!fs::exists(file) && fs::exists(old)) {
        if (file.has_parent_path()) fs::create_directories(file.parent_path());
        fs::rename(old, file);
        std::error_code ignored;
        if (old.has_parent_path()) fs::remove(old.parent_path(), ignored); // only if it is empty
    }
    return file;
}

struct Settings {
    fs::path file;
    std::string uniqueId, focuserId, telescopeId; // programs use these to recognise the devices again
    int gain = 50;
    alpaca::Limits limits;
    std::optional<celestron::Site> site;
    double turned = 0; // degrees of azimuth since the mount was switched on: how far the cables are wound up

    explicit Settings(fs::path f) : file(std::move(f)) {
        if (std::ifstream in(file); in) {
            const auto j = nlohmann::json::parse(in, nullptr, false);
            if (!j.is_object()) throw std::runtime_error("the settings file is damaged: " + file.string());
            uniqueId = j.value("uniqueId", "");
            focuserId = j.value("focuserId", "");
            telescopeId = j.value("telescopeId", "");
            limits = {j.value("lowestAltitude", limits.lowest), j.value("highestAltitude", limits.highest), j.value("rotationLimit", limits.rotation)};
            if (j.contains("latitude") && j.contains("longitude")) site = {j["latitude"].get<double>(), j["longitude"].get<double>()};
            gain = j.value("gain", gain);
            turned = j.value("turned", turned);
        }
        bool changed = false;
        for (auto* id : {&uniqueId, &focuserId, &telescopeId})
            if (id->empty()) { // first run
                std::random_device r;
                for (int i = 0; i < 32; ++i) *id += "0123456789abcdef"[r() & 15];
                changed = true;
            }
        if (changed) save();
    }
    void save() const {
        if (file.has_parent_path()) fs::create_directories(file.parent_path());
        auto part = file;
        part += ".new";
        {
            std::ofstream out(part);
            nlohmann::json j{{"uniqueId", uniqueId}, {"focuserId", focuserId}, {"telescopeId", telescopeId}, {"gain", gain},
                             {"lowestAltitude", limits.lowest}, {"highestAltitude", limits.highest}, {"rotationLimit", limits.rotation}, {"turned", turned}};
            if (site) {
                j["latitude"] = site->latitude;
                j["longitude"] = site->longitude;
            }
            out << j.dump(2) << "\n";
            if (!out) throw std::runtime_error("cannot save settings to " + file.string());
        }
        fs::rename(part, file);
    }
};

} // namespace

int main(int argc, char** argv) {
    alpaca::CameraOptions camera;
    alpaca::ServerOptions server;
    std::string focuserPort, mountPort;
    bool simulateFocuser = false, simulateMount = false;
    fs::path settingsFile;
    bool lan = false, log = false;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            const auto value = [&]() -> std::string {
                if (i + 1 >= argc) throw std::invalid_argument(a);
                return argv[++i];
            };
            if (a == "--port") server.port = std::stoi(value());
            else if (a == "--lan") lan = true;
            else if (a == "--log") log = true;
            else if (a == "--output") {
                // Both streams, so that error messages are not lost when there is no window.
                const std::string file = value();
                if (!std::freopen(file.c_str(), "w", stdout) || !std::freopen(file.c_str(), "a", stderr)) throw std::invalid_argument(file);
            }
            else if (a == "--ssag-host") camera.ssag.host = value();
            else if (a == "--ssag-port") camera.ssag.port = std::stoi(value());
            else if (a == "--focuser-port") focuserPort = value();
            else if (a == "--simulate-focuser") simulateFocuser = true;
            else if (a == "--mount-port") mountPort = value();
            else if (a == "--simulate-mount") simulateMount = true;
            else if (a == "--settings") settingsFile = value();
            else throw std::invalid_argument(a);
        }
    } catch (const std::exception&) {
        std::cerr << kUsage;
        return 2;
    }
    std::signal(SIGINT, [](int) { stopping = true; });
    std::signal(SIGTERM, [](int) { stopping = true; });
#ifdef SIGBREAK
    std::signal(SIGBREAK, [](int) { stopping = true; }); // Ctrl+Break
#endif

    try {
        Settings settings(settingsFile.empty() ? defaultSettingsFile() : settingsFile);
        std::mutex mutex;
        camera.gain = settings.gain;
        server.host = lan ? "0.0.0.0" : "127.0.0.1";
        const auto saveGain = [&](int gain) {
            std::lock_guard lock(mutex);
            settings.gain = gain;
            settings.save();
        };
        if (log) server.log = [&](const std::string& line) {
            std::lock_guard lock(mutex);
            std::cout << line << std::endl;
        };
        const auto say = [&](const std::string& what) {
            const std::time_t now = std::time(nullptr);
            char at[16];
            std::strftime(at, sizeof at, "%H:%M:%S", std::localtime(&now));
            std::lock_guard lock(mutex);
            std::cout << at << "  " << what << std::endl;
        };
        camera.ssag.onConnectFailure = [&](int n, const std::string& why) { say("connection try " + std::to_string(n) + " failed: " + why); };
        alpaca::Camera device(camera);
        celestron::sim::FocusMotor simulated(1'000, 41'000, 21'000, 4'000);
        alpaca::FocuserOptions motor;
        motor.log = say;
        const auto cable = std::make_shared<celestron::AuxPort>([&] { return simulateFocuser ? simulated.open() : alpaca::openFocuserPort(focuserPort); });
        motor.cable = cable;
        alpaca::Focuser focuser(motor);
        celestron::sim::Mount pretend({.site = settings.site.value_or(celestron::Site{45, 0})});
        alpaca::TelescopeOptions nexstar;
        nexstar.site = settings.site;
        nexstar.limits = settings.limits;
        nexstar.log = say;
        nexstar.turned = settings.turned;
        nexstar.onTurned = [&](double degrees) {
            std::lock_guard lock(mutex);
            settings.turned = degrees;
            settings.save();
        };
        if (simulateMount) {
            if (!nexstar.site) nexstar.site = {45, 0};
            const auto wires = std::make_shared<celestron::AuxPort>([&] { return pretend.open(); });
            nexstar.open = [wires] { return wires->link(std::chrono::milliseconds(400), 3); };
            nexstar.solve = [&]() -> std::optional<celestron::Equatorial> {
                std::this_thread::sleep_for(std::chrono::seconds(2)); // a picture and its solution
                return pretend.position();
            };
        } else nexstar.open = [&, cable] { return alpaca::reachMotors(*cable, mountPort); };
        alpaca::Telescope telescope(nexstar);
        const auto saveMount = [&] {
            std::lock_guard lock(mutex);
            settings.limits = telescope.limits();
            settings.site = telescope.site();
            if (settings.site) pretend.setSite(*settings.site);
            settings.save();
        };
        alpaca::Server web({alpaca::cameraApi(device, settings.uniqueId, saveGain), alpaca::focuserApi(focuser, settings.focuserId),
                            alpaca::telescopeApi(telescope, settings.telescopeId, saveMount)}, server);
        web.start();
        std::cout << "Celestron Alpaca: StarSense Autoguider camera, " << (simulateFocuser ? "simulated " : "") << "focus motor and " << (simulateMount ? "simulated " : "") << "mount ready on port " << web.port() << (lan ? ", open to your network" : ", this computer only")
                  << ".\nSetup page: http://127.0.0.1:" << web.port() << "/setup\n";
        std::optional<alpaca::Discovery> discovery;
        try {
            discovery.emplace(web.port(), !lan);
        } catch (const std::exception& e) {
            std::cout << "Automatic discovery is off (" << e.what() << "). Enter the address by hand instead.\n";
        }
        std::cout << "Press Ctrl+C to stop." << std::endl;
        while (!stopping) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::cout << "Stopping, and putting the autoguider's settings back." << std::endl;
        telescope.disconnect();
        focuser.disconnect();
        device.disconnect();
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
}
