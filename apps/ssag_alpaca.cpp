// The bridge: makes the SSAG available as an Alpaca camera.
#include "alpaca/camera.hpp"
#include "alpaca/discovery.hpp"
#include "alpaca/server.hpp"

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
    "usage: ssag-alpaca [options]\n"
    "  --port N        Alpaca port (default 11121)\n"
    "  --lan           also accept programs on other computers in your network\n"
    "  --log           print every request\n"
    "  --output F      write messages to this file instead of the screen, replacing it\n"
    "  --ssag-host H   default 169.254.54.1\n"
    "  --ssag-port N   default 80 (the simulator uses 8054)\n"
    "  --settings F    settings file (default: in your user settings folder)\n";

fs::path defaultSettingsFile() {
#ifdef _WIN32
    if (const char* p = std::getenv("APPDATA")) return fs::path(p) / "ssag-alpaca" / "settings.json";
#else
    if (const char* p = std::getenv("XDG_CONFIG_HOME")) return fs::path(p) / "ssag-alpaca" / "settings.json";
    if (const char* p = std::getenv("HOME")) return fs::path(p) / ".config" / "ssag-alpaca" / "settings.json";
#endif
    return "ssag-alpaca-settings.json";
}

struct Settings {
    fs::path file;
    std::string uniqueId;
    int gain = 50;

    explicit Settings(fs::path f) : file(std::move(f)) {
        if (std::ifstream in(file); in) {
            const auto j = nlohmann::json::parse(in, nullptr, false);
            if (!j.is_object()) throw std::runtime_error("the settings file is damaged: " + file.string());
            uniqueId = j.value("uniqueId", "");
            gain = j.value("gain", gain);
        }
        if (uniqueId.empty()) { // first run: programs use this to recognise the camera again
            std::random_device r;
            for (int i = 0; i < 32; ++i) uniqueId += "0123456789abcdef"[r() & 15];
            save();
        }
    }
    void save() const {
        if (file.has_parent_path()) fs::create_directories(file.parent_path());
        auto part = file;
        part += ".new";
        {
            std::ofstream out(part);
            out << nlohmann::json{{"uniqueId", uniqueId}, {"gain", gain}}.dump(2) << "\n";
            if (!out) throw std::runtime_error("cannot save settings to " + file.string());
        }
        fs::rename(part, file);
    }
};

} // namespace

int main(int argc, char** argv) {
    alpaca::CameraOptions camera;
    alpaca::ServerOptions server;
    fs::path settingsFile = defaultSettingsFile();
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
        Settings settings(settingsFile);
        std::mutex mutex;
        camera.gain = settings.gain;
        server.uniqueId = settings.uniqueId;
        server.host = lan ? "0.0.0.0" : "127.0.0.1";
        server.saveGain = [&](int gain) {
            std::lock_guard lock(mutex);
            settings.gain = gain;
            settings.save();
        };
        if (log) server.log = [&](const std::string& line) {
            std::lock_guard lock(mutex);
            std::cout << line << std::endl;
        };
        camera.ssag.onConnectFailure = [&](int n, const std::string& why) {
            const std::time_t now = std::time(nullptr);
            char at[16];
            std::strftime(at, sizeof at, "%H:%M:%S", std::localtime(&now));
            std::lock_guard lock(mutex);
            std::cout << at << "  connection try " << n << " failed: " << why << std::endl;
        };
        alpaca::Camera device(camera);
        alpaca::Server web(device, server);
        web.start();
        std::cout << "StarSense Autoguider camera ready on port " << web.port() << (lan ? ", open to your network" : ", this computer only")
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
        device.disconnect();
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
}
