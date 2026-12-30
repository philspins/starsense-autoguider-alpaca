// A stand-in for the SSAG: same web interface, timing and quirks, with a simulated star field.
// Behaviour follows the measurements in docs/ssag-protocol.md.
#pragma once
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ssag::sim {

struct Options {
    using ms = std::chrono::milliseconds;
    std::string host = "127.0.0.1";
    int port = 0; // 0 picks a free port
    std::string user = "app", password = "staraid";
    ms deadTime{11};        // between exposures
    ms previewDelay{160};   // from the end of an exposure to its notice
    ms rawDelay{210};
    ms autoExposureLag{600};// a last automatic change lands this long after auto-exposure is turned off
    ms gainLag{250};        // a new gain acts this long after it is accepted, though headers show it at once
    ms heartbeat{1000};
    unsigned seed = 1;
};

struct Star { double x, y, flux; }; // position in the usable area; flux in 16-bit counts per second at gain 0

class Simulator {
public:
    explicit Simulator(Options options = {});
    ~Simulator();
    Simulator(const Simulator&) = delete;
    Simulator& operator=(const Simulator&) = delete;

    void start(); // throws std::runtime_error if the port is taken
    void stop();
    int port() const;

    // The sky.
    void setStars(std::vector<Star> stars);
    void moveStars(double dx, double dy);

    // What the device looks like from outside.
    std::string mode() const;
    bool autoExposure() const;
    std::int64_t exposureUs() const;
    int gain() const;
    int storedRawFiles() const; // raw frames held in memory
    int clients() const;

    // Things that happen to a real one.
    void setMode(const std::string& mode);         // e.g. "AUTOGUIDING" from the hand control
    void changeFromWebPage(std::int64_t exposureUs, int gain, bool autoExposure);
    void ignoreCommands(int count);                // no reply and no effect, as just after power-on
    void ignoreLogins(int count);                  // accepts the connection but never answers the login
    int logins() const;                            // how many were tried, ignored ones included
    void refuseCommands(int count);                // replies that the change was not accepted
    void loseRawFrames(int count);                 // takes the request but never announces a frame
    void corruptRawFrames(int count);              // the file is cut short
    void goSilent(bool silent);                    // connected, but sends nothing
    void dropConnections();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace ssag::sim
