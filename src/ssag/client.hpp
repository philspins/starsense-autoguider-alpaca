// Uses a StarSense Autoguider as a camera through its own web interface.
// What the device does, and how it was measured, is in docs/ssag-protocol.md.
#pragma once
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <vector>

namespace ssag {

enum class ErrorKind {
    Connection, // not reachable, or the connection was lost
    Busy,       // guiding or calibrating, or another capture is running
    Rejected,   // the SSAG refused a setting, or the caller asked for something out of range
    Timeout,    // no usable frame in time
    Aborted,    // stopped by the caller
    BadFrame    // the frame could not be downloaded or read
};

struct Error : std::runtime_error {
    Error(ErrorKind k, const std::string& what) : std::runtime_error(what), kind(k) {}
    ErrorKind kind;
};

inline constexpr std::int64_t kMinExposureUs = 200, kMaxExposureUs = 5'000'000;
inline constexpr int kMinGain = 0, kMaxGain = 200;
inline constexpr int kConnectTries = 5;
inline constexpr int kFrameWidth = 1864, kFrameHeight = 1032; // usable area, without the empty border
inline constexpr int kSaturated = 65520;                      // 12-bit data in the top bits of 16

struct ClientOptions {
    using ms = std::chrono::milliseconds;
    std::string host = "169.254.54.1";
    int port = 80;
    std::string user = "app", password = "staraid"; // published in the SSAG's own web page
    ms connectTimeout{2500};     // for each try; the SSAG normally needs about 1 s, mostly waiting for its heartbeat
    ms connectPause{200};        // between tries
    std::function<void(int tryNumber, const std::string& why)> onConnectFailure; // after each failed try
    ms replyTimeout{1500};
    int replyAttempts = 4;       // just after power-on, some commands get no reply
    ms autoExposureSettle{1500}; // a late automatic change can overwrite settings sent sooner
    ms gainSettle{500};          // frames that start sooner after a gain change can still have the old gain
    ms heartbeatTimeout{6000};   // the SSAG sends a heartbeat every second
    ms freshMargin{50};          // how long after the request a fresh frame must start
    ms captureMargin{8000};      // allowance on top of the exposures a capture has to wait for
};

struct CaptureRequest {
    std::int64_t exposureUs = 1'000'000;
    int gain = 0;
    // The SSAG exposes continuously and returns the frame in progress. When true, wait for one that
    // started after this request. When false, frames come faster but may have started earlier.
    bool fresh = true;
};

struct Frame {
    int width = 0, height = 0;
    std::vector<std::uint16_t> pixels;  // row by row, top-left first
    std::int64_t exposureUs = 0;        // what the SSAG says it used
    int gain = 0;
    double startedAfterRequest = 0;     // seconds; negative if it was already in progress
    int attempts = 0;                   // raw frames downloaded to get this one
};

class Client {
public:
    explicit Client(ClientOptions options = {});
    ~Client(); // disconnects
    Client(const Client&) = delete;
    Client& operator=(const Client&) = delete;

    // Connects, starts Live View and turns auto-exposure off. Refuses if the SSAG is guiding.
    // Starts afresh if the SSAG does not answer, at most `tries` times in all.
    void connect(std::stop_token stop = {}, int tries = kConnectTries);
    // Puts the exposure settings back, stops Live View and disconnects. Never throws.
    void disconnect() noexcept;
    bool connected() const;

    // Blocks until a frame with exactly these settings arrives. One capture at a time.
    Frame capture(const CaptureRequest& request, std::stop_token stop = {});

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace ssag
