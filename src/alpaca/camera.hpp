// The SSAG as an ASCOM camera (ICameraV4). Knows nothing about HTTP.
#pragma once
#include "alpaca/error.hpp"
#include "alpaca/image.hpp"
#include "ssag/client.hpp"

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace alpaca {

enum class CameraState { Idle = 0, Waiting = 1, Exposing = 2, Reading = 3, Download = 4, Error = 5 };

struct CameraOptions {
    ssag::ClientOptions ssag;
    int gain = 50;
    // If the SSAG drops out during an exposure, keep trying to get it back for this long.
    std::chrono::milliseconds recovery{45'000};
    std::chrono::milliseconds retryPause{1'000};
};

class Camera {
public:
    static constexpr int kWidth = ssag::kFrameWidth, kHeight = ssag::kFrameHeight;
    static constexpr double kPixelMicrons = 2.9;
    static constexpr double kExposureStep = 29.6e-6; // one sensor line
    // Mode 0 is the default, and the right one for guiding.
    static const std::vector<std::string>& readoutModes();

    explicit Camera(CameraOptions options);
    ~Camera();
    Camera(const Camera&) = delete;
    Camera& operator=(const Camera&) = delete;

    void connect();          // blocks until connected, or throws
    void disconnect();
    void beginConnect();     // returns at once; watch connecting()
    void beginDisconnect();
    bool connected() const;
    bool connecting() const; // throws if the last beginConnect() failed

    void startExposure(double seconds, bool light);
    void abortExposure();
    CameraState state() const;
    bool imageReady() const;                 // throws if the exposure failed
    std::optional<int> percentCompleted() const; // nothing when no exposure is running
    std::shared_ptr<const Image> image() const;
    double lastExposureSeconds() const;
    std::string lastExposureStart() const;   // UTC

    int gain() const;
    void setGain(int);
    // The setup page's gain. Works whether or not the camera is connected.
    int startingGain() const;
    void setStartingGain(int);
    int readoutMode() const;
    void setReadoutMode(int);
    int binning() const;
    void setBinning(int);
    // The part of the image to return. Checked when an exposure starts, as ASCOM requires.
    struct Area { int x = 0, y = 0, w = kWidth, h = kHeight; };
    Area area() const;
    void setArea(int Area::* field, int value);

private:
    using Clock = std::chrono::steady_clock;
    void requireConnected() const; // lock held
    void run(std::stop_token stop, ssag::CaptureRequest request, Area area);
    void stopExposure();
    void joinLink();

    const CameraOptions options_;
    ssag::Client client_;

    std::mutex control_; // serialises connect, disconnect, start and abort
    mutable std::mutex mutex_;
    std::condition_variable_any wake_;
    bool connected_ = false, connecting_ = false;
    std::string connectError_, exposureError_;
    bool exposing_ = false;
    Clock::time_point exposureStart_{};
    double exposureSeconds_ = 0;
    std::shared_ptr<const Image> image_;
    double lastSeconds_ = 0;
    std::chrono::system_clock::time_point lastStart_{};
    int startingGain_, gain_, readoutMode_ = 0;
    Area area_;

    std::jthread link_;     // beginConnect and beginDisconnect
    std::jthread exposure_; // last, so it stops first
};

} // namespace alpaca
