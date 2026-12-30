#include "alpaca/camera.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

namespace alpaca {
namespace {

DeviceError translate(const ssag::Error& e) {
    switch (e.kind) {
    case ssag::ErrorKind::Busy: return {kInvalidOperation, e.what()};
    default: return {kDriverError, e.what()};
    }
}

std::string utc(std::chrono::system_clock::time_point t) {
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch()).count();
    const auto secs = static_cast<std::time_t>(ms / 1000);
    std::tm tm{};
#ifdef _WIN32
    gmtime_s(&tm, &secs);
#else
    gmtime_r(&secs, &tm);
#endif
    char out[40];
    std::snprintf(out, sizeof out, "%04d-%02d-%02dT%02d:%02d:%02d.%03d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                  tm.tm_hour, tm.tm_min, tm.tm_sec, static_cast<int>(ms % 1000));
    return out;
}

} // namespace

const std::vector<std::string>& Camera::readoutModes() {
    static const std::vector<std::string> modes{"Fresh frames (for guiding)", "Overlapping frames (faster)"};
    return modes;
}

Camera::Camera(CameraOptions o) : options_(std::move(o)), client_(options_.ssag),
    startingGain_(std::clamp(options_.gain, ssag::kMinGain, ssag::kMaxGain)), gain_(startingGain_) {}

Camera::~Camera() {
    joinLink();
    stopExposure();
}

void Camera::requireConnected() const {
    if (!connected_) throw DeviceError(kNotConnected, "the camera is not connected");
}

// ---- Connecting ----

void Camera::connect() {
    std::lock_guard control(control_);
    {
        std::lock_guard lock(mutex_);
        if (connected_) return;
    }
    try {
        client_.connect();
    } catch (const ssag::Error& e) {
        throw translate(e);
    }
    std::lock_guard lock(mutex_);
    connected_ = true;
    exposureError_.clear();
    image_.reset();
    area_ = {};
    gain_ = startingGain_; // not what an earlier program left behind: some, like PHD2, never set it
    readoutMode_ = 0;
}

void Camera::disconnect() {
    std::lock_guard control(control_);
    stopExposure();
    client_.disconnect();
    std::lock_guard lock(mutex_);
    connected_ = false;
    exposureError_.clear();
    image_.reset();
}

void Camera::joinLink() {
    if (link_.joinable()) link_.join();
}

void Camera::beginConnect() {
    {
        std::lock_guard lock(mutex_);
        if (connecting_) return;
        connectError_.clear();
        if (connected_) return;
        connecting_ = true;
    }
    joinLink();
    link_ = std::jthread([this] {
        std::string error;
        try {
            connect();
        } catch (const std::exception& e) {
            error = e.what();
        }
        std::lock_guard lock(mutex_);
        connectError_ = error;
        connecting_ = false;
    });
}

void Camera::beginDisconnect() {
    {
        std::lock_guard lock(mutex_);
        if (connecting_) throw DeviceError(kInvalidOperation, "still connecting or disconnecting");
        connectError_.clear();
        if (!connected_) return;
        connecting_ = true;
    }
    joinLink();
    link_ = std::jthread([this] {
        disconnect();
        std::lock_guard lock(mutex_);
        connecting_ = false;
    });
}

bool Camera::connected() const {
    std::lock_guard lock(mutex_);
    return connected_;
}

bool Camera::connecting() const {
    std::lock_guard lock(mutex_);
    if (!connectError_.empty()) throw DeviceError(kDriverError, connectError_);
    return connecting_;
}

// ---- Exposures ----

void Camera::startExposure(double seconds, bool light) {
    std::lock_guard control(control_);
    ssag::CaptureRequest request;
    Area area;
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        if (exposing_) throw DeviceError(kInvalidOperation, "an exposure is already running");
        const auto bad = [](const std::string& s) { return DeviceError(kInvalidValue, s); };
        const double least = ssag::kMinExposureUs / 1e6, most = ssag::kMaxExposureUs / 1e6;
        if (!std::isfinite(seconds) || seconds < 0 || seconds > most || (light && seconds < least))
            throw bad("exposure must be 0.0002 to 5 seconds");
        area = area_;
        if (area.x < 0 || area.w < 1 || area.x >= kWidth || area.w > kWidth - area.x)
            throw bad("StartX " + std::to_string(area.x) + " and NumX " + std::to_string(area.w) + " do not fit the image width of " + std::to_string(kWidth));
        if (area.y < 0 || area.h < 1 || area.y >= kHeight || area.h > kHeight - area.y)
            throw bad("StartY " + std::to_string(area.y) + " and NumY " + std::to_string(area.h) + " do not fit the image height of " + std::to_string(kHeight));
        // There is no shutter, so a dark frame is an ordinary one. Bias frames get the shortest exposure.
        request.exposureUs = std::max<std::int64_t>(std::llround(seconds * 1e6), ssag::kMinExposureUs);
        request.gain = gain_;
        request.fresh = readoutMode_ == 0;
        exposing_ = true;
        exposureStart_ = Clock::now();
        exposureSeconds_ = static_cast<double>(request.exposureUs) / 1e6;
        exposureError_.clear();
        image_.reset();
    }
    // The previous thread has finished, or exposing_ would have been set.
    exposure_ = std::jthread([this, request, area](std::stop_token stop) { run(stop, request, area); });
}

void Camera::run(std::stop_token stop, ssag::CaptureRequest request, Area area) {
    std::string error;
    bool lost = false;
    std::optional<Clock::time_point> giveUp;
    while (!stop.stop_requested()) {
        try {
            if (!client_.connected()) client_.connect(stop, 1); // it dropped out earlier; this loop does the retrying
            const auto asked = std::chrono::system_clock::now();
            const auto frame = client_.capture(request, stop);
            auto image = std::make_shared<Image>(cut(frame.pixels, frame.width, area.x, area.y, area.w, area.h));
            std::lock_guard lock(mutex_);
            if (stop.stop_requested()) break;
            image_ = std::move(image);
            lastSeconds_ = static_cast<double>(frame.exposureUs) / 1e6;
            lastStart_ = asked + std::chrono::duration_cast<std::chrono::system_clock::duration>(std::chrono::duration<double>(frame.startedAfterRequest));
            exposing_ = false;
            return;
        } catch (const ssag::Error& e) {
            if (e.kind == ssag::ErrorKind::Aborted) break;
            error = e.what();
            lost = e.kind == ssag::ErrorKind::Connection || (e.kind == ssag::ErrorKind::Timeout && !client_.connected());
            if (!lost) break;
            // It may only be restarting. Hide that from the application if it comes back soon enough.
            if (!giveUp) giveUp = Clock::now() + options_.recovery;
            if (Clock::now() >= *giveUp) break;
            std::unique_lock lock(mutex_);
            wake_.wait_for(lock, stop, options_.retryPause, [] { return false; });
        } catch (const std::exception& e) {
            error = e.what();
            break;
        }
    }
    std::lock_guard lock(mutex_);
    exposing_ = false;
    if (stop.stop_requested()) return;
    exposureError_ = error;
    if (lost) connected_ = false;
}

void Camera::stopExposure() {
    if (!exposure_.joinable()) return;
    exposure_.request_stop();
    exposure_.join();
    std::lock_guard lock(mutex_);
    exposing_ = false;
}

void Camera::abortExposure() {
    std::lock_guard control(control_);
    {
        std::lock_guard lock(mutex_);
        requireConnected();
        if (!exposing_) return;
    }
    stopExposure();
    std::lock_guard lock(mutex_);
    image_.reset();
}

CameraState Camera::state() const {
    std::lock_guard lock(mutex_);
    if (!exposureError_.empty()) return CameraState::Error;
    requireConnected();
    return exposing_ ? CameraState::Exposing : CameraState::Idle;
}

bool Camera::imageReady() const {
    std::lock_guard lock(mutex_);
    if (!exposureError_.empty()) throw DeviceError(kDriverError, "the exposure failed: " + exposureError_);
    requireConnected();
    return image_ != nullptr;
}

std::optional<int> Camera::percentCompleted() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!exposing_) return std::nullopt;
    const double elapsed = std::chrono::duration<double>(Clock::now() - exposureStart_).count();
    // The wait for a fresh frame and the download come on top, so never claim to be finished.
    return static_cast<int>(std::clamp(100 * elapsed / (2 * exposureSeconds_ + 0.5), 0.0, 99.0));
}

std::shared_ptr<const Image> Camera::image() const {
    std::lock_guard lock(mutex_);
    if (!exposureError_.empty()) throw DeviceError(kDriverError, "the exposure failed: " + exposureError_);
    requireConnected();
    if (!image_) throw DeviceError(kInvalidOperation, "there is no image yet");
    return image_;
}

double Camera::lastExposureSeconds() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!image_) throw DeviceError(kInvalidOperation, "there is no image yet");
    return lastSeconds_;
}

std::string Camera::lastExposureStart() const {
    std::lock_guard lock(mutex_);
    requireConnected();
    if (!image_) throw DeviceError(kInvalidOperation, "there is no image yet");
    return utc(lastStart_);
}

// ---- Settings ----

int Camera::gain() const { std::lock_guard l(mutex_); requireConnected(); return gain_; }
void Camera::setGain(int v) {
    std::lock_guard l(mutex_);
    requireConnected();
    if (v < ssag::kMinGain || v > ssag::kMaxGain) throw DeviceError(kInvalidValue, "gain must be 0 to 200");
    gain_ = v;
}

int Camera::startingGain() const { std::lock_guard l(mutex_); return startingGain_; }
void Camera::setStartingGain(int v) { std::lock_guard l(mutex_); gain_ = startingGain_ = std::clamp(v, ssag::kMinGain, ssag::kMaxGain); }

int Camera::readoutMode() const { std::lock_guard l(mutex_); requireConnected(); return readoutMode_; }
void Camera::setReadoutMode(int v) {
    std::lock_guard l(mutex_);
    requireConnected();
    if (v < 0 || v >= static_cast<int>(readoutModes().size())) throw DeviceError(kInvalidValue, "readout mode must be 0 or 1");
    readoutMode_ = v;
}

int Camera::binning() const { std::lock_guard l(mutex_); requireConnected(); return 1; }
void Camera::setBinning(int v) {
    std::lock_guard l(mutex_);
    requireConnected();
    if (v != 1) throw DeviceError(kInvalidValue, "only 1x1 binning is available");
}

Camera::Area Camera::area() const { std::lock_guard l(mutex_); requireConnected(); return area_; }
void Camera::setArea(int Area::* field, int value) {
    std::lock_guard l(mutex_);
    requireConnected();
    area_.*field = value;
}

} // namespace alpaca
