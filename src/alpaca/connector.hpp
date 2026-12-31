// Connecting and disconnecting in the background, as ASCOM's Connect, Disconnect and Connecting want it.
#pragma once
#include "alpaca/error.hpp"

#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace alpaca {

class Connector {
public:
    ~Connector() { wait(); }
    void wait() {
        if (thread_.joinable()) thread_.join();
    }
    // Return at once. "connected" is whether the device is connected now.
    void connect(bool connected, std::function<void()> work) {
        {
            std::lock_guard lock(mutex_);
            if (busy_) return;
            error_.clear();
            if (connected) return;
            busy_ = true;
        }
        start(std::move(work));
    }
    void disconnect(bool connected, std::function<void()> work) {
        {
            std::lock_guard lock(mutex_);
            if (busy_) throw DeviceError(kInvalidOperation, "still connecting or disconnecting");
            error_.clear();
            if (!connected) return;
            busy_ = true;
        }
        start(std::move(work));
    }
    bool connecting() const { // throws if the last attempt failed
        std::lock_guard lock(mutex_);
        if (!error_.empty()) throw DeviceError(kDriverError, error_);
        return busy_;
    }

private:
    void start(std::function<void()> work) {
        wait();
        thread_ = std::jthread([this, work = std::move(work)] {
            std::string error;
            try {
                work();
            } catch (const std::exception& e) {
                error = e.what();
            }
            std::lock_guard lock(mutex_);
            error_ = error;
            busy_ = false;
        });
    }
    mutable std::mutex mutex_;
    bool busy_ = false;
    std::string error_;
    std::jthread thread_;
};

} // namespace alpaca
