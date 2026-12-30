// Answers Alpaca discovery broadcasts, so programs can find the camera by themselves (IPv4).
#pragma once
#include <atomic>
#include <cstdint>
#include <string>
#include <string_view>
#include <thread>

namespace alpaca {

inline constexpr int kDiscoveryPort = 32227;

// The reply to a discovery packet, or empty if it is not one.
std::string discoveryReply(std::string_view packet, int alpacaPort);

class Discovery {
public:
    // localOnly: answer only programs on this computer.
    Discovery(int alpacaPort, bool localOnly, int discoveryPort = kDiscoveryPort);
    ~Discovery();
    Discovery(const Discovery&) = delete;
    Discovery& operator=(const Discovery&) = delete;

private:
    void run();
    int alpacaPort_;
    bool localOnly_;
    std::intptr_t socket_ = -1;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

} // namespace alpaca
