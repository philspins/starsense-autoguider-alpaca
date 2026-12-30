#include "alpaca/discovery.hpp"

#include <ixwebsocket/IXNetSystem.h>

#include <stdexcept>

#ifndef _WIN32
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace alpaca {
namespace {
#ifdef _WIN32
using Handle = SOCKET;
void closeHandle(Handle s) { ::closesocket(s); }
#else
using Handle = int;
void closeHandle(Handle s) { ::close(s); }
#endif
} // namespace

std::string discoveryReply(std::string_view packet, int alpacaPort) {
    // "alpacadiscovery" and a version digit; anything after that is reserved for later versions.
    constexpr std::string_view kStart = "alpacadiscovery";
    if (!packet.starts_with(kStart) || packet.size() <= kStart.size() || packet[kStart.size()] < '1' || packet[kStart.size()] > '9') return {};
    return "{\"AlpacaPort\":" + std::to_string(alpacaPort) + "}";
}

Discovery::Discovery(int alpacaPort, bool localOnly, int discoveryPort) : alpacaPort_(alpacaPort), localOnly_(localOnly) {
    static const bool network = ix::initNetSystem();
    (void)network;
    const auto s = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (static_cast<std::intptr_t>(s) < 0) throw std::runtime_error("cannot open the discovery socket");
    const int yes = 1; // other Alpaca programs on this computer listen on the same port
    ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&yes), sizeof yes);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<std::uint16_t>(discoveryPort));
    a.sin_addr.s_addr = htonl(INADDR_ANY);
#ifdef _WIN32
    // Windows delivers loopback broadcasts to this address, and then has no reason to ask about the firewall.
    // Linux does not deliver them, so there the sender's address is checked instead.
    if (localOnly) a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
#endif
    if (::bind(s, reinterpret_cast<const sockaddr*>(&a), sizeof a) != 0) {
        closeHandle(s);
        throw std::runtime_error("cannot listen for discovery on port " + std::to_string(discoveryPort));
    }
    socket_ = static_cast<std::intptr_t>(s);
    thread_ = std::thread([this] { run(); });
}

Discovery::~Discovery() {
    stop_ = true;
    thread_.join();
    closeHandle(static_cast<Handle>(socket_));
}

void Discovery::run() {
    const auto s = static_cast<Handle>(socket_);
    while (!stop_) {
        fd_set set;
        FD_ZERO(&set);
        FD_SET(s, &set);
        timeval wait{0, 200'000};
        if (::select(static_cast<int>(s) + 1, &set, nullptr, nullptr, &wait) <= 0) continue;
        char data[64];
        sockaddr_in from{};
#ifdef _WIN32
        int size = sizeof from;
#else
        socklen_t size = sizeof from;
#endif
        const auto n = ::recvfrom(s, data, sizeof data, 0, reinterpret_cast<sockaddr*>(&from), &size);
        if (n <= 0) continue; // on Windows, also an earlier reply that could not be delivered
        if (localOnly_ && (ntohl(from.sin_addr.s_addr) >> 24) != 127) continue;
        const auto reply = discoveryReply({data, static_cast<std::size_t>(n)}, alpacaPort_);
        if (reply.empty()) continue;
        ::sendto(s, reply.data(), static_cast<int>(reply.size()), 0, reinterpret_cast<const sockaddr*>(&from), size);
    }
}

} // namespace alpaca
