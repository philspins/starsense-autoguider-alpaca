// The Alpaca web interface: device API, management API and setup pages.
#pragma once
#include "alpaca/device.hpp"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace alpaca {

struct ServerOptions {
    std::string host = "127.0.0.1"; // "0.0.0.0" to accept other computers
    int port = 11121;
    std::function<void(const std::string& line)> log; // one line per request
};

struct Reply {
    int status = 200;
    std::string type, body;
};

class Server {
public:
    Server(std::vector<DeviceApi> devices, ServerOptions options); // at most one of each kind
    ~Server();
    Server(const Server&) = delete;
    Server& operator=(const Server&) = delete;

    void start(); // throws std::runtime_error if the port is taken
    int port() const;

    // Handles one request. Separate from the network, so it can be tested directly.
    Reply handle(const std::string& method, const std::string& target, const std::string& body, const std::string& accept);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace alpaca
