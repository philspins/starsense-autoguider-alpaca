// A serial port, and how to find one by the USB device behind it.
#pragma once
#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace celestron {

using Bytes = std::vector<std::uint8_t>;

// The device is missing, silent or answering nonsense.
struct LinkError : std::runtime_error { using std::runtime_error::runtime_error; };

// Bytes in and out. Real ports and simulated devices both look like this.
class ByteStream {
public:
    virtual ~ByteStream() = default;
    virtual void write(const Bytes&) = 0;
    virtual Bytes read(std::chrono::milliseconds timeout) = 0; // whatever has arrived; empty after the timeout
    virtual void discardInput() = 0;
};

// Opens a port for this program alone: 8 data bits, no parity, 1 stop bit.
std::unique_ptr<ByteStream> openSerial(const std::string& port, unsigned baud);

// Ports, such as COM6, that belong to a connected USB device with this identity.
std::vector<std::string> findUsbSerial(std::uint16_t vendor, std::uint16_t product);

} // namespace celestron
