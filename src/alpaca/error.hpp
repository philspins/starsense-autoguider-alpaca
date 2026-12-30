#pragma once
#include <stdexcept>
#include <string>

namespace alpaca {

// ASCOM's reserved error numbers, and one of our own.
enum : int {
    kNotImplemented = 0x400, kInvalidValue = 0x401, kNotConnected = 0x407,
    kInvalidOperation = 0x40B, kActionNotImplemented = 0x40C, kDriverError = 0x500
};

// Reported to the client in the normal Alpaca reply.
struct DeviceError : std::runtime_error {
    DeviceError(int n, const std::string& what) : std::runtime_error(what), number(n) {}
    int number;
};

} // namespace alpaca
