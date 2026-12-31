// Celestron's AUX packets: how the focus motor and the mount's motors are addressed.
// Based on the NexStar AUX command set (A. Paquette, 2003) and on INDI's celestronauxpacket
// (Copyright 2019 Chris Rowland and Jasem Mutlaq, LGPL 2.1 or later).
#pragma once
#include "celestron/serial.hpp"

#include <optional>

namespace celestron {

enum class Device : std::uint8_t { Azimuth = 0x10, Altitude = 0x11, Focuser = 0x12, App = 0x20 };

enum class Command : std::uint8_t {
    GetPosition = 0x01,  // returns 3 bytes
    GotoFast = 0x02,     // 3 bytes: the target
    SlewDone = 0x13,     // returns 0xFF when finished
    MovePositive = 0x24, // 1 byte: speed 0 to 9, 0 stops
    FocuserLimits = 0x2C, // returns 2 x 4 bytes, set by calibration
    GetVersion = 0xFE,   // returns 2 or 4 bytes
};

struct Packet {
    std::uint8_t source = 0, target = 0, command = 0;
    Bytes data;
};

Bytes encode(const Packet&);

// Takes packets out of a stream of bytes, skipping noise and damaged packets.
class Parser {
public:
    void add(const Bytes& data) { buffer_.insert(buffer_.end(), data.begin(), data.end()); }
    std::optional<Packet> next();
    void clear() { buffer_.clear(); }

private:
    Bytes buffer_;
};

// Sends commands and waits for their answers. Not safe to use from two threads at once.
class AuxLink {
public:
    AuxLink(std::unique_ptr<ByteStream> stream, std::chrono::milliseconds replyTimeout, int tries)
        : stream_(std::move(stream)), timeout_(replyTimeout), tries_(tries) {}
    // Repeats the command if no answer comes, so only use it for commands that may safely arrive twice.
    // Returns the answer's data, at least minReply bytes of it. Throws LinkError.
    Bytes send(Device target, Command command, const Bytes& data = {}, std::size_t minReply = 0);

private:
    std::unique_ptr<ByteStream> stream_;
    std::chrono::milliseconds timeout_;
    int tries_;
    Parser parser_;
};

} // namespace celestron
