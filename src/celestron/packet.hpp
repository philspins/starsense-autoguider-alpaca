// Celestron's AUX packets: how the focus motor and the mount's motors are addressed.
// Based on the NexStar AUX command set (A. Paquette, 2003) and on INDI's celestronauxpacket
// (Copyright 2019 Chris Rowland and Jasem Mutlaq, LGPL 2.1 or later).
#pragma once
#include "celestron/serial.hpp"

#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>

namespace celestron {

enum class Device : std::uint8_t { Azimuth = 0x10, Altitude = 0x11, Focuser = 0x12, App = 0x20 };

enum class Command : std::uint8_t {
    GetPosition = 0x01,  // returns 3 bytes
    GotoFast = 0x02,     // 3 bytes: the target
    PositiveRate = 0x06, // 3 bytes: a steady speed, for tracking. 1024 is one arcsecond per second, 0 stops
    NegativeRate = 0x07,
    SlewDone = 0x13,     // returns 0xFF when finished
    GotoSlow = 0x17,
    MovePositive = 0x24, // 1 byte: speed 0 to 9, 0 stops
    MoveNegative = 0x25,
    PollCordwrap = 0x3B, // azimuth only: returns 0xFF if the mount's own cordwrap prevention is on
    FocuserLimits = 0x2C, // returns 2 x 4 bytes, set by calibration
    GetVersion = 0xFE,   // returns 2 or 4 bytes
};

// A way to reach the motors. Not safe to use from two threads at once.
class MotorLink {
public:
    virtual ~MotorLink() = default;
    // Repeats the command if no answer comes, so only use it for commands that may safely arrive twice.
    // Returns the answer's data, at least minReply bytes of it. Throws LinkError.
    virtual Bytes send(Device target, Command command, const Bytes& data = {}, std::size_t minReply = 0) = 0;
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

// One cable that leads to several devices: the focus motor's own, which also reaches the mount's motors.
// Each device's driver gets its own link. The cable is opened by the first link and closed with the last.
class AuxPort {
public:
    explicit AuxPort(std::function<std::unique_ptr<ByteStream>()> open);
    // Opens the cable, or opens it again after it was lost. Throws LinkError.
    std::unique_ptr<MotorLink> link(std::chrono::milliseconds replyTimeout, int tries);

private:
    class Link;
    struct Shared {
        std::function<std::unique_ptr<ByteStream>()> open;
        std::mutex mutex;
        std::condition_variable free;
        unsigned next = 0, serving = 0; // first come, first served, so that one device cannot keep the others waiting
        std::unique_ptr<ByteStream> stream; // null while closed or lost
        Parser parser;
        int links = 0;
    };
    class Turn;
    std::shared_ptr<Shared> shared_;
};

} // namespace celestron
