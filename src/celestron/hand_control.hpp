// A NexStar hand control on its USB cable, used only as a way to the mount's motors: nothing has to be set or aligned
// on it. From Celestron's "NexStar Communication Protocol", version 1.2, which covers the NexStar SE.
#pragma once
#include "celestron/motors.hpp"

namespace celestron {

// The hand control works, but the motor or other device behind it did not answer or does not know the command.
struct NoDevice : LinkError { using LinkError::LinkError; };

// Not safe to use from two threads at once. Everything throws LinkError when the answer is missing or makes no sense.
class HandControl : public MotorLink {
public:
    // Celestron: answers can take up to 3.5 s.
    explicit HandControl(std::unique_ptr<ByteStream> stream, std::chrono::milliseconds replyTimeout = std::chrono::milliseconds(4'000))
        : stream_(std::move(stream)), timeout_(replyTimeout) {}

    // Checks that a hand control is listening, and gets rid of answers to earlier commands.
    void synchronise();
    Version version();
    int model(); // 12 is the NexStar 6/8 SE

    // Passes a command on. The answer must be exactly this long.
    Bytes send(Device target, Command command, const Bytes& data = {}, std::size_t reply = 0) override;

private:
    Bytes exchange(const Bytes& command, std::size_t answer);
    Bytes ask(const Bytes& command, std::size_t answer);
    Bytes passThrough(const Bytes& command, std::size_t answer);
    Bytes read(std::size_t count);
    std::unique_ptr<ByteStream> stream_;
    std::chrono::milliseconds timeout_;
    Bytes waiting_; // received but not used yet
    std::uint8_t mark_ = 0;
};

} // namespace celestron
