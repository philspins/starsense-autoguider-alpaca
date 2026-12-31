#include "celestron/packet.hpp"

namespace celestron {
namespace {

constexpr std::uint8_t kStart = 0x3B;
constexpr std::size_t kMaxLength = 32; // real packets are much shorter; anything longer is noise

} // namespace

Bytes encode(const Packet& p) {
    Bytes b{kStart, static_cast<std::uint8_t>(p.data.size() + 3), p.source, p.target, p.command};
    b.insert(b.end(), p.data.begin(), p.data.end());
    unsigned sum = 0;
    for (std::size_t i = 1; i < b.size(); ++i) sum += b[i];
    b.push_back(static_cast<std::uint8_t>(0u - sum));
    return b;
}

std::optional<Packet> Parser::next() {
    while (!buffer_.empty()) {
        std::size_t skip = 1;
        if (buffer_[0] == kStart) {
            if (buffer_.size() < 2) return std::nullopt;
            const std::size_t length = buffer_[1];
            if (length >= 3 && length <= kMaxLength) {
                if (buffer_.size() < length + 3) return std::nullopt;
                unsigned sum = 0;
                for (std::size_t i = 1; i < length + 3; ++i) sum += buffer_[i];
                if ((sum & 0xFF) == 0) {
                    const auto at = [&](std::size_t i) { return buffer_.begin() + static_cast<std::ptrdiff_t>(i); };
                    Packet p{buffer_[2], buffer_[3], buffer_[4], Bytes(at(5), at(length + 2))};
                    buffer_.erase(buffer_.begin(), at(length + 3));
                    return p;
                }
            }
        }
        // Not a packet. Continue at the next byte, because a real one may start inside the damaged part.
        while (skip < buffer_.size() && buffer_[skip] != kStart) ++skip;
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(skip));
    }
    return std::nullopt;
}

// While it exists, nobody else uses the cable.
class AuxPort::Turn {
public:
    explicit Turn(Shared& s) : shared_(s) {
        std::unique_lock lock(s.mutex);
        const auto mine = s.next++;
        s.free.wait(lock, [&] { return s.serving == mine; });
    }
    ~Turn() {
        std::lock_guard lock(shared_.mutex);
        ++shared_.serving;
        shared_.free.notify_all();
    }

private:
    Shared& shared_;
};

class AuxPort::Link : public MotorLink {
public:
    Link(std::shared_ptr<Shared> s, std::chrono::milliseconds timeout, int tries) : shared_(std::move(s)), timeout_(timeout), tries_(tries) {
        Turn turn(*shared_);
        if (!shared_->stream) shared_->stream = shared_->open();
        ++shared_->links;
    }
    ~Link() override {
        Turn turn(*shared_);
        if (--shared_->links == 0) shared_->stream.reset();
    }
    Bytes send(Device target, Command command, const Bytes& data, std::size_t minReply) override {
        for (int i = 0; i < tries_; ++i) {
            Turn turn(*shared_); // for each try, so that a silent device does not hold up the others for long
            if (!shared_->stream) throw LinkError("the cable was lost");
            try {
                if (auto answer = attempt(target, command, data, minReply)) return *answer;
            } catch (const LinkError&) {
                shared_->stream.reset(); // so that it can be opened again
                throw;
            }
        }
        throw LinkError("no answer after " + std::to_string(tries_) + " tries");
    }

private:
    std::optional<Bytes> attempt(Device target, Command command, const Bytes& data, std::size_t minReply) {
        using Clock = std::chrono::steady_clock;
        const auto to = static_cast<std::uint8_t>(target), code = static_cast<std::uint8_t>(command);
        auto& stream = *shared_->stream;
        auto& parser = shared_->parser;
        stream.discardInput();
        parser.clear();
        stream.write(encode({static_cast<std::uint8_t>(Device::App), to, code, data}));
        const auto deadline = Clock::now() + timeout_;
        for (auto left = timeout_; left.count() > 0; left = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now())) {
            parser.add(stream.read(left));
            while (const auto p = parser.next()) // our own packet may be echoed, so check who sent it
                if (p->source == to && p->target == static_cast<std::uint8_t>(Device::App) && p->command == code && p->data.size() >= minReply) return p->data;
        }
        return std::nullopt;
    }
    std::shared_ptr<Shared> shared_;
    std::chrono::milliseconds timeout_;
    int tries_;
};

AuxPort::AuxPort(std::function<std::unique_ptr<ByteStream>()> open) : shared_(std::make_shared<Shared>()) { shared_->open = std::move(open); }

std::unique_ptr<MotorLink> AuxPort::link(std::chrono::milliseconds replyTimeout, int tries) { return std::make_unique<Link>(shared_, replyTimeout, tries); }

} // namespace celestron
