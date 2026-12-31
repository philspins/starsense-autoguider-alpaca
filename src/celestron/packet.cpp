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

Bytes AuxLink::send(Device target, Command command, const Bytes& data, std::size_t minReply) {
    using Clock = std::chrono::steady_clock;
    const auto to = static_cast<std::uint8_t>(target), code = static_cast<std::uint8_t>(command);
    const auto request = encode({static_cast<std::uint8_t>(Device::App), to, code, data});
    for (int i = 0; i < tries_; ++i) {
        stream_->discardInput();
        parser_.clear();
        stream_->write(request);
        const auto deadline = Clock::now() + timeout_;
        for (auto left = timeout_; left.count() > 0; left = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now())) {
            parser_.add(stream_->read(left));
            while (const auto p = parser_.next()) // our own packet may be echoed, so check who sent it
                if (p->source == to && p->target == static_cast<std::uint8_t>(Device::App) && p->command == code && p->data.size() >= minReply) return p->data;
        }
    }
    throw LinkError("no answer after " + std::to_string(tries_) + " tries");
}

} // namespace celestron
