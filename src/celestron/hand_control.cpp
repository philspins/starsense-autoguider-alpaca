#include "celestron/hand_control.hpp"

#include <stdexcept>
#include <string>

namespace celestron {
namespace {

using Clock = std::chrono::steady_clock;

} // namespace

Bytes HandControl::read(std::size_t count) {
    const auto deadline = Clock::now() + timeout_;
    while (waiting_.size() < count) {
        const auto left = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
        if (left.count() <= 0) throw LinkError("the hand control did not answer");
        const auto more = stream_->read(left);
        waiting_.insert(waiting_.end(), more.begin(), more.end());
    }
    const auto end = waiting_.begin() + static_cast<std::ptrdiff_t>(count);
    Bytes out(waiting_.begin(), end);
    waiting_.erase(waiting_.begin(), end);
    return out;
}

void HandControl::synchronise() {
    // It repeats any character after K. Whatever comes before our character is the answer to something older.
    for (int i = 0; i < 2; ++i) {
        mark_ = static_cast<std::uint8_t>('a' + (mark_ + 1) % 26);
        stream_->discardInput();
        waiting_.clear();
        stream_->write({'K', mark_});
        try {
            for (std::uint8_t last = 0, now = 0;; last = now)
                if (now = read(1)[0]; last == mark_ && now == '#') return;
        } catch (const LinkError&) {
            if (i == 1) throw;
        }
    }
}

// Sends a command and reads its answer without the closing '#'. Answers can contain that character, so they are counted.
Bytes HandControl::exchange(const Bytes& command, std::size_t answer) {
    try {
        stream_->discardInput();
        waiting_.clear();
        stream_->write(command);
        auto b = read(answer + 1);
        if (b.back() != '#') throw LinkError("the hand control gave an answer that makes no sense");
        b.pop_back();
        return b;
    } catch (const LinkError& e) {
        const std::string why = e.what(); // the answer may still come, and must not be taken for the next one
        synchronise();
        throw LinkError(why);
    }
}

Bytes HandControl::ask(const Bytes& command, std::size_t answer) {
    try {
        return exchange(command, answer);
    } catch (const LinkError&) {
        return exchange(command, answer);
    }
}

Bytes HandControl::passThrough(const Bytes& command, std::size_t answer) {
    stream_->discardInput();
    waiting_.clear();
    stream_->write(command);
    bool failed = false;
    Bytes b;
    try {
        b = read(answer + 1);
        failed = b.back() != '#'; // one byte more than expected means that the device did not answer
        if (failed && read(1)[0] != '#') throw LinkError("the hand control gave an answer that makes no sense");
    } catch (const LinkError& e) {
        const std::string why = e.what();
        synchronise();
        throw LinkError(why);
    }
    if (failed) throw NoDevice("the mount's motor did not answer the hand control");
    b.pop_back();
    return b;
}

Bytes HandControl::send(Device target, Command command, const Bytes& data, std::size_t reply) {
    if (data.size() > 3) throw std::invalid_argument("the hand control passes on 3 bytes at most");
    Bytes c{'P', static_cast<std::uint8_t>(data.size() + 1), static_cast<std::uint8_t>(target), static_cast<std::uint8_t>(command)};
    c.insert(c.end(), data.begin(), data.end());
    c.resize(7);
    c.push_back(static_cast<std::uint8_t>(reply));
    try {
        return passThrough(c, reply);
    } catch (const LinkError&) {
        return passThrough(c, reply);
    }
}

Version HandControl::version() {
    const auto b = ask({'V'}, 2);
    return {b[0], b[1]};
}
int HandControl::model() { return ask({'m'}, 1)[0]; }

} // namespace celestron
