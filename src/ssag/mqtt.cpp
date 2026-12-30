#include "ssag/mqtt.hpp"

namespace ssag::mqtt {
namespace {

constexpr std::size_t kMaxPacket = 1u << 20;

void putU16(std::string& out, std::size_t v) {
    out += static_cast<char>((v >> 8) & 0xff);
    out += static_cast<char>(v & 0xff);
}

void putString(std::string& out, std::string_view s) {
    if (s.size() > 0xffff) throw ProtocolError("MQTT string too long");
    putU16(out, s.size());
    out += s;
}

std::string frame(Type type, std::uint8_t flags, std::string_view body) {
    std::string out(1, static_cast<char>((static_cast<unsigned>(type) << 4) | flags));
    std::size_t n = body.size();
    do {
        unsigned b = n % 128;
        n /= 128;
        out += static_cast<char>(n ? b | 0x80u : b);
    } while (n);
    out += body;
    return out;
}

class Reader {
public:
    explicit Reader(std::string_view s) : s_(s) {}
    std::uint8_t u8() { return static_cast<std::uint8_t>(take(1)[0]); }
    std::uint16_t u16() {
        const unsigned hi = u8();
        return static_cast<std::uint16_t>((hi << 8) | u8());
    }
    std::string str() { const auto n = u16(); return std::string(take(n)); }
    std::string rest() { return std::string(take(s_.size())); }
    bool empty() const { return s_.empty(); }

private:
    std::string_view take(std::size_t n) {
        if (n > s_.size()) throw ProtocolError("truncated MQTT packet");
        const auto r = s_.substr(0, n);
        s_.remove_prefix(n);
        return r;
    }
    std::string_view s_;
};

void expect(const Packet& p, Type t) {
    if (p.type != t) throw ProtocolError("unexpected MQTT packet type");
}

} // namespace

std::string encodeConnect(const Connect& c) {
    std::string b;
    putString(b, "MQTT");
    b += static_cast<char>(4);    // protocol level: 3.1.1
    b += static_cast<char>(0xc2); // user name, password, clean session
    putU16(b, 0);                 // keep-alive off: the SSAG sends a heartbeat every second
    putString(b, c.clientId);
    putString(b, c.user);
    putString(b, c.password);
    return frame(Type::Connect, 0, b);
}

std::string encodeConnAck(std::uint8_t code) {
    return frame(Type::ConnAck, 0, std::string{'\0', static_cast<char>(code)});
}

std::string encodePublish(const Publish& p) {
    std::string b;
    putString(b, p.topic);
    b += p.payload;
    return frame(Type::Publish, p.retain ? 1 : 0, b);
}

std::string encodeSubscribe(const Subscribe& s) {
    std::string b;
    putU16(b, s.id);
    for (const auto& f : s.filters) {
        putString(b, f);
        b += '\0';
    }
    return frame(Type::Subscribe, 2, b);
}

std::string encodeSubAck(std::uint16_t id, std::size_t count) {
    std::string b;
    putU16(b, id);
    b.append(count, '\0');
    return frame(Type::SubAck, 0, b);
}

std::string encodeEmpty(Type t) { return frame(t, 0, {}); }

Connect parseConnect(const Packet& p) {
    expect(p, Type::Connect);
    Reader r(p.body);
    if (r.str() != "MQTT" || r.u8() != 4) throw ProtocolError("unsupported MQTT version");
    const auto flags = r.u8();
    r.u16();
    Connect c;
    c.clientId = r.str();
    if (flags & 0x04) throw ProtocolError("MQTT wills are not supported");
    if (flags & 0x80) c.user = r.str();
    if (flags & 0x40) c.password = r.str();
    return c;
}

std::uint8_t parseConnAck(const Packet& p) {
    expect(p, Type::ConnAck);
    Reader r(p.body);
    r.u8();
    return r.u8();
}

Publish parsePublish(const Packet& p) {
    expect(p, Type::Publish);
    Reader r(p.body);
    Publish m;
    m.retain = p.flags & 1;
    m.topic = r.str();
    if ((p.flags >> 1) & 3) r.u16(); // packet id, only present above QoS 0
    m.payload = r.rest();
    return m;
}

Subscribe parseSubscribe(const Packet& p) {
    expect(p, Type::Subscribe);
    Reader r(p.body);
    Subscribe s;
    s.id = r.u16();
    while (!r.empty()) {
        s.filters.push_back(r.str());
        r.u8();
    }
    return s;
}

bool matches(std::string_view filter, std::string_view topic) {
    while (true) {
        const auto fe = filter.find('/'), te = topic.find('/');
        const auto f = filter.substr(0, fe), t = topic.substr(0, te);
        if (f == "#") return true;
        if (f != "+" && f != t) return false;
        const bool fEnd = fe == std::string_view::npos, tEnd = te == std::string_view::npos;
        if (tEnd) return fEnd || filter.substr(fe + 1) == "#"; // "a/#" also matches "a"
        if (fEnd) return false;
        filter.remove_prefix(fe + 1);
        topic.remove_prefix(te + 1);
    }
}

std::optional<Packet> Decoder::next() {
    std::size_t length = 0, pos = 1;
    for (unsigned shift = 0;; shift += 7, ++pos) {
        if (shift > 21) throw ProtocolError("bad MQTT packet length");
        if (pos >= buffer_.size()) return std::nullopt;
        const auto b = static_cast<std::uint8_t>(buffer_[pos]);
        length |= static_cast<std::size_t>(b & 0x7f) << shift;
        if (!(b & 0x80)) { ++pos; break; }
    }
    if (length > kMaxPacket) throw ProtocolError("MQTT packet too large");
    if (buffer_.size() - pos < length) return std::nullopt;
    const auto head = static_cast<std::uint8_t>(buffer_[0]);
    Packet p{static_cast<Type>(head >> 4), static_cast<std::uint8_t>(head & 0x0f), buffer_.substr(pos, length)};
    buffer_.erase(0, pos + length);
    return p;
}

} // namespace ssag::mqtt
