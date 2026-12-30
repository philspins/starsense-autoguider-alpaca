// The small part of MQTT 3.1.1 that the SSAG's web interface uses (QoS 0 only).
#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace ssag::mqtt {

enum class Type : std::uint8_t {
    Connect = 1, ConnAck = 2, Publish = 3, Subscribe = 8, SubAck = 9,
    PingReq = 12, PingResp = 13, Disconnect = 14
};

struct ProtocolError : std::runtime_error { using std::runtime_error::runtime_error; };

struct Packet {
    Type type{};
    std::uint8_t flags = 0;
    std::string body;
};

struct Publish { std::string topic, payload; bool retain = false; };
struct Connect { std::string clientId, user, password; };
struct Subscribe { std::uint16_t id = 0; std::vector<std::string> filters; };

std::string encodeConnect(const Connect&);
std::string encodeConnAck(std::uint8_t code);
std::string encodePublish(const Publish&);
std::string encodeSubscribe(const Subscribe&);
std::string encodeSubAck(std::uint16_t id, std::size_t count);
std::string encodeEmpty(Type);

Connect parseConnect(const Packet&);
std::uint8_t parseConnAck(const Packet&);
Publish parsePublish(const Packet&);
Subscribe parseSubscribe(const Packet&);

// True if a topic matches a subscription filter ('+' and '#' wildcards).
bool matches(std::string_view filter, std::string_view topic);

// Splits a byte stream into packets. WebSocket messages need not line up with MQTT packets.
class Decoder {
public:
    void feed(std::string_view bytes) { buffer_.append(bytes); }
    std::optional<Packet> next();

private:
    std::string buffer_;
};

} // namespace ssag::mqtt
