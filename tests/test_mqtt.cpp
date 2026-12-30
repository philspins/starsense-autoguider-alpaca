#include "ssag/mqtt.hpp"

#include <doctest/doctest.h>

using namespace ssag::mqtt;

TEST_SUITE("mqtt") {

TEST_CASE("connect uses the exact bytes MQTT 3.1.1 defines") {
    const std::string expected("\x10\x15\x00\x04MQTT\x04\xc2\x00\x00\x00\x01" "a\x00\x02me\x00\x02pw", 23);
    CHECK(encodeConnect({"a", "me", "pw"}) == expected);
}

TEST_CASE("messages survive encoding at every length-field size") {
    for (std::size_t n : {0u, 1u, 120u, 125u, 126u, 16380u, 16384u, 300000u}) {
        Decoder d;
        d.feed(encodePublish({"t", std::string(n, 'x'), n % 2 == 0}));
        const auto p = d.next();
        REQUIRE(p);
        const auto m = parsePublish(*p);
        CHECK(m.topic == "t");
        CHECK(m.payload.size() == n);
        CHECK(m.retain == (n % 2 == 0));
        CHECK_FALSE(d.next());
    }
}

TEST_CASE("packets are found however the bytes are split") {
    const auto bytes = encodePublish({"a/b", std::string(200, 'y')}) + encodeConnAck(0) + encodePublish({"c", "z"});
    Decoder d;
    std::vector<Packet> got;
    for (char c : bytes) {
        d.feed(std::string(1, c));
        while (auto p = d.next()) got.push_back(*p);
    }
    REQUIRE(got.size() == 3);
    CHECK(parsePublish(got[0]).payload.size() == 200);
    CHECK(parseConnAck(got[1]) == 0);
    CHECK(parsePublish(got[2]).payload == "z");
}

TEST_CASE("a quality-of-service message id is not mistaken for payload") {
    CHECK(parsePublish({Type::Publish, 2, std::string("\0\1t\0\7hi", 7)}).payload == "hi");
}

TEST_CASE("damaged data is reported, not trusted") {
    Decoder endless;
    endless.feed("\x30\xff\xff\xff\xff\x01");
    CHECK_THROWS_AS(endless.next(), ProtocolError);
    Decoder huge;
    huge.feed("\x30\xff\xff\xff\x7f");
    CHECK_THROWS_AS(huge.next(), ProtocolError);
    CHECK_THROWS_AS(parsePublish({Type::Publish, 0, std::string("\0\x09t", 3)}), ProtocolError);
    CHECK_THROWS_AS(parsePublish({Type::Publish, 0, ""}), ProtocolError);
}

TEST_CASE("wildcards") {
    CHECK(matches("a/b", "a/b"));
    CHECK(matches("a/+", "a/b"));
    CHECK(matches("a/#", "a/b/c"));
    CHECK(matches("a/#", "a"));
    CHECK(matches("+/+/x", "a/b/x"));
    CHECK_FALSE(matches("a/+", "a/b/c"));
    CHECK_FALSE(matches("a/+", "a"));
    CHECK_FALSE(matches("a/b/c", "a/b"));
    CHECK_FALSE(matches("a", "a/b"));
}
}
