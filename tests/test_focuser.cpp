#include "alpaca/focuser.hpp"
#include "alpaca/server.hpp"
#include "sim/focus_motor.hpp"

#include <doctest/doctest.h>
#include <nlohmann/json.hpp>

#include <cstdlib>
#include <functional>
#include <thread>

using namespace alpaca;
using namespace std::chrono_literals;
using celestron::Bytes;
using celestron::Command;
using celestron::Packet;
using celestron::Parser;
using celestron::sim::FocusMotor;
using json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using Faults = FocusMotor::Faults;

namespace {

double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

bool eventually(const std::function<bool()>& f, double seconds = 5) {
    for (const auto t = Clock::now(); since(t) < seconds; std::this_thread::sleep_for(2ms))
        if (f()) return true;
    return false;
}

int errorOf(const std::function<void()>& f) {
    try {
        f();
    } catch (const DeviceError& e) {
        return e.number;
    }
    return 0;
}

// The motor's own range is 1000 to 41000 and it stands at 21000, so our positions are 0 to 40000 and it stands at 20000.
struct Rig {
    FocusMotor motor{1'000, 41'000, 21'000, 20'000};
    FocuserOptions options;
    std::unique_ptr<Focuser> focuser;

    explicit Rig(std::function<void(FocuserOptions&)> change = {}) {
        options.cable = std::make_shared<celestron::AuxPort>([this] { return motor.open(); });
        options.replyTimeout = 60ms;
        options.movingPoll = 10ms;
        options.idlePoll = 30ms;
        options.stallTime = 300ms;
        options.stopWait = 500ms;
        options.recovery = 2'000ms;
        options.retryPause = 30ms;
        if (change) change(options);
        focuser = std::make_unique<Focuser>(options);
    }
    bool still() { return eventually([&] { return !focuser->moving(); }); }
};

} // namespace

TEST_SUITE("focuser-packets") {

TEST_CASE("packets match the published examples") {
    CHECK(celestron::encode({0x04, 0x10, 0xFE, {}}) == Bytes{0x3B, 0x03, 0x04, 0x10, 0xFE, 0xEB});
    CHECK(celestron::encode({0x04, 0x11, 0xFE, {}}) == Bytes{0x3B, 0x03, 0x04, 0x11, 0xFE, 0xEA});
    Parser parser;
    parser.add({0x3B, 0x05, 0x10, 0x04, 0xFE, 0x04, 0x03, 0xE2});
    const auto p = parser.next();
    REQUIRE(p);
    CHECK(p->source == 0x10);
    CHECK(p->target == 0x04);
    CHECK(p->command == 0xFE);
    CHECK(p->data == Bytes{4, 3});
    CHECK_FALSE(parser.next());
}

TEST_CASE("packets are found in pieces, between noise and after damaged ones") {
    const auto good = celestron::encode({0x12, 0x20, 0x01, {0x3B, 0x3B, 0x03}}); // data that looks like a start
    auto bad = good;
    bad[6] ^= 1;
    Bytes all{0x00, 0x3B, 0x3B, 0xFF};
    for (const Bytes* b : std::initializer_list<const Bytes*>{&good, &bad, &good}) all.insert(all.end(), b->begin(), b->end());
    Parser parser;
    int found = 0;
    for (const auto b : all) {
        parser.add({b});
        while (const auto p = parser.next()) {
            ++found;
            CHECK(p->data == Bytes{0x3B, 0x3B, 0x03});
        }
    }
    CHECK(found == 2);
}
}

TEST_SUITE("focuser-moves") {

TEST_CASE("connecting reads the motor and moves nothing") {
    Rig rig;
    CHECK(errorOf([&] { rig.focuser->position(); }) == kNotConnected);
    CHECK(errorOf([&] { rig.focuser->move(5); }) == kNotConnected);
    rig.focuser->connect();
    rig.focuser->connect(); // twice is not an error
    CHECK(rig.focuser->connected());
    CHECK(rig.focuser->maxStep() == 40'000);
    CHECK(rig.focuser->position() == 20'000);
    CHECK(rig.focuser->firmware() == "7.20.50");
    std::this_thread::sleep_for(100ms);
    rig.focuser->disconnect();
    CHECK(rig.motor.count(Command::GotoFast) == 0);
    CHECK(rig.motor.count(Command::MovePositive) == 0);
}

TEST_CASE("a move") {
    Rig rig;
    rig.focuser->connect();
    rig.focuser->move(25'000);
    CHECK(rig.focuser->moving());
    CHECK(rig.still());
    CHECK(rig.focuser->position() == 25'000);
    CHECK(rig.motor.position() == 26'000);
    rig.focuser->move(24'995); // a very short one
    CHECK(rig.still());
    CHECK(rig.motor.position() == 25'995);
    rig.focuser->move(24'995);
    CHECK_FALSE(rig.focuser->moving());
}

TEST_CASE("moves stay inside the calibrated range") {
    Rig rig;
    rig.focuser->connect();
    rig.focuser->move(-500);
    CHECK(rig.still());
    CHECK(rig.motor.position() == 1'000);
    rig.focuser->move(2'000'000'000);
    CHECK(eventually([&] { return !rig.focuser->moving(); }));
    CHECK(rig.motor.position() == 41'000);
    CHECK(rig.focuser->position() == 40'000);
}

TEST_CASE("a new target during a move") {
    Rig rig;
    rig.focuser->connect();
    rig.focuser->move(40'000);
    std::this_thread::sleep_for(100ms);
    rig.focuser->move(20'500);
    CHECK(rig.still());
    CHECK(rig.focuser->position() == 20'500);
}

TEST_CASE("inward moves that go too far and come back are not mistaken for a fault") {
    for (const int target : {19'980, 19'500, 15'000, 0}) {
        CAPTURE(target);
        Rig rig;
        rig.motor.setLimits(1'000, 41'000);
        rig.motor.set({.overshoot = 500});
        rig.focuser->connect();
        rig.focuser->move(target);
        CHECK(rig.still()); // throws if the driver calls it a failure
        CHECK_FALSE(rig.motor.moving());
        CHECK(rig.focuser->position() == target);
    }
}

TEST_CASE("stopping") {
    Rig rig;
    rig.focuser->connect();
    rig.focuser->halt(); // nothing to stop is not an error
    rig.focuser->move(40'000);
    std::this_thread::sleep_for(100ms);
    rig.focuser->halt();
    CHECK_FALSE(rig.focuser->moving());
    const auto at = rig.motor.position();
    std::this_thread::sleep_for(50ms);
    CHECK(rig.motor.position() == at);
    CHECK(rig.focuser->position() == static_cast<int>(at) - 1'000);
    CHECK(rig.focuser->position() < 30'000);
}

TEST_CASE("disconnecting stops a move") {
    Rig rig;
    rig.focuser->connect();
    rig.focuser->move(40'000);
    rig.focuser->disconnect();
    CHECK_FALSE(rig.motor.moving());
    CHECK_FALSE(rig.focuser->connected());
}

TEST_CASE("turning it with its own buttons is noticed") {
    Rig rig;
    rig.focuser->connect();
    rig.motor.turnTo(11'000);
    CHECK(eventually([&] { return rig.focuser->position() == 10'000; }));
}
}

TEST_SUITE("focuser-faults") {

TEST_CASE("an uncalibrated motor is refused, with the reason") {
    Rig rig;
    rig.motor.setLimits(0, 0);
    CHECK_THROWS_WITH_AS(rig.focuser->connect(), doctest::Contains("calibrated"), DeviceError);
    CHECK_FALSE(rig.focuser->connected());
    rig.motor.setLimits(1'000, 41'000);
    rig.focuser->connect();
}

TEST_CASE("lost and damaged answers, echoes and noise") {
    Rig rig;
    rig.motor.set({.silent = 2, .echo = true, .noise = true});
    rig.focuser->connect();
    rig.focuser->move(21'000);
    for (int i = 0; i < 4; ++i) {
        rig.motor.set({.unanswered = i % 2, .damaged = 1 + i % 2, .echo = true, .noise = true});
        std::this_thread::sleep_for(20ms);
    }
    CHECK(rig.still());
    CHECK(rig.focuser->position() == 21'000);
}

TEST_CASE("a wrong position is never reported") {
    Rig rig;
    rig.motor.set({.wildPositions = 1});
    rig.focuser->connect();
    CHECK(rig.focuser->position() == 20'000);
    rig.focuser->move(28'000);
    bool sensible = true;
    for (const auto t = Clock::now(); since(t) < 0.6; std::this_thread::sleep_for(1ms)) {
        if (rig.motor.position() % 7 == 0) rig.motor.set({.wildPositions = 1});
        const int p = rig.focuser->position();
        sensible = sensible && p >= 20'000 && p <= 28'000;
    }
    CHECK(sensible);
    CHECK(rig.still());
    CHECK(rig.focuser->position() == 28'000);
}

TEST_CASE("a stuck motor is reported, and works again afterwards") {
    Rig rig;
    rig.focuser->connect();
    rig.motor.set({.stuck = true});
    rig.focuser->move(30'000);
    CHECK(eventually([&] { return errorOf([&] { rig.focuser->moving(); }) == kDriverError; }));
    CHECK_FALSE(rig.motor.moving());
    rig.motor.set({});
    rig.focuser->move(21'000);
    CHECK(rig.still());
    CHECK(rig.focuser->position() == 21'000);
}

TEST_CASE("a motor that turns the wrong way is stopped") {
    Rig rig;
    rig.focuser->connect();
    rig.motor.set({.backwards = true});
    rig.focuser->move(21'000);
    CHECK(eventually([&] { return errorOf([&] { rig.focuser->moving(); }) == kDriverError; }));
    CHECK_FALSE(rig.motor.moving());
    CHECK(rig.focuser->position() > 17'000); // not far: 1000 steps too many at 20000 steps per second
}

TEST_CASE("a move that is carried out but never confirmed is stopped") {
    Rig rig;
    rig.focuser->connect();
    rig.motor.set({.unanswered = 1'000});
    CHECK(errorOf([&] { rig.focuser->move(40'000); }) == kDriverError);
    rig.motor.set({});
    CHECK(eventually([&] { return !rig.motor.moving(); }, 1));
    CHECK(rig.still());
    CHECK(rig.motor.position() < 41'000); // before it got there
}

TEST_CASE("a stop asked for while the motor is lost is carried out when it is back") {
    Rig rig([](FocuserOptions& o) { o.stopWait = 100ms; });
    rig.focuser->connect();
    rig.focuser->move(40'000);
    rig.motor.set({.silent = 1'000'000}); // it keeps turning
    CHECK(errorOf([&] { rig.focuser->halt(); }) == kDriverError);
    CHECK(rig.focuser->moving()); // never "stopped" without proof
    rig.motor.set({});
    CHECK(rig.still());
    CHECK_FALSE(rig.motor.moving());
    CHECK(rig.motor.position() < 41'000);
}

TEST_CASE("a cable that comes loose for a moment does not end the session") {
    Rig rig;
    rig.focuser->connect();
    rig.focuser->move(24'000);
    rig.motor.set({.unplugged = true});
    std::this_thread::sleep_for(300ms);
    CHECK(rig.focuser->connected());
    CHECK(rig.focuser->moving());
    rig.motor.set({});
    CHECK(rig.still());
    CHECK(rig.focuser->position() == 24'000);
}

TEST_CASE("a motor that stays away is reported") {
    Rig rig([](FocuserOptions& o) { o.recovery = 200ms; });
    rig.focuser->connect();
    rig.motor.set({.unplugged = true});
    CHECK(eventually([&] { return !rig.focuser->connected(); }));
    CHECK_THROWS_WITH_AS(rig.focuser->position(), doctest::Contains("unplugged"), DeviceError);
    CHECK(errorOf([&] { rig.focuser->connect(); }) == kDriverError);
    rig.motor.set({});
    rig.focuser->connect();
    CHECK(rig.focuser->position() == 20'000);
}

TEST_CASE("only the right USB device is ever opened") {
    CHECK(celestron::findUsbSerial(0xFFFF, 0xFFFF).empty());
    CHECK_THROWS_AS(openFocuserPort("COM250"), celestron::LinkError);
}
}

TEST_SUITE("focuser-api") {

TEST_CASE("the focuser over Alpaca") {
    Rig rig;
    Server server({focuserApi(*rig.focuser, "focuser-id")}, {});
    const auto get = [&](const std::string& n) { return json::parse(server.handle("GET", "/api/v1/focuser/0/" + n, "", "").body); };
    const auto put = [&](const std::string& n, const std::string& body = "") { return json::parse(server.handle("PUT", "/api/v1/focuser/0/" + n, body, "").body); };

    const auto listed = json::parse(server.handle("GET", "/management/v1/configureddevices", "", "").body)["Value"];
    REQUIRE(listed.size() == 1);
    CHECK(listed[0]["DeviceType"] == "Focuser");
    CHECK(listed[0]["UniqueID"] == "focuser-id");

    CHECK(get("interfaceversion")["Value"] == 4);
    for (const char* n : {"absolute", "position", "ismoving", "maxstep", "maxincrement", "stepsize", "tempcomp", "tempcompavailable", "temperature", "devicestate"})
        CHECK(get(n)["ErrorNumber"] == kNotConnected);
    CHECK(put("move", "Position=5")["ErrorNumber"] == kNotConnected);

    CHECK(put("connect")["ErrorNumber"] == 0);
    CHECK(eventually([&] { return get("connecting")["Value"] == false; }));
    CHECK(get("connected")["Value"] == true);
    CHECK(get("absolute")["Value"] == true);
    CHECK(get("maxstep")["Value"] == 40'000);
    CHECK(get("maxincrement")["Value"] == 40'000);
    CHECK(get("tempcompavailable")["Value"] == false);
    CHECK(get("temperature")["ErrorNumber"] == kNotImplemented);
    CHECK(get("stepsize")["ErrorNumber"] == kNotImplemented);
    CHECK(put("tempcomp", "TempComp=true")["ErrorNumber"] == kNotImplemented);
    CHECK(get("devicestate")["Value"].size() == 2);

    CHECK(put("move", "Position=21000")["ErrorNumber"] == 0);
    CHECK(get("ismoving")["Value"] == true);
    CHECK(eventually([&] { return get("ismoving")["Value"] == false; }));
    CHECK(get("position")["Value"] == 21'000);
    CHECK(put("halt")["ErrorNumber"] == 0);
    CHECK(server.handle("PUT", "/api/v1/focuser/0/move", "Position=1.5", "").status == 400);
    CHECK(server.handle("GET", "/api/v1/focuser/0/imagearray", "", "").status == 400);
    CHECK(server.handle("GET", "/api/v1/camera/0/name", "", "").status == 400);
    CHECK(server.handle("GET", "/setup/v1/focuser/0/setup", "", "").body.find("Position 21000 of 40000") != std::string::npos);
    CHECK(server.handle("GET", "/setup", "", "").body.find("Celestron Focus Motor</a>: connected") != std::string::npos);
}
}
