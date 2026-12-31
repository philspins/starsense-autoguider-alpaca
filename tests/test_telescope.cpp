#include "alpaca/server.hpp"
#include "alpaca/telescope.hpp"
#include "sim/mount.hpp"

#include <doctest/doctest.h>
#include <nlohmann/json.hpp>

#include <cmath>
#include <functional>
#include <thread>

using namespace alpaca;
using namespace std::chrono_literals;
using celestron::Axis;
using celestron::Equatorial;
using celestron::HandControl;
using celestron::separation;
using celestron::sim::Mount;
using json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using Faults = Mount::Faults;

namespace {

bool eventually(const std::function<bool()>& f, std::chrono::milliseconds limit = 10s) {
    for (const auto end = Clock::now() + limit; Clock::now() < end; std::this_thread::sleep_for(2ms))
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

const auto kNight = std::chrono::sys_days(std::chrono::year(2026) / 1 / 15) + 22h;

// The simulated mount stands at 45 N 0 E and points at azimuth 180, altitude 40, tracking. Time passes 20 times faster.
struct Rig {
    Mount mount;
    std::unique_ptr<Telescope> telescope;

    explicit Rig(std::function<void(Mount::Options&, TelescopeOptions&)> change = {}) : Rig(prepare(change)) {}
    explicit Rig(std::pair<Mount::Options, TelescopeOptions> o) : mount(o.first) {
        o.second.open = [this] { return mount.open(); };
        telescope = std::make_unique<Telescope>(o.second);
    }
    static std::pair<Mount::Options, TelescopeOptions> prepare(const std::function<void(Mount::Options&, TelescopeOptions&)>& change) {
        Mount::Options m;
        m.time = kNight;
        m.timeScale = 20;
        TelescopeOptions t;
        t.replyTimeout = 60ms;
        t.movingPoll = 10ms;
        t.idlePoll = 30ms;
        t.recovery = 3'000ms;
        t.retryPause = 30ms;
        t.stall = 500ms;
        t.stopWait = 2'000ms;
        if (change) change(m, t);
        return {m, t};
    }
    // The place in the sky at this azimuth and altitude now.
    Equatorial towards(double azimuth, double altitude) const {
        return celestron::toEquatorial({azimuth, altitude}, telescope->siderealTime(), 45);
    }
    bool still() { return eventually([&] { return !telescope->slewing(); }); }
    bool sent(char c) const { return mount.received().find(c) != std::string::npos; }
};

constexpr double kFast = Telescope::kSpeeds[6];

} // namespace

TEST_SUITE("telescope-goto") {

TEST_CASE("connecting only reads") {
    Rig rig;
    auto& t = *rig.telescope;
    CHECK(errorOf([&] { t.position(); }) == kNotConnected);
    CHECK(errorOf([&] { t.goTo({5, 5}); }) == kNotConnected);
    CHECK(errorOf([&] { t.stop(); }) == kNotConnected);
    t.connect();
    t.connect(); // twice is not an error
    CHECK(t.connected());
    CHECK(t.tracking());
    CHECK_FALSE(t.slewing());
    CHECK(t.firmware() == "5.31");
    CHECK(t.site().latitude == doctest::Approx(45));
    CHECK(t.direction().altitude == doctest::Approx(40).epsilon(0.01));
    CHECK(separation(t.position(), rig.mount.position()) < 0.05);
    std::this_thread::sleep_for(400ms);
    t.disconnect();
    CHECK_FALSE(t.connected());
    CHECK(rig.mount.tracks()); // it keeps tracking
    CHECK(rig.mount.received().find_first_not_of("KVmJtwhezL") == std::string::npos);
}

TEST_CASE("a mount that is not aligned is refused, with the reason") {
    Rig rig([](auto& m, auto&) { m.aligned = false; });
    CHECK_THROWS_WITH_AS(rig.telescope->connect(), doctest::Contains("Align it"), DeviceError);
    CHECK_FALSE(rig.telescope->connected());
}

TEST_CASE("a GoTo") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    const auto goal = rig.towards(120, 50);
    t.goTo(goal);
    CHECK(t.slewing()); // at once
    CHECK(rig.still());
    CHECK(separation(t.position(), goal) < 0.05);
    CHECK(separation(rig.mount.position(), goal) < 0.05);
    CHECK(rig.mount.tracks());
    CHECK(t.targetRa() == goal.ra);
    CHECK(t.targetDec() == goal.dec);
    t.goTo(goal); // to where it is already
    CHECK(rig.still());
    const auto next = rig.towards(200, 30);
    t.goToAndWait(next);
    CHECK_FALSE(t.slewing());
    CHECK(separation(t.position(), next) < 0.05);
}

TEST_CASE("what a GoTo needs") {
    Rig rig([](auto& m, auto&) { m.timeScale = 2; }); // slower, so that the first GoTo is still running
    auto& t = *rig.telescope;
    t.connect();
    CHECK(errorOf([&] { t.target(); }) == kInvalidOperation);
    CHECK(errorOf([&] { t.goTo({24, 0}); }) == kInvalidValue);
    CHECK(errorOf([&] { t.goTo({1, 90.1}); }) == kInvalidValue);
    CHECK(errorOf([&] { t.goTo({std::nan(""), 0}); }) == kInvalidValue);
    const auto goal = rig.towards(100, 45);
    t.setTracking(false);
    CHECK(errorOf([&] { t.goTo(goal); }) == kInvalidOperation);
    CHECK(errorOf([&] { t.sync(goal); }) == kInvalidOperation);
    t.setTracking(true);
    t.goTo(goal);
    CHECK(errorOf([&] { t.goTo(rig.towards(150, 45)); }) == kInvalidOperation);
    CHECK(errorOf([&] { t.move(Axis::Azimuth, kFast); }) == kInvalidOperation);
    CHECK(errorOf([&] { t.sync(goal); }) == kInvalidOperation);
    t.stop();
}

TEST_CASE("stopping a GoTo") {
    Rig rig([](auto& m, auto&) { m.timeScale = 4; });
    auto& t = *rig.telescope;
    t.connect();
    const auto goal = rig.towards(40, 45);
    t.goTo(goal);
    CHECK(eventually([&] { return rig.mount.direction().azimuth < 170; }));
    t.stop();
    CHECK_FALSE(rig.mount.turning());
    CHECK(rig.still());
    CHECK(rig.mount.tracks()); // tracking is as it was before
    CHECK(rig.mount.direction().azimuth > 60);
    t.goTo(goal);
    std::jthread other([&] { std::this_thread::sleep_for(150ms); t.stop(); });
    CHECK(errorOf([&] { t.goToAndWait(rig.towards(40, 45)); }) != 0); // busy
    CHECK(rig.still());
}

TEST_CASE("a blocking GoTo that is stopped does not count as done") {
    Rig rig([](auto& m, auto&) { m.timeScale = 2; });
    auto& t = *rig.telescope;
    t.connect();
    std::jthread other([&] { eventually([&] { return t.slewing(); }); std::this_thread::sleep_for(100ms); t.stop(); });
    CHECK(errorOf([&] { t.goToAndWait(rig.towards(40, 45)); }) == kInvalidOperation);
}

TEST_CASE("a GoTo started on the hand control is noticed") {
    Rig rig([](auto& m, auto&) { m.timeScale = 4; });
    auto& t = *rig.telescope;
    t.connect();
    HandControl user(rig.mount.open(), 100ms);
    user.goTo(rig.towards(120, 45));
    CHECK(eventually([&] { return t.slewing(); }));
    CHECK(errorOf([&] { t.goTo(rig.towards(150, 45)); }) == kInvalidOperation);
    t.disconnect(); // not ours to stop
    CHECK(rig.mount.turning());
}

TEST_CASE("sync corrects the position") {
    Rig rig([](auto& m, auto&) { m.pointingError = {0.1, 1}; });
    auto& t = *rig.telescope;
    t.connect();
    const auto truth = rig.mount.position();
    CHECK(separation(t.position(), truth) > 1);
    t.sync(truth);
    CHECK(separation(t.position(), truth) < 0.02); // at once
    CHECK(separation(t.target(), truth) < 0.001);
    const auto goal = rig.towards(150, 50);
    t.goToAndWait(goal);
    CHECK(separation(rig.mount.position(), goal) < 0.05);
}
}

TEST_SUITE("telescope-moves") {

TEST_CASE("the arrow buttons, at every speed and in every direction") {
    for (const Axis axis : {Axis::Azimuth, Axis::Altitude})
        for (const double sign : {1.0, -1.0})
            for (const double speed : Telescope::kSpeeds) {
                Rig rig([](auto& m, auto&) { m.timeScale = 5; });
                auto& t = *rig.telescope;
                CAPTURE(sign * speed);
                t.connect();
                t.setTracking(false);
                const auto before = rig.mount.direction();
                const auto began = Clock::now();
                t.move(axis, sign * speed);
                CHECK(t.slewing());
                std::this_thread::sleep_for(100ms);
                t.move(axis, 0);
                const double way = speed * 5 * std::chrono::duration<double>(Clock::now() - began).count();
                CHECK(rig.still());
                CHECK_FALSE(rig.mount.turning());
                const auto after = rig.mount.direction();
                const double moved = sign * (axis == Axis::Azimuth ? after.azimuth - before.azimuth : after.altitude - before.altitude);
                const double other = axis == Axis::Azimuth ? after.altitude - before.altitude : after.azimuth - before.azimuth;
                CHECK(moved > speed * 5 * 0.09);
                CHECK(moved <= way + 0.0001);
                CHECK(std::abs(other) < 0.0001);
                CHECK_FALSE(t.tracking());
            }
}

TEST_CASE("tracking pauses during a move and comes back when both axes stand still") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.move(Axis::Azimuth, -kFast);
    t.move(Axis::Altitude, 0.5 * Telescope::kSky);
    CHECK(t.tracking());
    t.move(Axis::Azimuth, 0);
    std::this_thread::sleep_for(100ms);
    CHECK(t.slewing()); // the other axis
    CHECK_FALSE(rig.mount.tracks());
    t.move(Axis::Altitude, 0);
    CHECK(rig.still());
    CHECK(rig.mount.tracks());
    CHECK(t.tracking());
}

TEST_CASE("tracking changed during a move applies afterwards") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.move(Axis::Azimuth, kFast);
    t.setTracking(false);
    CHECK_FALSE(t.tracking());
    t.stop();
    CHECK(rig.still());
    CHECK_FALSE(rig.mount.tracks());
    CHECK_FALSE(t.tracking());
}

TEST_CASE("tracking changed on the hand control is noticed") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    HandControl user(rig.mount.open(), 100ms);
    user.setTracking(celestron::Tracking::Off);
    CHECK(eventually([&] { return !t.tracking(); }));
    t.setTracking(true);
    CHECK(rig.mount.tracks());
}

TEST_CASE("an arrow pressed again right after a stop, and reversed without one") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.move(Axis::Azimuth, kFast);
    t.move(Axis::Azimuth, 0);
    t.move(Axis::Azimuth, -kFast);
    CHECK(rig.mount.turning());
    t.move(Axis::Azimuth, kFast);
    const double from = rig.mount.azimuthTurned();
    CHECK(eventually([&] { return rig.mount.azimuthTurned() > from + 1; }));
    t.stop();
    CHECK_FALSE(rig.mount.turning());
    CHECK(rig.still());
}

TEST_CASE("only the offered speeds") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    for (const double r : {0.5, 3.0, 5.0, -2.0, 1e9, std::nan("")}) CHECK(errorOf([&] { t.move(Axis::Azimuth, r); }) == kInvalidValue);
    CHECK_FALSE(rig.sent('P'));
    CHECK_FALSE(t.slewing());
}

TEST_CASE("disconnecting stops our movement") {
    for (const bool goTo : {false, true}) {
        Rig rig([](auto& m, auto&) { m.timeScale = 2; });
        auto& t = *rig.telescope;
        t.connect();
        goTo ? t.goTo(rig.towards(40, 40)) : t.move(Axis::Azimuth, kFast);
        CHECK(rig.mount.turning());
        t.disconnect();
        CHECK_FALSE(rig.mount.turning());
        CHECK(rig.mount.tracks());
    }
}
}

TEST_SUITE("telescope-limits") {

TEST_CASE("GoTos outside the limits are not sent") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    CHECK_THROWS_WITH_AS(t.goTo(rig.towards(180, 62)), doctest::Contains("highest"), DeviceError);
    CHECK_THROWS_WITH_AS(t.goTo(rig.towards(180, 3)), doctest::Contains("lowest"), DeviceError);
    CHECK_FALSE(rig.sent('r'));
    t.setLimits({0, 70});
    t.goTo(rig.towards(180, 62));
    CHECK(rig.still());
    for (const Limits l : {Limits{50, 40}, Limits{0, 91}, Limits{-20, 60}, Limits{50, 55}, Limits{std::nan(""), 60}})
        CHECK(errorOf([&] { t.setLimits(l); }) == kInvalidValue);
    CHECK(t.limits().highest == 70);
}

TEST_CASE("moves stop at the limits, and only the way back is open") {
    for (const double sign : {1.0, -1.0}) {
        Rig rig([](auto&, auto& t) { t.limits = {30, 50}; });
        auto& t = *rig.telescope;
        t.connect();
        t.setTracking(false);
        t.move(Axis::Altitude, sign * kFast);
        CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }));
        CHECK_FALSE(rig.mount.turning());
        CHECK(std::abs(rig.mount.direction().altitude - 40) > 8);
        CHECK(std::abs(rig.mount.direction().altitude - 40) < 12);
        CHECK(t.notice().find("allowed altitude") != std::string::npos);
        CHECK(errorOf([&] { t.move(Axis::Altitude, sign * kFast); }) == kInvalidOperation);
        t.move(Axis::Altitude, -sign * kFast);
        CHECK(eventually([&] { return std::abs(rig.mount.direction().altitude - 40) < 5; }));
        t.move(Axis::Altitude, 0);
        CHECK(rig.still());
    }
}

TEST_CASE("tracking ends at the highest altitude") {
    Rig rig([](auto& m, auto&) { m.direction = {100, 59.7}; m.timeScale = 200; });
    auto& t = *rig.telescope;
    t.connect();
    CHECK(t.tracking());
    CHECK(eventually([&] { return !t.tracking(); }));
    CHECK(rig.still()); // not an error of a GoTo
    CHECK_FALSE(rig.mount.tracks());
    CHECK(rig.mount.direction().altitude < 63);
    CHECK(t.notice().find("tracking was switched off") != std::string::npos);
    CHECK(errorOf([&] { t.setTracking(true); }) == kInvalidOperation);
}

TEST_CASE("above the highest altitude, tracking downwards is fine") {
    Rig rig([](auto& m, auto&) { m.direction = {250, 65}; });
    auto& t = *rig.telescope;
    t.connect();
    std::this_thread::sleep_for(200ms);
    CHECK(t.tracking());
    CHECK(rig.mount.tracks());
}

TEST_CASE("the cables are not wound up without end") {
    Rig rig([](auto&, auto& t) { t.cable = 30; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(false);
    t.move(Axis::Azimuth, kFast);
    CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }));
    CHECK_FALSE(rig.mount.turning());
    CHECK(t.turned() > 30);
    CHECK(t.turned() < 40);
    CHECK(t.turned() == doctest::Approx(rig.mount.azimuthTurned()).epsilon(0.01));
    CHECK(errorOf([&] { t.move(Axis::Azimuth, kFast); }) == kInvalidOperation);
    t.setTracking(true);
    CHECK(errorOf([&] { t.goTo(rig.towards(180, 40)); }) == kInvalidOperation);
    t.move(Axis::Azimuth, -kFast);
    CHECK(eventually([&] { return t.turned() < 20; }));
    t.stop();
    CHECK(rig.still());
    t.goTo(rig.towards(180, 40));
    CHECK(rig.still());
}

TEST_CASE("full turns are counted across north") {
    Rig rig([](auto& m, auto&) { m.timeScale = 60; m.direction = {350, 40}; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(false);
    t.move(Axis::Azimuth, kFast);
    CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }, 20s));
    CHECK(rig.mount.azimuthTurned() > 360);
    CHECK(rig.mount.azimuthTurned() < 385);
}
}

TEST_SUITE("telescope-faults") {

TEST_CASE("lost and damaged answers do not matter while reading") {
    Rig rig;
    auto& t = *rig.telescope;
    rig.mount.set({.silent = 1});
    t.connect();
    const auto goal = rig.towards(140, 45);
    t.goTo(goal);
    for (int i = 0; i < 6; ++i) {
        rig.mount.set({.unanswered = i % 2, .damaged = 1 - i % 2});
        std::this_thread::sleep_for(30ms);
    }
    CHECK(rig.still());
    CHECK(separation(rig.mount.position(), goal) < 0.05);
}

TEST_CASE("a GoTo or move that is carried out but never confirmed is stopped") {
    for (const bool goTo : {true, false}) {
        CAPTURE(goTo);
        Rig rig([](auto& m, auto&) { m.timeScale = 1; });
        auto& t = *rig.telescope;
        t.connect();
        t.setTracking(goTo); // so that the first command is the move itself
        const auto goal = rig.towards(100, 40);
        rig.mount.set({.unanswered = 1'000});
        CHECK(errorOf([&] { goTo ? t.goTo(goal) : t.move(Axis::Azimuth, kFast); }) == kDriverError);
        CHECK(t.slewing());
        rig.mount.set({});
        CHECK(eventually([&] { return !rig.mount.turning(); }, 2s));
        CHECK(rig.still());
        CHECK(rig.mount.tracks() == goTo);
    }
}

TEST_CASE("a GoTo that the hand control refuses is reported") {
    Rig rig([](auto& m, auto&) { m.highest = 50; });
    auto& t = *rig.telescope;
    t.connect();
    t.goTo(rig.towards(180, 55));
    CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }));
    CHECK(errorOf([&] { t.goToAndWait(rig.towards(180, 55)); }) == kDriverError);
    const auto goal = rig.towards(170, 45);
    t.goTo(goal); // and the next one works
    CHECK(rig.still());
    CHECK(separation(t.position(), goal) < 0.05);
}

TEST_CASE("a mount that is stuck is reported and stopped") {
    Rig rig([](auto& m, auto&) { m.timeScale = 4; });
    auto& t = *rig.telescope;
    t.connect();
    t.goTo(rig.towards(100, 40));
    rig.mount.set({.stuck = true});
    CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }));
    rig.mount.set({});
    CHECK_FALSE(rig.mount.turning());
}

TEST_CASE("a stop asked for while the mount is silent is carried out when it is back") {
    Rig rig([](auto& m, auto&) { m.timeScale = 1; });
    auto& t = *rig.telescope;
    t.connect();
    t.move(Axis::Azimuth, kFast);
    rig.mount.set({.silent = 1'000'000}); // it keeps turning
    CHECK(errorOf([&] { t.stop(); }) == kDriverError);
    CHECK(t.slewing()); // never "stopped" without proof
    CHECK(rig.mount.turning());
    rig.mount.set({});
    CHECK(rig.still());
    CHECK_FALSE(rig.mount.turning());
    CHECK(rig.mount.tracks());
}

TEST_CASE("motors that do not answer a stop keep being asked") {
    Rig rig([](auto& m, auto&) { m.timeScale = 1; });
    auto& t = *rig.telescope;
    t.connect();
    t.move(Axis::Azimuth, kFast);
    rig.mount.set({.motorsGone = true});
    CHECK(errorOf([&] { t.move(Axis::Azimuth, 0); }) == kDriverError);
    CHECK(t.slewing());
    rig.mount.set({});
    CHECK(rig.still());
    CHECK_FALSE(rig.mount.turning());
}

TEST_CASE("a cable that comes loose for a moment") {
    SUBCASE("a GoTo carries on") {
        Rig rig([](auto& m, auto&) { m.timeScale = 10; });
        auto& t = *rig.telescope;
        t.connect();
        const auto goal = rig.towards(120, 45);
        t.goTo(goal);
        rig.mount.set({.unplugged = true});
        std::this_thread::sleep_for(300ms);
        CHECK(t.connected());
        rig.mount.set({});
        CHECK(rig.still());
        CHECK(separation(t.position(), goal) < 0.05);
    }
    SUBCASE("a move is stopped") {
        Rig rig([](auto& m, auto&) { m.timeScale = 2; });
        auto& t = *rig.telescope;
        t.connect();
        t.move(Axis::Azimuth, kFast);
        rig.mount.set({.unplugged = true});
        std::this_thread::sleep_for(200ms);
        rig.mount.set({});
        CHECK(eventually([&] { return !rig.mount.turning(); }, 3s));
        CHECK(rig.still());
        CHECK(t.turned() == doctest::Approx(rig.mount.azimuthTurned()).epsilon(0.02));
    }
}

TEST_CASE("a mount that stays away is reported, and can be connected again") {
    Rig rig([](auto&, auto& t) { t.recovery = 200ms; });
    auto& t = *rig.telescope;
    t.connect();
    rig.mount.set({.unplugged = true});
    CHECK(eventually([&] { return !t.connected(); }));
    CHECK_THROWS_WITH_AS(t.position(), doctest::Contains("unplugged"), DeviceError);
    CHECK(errorOf([&] { t.connect(); }) == kDriverError);
    rig.mount.set({});
    t.connect();
    CHECK(t.tracking());
}

TEST_CASE("a mount that was switched off and on is no longer trusted") {
    Rig rig([](auto&, auto& t) { t.recovery = 200ms; });
    auto& t = *rig.telescope;
    t.connect();
    rig.mount.forgetAlignment();
    CHECK(eventually([&] { return !t.connected(); }));
    CHECK_THROWS_WITH_AS(t.position(), doctest::Contains("aligned"), DeviceError);
    CHECK_THROWS_WITH_AS(t.connect(), doctest::Contains("Align it"), DeviceError);
}

TEST_CASE("many clients at once, and stops at any moment") {
    Rig rig([](auto& m, auto&) { m.timeScale = 10; });
    auto& t = *rig.telescope;
    t.connect();
    std::atomic<bool> done{false};
    std::jthread reader([&] {
        while (!done) {
            errorOf([&] { t.position(); t.direction(); t.siderealTime(); t.slewing(); t.tracking(); });
            std::this_thread::sleep_for(1ms);
        }
    });
    for (int i = 0; i < 25; ++i) {
        CAPTURE(i);
        errorOf([&] { i % 2 ? t.goTo(rig.towards(150 + i, 45)) : t.move(Axis::Azimuth, i % 4 ? kFast : -kFast); });
        std::this_thread::sleep_for(std::chrono::milliseconds(i * 7 % 40));
        t.stop();
        CHECK_FALSE(rig.mount.turning());
        CHECK(rig.still());
        CHECK_FALSE(rig.mount.turning());
        CHECK(rig.mount.tracks());
    }
    done = true;
}
}

TEST_SUITE("telescope-api") {

TEST_CASE("the mount over Alpaca") {
    Rig rig;
    Limits saved;
    Server server({telescopeApi(*rig.telescope, "mount-id", [&](double low, double high) { saved = {low, high}; })}, {});
    const auto get = [&](const std::string& n) {
        const auto q = n.find('?');
        return json::parse(server.handle("GET", "/api/v1/telescope/0/" + n.substr(0, q) + (q == std::string::npos ? "" : n.substr(q)), "", "").body);
    };
    const auto put = [&](const std::string& n, const std::string& body = "") { return json::parse(server.handle("PUT", "/api/v1/telescope/0/" + n, body, "").body); };
    const auto status = [&](const char* method, const std::string& n, const std::string& body = "") { return server.handle(method, "/api/v1/telescope/0/" + n, body, "").status; };
    const auto place = [&](double az, double alt) {
        const auto e = rig.towards(az, alt);
        return "RightAscension=" + std::to_string(e.ra) + "&Declination=" + std::to_string(e.dec);
    };

    const auto listed = json::parse(server.handle("GET", "/management/v1/configureddevices", "", "").body)["Value"];
    CHECK(listed[0]["DeviceType"] == "Telescope");
    CHECK(get("interfaceversion")["Value"] == 4);
    for (const char* n : {"rightascension", "slewing", "tracking", "canslew", "atpark", "devicestate", "utcdate", "sideofpier", "axisrates?Axis=0"}) {
        CAPTURE(n);
        CHECK(get(n)["ErrorNumber"] == kNotConnected);
    }

    CHECK(put("connect")["ErrorNumber"] == 0);
    CHECK(eventually([&] { return get("connecting")["Value"] == false; }));
    CHECK(get("connected")["Value"] == true);
    CHECK(get("equatorialsystem")["Value"] == 1);
    CHECK(get("canslewasync")["Value"] == true);
    CHECK(get("canpulseguide")["Value"] == false);
    CHECK(get("sitelatitude")["Value"].get<double>() == doctest::Approx(45));
    CHECK(get("utcdate")["Value"].get<std::string>().starts_with("2026-01-15T22:0"));
    CHECK(get("devicestate")["Value"].size() == 10);
    CHECK(get("canmoveaxis?Axis=0")["Value"] == true);
    CHECK(get("canmoveaxis?axis=2")["Value"] == false);
    CHECK(get("canmoveaxis?Axis=3")["ErrorNumber"] == kInvalidValue);
    CHECK(status("GET", "canmoveaxis") == 400);
    CHECK(get("axisrates?Axis=1")["Value"].size() == 7);
    CHECK(get("axisrates?Axis=2")["Value"].empty());
    CHECK(get("targetdeclination")["ErrorNumber"] == kInvalidOperation);
    CHECK(get("siteelevation")["Value"] == 0);
    CHECK(put("siteelevation", "SiteElevation=250")["ErrorNumber"] == 0);
    CHECK(put("siteelevation", "SiteElevation=10001")["ErrorNumber"] == kInvalidValue);
    CHECK(get("siteelevation")["Value"] == 250);
    CHECK(get("ispulseguiding")["ErrorNumber"] == kNotImplemented);
    for (const char* n : {"park", "unpark", "findhome", "setpark"}) CHECK(put(n)["ErrorNumber"] == kNotImplemented);
    CHECK(put("sitelatitude", "SiteLatitude=10")["ErrorNumber"] == kNotImplemented);
    CHECK(status("PUT", "sitelatitude", "SiteLatitude=north") == 400);
    CHECK(put("trackingrate", "TrackingRate=0")["ErrorNumber"] == 0);
    CHECK(put("trackingrate", "TrackingRate=1")["ErrorNumber"] == kInvalidValue);

    CHECK(put("slewtocoordinatesasync", place(150, 45))["ErrorNumber"] == 0);
    CHECK(get("slewing")["Value"] == true);
    CHECK(eventually([&] { return get("slewing")["Value"] == false; }));
    CHECK(get("azimuth")["Value"].get<double>() == doctest::Approx(150).epsilon(0.01));
    CHECK(put("synctocoordinates", place(151, 45))["ErrorNumber"] == 0);
    CHECK(put("targetrightascension", "TargetRightAscension=25")["ErrorNumber"] == kInvalidValue);
    CHECK(put("slewtotarget")["ErrorNumber"] == 0);
    CHECK(put("moveaxis", "Axis=0&Rate=1")["ErrorNumber"] == 0);
    CHECK(get("slewing")["Value"] == true);
    CHECK(put("moveaxis", "Axis=0&Rate=0")["ErrorNumber"] == 0);
    CHECK(eventually([&] { return get("slewing")["Value"] == false; }));
    CHECK(put("moveaxis", "Axis=0&Rate=2")["ErrorNumber"] == kInvalidValue);
    CHECK(put("moveaxis", "Axis=2&Rate=1")["ErrorNumber"] == kNotImplemented);
    CHECK(put("abortslew")["ErrorNumber"] == 0);

    const std::string page = "/setup/v1/telescope/0/setup";
    CHECK(server.handle("GET", page, "", "").body.find("Hand control 5.31") != std::string::npos);
    CHECK(server.handle("POST", page, "highest=70&lowest=10", "").body.find("Saved") != std::string::npos);
    CHECK(saved.highest == 70);
    CHECK(rig.telescope->limits().lowest == 10);
    CHECK(server.handle("POST", page, "highest=10&lowest=70", "").body.find("Nothing was changed") != std::string::npos);
    CHECK(saved.highest == 70);
}
}
