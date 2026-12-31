#include "alpaca/focuser.hpp"
#include "alpaca/server.hpp"
#include "alpaca/telescope.hpp"
#include "celestron/hand_control.hpp"
#include "sim/focus_motor.hpp"
#include "sim/mount.hpp"

#include <doctest/doctest.h>
#include <nlohmann/json.hpp>

#include <atomic>
#include <cmath>
#include <functional>
#include <thread>

using namespace alpaca;
using namespace std::chrono_literals;
using celestron::AuxPort;
using celestron::Axis;
using celestron::Command;
using celestron::Equatorial;
using celestron::separation;
using celestron::sim::Mount;
using json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using Faults = Mount::Faults;

namespace {

bool eventually(const std::function<bool()>& f, std::chrono::milliseconds limit = 15s) {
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

// The simulated mount stands at 45 N 0 E, turned by 12 degrees and leaning by 1. Time passes 20 times faster.
struct Rig {
    using Change = std::function<void(Mount::Options&, TelescopeOptions&)>;
    Mount mount;
    AuxPort cable{[this] { return mount.open(); }};
    std::unique_ptr<Telescope> telescope;
    std::atomic<int> pictures{0};
    std::function<std::optional<Equatorial>(int)> picture = [this](int) { return std::optional(mount.position()); };

    explicit Rig(const Change& change = {}) : Rig(prepare(change)) {}
    explicit Rig(std::pair<Mount::Options, TelescopeOptions> o) : mount(o.first) {
        o.second.open = [this] { return cable.link(60ms, 3); };
        o.second.now = [this] { return mount.time(); };
        o.second.solve = [this] { return picture(++pictures); };
        telescope = std::make_unique<Telescope>(o.second);
    }
    static std::pair<Mount::Options, TelescopeOptions> prepare(const Change& change) {
        Mount::Options m;
        m.timeScale = 20;
        TelescopeOptions t;
        t.site = m.site;
        t.movingPoll = 10ms;
        t.idlePoll = 30ms;
        t.recovery = 3'000ms;
        t.retryPause = 30ms;
        t.stall = 1'000ms;
        t.stopWait = 2'000ms;
        t.settle = 30ms;
        if (change) change(m, t);
        return {m, t};
    }
    // The place in the sky at this azimuth and altitude now.
    Equatorial towards(double azimuth, double altitude) const { return celestron::toEquatorial({azimuth, altitude}, telescope->siderealTime(), 45); }
    bool still() { return eventually([&] { return !telescope->slewing(); }); }
    // Connects, and solves pictures at four places, as the alignment would.
    void align() {
        telescope->connect();
        telescope->align();
        REQUIRE(still());
        REQUIRE(telescope->alignment().starts_with("aligned from 4"));
    }
    // How far the telescope really is from a place, for a moment and then for a while.
    double off(Equatorial e) const { return separation(mount.position(), e); }
    double worstOff(Equatorial e, std::chrono::milliseconds time) const {
        double worst = 0;
        for (const auto end = Clock::now() + time; Clock::now() < end; std::this_thread::sleep_for(3ms)) worst = std::max(worst, off(e));
        return worst;
    }
};

constexpr double kFast = Telescope::kSpeeds[6];
constexpr double kExact = 0.03;

} // namespace

TEST_SUITE("telescope-align") {

TEST_CASE("connecting moves nothing and assumes a level tube pointing north") {
    Rig rig;
    auto& t = *rig.telescope;
    CHECK(errorOf([&] { t.position(); }) == kNotConnected);
    CHECK(errorOf([&] { t.goTo({5, 5}); }) == kNotConnected);
    CHECK(errorOf([&] { t.stop(); }) == kNotConnected);
    CHECK(errorOf([&] { t.align(); }) == kNotConnected);
    t.connect();
    t.connect(); // twice is not an error
    CHECK_FALSE(t.tracking());
    CHECK_FALSE(t.slewing());
    CHECK(t.firmware() == "5.14");
    CHECK(t.alignment() == "not aligned yet");
    CHECK(std::abs(celestron::wrapSigned(t.direction().azimuth, 360)) < 0.001);
    CHECK(std::abs(t.direction().altitude) < 0.001);
    std::this_thread::sleep_for(150ms);
    t.disconnect();
    CHECK(rig.mount.azimuthTurned() == 0);
    CHECK(rig.mount.count(Command::GotoFast) == 0);
}

TEST_CASE("without a location it does not connect, and says what to do") {
    Rig rig([](auto&, auto& t) { t.site.reset(); });
    CHECK_THROWS_WITH_AS(rig.telescope->connect(), doctest::Contains("enter your location"), DeviceError);
    CHECK(errorOf([&] { rig.telescope->setSite({91, 0}); }) == kInvalidValue);
    rig.telescope->setSite({45, 0});
    rig.telescope->connect();
}

TEST_CASE("the whole evening: one button, then GoTos and tracking are exact everywhere") {
    Rig rig([](auto& m, auto&) { m.slip = 0.02; });
    auto& t = *rig.telescope;
    rig.align();
    CHECK(rig.pictures == 4);
    CHECK(std::abs(rig.mount.azimuthTurned()) < 290);
    for (const auto& [az, alt] : {std::pair{40.0, 50.0}, {130.0, 15.0}, {220.0, 55.0}, {310.0, 30.0}}) {
        CAPTURE(az);
        const auto goal = rig.towards(az, alt);
        t.goTo(goal);
        CHECK(t.slewing()); // at once
        CHECK(rig.still());
        CHECK(rig.off(goal) < kExact);
        CHECK(separation(t.position(), goal) < 0.01);
        CHECK(rig.worstOff(goal, 300ms) < kExact); // 6 s for the mount
    }
}
}

TEST_SUITE("telescope-restart") {

TEST_CASE("the alignment outlives a disconnection, but not a mount that was switched off") {
    Rig rig;
    auto& t = *rig.telescope;
    rig.align();
    t.disconnect();
    CHECK(rig.mount.speed() == 0);
    t.connect();
    CHECK(t.alignment().starts_with("aligned from 4"));
    t.setTracking(true);
    const auto goal = rig.towards(100, 45);
    t.goToAndWait(goal);
    CHECK(rig.off(goal) < kExact);
    SUBCASE("while disconnected") {
        t.disconnect();
        rig.mount.switchOffAndOn();
        t.connect();
        CHECK(t.alignment() == "not aligned yet");
    }
    SUBCASE("while connected") {
        rig.mount.switchOffAndOn();
        CHECK(eventually([&] { return !t.connected(); }));
        CHECK_THROWS_WITH_AS(t.position(), doctest::Contains("switched off and on"), DeviceError);
        t.connect();
        CHECK(t.alignment() == "not aligned yet");
    }
}

TEST_CASE("when the program is started again, the mount still knows where it is and how far it has turned") {
    double saved = 0;
    int saves = 0;
    const auto change = [&](Mount::Options& m, TelescopeOptions& t) {
        m.altitudeZero = m.azimuthZero = m.tiltNorth = m.tiltEast = m.sideways = 0;
        t.onTurned = [&](double d) { saved = d; ++saves; };
    };
    Rig rig(change);
    const auto again = [&](double turned) {
        auto o = Rig::prepare(change).second;
        o.turned = turned;
        o.open = [&] { return rig.cable.link(60ms, 3); };
        o.now = [&] { return rig.mount.time(); };
        rig.telescope.reset();
        rig.telescope = std::make_unique<Telescope>(o);
        rig.telescope->connect();
    };
    rig.telescope->connect();
    rig.telescope->move(Axis::Azimuth, kFast);
    CHECK(eventually([&] { return rig.telescope->turned() > 215; }));
    rig.telescope->stop();
    CHECK(rig.still());
    rig.telescope->setTracking(true);
    rig.telescope->goToAndWait(rig.towards(220, 40));
    rig.telescope.reset();
    CHECK(saved == doctest::Approx(rig.mount.azimuthTurned()).epsilon(0.001));
    CHECK(saves < 15);
    SUBCASE("in the middle of the evening") {
        again(saved);
        const auto d = rig.telescope->direction(), real = rig.mount.direction();
        CHECK(d.azimuth == doctest::Approx(real.azimuth).epsilon(0.001));
        CHECK(d.altitude == doctest::Approx(real.altitude).epsilon(0.001));
        CHECK(rig.telescope->turned() == doctest::Approx(rig.mount.azimuthTurned()).epsilon(0.001)); // not -140
        rig.telescope->setTracking(true);
        rig.telescope->goToAndWait(rig.towards(300, 40));
        CHECK(rig.mount.azimuthTurned() < 0); // back round, not on to 300
    }
    SUBCASE("on another evening") {
        const double cables = rig.mount.azimuthTurned();
        rig.mount.switchOffAndOn();
        again(saved);
        CHECK(rig.telescope->turned() == 0);
        CHECK(std::abs(rig.telescope->direction().altitude) < 0.01);
        CHECK(rig.mount.azimuthTurned() == cables); // nothing moved
    }
}
}

TEST_SUITE("telescope-pictures") {

TEST_CASE("pictures that cannot be solved, or are solved wrongly, are passed over") {
    Rig rig;
    auto& t = *rig.telescope;
    SUBCASE("some") {
        rig.picture = [&](int n) { return n == 1 || n == 4 ? std::nullopt : n == 3 ? std::optional(Equatorial{3, 88}) : std::optional(rig.mount.position()); };
        t.connect();
        t.align();
        CHECK(rig.still());
        CHECK(t.alignment().starts_with("aligned from 4"));
        CHECK(rig.pictures == 7);
        const auto goal = rig.towards(100, 45);
        t.goToAndWait(goal);
        CHECK(rig.off(goal) < kExact);
    }
    SUBCASE("all") {
        rig.picture = [](int) { return std::nullopt; };
        t.connect();
        t.align();
        CHECK(rig.still());
        CHECK(t.alignment().starts_with("Only 0 of 8"));
    }
    SUBCASE("the camera fails") {
        rig.picture = [](int) -> std::optional<Equatorial> { throw std::runtime_error("no camera"); };
        t.connect();
        t.align();
        CHECK(rig.still());
        CHECK(t.alignment().find("no camera") != std::string::npos);
    }
}

TEST_CASE("an alignment can be stopped at any moment, and nothing else interferes with it") {
    for (int i = 0; i < 12; ++i) {
        CAPTURE(i);
        Rig rig;
        auto& t = *rig.telescope;
        rig.picture = [&](int) { std::this_thread::sleep_for(20ms); return std::optional(rig.mount.position()); };
        t.connect();
        t.align();
        CHECK(t.slewing());
        CHECK(errorOf([&] { t.goTo(rig.towards(100, 45)); }) == kInvalidOperation);
        CHECK(errorOf([&] { t.move(Axis::Azimuth, kFast); }) == kInvalidOperation);
        CHECK(errorOf([&] { t.setTracking(false); }) == kInvalidOperation);
        CHECK(errorOf([&] { t.align(); }) == kInvalidOperation);
        std::this_thread::sleep_for(std::chrono::milliseconds(i * 23));
        i % 3 == 2 ? t.disconnect() : t.stop();
        CHECK(rig.mount.speed() < 0.02);
        if (i % 3 == 2) continue;
        CHECK(rig.still());
        const auto n = rig.pictures.load();
        std::this_thread::sleep_for(60ms);
        CHECK(rig.pictures == n);
        CHECK(rig.mount.speed() < 0.02);
    }
}

}

TEST_SUITE("telescope-sync") {

TEST_CASE("without the button: GoTo, solve and sync, as when a program centres a target") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    double first = 0;
    for (const auto& [az, alt] : {std::pair{100.0, 45.0}, {190.0, 30.0}, {280.0, 50.0}}) {
        const auto goal = rig.towards(az, alt);
        t.goToAndWait(goal);
        first = rig.off(goal);
        int pictures = 0;
        for (; rig.off(goal) > kExact && pictures < 5; ++pictures) {
            t.sync(rig.mount.position());
            CHECK(separation(t.position(), rig.mount.position()) < 0.01); // at once
            t.goToAndWait(goal);
        }
        CAPTURE(first);
        CHECK(pictures <= 2); // the first place is some 10 degrees off, which leaves 0.2 after one picture
        t.sync(rig.mount.position());
    }
    CHECK(first < 1); // two places tell the lean already
    CHECK(t.alignment().starts_with("aligned from 4")); // the first picture was a place of its own
}

TEST_CASE("a sync does not move the telescope") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    t.goToAndWait(rig.towards(150, 40));
    const auto there = rig.mount.position();
    t.sync(there);
    CHECK(rig.worstOff(there, 300ms) < 0.05);
    CHECK(errorOf([&] { t.sync(rig.towards(10, -20)); }) == kInvalidOperation); // below the horizon
}

TEST_CASE("after somebody knocks the tripod, one sync puts it right where it points") {
    Rig rig;
    auto& t = *rig.telescope;
    rig.align();
    t.goToAndWait(rig.towards(100, 45));
    rig.mount.knock(4);
    t.sync(rig.mount.position());
    const auto goal = rig.towards(104, 47);
    t.goToAndWait(goal);
    CHECK(rig.off(goal) < 0.2);
    t.startOver();
    CHECK(t.alignment() == "not aligned yet");
}
}

TEST_SUITE("telescope-goto") {

TEST_CASE("what a GoTo needs") {
    Rig rig([](auto& m, auto&) { m.timeScale = 3; });
    auto& t = *rig.telescope;
    t.connect();
    const auto goal = rig.towards(100, 45);
    CHECK(errorOf([&] { t.target(); }) == kInvalidOperation);
    CHECK(errorOf([&] { t.goTo(goal); }) == kInvalidOperation); // not tracking
    CHECK(errorOf([&] { t.sync(goal); }) == kInvalidOperation);
    t.setTracking(true);
    CHECK(errorOf([&] { t.goTo({24, 0}); }) == kInvalidValue);
    CHECK(errorOf([&] { t.goTo({1, 90.1}); }) == kInvalidValue);
    CHECK(errorOf([&] { t.goTo({std::nan(""), 0}); }) == kInvalidValue);
    t.goTo(goal);
    CHECK(t.targetRa() == goal.ra);
    CHECK(errorOf([&] { t.goTo(rig.towards(150, 45)); }) == kInvalidOperation);
    CHECK(errorOf([&] { t.move(Axis::Azimuth, kFast); }) == kInvalidOperation);
    CHECK(errorOf([&] { t.sync(goal); }) == kInvalidOperation);
    CHECK(errorOf([&] { t.setSite({10, 10}); }) == kInvalidOperation);
}

TEST_CASE("stopping a GoTo") {
    Rig rig([](auto& m, auto&) { m.timeScale = 4; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    t.goTo(rig.towards(140, 45));
    CHECK(eventually([&] { return rig.mount.azimuthTurned() > 10; }));
    t.stop();
    CHECK(rig.mount.speed() < 0.02);
    CHECK(rig.still());
    CHECK(rig.mount.azimuthTurned() < 60);
    CHECK(t.tracking()); // it follows the sky from where it stopped
    const auto here = rig.mount.position();
    CHECK(rig.worstOff(here, 200ms) < 0.05);
    std::jthread other([&] { eventually([&] { return rig.mount.speed() > 1; }); t.stop(); });
    CHECK(errorOf([&] { t.goToAndWait(rig.towards(140, 45)); }) == kInvalidOperation); // stopped is not done
}

TEST_CASE("it never winds up the cables, and unwinds them on the way") {
    Rig rig([](auto& m, auto&) { m.azimuthZero = 0; m.timeScale = 60; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    double most = 0;
    for (const double az : {100.0, 200.0, 262.0, 300.0, 350.0, 200.0, 100.0, 10.0, 280.0, 180.0, 92.0, 5.0}) {
        CAPTURE(az);
        const auto goal = rig.towards(az, 40);
        t.goTo(goal);
        CHECK(eventually([&] { most = std::max(most, std::abs(rig.mount.azimuthTurned())); return !t.slewing(); }));
        CHECK(separation(t.position(), goal) < 0.05);
        CHECK(t.turned() == doctest::Approx(rig.mount.azimuthTurned()).epsilon(0.01));
    }
    CHECK(most < 275);
}

TEST_CASE("the rotation limit can be set, and every direction stays within reach") {
    for (const double limit : {180.0, 360.0}) {
        CAPTURE(limit);
        Rig rig([](auto& m, auto&) { m.azimuthZero = 0; m.timeScale = 60; });
        auto& t = *rig.telescope;
        t.connect();
        t.setTracking(true);
        t.setLimits({5, 60, limit});
        double most = 0;
        for (const double az : {100.0, 170.0, 250.0, 340.0, 60.0, 190.0}) {
            CAPTURE(az);
            const auto goal = rig.towards(az, 40);
            t.goTo(goal);
            CHECK(eventually([&] { most = std::max(most, std::abs(rig.mount.azimuthTurned())); return !t.slewing(); }));
            CHECK(separation(t.position(), goal) < 0.05);
        }
        CHECK(most < limit + 5);
        CHECK((limit < 200 || most > 300)); // the wider one is made use of
    }
}

TEST_CASE("the mount's own cordwrap prevention") {
    Rig rig([](auto& m, auto&) { m.azimuthZero = 0; m.timeScale = 60; });
    auto& t = *rig.telescope;
    SUBCASE("off") {
        t.connect();
        CHECK_FALSE(t.ownCordwrap());
    }
    SUBCASE("on: it is reported, and a GoTo that it leads astray is stopped") {
        rig.mount.set({.cordwrap = true});
        t.connect();
        CHECK(t.ownCordwrap());
        CHECK(rig.mount.azimuthTurned() == 0); // asking moves nothing
        t.setTracking(true);
        t.goToAndWait(rig.towards(130, 40));
        CHECK(errorOf([&] { t.goToAndWait(rig.towards(230, 40)); }) != 0);
        CHECK(eventually([&] { return rig.mount.speed() < 0.1; }));
        CHECK(rig.mount.azimuthTurned() > 60);
        t.disconnect();
        CHECK_FALSE(t.ownCordwrap());
        rig.mount.set({});
        t.connect();
        CHECK_FALSE(t.ownCordwrap());
    }
}

TEST_CASE("motors that do not know about cordwrap can still be connected") {
    Rig rig([](auto& m, auto&) { m.knowsCordwrap = false; });
    rig.telescope->connect();
    CHECK_FALSE(rig.telescope->ownCordwrap());
    std::this_thread::sleep_for(100ms);
    CHECK(rig.telescope->connected());
    rig.telescope->setTracking(true);
    rig.telescope->goToAndWait(rig.towards(40, 40));
}

TEST_CASE("switching tracking") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    CHECK(eventually([&] { return rig.mount.speed() > 0.001; }));
    CHECK_FALSE(t.slewing());
    t.setTracking(false);
    CHECK(rig.mount.speed() == 0);
    CHECK_FALSE(t.slewing());
    std::this_thread::sleep_for(100ms);
    CHECK(rig.mount.speed() == 0);
}
}

TEST_SUITE("telescope-brakes") {

TEST_CASE("a GoTo never swings past its target, although the motors' own fast GoTos do") {
    Rig rig([](auto& m, auto&) { m.tiltNorth = m.tiltEast = m.sideways = m.altitudeZero = m.azimuthZero = 0; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    for (const auto& [az, alt] : {std::pair{40.0, 59.5}, {100.0, 10.0}, {60.0, 59.5}, {68.0, 30.0}, {74.0, 59.5}, {75.0, 52.0}, {30.0, 59.5}}) {
        CAPTURE(az);
        const auto goal = rig.towards(az, alt);
        const auto from = rig.mount.direction();
        t.goTo(goal);
        double over = -100, past = -100;
        CHECK(eventually([&] {
            const auto d = rig.mount.direction();
            over = std::max(over, (d.altitude - alt) * (alt > from.altitude ? 1 : -1));
            past = std::max(past, celestron::wrapSigned(d.azimuth - az, 360) * (celestron::wrapSigned(az - from.azimuth, 360) > 0 ? 1 : -1));
            return !t.slewing();
        }));
        CHECK(over < 0.6); // the sky itself moves by up to 0.4 degrees meanwhile
        CHECK(past < 0.8);
        CHECK(rig.off(goal) < kExact);
    }
    CHECK(rig.mount.count(Command::GotoFast) > 5);
}

TEST_CASE("a stop is only confirmed when the mount has run out") {
    for (int i = 0; i < 15; ++i) {
        CAPTURE(i);
        Rig rig([](auto& m, auto&) { m.timeScale = 2; });
        auto& t = *rig.telescope;
        t.connect();
        t.setTracking(true);
        t.goTo(rig.towards(140, 45));
        CHECK(eventually([&] { return rig.mount.azimuthTurned() > 5 + i * 0.3; }));
        t.stop();
        CHECK(rig.still());
        t.setTracking(false);
        const double a = rig.mount.azimuthTurned();
        std::this_thread::sleep_for(150ms);
        CHECK(std::abs(rig.mount.azimuthTurned() - a) < 0.02);
    }
}
}

TEST_SUITE("telescope-tracking") {

TEST_CASE("tracking stays exact for hours") {
    Rig rig([](auto& m, auto& t) { m.timeScale = 400; m.slip = -0.03; t.idlePoll = 10ms; });
    auto& t = *rig.telescope;
    rig.align();
    const auto goal = rig.towards(120, 25);
    t.goToAndWait(goal);
    CHECK(rig.worstOff(goal, 6s) < 0.1); // 40 minutes
    CHECK(rig.mount.direction().altitude > 28);
}

TEST_CASE("the tracking error at the real pace is far below a camera pixel's trail") {
    Rig rig([](auto& m, auto& t) { m.slip = 0.01; m.timeScale = 1; m.fast = 60; m.slow = 20; t.idlePoll = 300ms; t.movingPoll = 50ms; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    t.goToAndWait(rig.towards(200, 45));
    t.sync(rig.mount.position());
    std::this_thread::sleep_for(2s);
    const auto goal = rig.mount.position();
    CHECK(rig.worstOff(goal, 4s) * 3600 < 3); // arcseconds
}
}

TEST_SUITE("telescope-moves") {

TEST_CASE("the arrow buttons, at every speed and in every direction") {
    for (const Axis axis : {Axis::Azimuth, Axis::Altitude})
        for (const double sign : {1.0, -1.0}) {
            Rig rig([](auto& m, auto& t) { m.timeScale = 5; m.tiltEast = m.tiltNorth = m.sideways = m.altitudeZero = m.azimuthZero = 0; t.limits = {-10, 60}; });
            auto& t = *rig.telescope;
            t.connect();
            for (const double speed : Telescope::kSpeeds) {
                CAPTURE(sign * speed);
                const auto before = rig.mount.direction();
                const auto began = Clock::now();
                t.move(axis, sign * speed);
                CHECK(t.slewing());
                std::this_thread::sleep_for(100ms);
                t.move(axis, 0);
                const double way = speed * 5 * std::chrono::duration<double>(Clock::now() - began).count();
                CHECK(rig.still());
                CHECK(rig.mount.speed() == 0);
                const auto after = rig.mount.direction();
                const double turned = celestron::wrapSigned(after.azimuth - before.azimuth, 360), climbed = after.altitude - before.altitude;
                CHECK(sign * (axis == Axis::Azimuth ? turned : climbed) > speed * 5 * 0.09);
                CHECK(sign * (axis == Axis::Azimuth ? turned : climbed) <= way + speed * speed / 12 + 0.001); // and what it takes to brake
                CHECK(std::abs(axis == Axis::Azimuth ? climbed : turned) < 0.0001);
            }
        }
}

TEST_CASE("starting the alignment over does not forget how far the cables are wound") {
    Rig rig([](auto& m, auto&) { m.timeScale = 60; });
    auto& t = *rig.telescope;
    t.connect();
    t.move(Axis::Azimuth, kFast);
    CHECK(eventually([&] { return t.turned() > 200; }));
    t.stop();
    REQUIRE(rig.still());
    t.startOver();
    CHECK(t.turned() == doctest::Approx(rig.mount.azimuthTurned()).epsilon(0.01));
    t.setTracking(true);
    t.goToAndWait(rig.towards(120, 45)); // 120 further would be too far
    CHECK(rig.mount.azimuthTurned() < 270);
}

TEST_CASE("tracking pauses during a move and goes on when both axes stand still") {
    Rig rig;
    auto& t = *rig.telescope;
    rig.align();
    t.goToAndWait(rig.towards(100, 40));
    t.move(Axis::Azimuth, -kFast);
    t.move(Axis::Altitude, 0.5 * celestron::Motors::kSky);
    CHECK(t.tracking());
    t.move(Axis::Azimuth, 0);
    std::this_thread::sleep_for(100ms);
    CHECK(t.slewing()); // the other axis
    t.move(Axis::Altitude, 0);
    CHECK(rig.still());
    std::this_thread::sleep_for(100ms);
    const auto here = rig.mount.position();
    CHECK(rig.worstOff(here, 300ms) < kExact);
}

TEST_CASE("tracking changed during a move applies afterwards") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    t.move(Axis::Azimuth, kFast);
    t.setTracking(false);
    CHECK_FALSE(t.tracking());
    t.stop();
    CHECK(rig.still());
    std::this_thread::sleep_for(60ms);
    CHECK(rig.mount.speed() == 0);
}

TEST_CASE("an arrow pressed again right after a stop, and reversed without one") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.move(Axis::Azimuth, kFast);
    t.move(Axis::Azimuth, 0);
    t.move(Axis::Azimuth, -kFast);
    CHECK(rig.mount.speed() == kFast);
    t.move(Axis::Azimuth, kFast);
    const double from = rig.mount.azimuthTurned();
    CHECK(eventually([&] { return rig.mount.azimuthTurned() > from + 1; }));
    t.stop();
    CHECK(rig.mount.speed() == 0);
    CHECK(rig.still());
}

TEST_CASE("only the offered speeds") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    for (const double r : {0.5, 3.0, 5.0, -2.0, 1e9, std::nan("")}) CHECK(errorOf([&] { t.move(Axis::Azimuth, r); }) == kInvalidValue);
    CHECK_FALSE(t.slewing());
}

TEST_CASE("disconnecting stops everything, tracking too") {
    for (int way = 0; way < 3; ++way) {
        CAPTURE(way);
        Rig rig([](auto& m, auto&) { m.timeScale = 2; });
        auto& t = *rig.telescope;
        t.connect();
        t.setTracking(true);
        if (way == 1) t.goTo(rig.towards(100, 40));
        if (way == 2) t.move(Axis::Azimuth, kFast);
        CHECK(eventually([&] { return rig.mount.speed() > 0; }));
        t.disconnect();
        CHECK(rig.mount.speed() == 0);
    }
}
}

TEST_SUITE("telescope-limits") {

TEST_CASE("GoTos outside the limits are not sent") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    CHECK_THROWS_WITH_AS(t.goTo(rig.towards(180, 62)), doctest::Contains("highest"), DeviceError);
    CHECK_THROWS_WITH_AS(t.goTo(rig.towards(180, 3)), doctest::Contains("lowest"), DeviceError);
    CHECK(rig.mount.count(Command::GotoFast) == 0);
    t.setLimits({0, 70});
    t.goTo(rig.towards(180, 62));
    CHECK(rig.still());
    for (const Limits l : {Limits{50, 40}, Limits{0, 91}, Limits{-20, 60}, Limits{50, 55}, Limits{std::nan(""), 60}, Limits{5, 60, 179}, Limits{5, 60, 361}, Limits{5, 60, std::nan("")}})
        CHECK(errorOf([&] { t.setLimits(l); }) == kInvalidValue);
    CHECK(t.limits().highest == 70);
}

TEST_CASE("moves stop at the limits, and only the way back is open") {
    Rig rig([](auto& m, auto&) { m.altitudeZero = m.tiltEast = m.tiltNorth = 0; });
    auto& t = *rig.telescope;
    t.connect();
    CHECK(errorOf([&] { t.move(Axis::Altitude, -kFast); }) == kInvalidOperation); // it begins below the lowest
    for (const double sign : {1.0, -1.0}) {
        CAPTURE(sign);
        t.move(Axis::Altitude, sign * kFast);
        CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }));
        CHECK(rig.mount.speed() == 0);
        const double limit = sign > 0 ? 60 : 5;
        CHECK(std::abs(rig.mount.direction().altitude - limit) < 3);
        CHECK(t.notice().find("allowed altitude") != std::string::npos);
        CHECK(errorOf([&] { t.move(Axis::Altitude, sign * kFast); }) == kInvalidOperation);
    }
}

TEST_CASE("tracking ends at the highest altitude") {
    Rig rig([](auto& m, auto&) { m.timeScale = 200; });
    auto& t = *rig.telescope;
    rig.align();
    t.goToAndWait(rig.towards(100, 59));
    CHECK(eventually([&] { return !t.tracking(); }));
    CHECK(rig.still()); // not an error of a GoTo
    CHECK(rig.mount.speed() == 0);
    CHECK(rig.mount.direction().altitude < 63);
    CHECK(t.notice().find("tracking was switched off") != std::string::npos);
    CHECK(errorOf([&] { t.setTracking(true); }) == kInvalidOperation);
}

TEST_CASE("arrow buttons do not wind up the cables") {
    Rig rig([](auto& m, auto&) { m.timeScale = 60; });
    auto& t = *rig.telescope;
    t.connect();
    t.move(Axis::Azimuth, kFast);
    CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }));
    CHECK(rig.mount.speed() == 0);
    CHECK(rig.mount.azimuthTurned() > 270);
    CHECK(rig.mount.azimuthTurned() < 300);
    CHECK(errorOf([&] { t.move(Axis::Azimuth, kFast); }) == kInvalidOperation);
    t.move(Axis::Azimuth, -kFast);
    CHECK(eventually([&] { return t.turned() < 250; }));
    t.stop();
    CHECK(rig.still());
}

TEST_CASE("a motor that takes the long way round is stopped") {
    Rig rig;
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    rig.mount.set({.longWay = true});
    t.goTo(rig.towards(100, 40));
    CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }));
    CHECK(rig.mount.speed() < 0.02);
    CHECK(std::abs(rig.mount.azimuthTurned()) < 40);
}
}

TEST_SUITE("telescope-faults") {

TEST_CASE("lost and damaged answers do not matter") {
    Rig rig;
    auto& t = *rig.telescope;
    rig.mount.set({.silent = 1});
    t.connect();
    t.setTracking(true);
    const auto goal = rig.towards(140, 45);
    t.goTo(goal);
    for (int i = 0; i < 12; ++i) {
        rig.mount.set({.silent = i % 3 == 0, .unanswered = i % 3 == 1, .damaged = i % 3 == 2});
        std::this_thread::sleep_for(30ms);
    }
    CHECK(rig.still());
    CHECK(separation(t.position(), goal) < 0.02);
}

TEST_CASE("a GoTo or move that is carried out but never confirmed is stopped") {
    for (const bool goTo : {true, false}) {
        CAPTURE(goTo);
        Rig rig([](auto& m, auto&) { m.timeScale = 1; });
        auto& t = *rig.telescope;
        t.connect();
        if (goTo) t.setTracking(true);
        const auto goal = rig.towards(100, 40);
        rig.mount.set({.unanswered = 1'000});
        CHECK(errorOf([&] { goTo ? t.goTo(goal) : t.move(Axis::Azimuth, kFast); }) == kDriverError);
        CHECK(t.slewing());
        rig.mount.set({});
        CHECK(eventually([&] { return rig.mount.speed() < 0.02; }, 2s));
        CHECK(rig.still());
    }
}

TEST_CASE("a mount that is stuck is reported and stopped") {
    Rig rig([](auto& m, auto&) { m.timeScale = 4; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    t.goTo(rig.towards(100, 40));
    rig.mount.set({.stuck = true});
    CHECK(eventually([&] { return errorOf([&] { t.slewing(); }) == kDriverError; }));
    rig.mount.set({});
    CHECK(rig.mount.speed() < 0.02);
}

TEST_CASE("a stop asked for while the mount is silent is carried out when it is back") {
    for (const bool gone : {false, true}) {
        Rig rig([](auto& m, auto&) { m.timeScale = 1; });
        auto& t = *rig.telescope;
        t.connect();
        t.move(Axis::Azimuth, kFast);
        rig.mount.set(gone ? Faults{.motorsGone = true} : Faults{.silent = 1'000'000}); // it keeps turning
        CHECK(errorOf([&] { gone ? t.move(Axis::Azimuth, 0) : t.stop(); }) == kDriverError);
        CHECK(t.slewing()); // never "stopped" without proof
        CHECK(rig.mount.speed() == kFast);
        rig.mount.set({});
        CHECK(rig.still());
        CHECK(rig.mount.speed() == 0);
    }
}

TEST_CASE("a cable that comes loose for a moment") {
    Rig rig([](auto& m, auto&) { m.timeScale = 10; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    t.goToAndWait(rig.towards(100, 40));
    t.sync(rig.mount.position());
    const auto goal = rig.towards(104, 42);
    const auto pull = [&] {
        rig.mount.set({.unplugged = true});
        std::this_thread::sleep_for(200ms);
        CHECK(t.connected());
        rig.mount.set({});
    };
    SUBCASE("a GoTo carries on") {
        const auto far = rig.towards(160, 42);
        t.goTo(far);
        pull();
        CHECK(rig.still());
        CHECK(separation(t.position(), far) < 0.02);
    }
    SUBCASE("tracking catches up") {
        t.goToAndWait(goal);
        t.sync(rig.mount.position());
        t.goToAndWait(goal);
        pull();
        CHECK(eventually([&] { return rig.off(goal) < kExact; }));
        CHECK(rig.worstOff(goal, 200ms) < kExact);
    }
    SUBCASE("a move is stopped") {
        t.goToAndWait(goal);
        t.move(Axis::Azimuth, -kFast);
        pull();
        CHECK(eventually([&] { return rig.mount.speed() < 0.02; }, 3s));
        CHECK(rig.still());
    }
}

TEST_CASE("a mount that stays away is reported, and can be connected again") {
    Rig rig([](auto&, auto& t) { t.recovery = 200ms; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    CHECK(eventually([&] { return rig.mount.speed() > 0; }));
    rig.mount.set({.unplugged = true});
    CHECK(eventually([&] { return !t.connected(); }));
    CHECK(rig.mount.speed() > 0); // nobody can stop it now
    CHECK_THROWS_WITH_AS(t.position(), doctest::Contains("unplugged"), DeviceError);
    CHECK(t.notice().find("STILL BE TURNING") != std::string::npos);
    CHECK(errorOf([&] { t.connect(); }) == kDriverError);
    rig.mount.set({});
    t.connect();
    CHECK(rig.mount.speed() == 0); // it had gone on tracking
}

TEST_CASE("many clients at once, and stops at any moment") {
    Rig rig([](auto& m, auto&) { m.timeScale = 10; });
    auto& t = *rig.telescope;
    t.connect();
    t.setTracking(true);
    std::atomic<bool> done{false};
    std::jthread reader([&] {
        while (!done) {
            errorOf([&] { t.position(); t.direction(); t.siderealTime(); t.slewing(); t.tracking(); t.alignment(); });
            std::this_thread::sleep_for(1ms);
        }
    });
    for (int i = 0; i < 25; ++i) {
        CAPTURE(i);
        errorOf([&] { i % 2 ? t.goTo(rig.towards(50 + i, 45)) : t.move(Axis::Azimuth, i % 4 ? kFast : -kFast); });
        std::this_thread::sleep_for(std::chrono::milliseconds(i * 7 % 40));
        t.stop();
        CHECK(rig.mount.speed() < 0.02);
        CHECK(rig.still());
        CHECK(rig.mount.speed() < 0.02);
    }
    done = true;
}

TEST_CASE("the mount and the focus motor on one cable, both moving") {
    Rig rig;
    celestron::sim::FocusMotor motor(1'000, 41'000, 21'000, 20'000);
    motor.plugInto(rig.mount);
    const auto cable = std::make_shared<AuxPort>([&] { return motor.open(); });
    FocuserOptions f;
    f.cable = cable;
    f.replyTimeout = 100ms;
    f.movingPoll = 10ms;
    f.idlePoll = 30ms;
    Focuser focuser(f);
    TelescopeOptions o = Rig::prepare({}).second;
    o.now = [&] { return rig.mount.time(); };
    o.open = [&] { return reachMotors(*cable, ""); };
    Telescope t(o);
    focuser.connect();
    t.connect();
    t.setTracking(true);
    const auto goal = celestron::toEquatorial({100, 40}, t.siderealTime(), 45);
    t.goTo(goal);
    focuser.move(35'000);
    CHECK(eventually([&] { return !t.slewing() && !focuser.moving(); }));
    CHECK(focuser.position() == 35'000);
    CHECK(separation(t.position(), goal) < 0.02);
    focuser.disconnect(); // leaves the cable to the mount
    std::this_thread::sleep_for(100ms);
    CHECK(t.connected());
    CHECK(separation(t.position(), goal) < 0.02);
}

TEST_CASE("nothing connected: the reasons are given for both ways to the mount") {
    AuxPort cable([]() -> std::unique_ptr<celestron::ByteStream> { throw celestron::LinkError("no motor here"); });
    CHECK_THROWS_WITH_AS(reachMotors(cable, "COM250"), doctest::Contains("hand control"), celestron::LinkError);
}
}

TEST_SUITE("telescope-api") {

TEST_CASE("the mount over Alpaca") {
    Rig rig;
    int saved = 0;
    Server server({telescopeApi(*rig.telescope, "mount-id", [&] { ++saved; })}, {});
    const auto get = [&](const std::string& n) { return json::parse(server.handle("GET", "/api/v1/telescope/0/" + n, "", "").body); };
    const auto put = [&](const std::string& n, const std::string& body = "") { return json::parse(server.handle("PUT", "/api/v1/telescope/0/" + n, body, "").body); };
    const auto status = [&](const char* method, const std::string& n, const std::string& body = "") { return server.handle(method, "/api/v1/telescope/0/" + n, body, "").status; };
    const auto place = [&](double az, double alt) {
        const auto e = rig.towards(az, alt);
        return "RightAscension=" + std::to_string(e.ra) + "&Declination=" + std::to_string(e.dec);
    };

    const auto listed = json::parse(server.handle("GET", "/management/v1/configureddevices", "", "").body)["Value"];
    CHECK(listed[0]["DeviceType"] == "Telescope");
    CHECK(get("interfaceversion")["Value"] == 4);
    for (const char* n : {"rightascension", "slewing", "tracking", "canslew", "atpark", "devicestate", "utcdate", "sideofpier", "axisrates?Axis=0", "sitelatitude"}) {
        CAPTURE(n);
        CHECK(get(n)["ErrorNumber"] == kNotConnected);
    }

    CHECK(put("connect")["ErrorNumber"] == 0);
    CHECK(eventually([&] { return get("connecting")["Value"] == false; }));
    CHECK(get("connected")["Value"] == true);
    CHECK(get("equatorialsystem")["Value"] == 1);
    CHECK(get("canslewasync")["Value"] == true);
    CHECK(get("canpulseguide")["Value"] == false);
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
    CHECK(put("sitelatitude", "SiteLatitude=44")["ErrorNumber"] == 0);
    CHECK(get("sitelatitude")["Value"] == 44);
    CHECK(put("sitelatitude", "SiteLatitude=45")["ErrorNumber"] == 0);
    CHECK(put("sitelongitude", "SiteLongitude=181")["ErrorNumber"] == kInvalidValue);
    CHECK(saved == 2);
    CHECK(status("PUT", "sitelatitude", "SiteLatitude=north") == 400);
    CHECK(put("trackingrate", "TrackingRate=0")["ErrorNumber"] == 0);
    CHECK(put("trackingrate", "TrackingRate=1")["ErrorNumber"] == kInvalidValue);

    CHECK(put("tracking", "Tracking=true")["ErrorNumber"] == 0);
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
}

TEST_CASE("the setup page does the whole alignment") {
    Rig rig([](auto&, auto& t) { t.site.reset(); });
    int saved = 0;
    Server server({telescopeApi(*rig.telescope, "mount-id", [&] { ++saved; })}, {});
    const auto page = [&](const std::string& form = "") { return server.handle(form.empty() ? "GET" : "POST", "/setup/v1/telescope/0/setup", form, "").body; };
    const auto has = [](const std::string& s, const char* part) { return s.find(part) != std::string::npos; };
    CHECK(has(page("action=connect"), "enter your location"));
    CHECK(has(page("action=save&latitude=45&longitude=0&highest=10&lowest=70"), "did not work"));
    CHECK(saved == 0);
    CHECK(has(page("action=save&latitude=45&longitude=0&highest=65&lowest=10"), "Saved"));
    CHECK(saved == 1);
    CHECK(rig.telescope->limits().highest == 65);
    CHECK(has(page("action=save&latitude=45&longitude=0&highest=65&lowest=10&rotation=100"), "did not work"));
    CHECK(has(page("action=save&latitude=45&longitude=0&highest=65&lowest=10&rotation=300"), "Saved"));
    CHECK(rig.telescope->limits().rotation == 300);
    CHECK(has(page("action=connect"), "Start the alignment"));
    CHECK(has(page(), "Not known yet"));
    CHECK_FALSE(has(page(), "own cordwrap"));
    CHECK(has(page("action=align"), "Being aligned"));
    CHECK(has(page("action=stop"), "value=\"stop\""));
    CHECK(eventually([&] { return has(page(), "The alignment was stopped"); }));
    CHECK(!has(page(), "Last problem: The alignment was stopped"));
    CHECK(eventually([&] { return !rig.telescope->slewing(); }));
    CHECK(has(page("action=align"), "Being aligned"));
    CHECK(eventually([&] { return has(page(), "Aligned from 4 places"); }));
    CHECK_FALSE(has(page(), "Not known yet"));
    CHECK(has(page("action=startover"), "Not aligned yet"));
    CHECK(has(page(), "Not known yet"));
    CHECK(server.handle("POST", "/setup/v1/telescope/0/setup", "action=nonsense", "").status == 400);
}
}
