#include "celestron/alignment.hpp"
#include "celestron/hand_control.hpp"
#include "sim/focus_motor.hpp"
#include "sim/mount.hpp"

#include <doctest/doctest.h>

#include <atomic>
#include <cmath>
#include <functional>
#include <thread>

using namespace celestron;
using namespace std::chrono_literals;
using sim::Mount;
using Clock = std::chrono::steady_clock;
using Faults = Mount::Faults;

namespace {

bool eventually(const std::function<bool()>& f, std::chrono::milliseconds limit = 5s) {
    for (const auto end = Clock::now() + limit; Clock::now() < end; std::this_thread::sleep_for(2ms))
        if (f()) return true;
    return false;
}

// Records what was sent, and answers like a motor that agrees with everything.
struct Script : MotorLink {
    std::vector<std::pair<int, Bytes>>& sent;
    explicit Script(std::vector<std::pair<int, Bytes>>& s) : sent(s) {}
    Bytes send(Device d, Command c, const Bytes& data, std::size_t reply) override {
        sent.push_back({static_cast<int>(d) << 8 | static_cast<int>(c), data});
        return Bytes(reply, 0x40);
    }
};

} // namespace

TEST_SUITE("mount-sky") {

TEST_CASE("sidereal time and directions match Meeus' worked examples") {
    // Astronomical Algorithms, examples 12.b and 13.b: Venus from Washington, 10 April 1987, 19:21 UT
    const auto t = std::chrono::sys_days(std::chrono::year(1987) / 4 / 10) + 19h + 21min;
    CHECK(siderealHours(t, 0) == doctest::Approx(8 + 34 / 60.0 + 57.0896 / 3600).epsilon(1e-7));
    const double lon = -(77 + 3 / 60.0 + 56 / 3600.0), lat = 38 + 55 / 60.0 + 17 / 3600.0;
    const Equatorial venus{23 + 9 / 60.0 + 16.641 / 3600, -(6 + 43 / 60.0 + 11.61 / 3600)};
    const auto p = toHorizontal(venus, siderealHours(t, lon), lat);
    CHECK(std::abs(p.altitude - 15.1249) < 0.002);
    CHECK(std::abs(p.azimuth - 248.0337) < 0.002); // he counts from the south
    const auto back = toEquatorial(p, siderealHours(t, lon), lat);
    CHECK(separation(back, venus) < 1e-6);
}

TEST_CASE("directions convert back everywhere") {
    bool good = true;
    for (double lat : {-60.0, -5.0, 0.5, 45.0, 80.0})
        for (double az = 0; az < 360; az += 37)
            for (double alt : {-20.0, 0.0, 35.0, 89.0}) {
                const auto p = toHorizontal(toEquatorial({az, alt}, 5, lat), 5, lat);
                good = good && std::abs(p.altitude - alt) < 1e-6 && std::abs(wrapSigned(p.azimuth - az, 360)) < 1e-5;
            }
    CHECK(good);
}
}

TEST_SUITE("mount-motors") {

TEST_CASE("commands are spelled as the documents say") {
    std::vector<std::pair<int, Bytes>> sent;
    Motors m(std::make_unique<Script>(sent));
    const auto last = [&](int code, const Bytes& data) { return sent.back().first == code && sent.back().second == data; };
    CHECK(m.angles().azimuth == doctest::Approx(0x404040 / 16777216.0 * 360));
    m.goTo(Axis::Azimuth, 90, true);
    CHECK(last(0x1002, {0x40, 0, 0}));
    m.goTo(Axis::Altitude, -45, false);
    CHECK(last(0x1117, {0xE0, 0, 0}));
    m.turn(Axis::Azimuth, 15.0 / 3600); // 15 arcseconds per second, times 1024
    CHECK(last(0x1006, {0, 0x3C, 0}));
    m.turn(Axis::Altitude, -15.0 / 3600);
    CHECK(last(0x1107, {0, 0x3C, 0}));
    m.move(Axis::Altitude, -7);
    CHECK(last(0x1125, {7}));
    sent.clear();
    m.stop(Axis::Azimuth);
    REQUIRE(sent.size() == 2);
    CHECK(sent[0] == std::pair<int, Bytes>{0x1006, {0, 0, 0}});
    CHECK(sent[1] == std::pair<int, Bytes>{0x1024, {0}});
    CHECK_THROWS_AS(m.move(Axis::Azimuth, 10), std::invalid_argument);
    CHECK_THROWS_AS(m.turn(Axis::Azimuth, 5), std::invalid_argument);
    CHECK_THROWS_AS(m.turn(Axis::Azimuth, std::nan("")), std::invalid_argument);
}

TEST_CASE("the motors obey over every cable") {
    Mount mount({.timeScale = 20});
    sim::FocusMotor focus(1'000, 41'000, 21'000, 4'000);
    focus.plugInto(mount);
    AuxPort direct([&] { return mount.open(); }), shared([&] { return focus.open(); });
    for (int way = 0; way < 3; ++way) {
        CAPTURE(way);
        Motors m(way == 0 ? direct.link(100ms, 3) : way == 1 ? shared.link(100ms, 3) : std::make_unique<HandControl>(mount.openHandControl(), 100ms));
        CHECK(m.version(Axis::Altitude) == Version{5, 14});
        m.goTo(Axis::Azimuth, 350 - way, false); // the shorter way, backwards
        m.goTo(Axis::Altitude, 30 + way, false);
        CHECK(eventually([&] { return m.finished(Axis::Azimuth) && m.finished(Axis::Altitude); }));
        CHECK(m.angles().azimuth == doctest::Approx(350 - way).epsilon(0.001));
        CHECK(m.angles().altitude == doctest::Approx(30 + way).epsilon(0.001));
        CHECK(mount.azimuthTurned() < 0);
        m.turn(Axis::Azimuth, 1);
        CHECK(mount.speed() == doctest::Approx(1).epsilon(0.001));
        m.move(Axis::Altitude, 9);
        CHECK(mount.speed() == 5);
        m.stop(Axis::Azimuth);
        m.stop(Axis::Altitude);
        CHECK(mount.speed() == 0);
    }
}

TEST_CASE("fast GoTos end as they did on a real 6SE") {
    Mount mount({.timeScale = 5});
    AuxPort port([&] { return mount.open(); });
    Motors m(port.link(100ms, 3));
    double from = 0;
    for (const auto& [goal, furthest] : {std::pair{20.0, 0.6}, {0.0, 3.9}}) { // measured: 0.59 and 3.56 to 3.89
        CAPTURE(goal);
        const double sign = goal > from ? 1 : -1;
        m.goTo(Axis::Altitude, goal, true);
        double most = 0, atFinish = 1e9;
        for (const auto end = std::chrono::steady_clock::now() + 2'500ms; std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(1ms)) {
            const double a = m.angles().altitude;
            most = std::max(most, (a - goal) * sign);
            if (atFinish > 1e8 && m.finished(Axis::Altitude)) atFinish = a;
        }
        const double rest = m.angles().altitude;
        CHECK(most == doctest::Approx(furthest).epsilon(0.05));
        CHECK(std::abs(rest - goal) == doctest::Approx(0.6).epsilon(0.05));
        CHECK(std::abs(rest - atFinish) > 0.3); // it says so too early
        from = rest;
    }
    m.goTo(Axis::Altitude, 60, true);
    CHECK(eventually([&] { return m.angles().altitude > 20; }));
    const double before = m.angles().altitude;
    m.stop(Axis::Altitude);
    std::this_thread::sleep_for(400ms);
    CHECK(m.angles().altitude - before == doctest::Approx(2.1).epsilon(0.15));
}

TEST_CASE("lost and damaged answers") {
    Mount mount({});
    AuxPort port([&] { return mount.open(); });
    Motors direct(port.link(50ms, 3)), handControl(std::make_unique<HandControl>(mount.openHandControl(), 50ms));
    for (auto* m : {&direct, &handControl})
        for (const auto f : {Faults{.silent = 1}, Faults{.unanswered = 1}, Faults{.damaged = 1}}) {
            mount.set(f);
            m->goTo(Axis::Azimuth, 0, true);
            CHECK(std::abs(m->angles().altitude) < 0.001);
        }
    mount.set({.motorsGone = true});
    CHECK_THROWS_AS(direct.angles(), LinkError);
    CHECK_THROWS_AS(handControl.angles(), NoDevice);
}

TEST_CASE("the hand control: a late answer is never taken for the answer to the next question") {
    Mount mount({});
    HandControl hand(mount.openHandControl(), 100ms);
    mount.set({.late = 1, .lateBy = 250ms}); // we stop waiting after 100 ms
    int model = 0;
    try {
        model = hand.model();
    } catch (const LinkError&) {
    }
    CHECK(hand.version() == Version{5, 31});
    CHECK(model == 12);
}
}

TEST_SUITE("mount-cable") {

TEST_CASE("two devices share one cable without mixing up answers") {
    Mount mount({});
    sim::FocusMotor focus(1'000, 41'000, 21'000, 4'000);
    focus.plugInto(mount);
    int opened = 0;
    AuxPort port([&] { ++opened; return focus.open(); });
    std::atomic<int> wrong{0};
    {
        auto a = port.link(500ms, 3), b = port.link(500ms, 3);
        std::jthread other([&] {
            for (int i = 0; i < 2'000; ++i)
                if (b->send(Device::Focuser, Command::GetPosition, {}, 3) != Bytes{0, 0x52, 0x08}) ++wrong;
        });
        for (int i = 0; i < 2'000; ++i)
            if (a->send(Device::Azimuth, Command::GetPosition, {}, 3) != Bytes{0, 0, 0}) ++wrong;
    }
    CHECK(wrong == 0);
    CHECK(opened == 1);
    port.link(50ms, 1); // closed in between, so it opens again
    CHECK(opened == 2);
}

TEST_CASE("a silent device does not hold up the other") {
    Mount mount({});
    sim::FocusMotor focus(1'000, 41'000, 21'000, 4'000);
    focus.plugInto(mount);
    focus.set({.silent = 1'000'000});
    AuxPort port([&] { return focus.open(); });
    auto a = port.link(500ms, 1), b = port.link(100ms, 20);
    std::jthread other([&] { try { b->send(Device::Focuser, Command::GetPosition, {}, 3); } catch (const LinkError&) {} });
    std::this_thread::sleep_for(20ms);
    const auto began = Clock::now();
    a->send(Device::Azimuth, Command::GetPosition, {}, 3);
    CHECK(Clock::now() - began < 400ms); // the other one keeps trying for 2 s
}

TEST_CASE("after a loss, whoever asks first opens the cable for both") {
    Mount mount({});
    int opened = 0;
    AuxPort port([&] { ++opened; return mount.open(); });
    auto a = port.link(50ms, 2), b = port.link(50ms, 2);
    mount.set({.unplugged = true});
    CHECK_THROWS_WITH_AS(a->send(Device::Azimuth, Command::GetPosition, {}, 3), doctest::Contains("unplugged"), LinkError);
    CHECK_THROWS_AS(b->send(Device::Azimuth, Command::GetPosition, {}, 3), LinkError);
    CHECK_THROWS_AS(port.link(50ms, 2), LinkError);
    mount.set({});
    a.reset();
    a = port.link(50ms, 2);
    CHECK(b->send(Device::Azimuth, Command::GetPosition, {}, 3).size() == 3);
    CHECK(opened == 3);
}
}

TEST_SUITE("mount-alignment") {

namespace {

// The simulated mount says where the telescope really points for given motor angles.
struct Truth {
    Mount::Options o;
    Site site{45, 0};
    Alignment::Time time = std::chrono::sys_days(std::chrono::year(2026) / 1 / 15) + 22h;
    Horizontal sky(Angles a) const {
        auto p = o;
        p.azimuthZero += a.azimuth; // a mount whose motors stand at 0 but which is turned that far
        p.altitudeZero += a.altitude;
        return Mount(p).direction();
    }
    Equatorial star(Angles a) const { return toEquatorial(sky(a), siderealHours(time, site.longitude), site.latitude); }
    Alignment begin() const {
        Alignment m;
        m.setSite(site);
        m.startOver({0, 0});
        return m;
    }
    double worst(const Alignment& m) const {
        double worst = 0;
        for (double az = 5; az < 360; az += 25)
            for (double alt : {5.0, 25.0, 40.0, 60.0}) {
                worst = std::max(worst, separation(m.toSky({az, alt}, time), star({az, alt})));
                const auto back = m.toMotors(m.toSky({az, alt}));
                worst = std::max(worst, std::abs(wrapSigned(back.azimuth - az, 360)) + std::abs(back.altitude - alt));
            }
        return worst;
    }
};

} // namespace

TEST_CASE("each solved place makes it better") {
    Truth t;
    auto m = t.begin();
    CHECK(m.places() == 0);
    CHECK(t.worst(m) > 10); // it is turned by 12 degrees
    m.add({30, 35}, t.star({30, 35}), t.time);
    CHECK(separation(m.toSky({30, 35}, t.time), t.star({30, 35})) < 1e-6);
    CHECK(t.worst(m) < 3);
    m.add({140, 50}, t.star({140, 50}), t.time);
    CHECK(t.worst(m) < 1);
    m.add({250, 25}, t.star({250, 25}), t.time);
    m.add({330, 55}, t.star({330, 55}), t.time);
    CHECK(m.places() == 4);
    CHECK(t.worst(m) < 0.02);
    CHECK(m.error() < 0.01);
    CHECK(m.tilt() == doctest::Approx(1).epsilon(0.05));
}

TEST_CASE("mounts standing in many ways, anywhere on Earth") {
    int bad = 0;
    for (int i = 0; i < 40; ++i) {
        Truth t;
        t.site = {-70.0 + i * 3.5, i * 9.0 - 180};
        t.o = {.azimuthZero = i * 47.0, .altitudeZero = i % 9 - 4.0, .tiltNorth = i % 5 - 2.0, .tiltEast = i % 7 - 3.0, .sideways = i % 4 * 0.3 - 0.4};
        auto m = t.begin();
        for (const Angles a : {Angles{10, 45}, Angles{95, 30}, Angles{190, 55}, Angles{280, 20}}) m.add(a, t.star(a), t.time);
        if (t.worst(m) > 0.1 || m.places() != 4) ++bad;
    }
    CHECK(bad == 0);
}

TEST_CASE("small errors in the solved places stay small") {
    Truth t;
    auto m = t.begin();
    int i = 0;
    for (const Angles a : {Angles{10, 45}, Angles{95, 30}, Angles{190, 55}, Angles{280, 20}, Angles{60, 50}, Angles{230, 40}}) {
        auto e = t.star(a);
        e.dec += ++i % 2 ? 0.02 : -0.02;
        m.add(a, e, t.time);
    }
    CHECK(m.places() == 6);
    CHECK(t.worst(m) < 0.1);
}

TEST_CASE("one wrong place among good ones is thrown out") {
    Truth t;
    auto m = t.begin();
    m.add({95, 30}, {3, 20}, t.time); // nonsense
    for (const Angles a : {Angles{10, 45}, Angles{190, 55}, Angles{280, 20}, Angles{60, 50}}) m.add(a, t.star(a), t.time);
    CHECK(m.places() == 4);
    CHECK(t.worst(m) < 0.05);
}

TEST_CASE("a wrong latest place is believed only until the next one") {
    for (const double wrong : {3.0, 10.0, 60.0}) {
        CAPTURE(wrong);
        Truth t;
        auto m = t.begin();
        for (const Angles a : {Angles{10, 45}, Angles{95, 30}, Angles{190, 55}}) m.add(a, t.star(a), t.time);
        auto e = t.star({280, 30});
        e.dec += e.dec > 20 ? -wrong : wrong;
        m.add({280, 30}, e, t.time);
        CHECK(separation(m.toSky({280, 30}, t.time), e) < 1e-6);
        m.add({60, 50}, t.star({60, 50}), t.time);
        CHECK(m.places() == 4);
        CHECK(t.worst(m) < 0.05);
    }
}

TEST_CASE("right after a knock, the sky around the latest place is right") {
    for (const double knock : {2.0, -5.0, 10.0, 90.0}) {
        CAPTURE(knock);
        Truth t;
        auto m = t.begin();
        for (const Angles a : {Angles{10, 45}, Angles{95, 30}, Angles{190, 55}, Angles{280, 20}}) m.add(a, t.star(a), t.time);
        t.o.azimuthZero += knock;
        m.add({100, 40}, t.star({100, 40}), t.time);
        CHECK(separation(m.toSky({105, 42}, t.time), t.star({105, 42})) < 0.25);
    }
}

TEST_CASE("after a knock the latest places win") {
    Truth t;
    auto m = t.begin();
    for (const Angles a : {Angles{10, 45}, Angles{95, 30}, Angles{190, 55}, Angles{280, 20}}) m.add(a, t.star(a), t.time);
    t.o.azimuthZero += 5;
    m.add({100, 40}, t.star({100, 40}), t.time);
    CHECK(separation(m.toSky({100, 40}, t.time), t.star({100, 40})) < 1e-6);
    for (const Angles a : {Angles{200, 50}, Angles{300, 30}, Angles{20, 45}}) m.add(a, t.star(a), t.time);
    CHECK(t.worst(m) < 0.05);
}

TEST_CASE("the same place twice counts once, and a corrected location is used for all places") {
    Truth t;
    auto m = t.begin();
    m.setSite({44, 3});
    for (const Angles a : {Angles{10, 45}, Angles{11, 45}, Angles{95, 30}, Angles{190, 55}, Angles{280, 20}}) m.add(a, t.star(a), t.time);
    m.setSite(t.site);
    CHECK(m.places() == 4);
    CHECK(t.worst(m) < 0.02);
}
}
