#include "celestron/hand_control.hpp"
#include "sim/mount.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <deque>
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

const auto kNight = std::chrono::sys_days(std::chrono::year(2026) / 1 / 15) + 22h;

Mount::Options at(double scale = 1) {
    Mount::Options o;
    o.time = kNight;
    o.timeScale = scale;
    return o;
}

struct Rig {
    Mount mount;
    HandControl hand;
    explicit Rig(Mount::Options o = at(), std::chrono::milliseconds timeout = 100ms) : mount(o), hand(mount.open(), timeout) {}
    // A place in the sky at this azimuth and altitude now.
    Equatorial towards(double azimuth, double altitude) const { return toEquatorial({azimuth, altitude}, siderealHours(kNight, 0), 45); }
};

// Plays back prepared answers and records what was sent.
struct Script : ByteStream {
    std::deque<std::string> answers;
    std::string* sent;
    Script(std::deque<std::string> a, std::string* s) : answers(std::move(a)), sent(s) {}
    void write(const Bytes& b) override { sent->append(b.begin(), b.end()); }
    Bytes read(std::chrono::milliseconds) override {
        if (answers.empty()) return {};
        const auto s = answers.front();
        answers.pop_front();
        return {s.begin(), s.end()};
    }
    void discardInput() override {}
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

TEST_SUITE("mount-commands") {

TEST_CASE("angles match the examples in Celestron's document") {
    std::string sent;
    HandControl h(std::make_unique<Script>(std::deque<std::string>{"34AB", "0500,12CE", "0500#", "12AB0500,40000500#"}, &sent), 20ms);
    const auto e = h.position();
    CHECK(e.dec == doctest::Approx(26.4441).epsilon(1e-4)); // 12CE
    CHECK(e.ra * 15 == doctest::Approx(0x34AB05 / 16777216.0 * 360));
    CHECK(h.direction().azimuth == doctest::Approx(26.252).epsilon(1e-4));
    CHECK(sent == "ez");
}

TEST_CASE("commands are spelled as Celestron's document says") {
    std::string sent;
    HandControl h(std::make_unique<Script>(std::deque<std::string>(9, "#"), &sent), 20ms);
    h.goTo({0x34AB05 / 16777216.0 * 24, 0x12CE05 / 16777216.0 * 360});
    CHECK(sent == "r34AB0500,12CE0500");
    sent.clear();
    h.sync({6, -45});
    CHECK(sent == "s40000000,E0000000");
    sent.clear();
    h.setTracking(Tracking::AltAz);
    CHECK(sent == std::string("T\1"));
    sent.clear();
    h.move(Axis::Altitude, -7);
    CHECK(sent == std::string("P\2\x11\x25\7\0\0\0", 8));
    CHECK_THROWS_AS(h.goTo({25, 0}), std::invalid_argument);
    CHECK_THROWS_AS(h.goTo({1, std::nan("")}), std::invalid_argument);
    CHECK_THROWS_AS(h.move(Axis::Azimuth, 10), std::invalid_argument);
}

TEST_CASE("questions") {
    auto o = at();
    o.site = {-33.5, -118.25};
    Rig rig(o);
    rig.hand.synchronise();
    CHECK(rig.hand.version() == Version{5, 31});
    CHECK(rig.hand.version() > Version{4, 10});
    CHECK(rig.hand.model() == 12);
    CHECK(rig.hand.motorVersion(Axis::Altitude) == Version{5, 14});
    CHECK(rig.hand.aligned());
    CHECK(rig.hand.tracking() == Tracking::AltAz);
    CHECK_FALSE(rig.hand.goingTo());
    CHECK(rig.hand.site().latitude == doctest::Approx(-33.5));
    CHECK(rig.hand.site().longitude == doctest::Approx(-118.25));
    CHECK(std::chrono::abs(rig.hand.time() - kNight) <= 2s);
    CHECK(separation(rig.hand.position(), rig.mount.position()) < 0.001);
    CHECK(rig.hand.direction().altitude == doctest::Approx(40).epsilon(0.001));
    CHECK(rig.mount.received().find_first_of("RrBbSsTPMWH") == rig.mount.received().find('P')); // nothing but questions
}
}

TEST_SUITE("mount-moves") {

TEST_CASE("a GoTo arrives and then follows the sky") {
    Rig rig(at(40));
    const auto to = rig.towards(120, 50);
    rig.hand.goTo(to);
    CHECK(rig.hand.goingTo());
    CHECK(eventually([&] { return !rig.hand.goingTo(); }));
    CHECK(separation(rig.mount.position(), to) < 0.01);
    CHECK(rig.mount.tracks());
    const auto before = rig.mount.direction();
    std::this_thread::sleep_for(500ms); // 20 s for the mount
    CHECK(rig.mount.direction().azimuth > before.azimuth + 0.03);
    CHECK(separation(rig.mount.position(), to) < 0.01);
}

TEST_CASE("without tracking it stays behind the sky") {
    Rig rig(at(40));
    rig.hand.setTracking(Tracking::Off);
    const auto before = rig.mount.position();
    std::this_thread::sleep_for(500ms);
    CHECK(separation(rig.mount.position(), before) > 0.03);
}

TEST_CASE("a GoTo it will not do is answered like any other") {
    auto o = at();
    SUBCASE("too high") {
        Rig rig(o);
        rig.hand.goTo(rig.towards(90, 89));
        CHECK_FALSE(rig.hand.goingTo());
    }
    SUBCASE("not aligned") {
        o.aligned = false;
        Rig rig(o);
        CHECK_FALSE(rig.hand.aligned());
        CHECK(rig.hand.direction().altitude == doctest::Approx(0));
        rig.hand.goTo(rig.towards(90, 40));
        CHECK_FALSE(rig.hand.goingTo());
        CHECK_FALSE(rig.mount.turning());
    }
}

TEST_CASE("a sync corrects a pointing error") {
    auto o = at(40);
    o.pointingError = {0.05, -0.4};
    Rig rig(o);
    const auto star = rig.towards(150, 45);
    rig.hand.goTo(star);
    CHECK(eventually([&] { return !rig.hand.goingTo(); }));
    CHECK(separation(rig.mount.position(), star) > 0.4);
    rig.hand.sync(rig.mount.position()); // as plate solving would find
    rig.hand.goTo(star);
    CHECK(eventually([&] { return !rig.hand.goingTo(); }));
    CHECK(separation(rig.mount.position(), star) < 0.01);
}

TEST_CASE("cancelling a GoTo does not stop the arrow buttons, stop() stops both") {
    Rig rig;
    rig.hand.goTo(rig.towards(10, 60));
    CHECK(rig.mount.turning());
    rig.hand.cancelGoTo();
    CHECK_FALSE(rig.mount.turning());
    rig.hand.move(Axis::Azimuth, 9);
    rig.hand.cancelGoTo();
    CHECK(rig.mount.turning());
    rig.hand.move(Axis::Altitude, -5);
    rig.hand.stop();
    CHECK_FALSE(rig.mount.turning());
}

TEST_CASE("a move upsets the tracking until it is switched on again") {
    Rig rig;
    CHECK(rig.mount.tracks());
    rig.hand.move(Axis::Altitude, 1);
    rig.hand.move(Axis::Altitude, 0);
    CHECK(rig.hand.tracking() == Tracking::AltAz); // as if nothing had happened
    CHECK_FALSE(rig.mount.tracks());
    rig.hand.setTracking(Tracking::AltAz);
    CHECK(rig.mount.tracks());
}

TEST_CASE("cable turns are counted") {
    Rig rig(at(100));
    rig.hand.move(Axis::Azimuth, 9);
    CHECK(eventually([&] { return rig.mount.azimuthTurned() > 400; }));
    rig.hand.stop();
    CHECK(rig.mount.direction().azimuth < 360);
}
}

TEST_SUITE("mount-faults") {

TEST_CASE("a lost or damaged answer to a question is asked for again") {
    Rig rig;
    for (const auto f : {Faults{.silent = 1}, Faults{.unanswered = 1}, Faults{.damaged = 1}}) {
        rig.mount.set(f);
        CHECK(separation(rig.hand.position(), rig.mount.position()) < 0.001);
    }
}

TEST_CASE("a late answer is never taken for the answer to the next question") {
    Rig rig;
    rig.mount.set({.late = 1, .lateBy = 250ms}); // we stop waiting after 100 ms
    int model = 0;
    try {
        model = rig.hand.model();
    } catch (const LinkError&) {
    }
    CHECK(rig.hand.aligned()); // the late 12 would read as "not aligned"
    CHECK(model == 12);
    CHECK(rig.hand.version() == Version{5, 31});
}

TEST_CASE("a command is not repeated by itself") {
    Rig rig;
    rig.mount.set({.unanswered = 1});
    CHECK_THROWS_AS(rig.hand.goTo(rig.towards(90, 50)), LinkError);
    CHECK(rig.mount.turning()); // so the caller has to look
    CHECK(rig.hand.goingTo());
    const auto r = rig.mount.received();
    CHECK(std::count(r.begin(), r.end(), 'r') == 1);
}

TEST_CASE("a stop gets through a lost answer, and says so if it cannot") {
    Rig rig;
    rig.hand.move(Axis::Azimuth, 5);
    rig.mount.set({.silent = 1});
    rig.hand.stop();
    CHECK_FALSE(rig.mount.turning());
    rig.hand.goTo(rig.towards(10, 60));
    rig.mount.set({.motorsGone = true});
    CHECK_THROWS_AS(rig.hand.stop(), LinkError);
    CHECK_FALSE(rig.mount.turning()); // the part that could be done was done
}

TEST_CASE("motors that do not answer are told apart from a silent hand control") {
    Rig rig;
    rig.mount.set({.motorsGone = true});
    CHECK_THROWS_AS(rig.hand.motorVersion(Axis::Azimuth), NoDevice);
    CHECK(rig.hand.model() == 12);
    rig.mount.set({.silent = 1'000});
    CHECK_THROWS_WITH_AS(rig.hand.model(), doctest::Contains("did not answer"), LinkError);
    rig.mount.set({.unplugged = true});
    CHECK_THROWS_WITH_AS(rig.hand.model(), doctest::Contains("unplugged"), LinkError);
}
}
