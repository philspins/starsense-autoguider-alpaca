#include "sim/simulator.hpp"
#include "ssag/client.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <thread>

using namespace ssag;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace {

double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

// The real delays, ten times shorter.
sim::Options quickSim() {
    sim::Options o;
    o.previewDelay = 16ms;
    o.rawDelay = 21ms;
    o.autoExposureLag = 60ms;
    o.gainLag = 100ms;
    o.heartbeat = 100ms;
    return o;
}

struct Rig {
    sim::Simulator sim;
    ClientOptions options;
    explicit Rig(sim::Options o = quickSim()) : sim(o) {
        sim.setStars({{930, 520, 400000}});
        sim.start();
        options.host = "127.0.0.1";
        options.port = sim.port();
        options.connectTimeout = 3000ms;
        options.replyTimeout = 300ms;
        options.autoExposureSettle = 150ms;
        options.gainSettle = 200ms;
        options.heartbeatTimeout = 1000ms;
        options.captureMargin = 2000ms;
    }
};

struct Point { double x, y; };
Point starIn(const Frame& f) {
    const auto it = std::max_element(f.pixels.begin(), f.pixels.end());
    const auto i = static_cast<int>(it - f.pixels.begin());
    const int bx = i % f.width, by = i / f.width;
    double sx = 0, sy = 0, sum = 0;
    for (int y = std::max(0, by - 5); y <= std::min(f.height - 1, by + 5); ++y)
        for (int x = std::max(0, bx - 5); x <= std::min(f.width - 1, bx + 5); ++x) {
            const double v = std::max(0.0, f.pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(f.width) + static_cast<std::size_t>(x)] - 1500.0);
            sx += v * x; sy += v * y; sum += v;
        }
    return {sx / sum, sy / sum};
}

template <class F>
std::optional<ErrorKind> failure(F f) {
    try { f(); } catch (const Error& e) { return e.kind; }
    return std::nullopt;
}

bool eventually(const std::function<bool()>& f) {
    for (const auto t = Clock::now(); since(t) < 3; std::this_thread::sleep_for(10ms))
        if (f()) return true;
    return false;
}

bool exposureIs(const Frame& f, std::int64_t us) { return std::abs(f.exposureUs - us) <= 60; }

} // namespace

TEST_SUITE("client-basic") {

TEST_CASE("a capture gives the usable image with the settings asked for") {
    Rig rig;
    Client c(rig.options);
    CHECK_FALSE(c.connected());
    c.connect();
    CHECK(c.connected());
    const auto f = c.capture({100'000, 20});
    CHECK(f.width == 1864);
    CHECK(f.height == 1032);
    CHECK(f.pixels.size() == 1864u * 1032u);
    CHECK(exposureIs(f, 100'000));
    CHECK(f.gain == 20);
    CHECK(*std::min_element(f.pixels.begin(), f.pixels.end()) > 0); // no empty border left
    const auto p = starIn(f);
    CHECK(p.x == doctest::Approx(930).epsilon(0.0005));
    CHECK(p.y == doctest::Approx(520).epsilon(0.0005));
}

TEST_CASE("disconnecting puts the settings back") {
    Rig rig;
    {
        Client c(rig.options);
        c.connect();
        CHECK(rig.sim.mode() == "LIVEVIEW");
        c.capture({50'000, 90});
        CHECK_FALSE(rig.sim.autoExposure());
    } // the destructor disconnects
    CHECK(rig.sim.mode() == "IDLE");
    CHECK(rig.sim.autoExposure());
    CHECK(eventually([&] { return rig.sim.clients() == 0; }));
}

TEST_CASE("manual settings are put back exactly") {
    Rig rig;
    rig.sim.changeFromWebPage(250'000, 33, false);
    Client c(rig.options);
    c.connect();
    c.capture({20'000, 5});
    c.disconnect();
    CHECK(rig.sim.gain() == 33);
    CHECK(std::abs(rig.sim.exposureUs() - 250'000) <= 60);
    CHECK_FALSE(rig.sim.autoExposure());
}

TEST_CASE("raw frames do not pile up in the SSAG's memory") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    for (int i = 0; i < 8; ++i) c.capture({10'000, 0});
    CHECK(rig.sim.storedRawFiles() <= 1);
}
}

TEST_SUITE("client-connect") {

TEST_CASE("an unanswered login is tried again, five times at most") {
    Rig rig;
    rig.options.connectTimeout = 500ms;
    std::vector<int> failed;
    rig.options.onConnectFailure = [&](int n, const std::string&) { failed.push_back(n); };
    SUBCASE("the second try is answered") {
        rig.sim.ignoreLogins(1);
        Client c(rig.options);
        c.connect();
        CHECK(rig.sim.logins() == 2);
        CHECK(failed == std::vector{1});
        CHECK(exposureIs(c.capture({10'000, 0}), 10'000));
    }
    SUBCASE("the fifth try is answered") {
        rig.sim.ignoreLogins(4);
        Client c(rig.options);
        c.connect();
        CHECK(rig.sim.logins() == 5);
        CHECK(exposureIs(c.capture({10'000, 0}), 10'000));
    }
    SUBCASE("none is answered") {
        rig.sim.ignoreLogins(100);
        Client c(rig.options);
        std::string message;
        try { c.connect(); } catch (const Error& e) { message = e.what(); }
        CHECK(message.find("did not answer") != std::string::npos);
        CHECK(message.find("tried 5 times") != std::string::npos);
        CHECK(failed == std::vector{1, 2, 3, 4, 5});
        std::this_thread::sleep_for(1s);
        CHECK(rig.sim.logins() == 5);
        rig.sim.ignoreLogins(0);
        c.connect(); // asking again works
        CHECK(c.connected());
    }
}

TEST_CASE("only an unanswered login is tried again") {
    Rig rig;
    SUBCASE("not a refused one") {
        rig.options.password = "nope";
        Client c(rig.options);
        CHECK(failure([&] { c.connect(); }) == ErrorKind::Connection);
    }
    SUBCASE("not while guiding") {
        rig.sim.setMode("AUTOGUIDING");
        Client c(rig.options);
        CHECK(failure([&] { c.connect(); }) == ErrorKind::Busy);
        CHECK(rig.sim.mode() == "AUTOGUIDING");
    }
    CHECK(rig.sim.logins() == 1);
}

TEST_CASE("the tries stop when told to") {
    Rig rig;
    rig.sim.ignoreLogins(100);
    Client c(rig.options);
    std::stop_source source;
    std::jthread later([&] { std::this_thread::sleep_for(300ms); source.request_stop(); });
    const auto t = Clock::now();
    CHECK(failure([&] { c.connect(source.get_token()); }) == ErrorKind::Aborted);
    CHECK(since(t) < 2);
}
}

TEST_SUITE("client-gain") {

TEST_CASE("a frame really has the gain its header says") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    const auto star = [](const Frame& f) { // all of the star's light, above the background beside it
        double sum = 0;
        for (int y = 516; y <= 524; ++y)
            for (int x = 926; x <= 934; ++x) {
                const auto i = static_cast<std::size_t>(y) * static_cast<std::size_t>(f.width) + static_cast<std::size_t>(x);
                sum += f.pixels[i] - 0.5 * (f.pixels[i - 20] + f.pixels[i + 20]);
            }
        return sum;
    };
    for (const bool fresh : {true, false})
        for (const std::int64_t us : {50'000, 200'000}) {
            double steady[2];
            for (const int i : {0, 1}) {
                c.capture({us, i ? 40 : 10, fresh});
                std::this_thread::sleep_for(400ms); // long past any delay
                steady[i] = star(c.capture({us, i ? 40 : 10, fresh}));
            }
            REQUIRE(steady[1] > 2 * steady[0]);
            for (int n = 0; n < 4; ++n) {
                std::this_thread::sleep_for(n * 37ms); // at different moments of an exposure
                CAPTURE(fresh); CAPTURE(us); CAPTURE(n);
                CHECK(star(c.capture({us, n % 2 ? 40 : 10, fresh})) == doctest::Approx(steady[n % 2]).epsilon(0.25));
            }
        }
}
}

TEST_SUITE("client-settings") {

TEST_CASE("every frame has the settings asked for, however they change") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    for (const CaptureRequest r : {CaptureRequest{5'000, 0}, {200'000, 0}, {5'000, 50}, {5'000, 50}, {200, 200}, {100'000, 7}}) {
        const auto f = c.capture(r);
        CHECK(exposureIs(f, r.exposureUs));
        CHECK(f.gain == r.gain);
    }
}

TEST_CASE("connecting does not wait for auto-exposure to settle, but the first frame does") {
    Rig rig;
    rig.options.autoExposureSettle = 1200ms;
    Client c(rig.options);
    const auto t = Clock::now();
    c.connect();
    CHECK(since(t) < 1);
    const auto f = c.capture({20'000, 3});
    CHECK(since(t) > 1.2);
    CHECK(exposureIs(f, 20'000));
    CHECK(f.gain == 3);
}

TEST_CASE("a late automatic change does not spoil a frame") {
    Rig rig;
    rig.options.autoExposureSettle = 0ms; // so that the late change lands on top of our settings
    Client c(rig.options);
    c.connect();
    for (int i = 0; i < 4; ++i) {
        const auto f = c.capture({20'000, 3});
        CHECK(exposureIs(f, 20'000));
        CHECK(f.gain == 3);
    }
}

TEST_CASE("changes made on the web page are undone") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    c.capture({20'000, 3});
    rig.sim.changeFromWebPage(300'000, 80, true);
    const auto f = c.capture({20'000, 3});
    CHECK(exposureIs(f, 20'000));
    CHECK(f.gain == 3);
    CHECK_FALSE(rig.sim.autoExposure());
}

TEST_CASE("impossible settings are refused before reaching the SSAG") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    for (const CaptureRequest r : {CaptureRequest{199, 0}, {5'000'001, 0}, {1000, -1}, {1000, 201}})
        CHECK(failure([&] { c.capture(r); }) == ErrorKind::Rejected);
    CHECK(exposureIs(c.capture({1000, 0}), 1000));
}
}

TEST_SUITE("client-timing") {

TEST_CASE("a fresh frame never shows the sky from before the request") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    c.capture({200'000, 0});
    double x = 930;
    for (const auto wait : {0ms, 50ms, 110ms, 170ms, 205ms}) { // different moments within an exposure
        std::this_thread::sleep_for(wait);
        rig.sim.moveStars(20, 0);
        x += 20;
        const auto f = c.capture({200'000, 0});
        CHECK(f.startedAfterRequest >= 0.05);
        CHECK(std::abs(starIn(f).x - x) < 0.5);
    }
}

TEST_CASE("overlapping frames come faster, and say when they started") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    const auto time = [&](bool fresh) {
        c.capture({300'000, 0, fresh});
        const auto t = Clock::now();
        double earliest = 1;
        for (int i = 0; i < 4; ++i) earliest = std::min(earliest, c.capture({300'000, 0, fresh}).startedAfterRequest);
        return std::pair(since(t) / 4, earliest);
    };
    const auto [fresh, freshStart] = time(true);
    const auto [overlap, overlapStart] = time(false);
    MESSAGE("seconds per 0.3 s frame: fresh " << fresh << ", overlapping " << overlap);
    CHECK(overlap < fresh * 0.75);
    CHECK(freshStart > 0);
    CHECK(overlapStart < 0);
}

TEST_CASE("a capture can be stopped at once") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    std::stop_source stop;
    std::jthread t([&] { std::this_thread::sleep_for(300ms); stop.request_stop(); });
    const auto start = Clock::now();
    CHECK(failure([&] { c.capture({5'000'000, 0}, stop.get_token()); }) == ErrorKind::Aborted);
    CHECK(since(start) < 0.6);
    CHECK(c.connected());
}

TEST_CASE("only one capture runs at a time") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    std::stop_source stop;
    std::jthread t([&] { failure([&] { c.capture({5'000'000, 0}, stop.get_token()); }); });
    std::this_thread::sleep_for(200ms);
    CHECK(failure([&] { c.capture({1000, 0}); }) == ErrorKind::Busy);
    stop.request_stop();
}

TEST_CASE("works at the real SSAG's own delays") {
    Rig rig{sim::Options{}};
    ClientOptions real;
    real.host = rig.options.host;
    real.port = rig.options.port;
    Client c(real);
    c.connect();
    const auto f = c.capture({500'000, 10});
    CHECK(exposureIs(f, 500'000));
    CHECK(f.gain == 10);
    CHECK(f.startedAfterRequest >= 0.05);
}
}

TEST_SUITE("client-faults") {

TEST_CASE("an SSAG that is guiding is left alone") {
    Rig rig;
    rig.sim.setMode("AUTOGUIDING");
    Client c(rig.options);
    CHECK(failure([&] { c.connect(); }) == ErrorKind::Busy);
    CHECK_FALSE(c.connected());
    CHECK(rig.sim.mode() == "AUTOGUIDING");
    CHECK(rig.sim.autoExposure());
}

TEST_CASE("guiding started during a session is left alone") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    c.capture({10'000, 0});
    rig.sim.setMode("AUTOGUIDING");
    CHECK(failure([&] { for (int i = 0; i < 20; ++i) c.capture({10'000, 0}); }) == ErrorKind::Busy);
    c.disconnect();
    CHECK(rig.sim.mode() == "AUTOGUIDING");
}

TEST_CASE("a missing SSAG or a wrong login is reported") {
    Rig rig;
    auto wrong = rig.options;
    wrong.password = "nope";
    Client a(wrong);
    CHECK(failure([&] { a.connect(); }) == ErrorKind::Connection);
    auto gone = rig.options;
    gone.connectTimeout = 500ms;
    rig.sim.stop();
    Client b(gone);
    const auto t = Clock::now();
    CHECK(failure([&] { b.connect(); }) == ErrorKind::Connection);
    CHECK(since(t) < 4.5); // five tries of 0.5 s, and the pauses between them
    CHECK(failure([&] { b.capture({1000, 0}); }) == ErrorKind::Connection);
}

TEST_CASE("commands ignored just after power-on are repeated") {
    Rig rig;
    rig.sim.ignoreCommands(2);
    Client c(rig.options);
    c.connect();
    CHECK(exposureIs(c.capture({10'000, 0}), 10'000));
}

TEST_CASE("a refused setting is reported") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    rig.sim.refuseCommands(1);
    CHECK(failure([&] { c.capture({10'000, 0}); }) == ErrorKind::Rejected);
    CHECK(exposureIs(c.capture({10'000, 0}), 10'000));
}

TEST_CASE("lost and damaged frames are asked for again") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    rig.sim.loseRawFrames(1);
    CHECK(exposureIs(c.capture({10'000, 0}), 10'000));
    rig.sim.corruptRawFrames(2);
    const auto f = c.capture({10'000, 0});
    CHECK(exposureIs(f, 10'000));
    CHECK(f.attempts == 3);
}

TEST_CASE("giving up on damaged frames takes a bounded time") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    rig.sim.corruptRawFrames(1'000'000);
    const auto t = Clock::now();
    CHECK(failure([&] { c.capture({10'000, 0}); }) == ErrorKind::BadFrame);
    CHECK(since(t) < 4);
}

TEST_CASE("a lost connection is noticed, and connecting again works") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    rig.sim.dropConnections();
    CHECK(eventually([&] { return !c.connected(); }));
    CHECK(failure([&] { c.capture({10'000, 0}); }) == ErrorKind::Connection);
    c.connect();
    CHECK(exposureIs(c.capture({10'000, 0}), 10'000));
}

TEST_CASE("an SSAG that goes silent is noticed") {
    Rig rig;
    Client c(rig.options);
    c.connect();
    rig.sim.goSilent(true);
    const auto t = Clock::now();
    CHECK(failure([&] { c.capture({5'000'000, 0}); }) == ErrorKind::Connection);
    CHECK(since(t) < 3);
    CHECK_FALSE(c.connected());
}
}
