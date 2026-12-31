#include "alpaca/camera.hpp"
#include "alpaca/discovery.hpp"
#include "alpaca/image.hpp"
#include "alpaca/page.hpp"
#include "alpaca/server.hpp"
#include "sim/simulator.hpp"

#include <doctest/doctest.h>
#include <ixwebsocket/IXHttpClient.h>
#include <ixwebsocket/IXUdpSocket.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <thread>

using namespace alpaca;
namespace sim = ssag::sim;
using namespace std::chrono_literals;
using json = nlohmann::json;
using Clock = std::chrono::steady_clock;

namespace {

double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

bool eventually(const std::function<bool()>& f, double seconds = 5) {
    for (const auto t = Clock::now(); since(t) < seconds; std::this_thread::sleep_for(5ms))
        if (f()) return true;
    return false;
}

std::uint32_t u32(const std::string& s, std::size_t at) {
    std::uint32_t v = 0;
    for (std::size_t i = 0; i < 4; ++i) v |= static_cast<std::uint32_t>(static_cast<unsigned char>(s[at + i])) << (8 * i);
    return v;
}
unsigned u16(const std::string& s, std::size_t at) {
    return static_cast<unsigned char>(s[at]) | static_cast<unsigned>(static_cast<unsigned char>(s[at + 1])) << 8;
}

sim::Options quickSim(int port = 0) {
    sim::Options o;
    o.port = port;
    o.previewDelay = 16ms;
    o.rawDelay = 21ms;
    o.autoExposureLag = 60ms;
    o.gainLag = 100ms;
    o.heartbeat = 100ms;
    return o;
}

struct Rig {
    std::unique_ptr<sim::Simulator> ssag;
    int ssagPort = 0;
    std::unique_ptr<Camera> camera;
    std::unique_ptr<Server> server;
    int savedGain = -1;

    explicit Rig(std::chrono::milliseconds recovery = 5000ms) {
        startSsag();
        CameraOptions c;
        c.ssag.host = "127.0.0.1";
        c.ssag.port = ssagPort;
        c.ssag.connectTimeout = 3000ms;
        c.ssag.replyTimeout = 300ms;
        c.ssag.autoExposureSettle = 150ms;
        c.ssag.gainSettle = 200ms;
        c.ssag.heartbeatTimeout = 1000ms;
        c.ssag.captureMargin = 2000ms;
        c.recovery = recovery;
        c.retryPause = 100ms;
        camera = std::make_unique<Camera>(c);
        ServerOptions s;
        s.port = 0;
        server = std::make_unique<Server>(std::vector{cameraApi(*camera, "test-id", [this](int g) { savedGain = g; })}, s);
    }
    void startSsag() {
        ssag = std::make_unique<sim::Simulator>(quickSim(ssagPort));
        ssag->setStars({{930, 520, 400000}});
        ssag->start();
        ssagPort = ssag->port();
    }

    static std::string path(const std::string& n) { return "/api/v1/camera/0/" + n; }
    json get(const std::string& n) {
        const auto r = server->handle("GET", path(n) + "?ClientID=1&ClientTransactionID=77", "", "application/json");
        REQUIRE(r.status == 200);
        return json::parse(r.body);
    }
    json put(const std::string& n, const std::string& body = "") {
        const auto r = server->handle("PUT", path(n), body + (body.empty() ? "" : "&") + "ClientID=1&ClientTransactionID=78", "");
        REQUIRE(r.status == 200);
        return json::parse(r.body);
    }
    json value(const std::string& n) {
        const auto j = get(n);
        INFO(n << ": " << j.dump());
        REQUIRE(j["ErrorNumber"] == 0);
        return j["Value"];
    }
    int error(const json& j) { return j["ErrorNumber"].get<int>(); }
    void connect() { REQUIRE(error(put("connected", "Connected=true")) == 0); }
    void expose(const std::string& seconds) {
        REQUIRE(error(put("startexposure", "Duration=" + seconds + "&Light=true")) == 0);
        REQUIRE(eventually([&] { return value("imageready") == true; }, 12));
    }
    std::string imageBytes() { return server->handle("GET", path("imagearray") + "?ClientTransactionID=9", "", "application/imagebytes").body; }
};

} // namespace

TEST_SUITE("alpaca-image") {

TEST_CASE("the binary image has the layout ASCOM defines") {
    const Image im{3, 2, {1, 2, 3, 4, 5, 65520}}; // rows: 1 2 3 / 4 5 65520
    const auto b = toImageBytes(im, 7, 8);
    REQUIRE(b.size() == 44 + 12);
    const std::uint32_t expected[] = {1, 0, 7, 8, 44, 2, 8, 2, 3, 2, 0};
    for (std::size_t i = 0; i < 11; ++i) CHECK(u32(b, i * 4) == expected[i]);
    const unsigned columns[] = {1, 4, 2, 5, 3, 65520}; // column by column
    for (std::size_t i = 0; i < 6; ++i) CHECK(u16(b, 44 + i * 2) == columns[i]);
}

TEST_CASE("the JSON image has the same content") {
    const auto j = json::parse(toImageJson({3, 2, {1, 2, 3, 4, 5, 65520}}, 7, 8));
    CHECK(j["Value"] == json::parse("[[1,4],[2,5],[3,65520]]"));
    CHECK(j["Type"] == 2);
    CHECK(j["Rank"] == 2);
    CHECK(j["ClientTransactionID"] == 7);
    CHECK(j["ErrorNumber"] == 0);
}

TEST_CASE("large images keep every pixel in place") {
    Image im{200, 131, {}};
    for (int i = 0; i < 200 * 131; ++i) im.pixels.push_back(static_cast<std::uint16_t>(i));
    const auto b = toImageBytes(im, 0, 0);
    bool same = true;
    for (std::size_t x = 0; x < 200; ++x)
        for (std::size_t y = 0; y < 131; ++y) same = same && u16(b, 44 + (x * 131 + y) * 2) == y * 200 + x;
    CHECK(same);
}

TEST_CASE("an error in binary form carries its message") {
    const auto b = errorImageBytes(0x40B, "no image", 5, 6);
    CHECK(u32(b, 4) == 0x40B);
    CHECK(b.substr(u32(b, 16)) == "no image");
}

TEST_CASE("cutting out a part") {
    const auto c = cut({0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}, 4, 1, 1, 2, 2);
    CHECK(c.width == 2);
    CHECK(c.pixels == std::vector<std::uint16_t>{5, 6, 9, 10});
}

TEST_CASE("discovery answers only Alpaca discovery messages") {
    CHECK(discoveryReply("alpacadiscovery1", 1234) == "{\"AlpacaPort\":1234}");
    CHECK(discoveryReply("alpacadiscovery1 later additions", 1) == "{\"AlpacaPort\":1}");
    for (const char* bad : {"", "alpacadiscovery", "alpacadiscoveryX", "Alpacadiscovery1", "hello"}) CHECK(discoveryReply(bad, 1).empty());
}
}

TEST_SUITE("alpaca-api") {

TEST_CASE("replies carry transaction numbers and numbers of the right kind") {
    Rig rig;
    const auto a = rig.get("name"), b = rig.get("name");
    CHECK(a["ClientTransactionID"] == 77);
    CHECK(b["ServerTransactionID"].get<int>() == a["ServerTransactionID"].get<int>() + 1);
    CHECK(a["ErrorMessage"] == "");
    CHECK(rig.value("interfaceversion") == 4);
    CHECK_FALSE(rig.put("connected", "Connected=true").contains("Value"));
}

TEST_CASE("requests that make no sense get status 400") {
    Rig rig;
    const auto status = [&](const char* m, const std::string& t, const std::string& b = "") { return rig.server->handle(m, t, b, "").status; };
    CHECK(status("GET", "/api/v1/camera/0/nonsense") == 400);
    CHECK(status("GET", "/api/v1/camera/1/name") == 400);
    CHECK(status("GET", "/api/v1/telescope/0/name") == 400);
    CHECK(status("GET", "/api/v2/camera/0/name") == 400);
    CHECK(status("GET", "/api/v1/camera/0/Name") == 400);
    CHECK(status("PUT", "/api/v1/camera/0/name") == 400);
    CHECK(status("DELETE", "/api/v1/camera/0/name") == 400);
    CHECK(status("PUT", "/api/v1/camera/0/connected") == 400);
    CHECK(status("PUT", "/api/v1/camera/0/connected", "Connected=maybe") == 400);
    CHECK(status("PUT", "/api/v1/camera/0/connected", "connected=true") == 400); // form names are case sensitive
    CHECK(status("PUT", "/api/v1/camera/0/startexposure", "Duration=1,5&Light=true") == 400);
    CHECK(status("GET", "/api/v1/camera/0/name?ClientID=-1") == 400);
    CHECK(status("GET", "/api/v1/camera/0/name?clientid=5&CLIENTTRANSACTIONID=6") == 200); // query names are not
}

TEST_CASE("a camera that is not connected says so") {
    Rig rig;
    CHECK(rig.value("connected") == false);
    CHECK(rig.value("connecting") == false);
    for (const char* n : {"cameraxsize", "gain", "imageready", "imagearray", "camerastate", "devicestate", "startx", "ccdtemperature"})
        CHECK(rig.error(rig.get(n)) == kNotConnected);
    CHECK(rig.error(rig.put("startexposure", "Duration=1&Light=true")) == kNotConnected);
}

TEST_CASE("properties") {
    Rig rig;
    rig.connect();
    CHECK(rig.value("cameraxsize") == 1864);
    CHECK(rig.value("cameraysize") == 1032);
    CHECK(rig.value("numx") == 1864);
    CHECK(rig.value("numy") == 1032);
    CHECK(rig.value("pixelsizex") == 2.9);
    CHECK(rig.value("exposuremax") == 5.0);
    CHECK(rig.value("gain") == 50);
    CHECK(rig.error(rig.put("gain", "Gain=120")) == 0);
    CHECK(rig.value("gain") == 120);
    CHECK(rig.error(rig.put("gain", "Gain=201")) == kInvalidValue);
    CHECK(rig.error(rig.put("binx", "BinX=2")) == kInvalidValue);
    CHECK(rig.error(rig.put("readoutmode", "ReadoutMode=2")) == kInvalidValue);
    CHECK(rig.error(rig.get("ccdtemperature")) == kNotImplemented);
    CHECK(rig.error(rig.get("percentcompleted")) == kInvalidOperation);
    CHECK(rig.error(rig.get("imagearray")) == kInvalidOperation);
    CHECK(rig.error(rig.get("lastexposureduration")) == kInvalidOperation);
    CHECK(rig.error(rig.put("action", "Action=x&Parameters=")) == kActionNotImplemented);
}

TEST_CASE("the setup page changes the starting gain") {
    Rig rig;
    const std::string at = "/setup/v1/camera/0/setup";
    const auto has = [](const std::string& s, const char* part) { return s.find(part) != std::string::npos; };
    const auto front = rig.server->handle("GET", "/setup", "", "");
    CHECK(front.status == 200);
    CHECK(has(front.body, "<title>Celestron Alpaca</title>"));
    CHECK(has(front.body, "Not connected"));
    CHECK(has(rig.server->handle("GET", "/management/v1/description", "", "").body, "\"ServerName\":\"Celestron Alpaca\""));
    CHECK(rig.server->handle("POST", at, "gain=90", "").body.find("Saved") != std::string::npos);
    CHECK(rig.savedGain == 90);
    rig.connect();
    CHECK(rig.value("gain") == 90);
    CHECK(rig.server->handle("POST", at, "gain=900", "").body.find("Nothing was changed") != std::string::npos);
    CHECK(rig.savedGain == 90);
}

TEST_CASE("text on the setup pages") {
    CHECK(page::sentence("lost <b> & \"gone\"") == "Lost &lt;b&gt; &amp; &quot;gone&quot;.");
    CHECK(page::sentence("Done.") == "Done.");
    CHECK(page::steps(0) == "0");
    CHECK(page::steps(999) == "999");
    CHECK(page::steps(42'806) == "42,806");
    CHECK(page::steps(-1'234'567) == "-1,234,567");
    CHECK(page::number(-0.04) == "0.0");
    CHECK(page::rotated(0.04) == "0.0°");
    CHECK(page::rotated(12.34) == "12.3° right");
    CHECK(page::rotated(-200) == "200.0° left");
    CHECK(page::travelScale(0, 0).find("nan") == std::string::npos);
}

TEST_CASE("each connection begins with the starting gain") {
    Rig rig;
    rig.connect();
    CHECK(rig.error(rig.put("gain", "Gain=0")) == 0);
    CHECK(rig.camera->startingGain() == 50);
    CHECK(rig.error(rig.put("connected", "Connected=false")) == 0);
    rig.connect();
    CHECK(rig.value("gain") == 50);
}

TEST_CASE("a second copy cannot share the port") {
    Rig rig;
    rig.server->start();
    ServerOptions same;
    same.port = rig.server->port();
    Server second({cameraApi(*rig.camera, "test-id")}, same);
    CHECK_THROWS_AS(second.start(), std::runtime_error);
}

TEST_CASE("works over the network, and can be discovered") {
    Rig rig;
    rig.server->start();
    ix::HttpClient http;
    const auto base = "http://127.0.0.1:" + std::to_string(rig.server->port());
    const auto args = http.createRequest();
    args->extraHeaders["Accept"] = "application/imagebytes";
    args->extraHeaders["Content-Type"] = "application/x-www-form-urlencoded";
    CHECK(json::parse(http.get(base + "/management/v1/configureddevices", args)->body)["Value"][0]["UniqueID"] == "test-id");
    CHECK(json::parse(http.put(base + "/api/v1/camera/0/connected", std::string("Connected=True"), args)->body)["ErrorNumber"] == 0);
    CHECK(json::parse(http.put(base + "/api/v1/camera/0/startexposure", std::string("Duration=0.01&Light=True"), args)->body)["ErrorNumber"] == 0);
    CHECK(eventually([&] { return rig.camera->imageReady(); }));
    const auto image = http.get(base + "/api/v1/camera/0/imagearray", args);
    CHECK(image->headers["Content-Type"] == "application/imagebytes");
    CHECK(image->body.size() == 44u + 1864 * 1032 * 2);
    CHECK(http.get(base + "/api/v1/camera/0/nonsense", args)->statusCode == 400);

    Discovery d(rig.server->port(), true, 32299);
    ix::UdpSocket udp;
    std::string why;
    REQUIRE(udp.init("127.0.0.1", 32299, why));
    udp.sendto("alpacadiscovery1");
    char reply[100];
    std::ptrdiff_t n = 0;
    CHECK(eventually([&] { n = udp.recvfrom(reply, sizeof reply); return n > 0; }));
    CHECK(json::parse(std::string(reply, static_cast<std::size_t>(std::max<std::ptrdiff_t>(n, 0))))["AlpacaPort"] == rig.server->port());
}
}

TEST_SUITE("alpaca-exposure") {

TEST_CASE("an exposure runs in the background and delivers its image") {
    Rig rig;
    rig.connect();
    const auto t = Clock::now();
    CHECK(rig.error(rig.put("startexposure", "Duration=0.5&Light=true")) == 0);
    CHECK(since(t) < 0.2);
    CHECK(rig.value("imageready") == false);
    CHECK(rig.value("camerastate") == 2);
    CHECK(rig.value("percentcompleted").get<int>() < 60);
    CHECK(rig.error(rig.put("startexposure", "Duration=0.5&Light=true")) == kInvalidOperation);
    CHECK(eventually([&] { return rig.value("imageready") == true; }));
    CHECK(rig.value("camerastate") == 0);
    CHECK(rig.value("lastexposureduration").get<double>() == doctest::Approx(0.5).epsilon(0.001));
    CHECK(rig.value("lastexposurestarttime").get<std::string>().size() == 23);
    const auto b = rig.imageBytes();
    CHECK(u32(b, 4) == 0);
    CHECK(u32(b, 8) == 9);
    CHECK(u32(b, 32) == 1864);
    CHECK(u32(b, 36) == 1032);
    // The star is where the simulator put it, counted column by column.
    std::size_t best = 0;
    for (std::size_t i = 0; i < 1864u * 1032u; ++i)
        if (u16(b, 44 + i * 2) > u16(b, 44 + best * 2)) best = i;
    CHECK(std::abs(static_cast<int>(best / 1032) - 930) <= 2);
    CHECK(std::abs(static_cast<int>(best % 1032) - 520) <= 2);
}

TEST_CASE("part of the image") {
    Rig rig;
    rig.connect();
    for (const char* p : {"startx StartX=900", "starty StartY=500", "numx NumX=64", "numy NumY=40"}) {
        const std::string s = p;
        rig.put(s.substr(0, s.find(' ')), s.substr(s.find(' ') + 1));
    }
    rig.expose("0.05");
    const auto j = rig.get("imagearray");
    CHECK(j["Value"].size() == 64);
    CHECK(j["Value"][0].size() == 40);
    CHECK(j["Value"][30][20].get<int>() > 5000); // the star
    CHECK(j["Value"][2][2].get<int>() < 3000);
}

TEST_CASE("an area that does not fit is refused, with the reason") {
    Rig rig;
    rig.connect();
    for (const char* p : {"startx StartX=-1", "startx StartX=1864", "numx NumX=1865", "numx NumX=0", "numx NumX=2147483647"}) {
        const std::string s = p;
        rig.put("startx", "StartX=0");
        rig.put("numx", "NumX=1864");
        CHECK(rig.error(rig.put(s.substr(0, s.find(' ')), s.substr(s.find(' ') + 1))) == 0);
        const auto j = rig.put("startexposure", "Duration=0.01&Light=true");
        CHECK(rig.error(j) == kInvalidValue);
        CHECK(j["ErrorMessage"].get<std::string>().find("NumX") != std::string::npos);
    }
}

TEST_CASE("exposure limits") {
    Rig rig;
    rig.connect();
    CHECK(rig.error(rig.put("startexposure", "Duration=-1&Light=true")) == kInvalidValue);
    CHECK(rig.error(rig.put("startexposure", "Duration=5.1&Light=true")) == kInvalidValue);
    CHECK(rig.error(rig.put("startexposure", "Duration=0&Light=true")) == kInvalidValue);
    CHECK(rig.error(rig.put("startexposure", "Duration=0&Light=false")) == 0); // a bias frame
    CHECK(eventually([&] { return rig.value("imageready") == true; }));
}

TEST_CASE("stopping an exposure") {
    Rig rig;
    rig.connect();
    CHECK(rig.error(rig.put("abortexposure")) == 0); // nothing to stop is not an error
    rig.put("startexposure", "Duration=5&Light=true");
    std::this_thread::sleep_for(100ms);
    const auto t = Clock::now();
    CHECK(rig.error(rig.put("abortexposure")) == 0);
    CHECK(since(t) < 0.5);
    CHECK(rig.value("camerastate") == 0);
    CHECK(rig.value("imageready") == false);
    CHECK(rig.error(rig.put("stopexposure")) == kNotImplemented);
    rig.expose("0.01");
}
}

TEST_SUITE("alpaca-link") {

TEST_CASE("connecting in the background") {
    Rig rig;
    CHECK(rig.error(rig.put("connect")) == 0);
    CHECK(rig.value("connecting") == true);
    CHECK(eventually([&] { return rig.value("connecting") == false; }));
    CHECK(rig.value("connected") == true);
    CHECK(rig.error(rig.put("disconnect")) == 0);
    CHECK(eventually([&] { return rig.value("connecting") == false; }));
    CHECK(rig.value("connected") == false);
    CHECK(rig.ssag->mode() == "IDLE");
}

TEST_CASE("connecting while the SSAG is guiding fails with the reason") {
    Rig rig;
    rig.ssag->setMode("AUTOGUIDING");
    const auto j = rig.put("connected", "Connected=true");
    CHECK(rig.error(j) == kInvalidOperation);
    CHECK(j["ErrorMessage"].get<std::string>().find("guiding") != std::string::npos);
    rig.put("connect");
    CHECK(eventually([&] { return rig.error(rig.get("connecting")) != 0; }));
    CHECK(rig.value("connected") == false);
    rig.ssag->setMode("IDLE");
    rig.connect(); // and it works once guiding has stopped
}

TEST_CASE("disconnecting during an exposure") {
    Rig rig;
    rig.connect();
    rig.put("startexposure", "Duration=5&Light=true");
    const auto t = Clock::now();
    CHECK(rig.error(rig.put("connected", "Connected=false")) == 0);
    CHECK(since(t) < 1);
    CHECK(rig.ssag->mode() == "IDLE");
}

TEST_CASE("an SSAG that restarts during an exposure only delays it") {
    Rig rig(10'000ms);
    rig.connect();
    rig.expose("0.05");
    rig.put("startexposure", "Duration=0.5&Light=true");
    std::this_thread::sleep_for(100ms);
    rig.ssag.reset();
    std::this_thread::sleep_for(700ms);
    CHECK(rig.value("imageready") == false);
    rig.startSsag();
    CHECK(eventually([&] { return rig.value("imageready") == true; }, 12));
    CHECK(rig.value("lastexposureduration").get<double>() == doctest::Approx(0.5).epsilon(0.001));
}

TEST_CASE("an SSAG that does not come back is reported") {
    Rig rig(500ms);
    rig.connect();
    rig.put("startexposure", "Duration=0.5&Light=true");
    rig.ssag.reset();
    json j;
    CHECK(eventually([&] { return rig.error(j = rig.get("imageready")) != 0; }, 10));
    CHECK(rig.error(j) == kDriverError);
    CHECK(rig.value("camerastate") == 5);
    CHECK(rig.value("connected") == false);
    rig.startSsag();
    rig.connect();
    CHECK(rig.value("camerastate") == 0);
    rig.expose("0.01");
}
}
