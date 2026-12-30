#include "alpaca/server.hpp"

#include <ixwebsocket/IXHttpServer.h>
#include <ixwebsocket/IXNetSystem.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <vector>

#ifndef SSAG_ALPACA_VERSION
#define SSAG_ALPACA_VERSION "0.0"
#endif

namespace alpaca {
namespace {

using json = nlohmann::json;

const std::string kName = "StarSense Autoguider";
const std::string kDevicePrefix = "/api/v1/camera/0/";
const std::string kSetupPath = "/setup/v1/camera/0/setup";

// The request itself is wrong. Alpaca wants plain text and status 400, not an ASCOM error.
struct BadRequest : std::runtime_error { using std::runtime_error::runtime_error; };

std::string lower(std::string s) {
    for (auto& c : s)
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    return s;
}

std::string urlDecode(std::string_view s) {
    const auto hex = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; };
    std::string out;
    for (std::size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '%' && i + 2 < s.size() && hex(s[i + 1]) >= 0 && hex(s[i + 2]) >= 0) {
            out += static_cast<char>(hex(s[i + 1]) * 16 + hex(s[i + 2]));
            i += 2;
        } else {
            out += s[i] == '+' ? ' ' : s[i];
        }
    }
    return out;
}

template <class T>
std::optional<T> parseNumber(std::string_view s) {
    if (s.starts_with('+')) s.remove_prefix(1);
    T v{};
    const auto [end, error] = std::from_chars(s.data(), s.data() + s.size(), v);
    if (error != std::errc{} || end != s.data() + s.size()) return std::nullopt;
    return v;
}

class Parameters {
public:
    // Names in a URL may use any case. Names in a form must be spelled exactly.
    Parameters(std::string_view text, bool exact) : exact_(exact) {
        while (!text.empty()) {
            const auto end = text.find('&');
            const auto item = text.substr(0, end);
            const auto eq = item.find('=');
            auto key = urlDecode(item.substr(0, eq));
            if (!key.empty()) values_[exact ? key : lower(key)] = eq == std::string_view::npos ? "" : urlDecode(item.substr(eq + 1));
            if (end == std::string_view::npos) break;
            text.remove_prefix(end + 1);
        }
    }
    std::optional<std::string> find(const std::string& key) const {
        const auto it = values_.find(exact_ ? key : lower(key));
        return it == values_.end() ? std::nullopt : std::optional(it->second);
    }
    std::string text(const std::string& key) const {
        const auto v = find(key);
        if (!v) throw BadRequest("missing parameter: " + key);
        return *v;
    }
    template <class T>
    T number(const std::string& key) const {
        const auto v = parseNumber<T>(text(key));
        if (!v) throw BadRequest("not a valid number: " + key);
        return *v;
    }
    bool boolean(const std::string& key) const {
        const auto v = lower(text(key));
        if (v != "true" && v != "false") throw BadRequest("must be true or false: " + key);
        return v == "true";
    }
    std::uint32_t id(const std::string& key) const {
        const auto v = find(key);
        if (!v) return 0;
        const auto n = parseNumber<std::uint32_t>(*v);
        if (!n) throw BadRequest("not a valid number: " + key);
        return *n;
    }

private:
    bool exact_;
    std::map<std::string, std::string> values_;
};

// Windows lets two programs listen on one port if both allow address reuse, as the web library does.
// Requests would then reach either of them, so check that nobody else has the port.
bool portIsFree([[maybe_unused]] const std::string& host, [[maybe_unused]] int port) {
#ifdef _WIN32
    const SOCKET s = ::socket(AF_INET, SOCK_STREAM, 0);
    if (s == INVALID_SOCKET) return false;
    const BOOL yes = TRUE;
    ::setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&yes), sizeof yes);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<u_short>(port));
    a.sin_addr.s_addr = ::inet_addr(host.c_str());
    const bool ok = ::bind(s, reinterpret_cast<const sockaddr*>(&a), sizeof a) == 0;
    ::closesocket(s);
    return ok;
#else
    return true; // elsewhere, listening fails by itself
#endif
}

std::string page(const std::string& body) {
    return "<!doctype html><html lang=\"en\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width\">"
           "<title>StarSense Autoguider camera</title><style>body{font:16px/1.5 system-ui,sans-serif;max-width:38rem;margin:2rem auto;padding:0 1rem;"
           "background:#16181d;color:#e4e4e4}a{color:#ff9d6b}input,button{font:inherit;padding:.3rem .6rem}</style></head><body>" + body + "</body></html>";
}

} // namespace

struct Server::Impl {
    Impl(Camera& c, ServerOptions o) : camera(c), options(std::move(o)), http(options.port, options.host, 64, 64) { addMethods(); }

    Camera& camera;
    const ServerOptions options;
    ix::HttpServer http;
    std::atomic<std::uint32_t> transactions{0};

    using Get = std::function<json()>;
    using Put = std::function<json(const Parameters&)>; // null when there is no value to return
    std::map<std::string, Get> gets;
    std::map<std::string, Put> puts;

    void addMethods() {
        const auto online = [this] {
            if (!camera.connected()) throw DeviceError(kNotConnected, "the camera is not connected");
        };
        const auto fixed = [online](json v) { return [online, v] { online(); return v; }; };
        const auto missing = [](const std::string& what) { return DeviceError(kNotImplemented, what + " is not available on this camera"); };

        // Common to every ASCOM device.
        gets["name"] = [] { return json(kName); };
        gets["description"] = [] { return json("Celestron StarSense Autoguider"); };
        gets["driverinfo"] = [] { return json("StarSense Autoguider Alpaca bridge " SSAG_ALPACA_VERSION ". Uses the autoguider's own web interface; not made by Celestron."); };
        gets["driverversion"] = [] { return json(SSAG_ALPACA_VERSION); };
        gets["interfaceversion"] = [] { return json(4); };
        gets["supportedactions"] = [] { return json::array(); };
        gets["connected"] = [this] { return json(camera.connected()); };
        gets["connecting"] = [this] { return json(camera.connecting()); };
        gets["devicestate"] = [this, online] {
            online();
            json list = json::array();
            const auto add = [&](const char* name, const json& v) { list.push_back({{"Name", name}, {"Value", v}}); };
            add("CameraState", static_cast<int>(camera.state()));
            try {
                add("ImageReady", camera.imageReady());
            } catch (const DeviceError&) {
                // Only known values belong in this list, and after a failed exposure this one is not.
            }
            if (const auto p = camera.percentCompleted()) add("PercentCompleted", *p);
            return list;
        };
        puts["connected"] = [this](const Parameters& p) {
            p.boolean("Connected") ? camera.connect() : camera.disconnect();
            return json();
        };
        puts["connect"] = [this](const Parameters&) { camera.beginConnect(); return json(); };
        puts["disconnect"] = [this](const Parameters&) { camera.beginDisconnect(); return json(); };
        puts["action"] = [](const Parameters& p) -> json {
            p.text("Parameters");
            throw DeviceError(kActionNotImplemented, "there is no action called " + p.text("Action"));
        };
        for (const std::string n : {"commandblind", "commandbool", "commandstring"})
            puts[n] = [missing, n](const Parameters& p) -> json { p.text("Command"); p.boolean("Raw"); throw missing(n); };

        // What the camera is.
        gets["cameraxsize"] = fixed(Camera::kWidth);
        gets["cameraysize"] = fixed(Camera::kHeight);
        gets["pixelsizex"] = gets["pixelsizey"] = fixed(Camera::kPixelMicrons);
        gets["sensorname"] = fixed("IMX462");
        gets["sensortype"] = fixed(0); // monochrome
        gets["maxadu"] = fixed(ssag::kSaturated);
        gets["exposuremin"] = fixed(ssag::kMinExposureUs / 1e6);
        gets["exposuremax"] = fixed(ssag::kMaxExposureUs / 1e6);
        gets["exposureresolution"] = fixed(Camera::kExposureStep);
        gets["maxbinx"] = gets["maxbiny"] = fixed(1);
        gets["gainmin"] = fixed(ssag::kMinGain);
        gets["gainmax"] = fixed(ssag::kMaxGain);
        gets["readoutmodes"] = fixed(Camera::readoutModes());
        gets["canabortexposure"] = fixed(true);
        for (const std::string n : {"canasymmetricbin", "canfastreadout", "cangetcoolerpower", "canpulseguide", "cansetccdtemperature", "canstopexposure", "hasshutter"})
            gets[n] = fixed(false);

        // What it does not have.
        for (const std::string n : {"bayeroffsetx", "bayeroffsety", "ccdtemperature", "cooleron", "coolerpower", "electronsperadu", "fastreadout",
                                    "fullwellcapacity", "gains", "heatsinktemperature", "ispulseguiding", "offset", "offsetmax", "offsetmin", "offsets",
                                    "setccdtemperature", "subexposureduration"})
            gets[n] = [online, missing, n]() -> json { online(); throw missing(n); };
        const auto refuse = [&](const std::string& n, std::function<void(const Parameters&)> check) {
            puts[n] = [online, missing, n, check](const Parameters& p) -> json { check(p); online(); throw missing(n); };
        };
        refuse("cooleron", [](const Parameters& p) { p.boolean("CoolerOn"); });
        refuse("fastreadout", [](const Parameters& p) { p.boolean("FastReadout"); });
        refuse("offset", [](const Parameters& p) { p.number<int>("Offset"); });
        refuse("setccdtemperature", [](const Parameters& p) { p.number<double>("SetCCDTemperature"); });
        refuse("subexposureduration", [](const Parameters& p) { p.number<double>("SubExposureDuration"); });
        refuse("pulseguide", [](const Parameters& p) { p.number<int>("Direction"); p.number<int>("Duration"); });
        refuse("stopexposure", [](const Parameters&) {});

        // Settings.
        gets["gain"] = [this] { return json(camera.gain()); };
        puts["gain"] = [this](const Parameters& p) { camera.setGain(p.number<int>("Gain")); return json(); };
        gets["readoutmode"] = [this] { return json(camera.readoutMode()); };
        puts["readoutmode"] = [this](const Parameters& p) { camera.setReadoutMode(p.number<int>("ReadoutMode")); return json(); };
        gets["binx"] = gets["biny"] = [this] { return json(camera.binning()); };
        puts["binx"] = [this](const Parameters& p) { camera.setBinning(p.number<int>("BinX")); return json(); };
        puts["biny"] = [this](const Parameters& p) { camera.setBinning(p.number<int>("BinY")); return json(); };
        const auto area = [this](const std::string& name, int Camera::Area::* field) {
            gets[lower(name)] = [this, field] { return json(camera.area().*field); };
            puts[lower(name)] = [this, name, field](const Parameters& p) { camera.setArea(field, p.number<int>(name)); return json(); };
        };
        area("StartX", &Camera::Area::x);
        area("StartY", &Camera::Area::y);
        area("NumX", &Camera::Area::w);
        area("NumY", &Camera::Area::h);

        // Exposures. The image itself is handled separately, because of its size.
        puts["startexposure"] = [this](const Parameters& p) {
            const auto seconds = p.number<double>("Duration");
            camera.startExposure(seconds, p.boolean("Light"));
            return json();
        };
        puts["abortexposure"] = [this](const Parameters&) { camera.abortExposure(); return json(); };
        gets["camerastate"] = [this] { return json(static_cast<int>(camera.state())); };
        gets["imageready"] = [this] { return json(camera.imageReady()); };
        gets["percentcompleted"] = [this] {
            const auto p = camera.percentCompleted();
            if (!p) throw DeviceError(kInvalidOperation, "no exposure is running");
            return json(*p);
        };
        gets["lastexposureduration"] = [this] { return json(camera.lastExposureSeconds()); };
        gets["lastexposurestarttime"] = [this] { return json(camera.lastExposureStart()); };
    }

    static Reply jsonReply(const json& value, std::uint32_t client, std::uint32_t server, int error = 0, const std::string& message = {}) {
        json j{{"ClientTransactionID", client}, {"ServerTransactionID", server}, {"ErrorNumber", error}, {"ErrorMessage", message}};
        if (!value.is_null()) j["Value"] = value;
        // Messages can contain text from the operating system in some other encoding.
        return {200, "application/json; charset=utf-8", j.dump(-1, ' ', false, json::error_handler_t::replace)};
    }

    Reply device(const std::string& method, const std::string& name, const Parameters& p, const std::string& accept) {
        const bool image = method == "GET" && (name == "imagearray" || name == "imagearrayvariant");
        const auto get = gets.find(name);
        const auto put = puts.find(name);
        if (!image && (method == "GET" ? get == gets.end() : put == puts.end()))
            throw BadRequest("the camera has no " + method + " method called " + name);
        p.id("ClientID"); // unused, but must be valid
        const auto client = p.id("ClientTransactionID");
        const auto server = ++transactions;
        const bool binary = image && lower(accept).find("application/imagebytes") != std::string::npos;
        try {
            if (image) {
                const auto im = camera.image();
                return binary ? Reply{200, "application/imagebytes", toImageBytes(*im, client, server)}
                              : Reply{200, "application/json; charset=utf-8", toImageJson(*im, client, server)};
            }
            return jsonReply(method == "GET" ? get->second() : put->second(p), client, server);
        } catch (const DeviceError& e) {
            if (binary) return {200, "application/imagebytes", errorImageBytes(e.number, e.what(), client, server)};
            return jsonReply(nullptr, client, server, e.number, e.what());
        }
    }

    Reply management(const std::string& path, const Parameters& p) {
        json v;
        if (path == "/management/apiversions") v = json::array({1});
        else if (path == "/management/v1/description")
            v = {{"ServerName", "StarSense Autoguider Alpaca bridge"}, {"Manufacturer", "Independent open-source project"},
                 {"ManufacturerVersion", SSAG_ALPACA_VERSION}, {"Location", ""}};
        else if (path == "/management/v1/configureddevices")
            v = json::array({{{"DeviceName", kName}, {"DeviceType", "Camera"}, {"DeviceNumber", 0}, {"UniqueID", options.uniqueId}}});
        else throw BadRequest("unknown management request");
        return jsonReply(v, p.id("ClientTransactionID"), ++transactions);
    }

    Reply setup(const std::string& method, const std::string& body) {
        std::string note;
        if (method != "GET") {
            const int gain = Parameters(body, true).number<int>("gain");
            if (gain < ssag::kMinGain || gain > ssag::kMaxGain) {
                note = "<p><strong>Gain must be 0 to 200. Nothing was changed.</strong></p>";
            } else {
                camera.setStartingGain(gain);
                if (options.saveGain) options.saveGain(gain);
                note = "<p><strong>Saved.</strong></p>";
            }
        }
        return {200, "text/html; charset=utf-8", page(
            "<h1>Camera setup</h1>" + note + "<form method=\"post\" action=\"" + kSetupPath + "\"><p><label>Gain, 0 to 200: "
            "<input name=\"gain\" type=\"number\" min=\"0\" max=\"200\" required value=\"" + std::to_string(camera.startingGain()) +
            "\"></label> <button>Save</button></p></form><p>Used by programs that do not set the gain themselves, such as PHD2. Every 20 steps "
            "make stars twice as bright, up to 100, with more noise and brighter stars overexposed. It takes effect at the next exposure.</p><p><a href=\"/setup\">Back</a></p>")};
    }

    Reply frontPage() {
        return {200, "text/html; charset=utf-8", page(
            "<h1>StarSense Autoguider camera</h1><p>Alpaca bridge version " SSAG_ALPACA_VERSION ", an independent open-source project.</p><p>The camera is <strong>" +
            std::string(camera.connected() ? "connected" : "not connected") + "</strong>.</p><p><a href=\"" + kSetupPath + "\">Camera setup</a></p>"
            "<p>While it is in use, keep the autoguider's own web page closed and do not start guiding from the hand control.</p>")};
    }

    Reply route(const std::string& method, const std::string& target, const std::string& body, const std::string& accept) {
        const auto q = target.find('?');
        const auto path = target.substr(0, q);
        const auto query = q == std::string::npos ? std::string() : target.substr(q + 1);
        if (path == kSetupPath && (method == "GET" || method == "POST")) return setup(method, body);
        if (method == "GET" && (path == "/" || path == "/setup")) return frontPage();
        if (method != "GET" && method != "PUT") throw BadRequest("only GET and PUT are supported");
        const Parameters p(method == "GET" ? query : body, method == "PUT");
        if (method == "GET" && path.starts_with("/management/")) return management(path, p);
        if (path.starts_with(kDevicePrefix)) return device(method, path.substr(kDevicePrefix.size()), p, accept);
        throw BadRequest("unknown address: the only device here is /api/v1/camera/0");
    }
};

Server::Server(Camera& c, ServerOptions o) {
    static const bool network = ix::initNetSystem();
    (void)network;
    impl_ = std::make_unique<Impl>(c, std::move(o));
}
Server::~Server() { impl_->http.stop(); }
int Server::port() const { return impl_->http.getPort(); }

Reply Server::handle(const std::string& method, const std::string& target, const std::string& body, const std::string& accept) {
    try {
        return impl_->route(method, target, body, accept);
    } catch (const BadRequest& e) {
        return {400, "text/plain; charset=utf-8", e.what()};
    } catch (const std::exception& e) {
        return {500, "text/plain; charset=utf-8", e.what()};
    }
}

void Server::start() {
    impl_->http.disablePerMessageDeflate();
    impl_->http.setOnConnectionCallback([this](ix::HttpRequestPtr r, std::shared_ptr<ix::ConnectionState>) {
        const auto began = std::chrono::steady_clock::now();
        const auto accept = r->headers.find("Accept");
        auto reply = handle(r->method, r->uri, r->body, accept == r->headers.end() ? "" : accept->second);
        if (impl_->options.log) {
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - began).count();
            impl_->options.log(r->method + " " + r->uri + (r->body.empty() ? "" : "  " + r->body.substr(0, 200)) + "  -> " + std::to_string(reply.status) + " " +
                               (reply.type.starts_with("application/json") || reply.status != 200 ? reply.body.substr(0, 200) : std::to_string(reply.body.size()) + " bytes") +
                               "  (" + std::to_string(ms) + " ms)");
        }
        ix::WebSocketHttpHeaders headers;
        headers["Content-Type"] = reply.type;
        headers["Cache-Control"] = "no-store";
        return std::make_shared<ix::HttpResponse>(reply.status, reply.status == 200 ? "OK" : reply.status == 400 ? "Bad Request" : "Internal Server Error",
                                                  ix::HttpErrorCode::Ok, headers, std::move(reply.body));
    });
    const auto port = std::to_string(impl_->options.port);
    if (!portIsFree(impl_->options.host, impl_->options.port))
        throw std::runtime_error("port " + port + " is already in use, perhaps by another copy of this program");
    const auto [ok, why] = impl_->http.listen();
    if (!ok) throw std::runtime_error("cannot start the Alpaca server on port " + port + ": " + why);
    impl_->http.start();
}

} // namespace alpaca
