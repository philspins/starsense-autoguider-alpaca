#include "alpaca/server.hpp"
#include "alpaca/page.hpp"

#include <ixwebsocket/IXHttpServer.h>
#include <ixwebsocket/IXNetSystem.h>

#include <atomic>
#include <chrono>
#include <stdexcept>

namespace alpaca {

using json = nlohmann::json;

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

namespace {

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

} // namespace

struct Server::Impl {
    Impl(std::vector<DeviceApi> d, ServerOptions o) : devices(std::move(d)), options(std::move(o)), http(options.port, options.host, 64, 64) {}

    const std::vector<DeviceApi> devices;
    const ServerOptions options;
    ix::HttpServer http;
    std::atomic<std::uint32_t> transactions{0};

    static std::string setupAddress(const DeviceApi& d) { return "/setup/v1/" + d.type + "/0/setup"; }

    static Reply jsonReply(const json& value, std::uint32_t client, std::uint32_t server, int error = 0, const std::string& message = {}) {
        json j{{"ClientTransactionID", client}, {"ServerTransactionID", server}, {"ErrorNumber", error}, {"ErrorMessage", message}};
        if (!value.is_null()) j["Value"] = value;
        // Messages can contain text from the operating system in some other encoding.
        return {200, "application/json; charset=utf-8", j.dump(-1, ' ', false, json::error_handler_t::replace)};
    }

    Reply device(const DeviceApi& d, const std::string& method, const std::string& name, const Parameters& p, const std::string& accept) {
        const bool image = d.image && method == "GET" && (name == "imagearray" || name == "imagearrayvariant");
        const auto get = d.gets.find(name);
        const auto query = d.queries.find(name);
        const auto put = d.puts.find(name);
        if (!image && (method == "GET" ? get == d.gets.end() && query == d.queries.end() : put == d.puts.end()))
            throw BadRequest("the " + d.type + " has no " + method + " method called " + name);
        p.id("ClientID"); // unused, but must be valid
        const auto client = p.id("ClientTransactionID");
        const auto server = ++transactions;
        const bool binary = image && lower(accept).find("application/imagebytes") != std::string::npos;
        try {
            if (image) {
                const auto im = d.image();
                return binary ? Reply{200, "application/imagebytes", toImageBytes(*im, client, server)}
                              : Reply{200, "application/json; charset=utf-8", toImageJson(*im, client, server)};
            }
            return jsonReply(method != "GET" ? put->second(p) : get != d.gets.end() ? get->second() : query->second(p), client, server);
        } catch (const DeviceError& e) {
            if (binary) return {200, "application/imagebytes", errorImageBytes(e.number, e.what(), client, server)};
            return jsonReply(nullptr, client, server, e.number, e.what());
        }
    }

    Reply management(const std::string& path, const Parameters& p) {
        json v;
        if (path == "/management/apiversions") v = json::array({1});
        else if (path == "/management/v1/description")
            v = {{"ServerName", kAppName}, {"Manufacturer", "Independent open-source project"},
                 {"ManufacturerVersion", SSAG_ALPACA_VERSION}, {"Location", ""}};
        else if (path == "/management/v1/configureddevices")
            for (v = json::array(); const auto& d : devices) {
                auto type = d.type;
                type[0] = static_cast<char>(type[0] - 'a' + 'A');
                v.push_back({{"DeviceName", d.name}, {"DeviceType", type}, {"DeviceNumber", 0}, {"UniqueID", d.uniqueId}});
            }
        else throw BadRequest("unknown management request");
        return jsonReply(v, p.id("ClientTransactionID"), ++transactions);
    }

    Reply frontPage() {
        std::string list;
        for (const auto& d : devices) {
            const bool on = d.connected();
            std::string doing;
            try {
                if (on && d.summary) doing = page::sentence(d.summary());
            } catch (const DeviceError& e) {
                doing = page::sentence(e.what());
            }
            list += "<li><a href=\"" + setupAddress(d) + "\"><span class=\"name\">" + d.name + "</span><span class=\"state" + (on ? " on\">Connected" : "\">Not connected") + "</span>" +
                    (doing.empty() ? "" : "<span class=\"hint\">" + doing + "</span>") + "</a></li>";
        }
        return html(page::whole(kAppName, {}, "", "<h1>" + kAppName + "</h1><p class=\"lead\">Celestron devices for N.I.N.A., PHD2 and other astronomy programs.</p>" +
                                                      page::live("devices", "<ul class=\"devices\">" + list + "</ul>") +
                                                      "<p>To use a device, choose it by this name in your astronomy program and connect it there. Open one here for its settings.</p>"));
    }
    Reply devicePage(const DeviceApi& device, const std::string& body) {
        std::vector<page::Link> links;
        for (const auto& d : devices) links.push_back({setupAddress(d), d.label});
        return html(page::whole(device.label + " | " + kAppName, links, setupAddress(device), body));
    }
    static Reply html(std::string text) { return {200, "text/html; charset=utf-8", std::move(text)}; }

    Reply route(const std::string& method, const std::string& target, const std::string& body, const std::string& accept) {
        const auto q = target.find('?');
        const auto path = target.substr(0, q);
        const auto query = q == std::string::npos ? std::string() : target.substr(q + 1);
        if (method == "GET" || method == "POST")
            for (const auto& d : devices)
                if (path == setupAddress(d)) return devicePage(d, d.setup(method == "POST" ? &body : nullptr, path));
        if (method == "GET" && (path == "/" || path == "/setup")) return frontPage();
        if (method != "GET" && method != "PUT") throw BadRequest("only GET and PUT are supported");
        const Parameters p(method == "GET" ? query : body, method == "PUT");
        if (method == "GET" && path.starts_with("/management/")) return management(path, p);
        for (const auto& d : devices)
            if (const auto prefix = "/api/v1/" + d.type + "/0/"; path.starts_with(prefix)) return device(d, method, path.substr(prefix.size()), p, accept);
        throw BadRequest("unknown address: there is no such device here");
    }
};

Server::Server(std::vector<DeviceApi> d, ServerOptions o) {
    static const bool network = ix::initNetSystem();
    (void)network;
    impl_ = std::make_unique<Impl>(std::move(d), std::move(o));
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
            // Where the telescope stands is nobody else's business, and logs get shared. Its direction gives it away as well.
            bool secret = false;
            for (const char* s : {"/telescope/0/site", "/telescope/0/setup", "/siderealtime", "/telescope/0/devicestate", "/azimuth", "/altitude"}) secret = secret || r->uri.find(s) != std::string::npos;
            impl_->options.log(r->method + " " + r->uri + (r->body.empty() || secret ? "" : "  " + r->body.substr(0, 200)) + "  -> " + std::to_string(reply.status) + " " +
                               (secret ? "(hidden)" : reply.type.starts_with("application/json") || reply.status != 200 ? reply.body.substr(0, 200) : std::to_string(reply.body.size()) + " bytes") +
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
