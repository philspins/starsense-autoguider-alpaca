// What the web server needs to know about a device, whatever kind it is.
#pragma once
#include "alpaca/error.hpp"
#include "alpaca/image.hpp"

#include <nlohmann/json.hpp>

#include <charconv>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace alpaca {

class Camera;
class Focuser;
class Telescope;

// The request itself is wrong. Alpaca wants plain text and status 400, not an ASCOM error.
struct BadRequest : std::runtime_error { using std::runtime_error::runtime_error; };

std::string lower(std::string);
std::string urlDecode(std::string_view);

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

struct DeviceApi {
    using Get = std::function<nlohmann::json()>;
    using Put = std::function<nlohmann::json(const Parameters&)>; // null when there is no value to return
    std::string type; // as it appears in addresses: "camera"
    std::string name;
    std::string label; // on the setup pages: "Mount"
    std::string uniqueId; // must stay the same between runs
    std::map<std::string, Get> gets;
    std::map<std::string, Put> puts;
    std::map<std::string, Put> queries; // GET methods with parameters of their own
    std::function<std::shared_ptr<const Image>()> image;     // cameras only
    std::function<bool()> connected;
    std::function<std::string()> summary; // what it is doing, for the front page. Only asked while connected; may throw.
    // The body of its setup page. The form's content is null when the page is only being opened.
    std::function<std::string(const std::string* form, const std::string& address)> setup;
};

// saveGain is called when the setup page changes the starting gain.
DeviceApi cameraApi(Camera&, std::string uniqueId, std::function<void(int)> saveGain = {});
DeviceApi focuserApi(Focuser&, std::string uniqueId);
// save is called when the location or the limits have changed.
DeviceApi telescopeApi(Telescope&, std::string uniqueId, std::function<void()> save = {});

// The methods every ASCOM device has, except devicestate. Works for any device class with these functions.
template <class Device>
void addCommonMethods(DeviceApi& api, Device& device, const std::string& description, const std::string& info, const std::string& version) {
    using json = nlohmann::json;
    api.connected = [&device] { return device.connected(); };
    api.gets["name"] = [name = api.name] { return json(name); };
    api.gets["description"] = [description] { return json(description); };
    api.gets["driverinfo"] = [info] { return json(info); };
    api.gets["driverversion"] = [version] { return json(version); };
    api.gets["interfaceversion"] = [] { return json(4); }; // ICameraV4, IFocuserV4, ITelescopeV4
    api.gets["supportedactions"] = [] { return json::array(); };
    api.gets["connected"] = [&device] { return json(device.connected()); };
    api.gets["connecting"] = [&device] { return json(device.connecting()); };
    api.puts["connected"] = [&device](const Parameters& p) {
        p.boolean("Connected") ? device.connect() : device.disconnect();
        return json();
    };
    api.puts["connect"] = [&device](const Parameters&) { device.beginConnect(); return json(); };
    api.puts["disconnect"] = [&device](const Parameters&) { device.beginDisconnect(); return json(); };
    api.puts["action"] = [](const Parameters& p) -> json {
        p.text("Parameters");
        throw DeviceError(kActionNotImplemented, "there is no action called " + p.text("Action"));
    };
    for (const std::string n : {"commandblind", "commandbool", "commandstring"})
        api.puts[n] = [n](const Parameters& p) -> json {
            p.text("Command");
            p.boolean("Raw");
            throw DeviceError(kNotImplemented, n + " is not available");
        };
}

} // namespace alpaca
