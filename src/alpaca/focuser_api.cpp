// The focus motor's Alpaca methods and setup page.
#include "alpaca/device.hpp"
#include "alpaca/focuser.hpp"

namespace alpaca {

using json = nlohmann::json;

DeviceApi focuserApi(Focuser& focuser, std::string uniqueId) {
    DeviceApi api;
    api.type = "focuser";
    api.name = "Celestron Focus Motor";
    api.uniqueId = std::move(uniqueId);
    addCommonMethods(api, focuser, "Celestron focus motor (USB)",
                     "Celestron focus motor driver " SSAG_ALPACA_VERSION ", part of the StarSense Autoguider Alpaca bridge. Not made by Celestron.", SSAG_ALPACA_VERSION);
    auto& gets = api.gets;
    auto& puts = api.puts;
    const auto online = [&focuser] { focuser.maxStep(); }; // throws if it is not connected

    gets["devicestate"] = [&focuser] {
        json list = json::array();
        const auto add = [&](const char* name, const json& v) { list.push_back({{"Name", name}, {"Value", v}}); };
        add("Position", focuser.position());
        try {
            add("IsMoving", focuser.moving());
        } catch (const DeviceError& e) {
            if (e.number == kNotConnected) throw; // after a failed move, leave it out
        }
        return list;
    };
    gets["absolute"] = [online] { online(); return json(true); };
    gets["position"] = [&focuser] { return json(focuser.position()); };
    gets["ismoving"] = [&focuser] { return json(focuser.moving()); };
    gets["maxstep"] = gets["maxincrement"] = [&focuser] { return json(focuser.maxStep()); };
    gets["tempcomp"] = gets["tempcompavailable"] = [online] { online(); return json(false); };
    for (const std::string n : {"stepsize", "temperature"})
        gets[n] = [online, n]() -> json { online(); throw DeviceError(kNotImplemented, n + " is not known for this focus motor"); };
    puts["tempcomp"] = [online](const Parameters& p) -> json {
        p.boolean("TempComp");
        online();
        throw DeviceError(kNotImplemented, "this focus motor has no temperature compensation");
    };
    puts["move"] = [&focuser](const Parameters& p) { focuser.move(p.number<int>("Position")); return json(); };
    puts["halt"] = [&focuser](const Parameters&) { focuser.halt(); return json(); };

    api.setup = [&focuser](const std::string*, const std::string&) {
        std::string s = "<h1>Focus motor</h1>";
        try {
            s += "<p>Position " + std::to_string(focuser.position()) + " of " + std::to_string(focuser.maxStep()) + " steps. Firmware " + focuser.firmware() + ".</p>";
        } catch (const DeviceError& e) {
            s += "<p>" + std::string(e.what()) + ".</p>";
        }
        return s + "<p>There is nothing to set. It needs its own USB cable, and must have been calibrated once with the hand control, "
                   "CPWI or Celestron's Focuser Utility. Close those programs before connecting it here.</p>";
    };
    return api;
}

} // namespace alpaca
