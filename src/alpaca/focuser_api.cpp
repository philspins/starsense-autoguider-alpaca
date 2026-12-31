// The focus motor's Alpaca methods and setup page.
#include "alpaca/device.hpp"
#include "alpaca/focuser.hpp"
#include "alpaca/page.hpp"

namespace alpaca {

using json = nlohmann::json;

DeviceApi focuserApi(Focuser& focuser, std::string uniqueId) {
    DeviceApi api;
    api.type = "focuser";
    api.name = "Celestron Focus Motor";
    api.label = "Focus motor";
    api.uniqueId = std::move(uniqueId);
    addCommonMethods(api, focuser, "Celestron focus motor (USB)",
                     "Celestron focus motor driver " SSAG_ALPACA_VERSION ", part of " + kAppName + ". Not made by Celestron.", SSAG_ALPACA_VERSION);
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

    api.summary = [&focuser] { return (focuser.moving() ? "moving, at " : "at ") + page::steps(focuser.position()) + " of " + page::steps(focuser.maxStep()) + " steps"; };
    api.setup = [&focuser, name = api.name](const std::string*, const std::string&) {
        std::string s;
        try {
            const int position = focuser.position(), most = focuser.maxStep(); // throw if it is not connected
            std::string problem;
            bool moving = false;
            try {
                moving = focuser.moving();
            } catch (const DeviceError& e) {
                problem = page::bad(e.what());
            }
            s = page::state(moving ? "moving" : "standing still", true) + problem + page::travelScale(position, most) +
                page::readings({{"Position", page::steps(position)}, {"Whole range", page::steps(most) + " steps"}, {"Firmware", page::escape(focuser.firmware())}});
        } catch (const DeviceError& e) {
            s = page::state(e.what(), false);
        }
        return "<h1>" + name + "</h1>" + page::live("state", s) +
               "<section><h2>Before you connect it</h2><p>It needs its own USB cable. It must have been calibrated once, with CPWI, Celestron's Focuser Utility "
               "or a hand control; it remembers that. Close those programs first.</p><p>There is nothing to set here.</p></section>";
    };
    return api;
}

} // namespace alpaca
