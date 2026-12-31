// The mount's Alpaca methods and setup page.
#include "alpaca/device.hpp"
#include "alpaca/telescope.hpp"

#include <atomic>
#include <cstdio>

namespace alpaca {

using json = nlohmann::json;
using celestron::Axis;

namespace {

std::string iso(std::chrono::system_clock::time_point t) {
    using namespace std::chrono;
    const auto ms = floor<milliseconds>(t);
    const auto day = floor<days>(ms);
    const year_month_day d(day);
    const hh_mm_ss h(ms - day);
    char s[48];
    std::snprintf(s, sizeof s, "%04d-%02u-%02uT%02d:%02d:%02d.%03dZ", static_cast<int>(d.year()), static_cast<unsigned>(d.month()), static_cast<unsigned>(d.day()),
                  static_cast<int>(h.hours().count()), static_cast<int>(h.minutes().count()), static_cast<int>(h.seconds().count()), static_cast<int>(h.subseconds().count()));
    return s;
}

std::string text(double v) {
    char s[32];
    std::snprintf(s, sizeof s, "%.4g", v);
    return s;
}

// 0 is the azimuth axis, 1 the altitude axis. ASCOM's third axis does not exist here.
int axisNumber(const Parameters& p) {
    const int a = p.number<int>("Axis");
    if (a < 0 || a > 2) throw DeviceError(kInvalidValue, "there is no such axis");
    return a;
}

} // namespace

DeviceApi telescopeApi(Telescope& mount, std::string uniqueId, std::function<void(double, double)> saveLimits) {
    DeviceApi api;
    api.type = "telescope";
    api.name = "NexStar SE Mount";
    api.uniqueId = std::move(uniqueId);
    addCommonMethods(api, mount, "Celestron NexStar SE",
                     "NexStar SE driver " SSAG_ALPACA_VERSION ", part of the StarSense Autoguider Alpaca bridge. Not made by Celestron.", SSAG_ALPACA_VERSION);
    auto& gets = api.gets;
    auto& puts = api.puts;
    const auto online = [&mount] { mount.position(); }; // throws if it is not connected
    const auto fixed = [online](json v) { return [online, v] { online(); return v; }; };
    const auto missing = [](const std::string& what) { return DeviceError(kNotImplemented, what + " is not available on this mount"); };

    // What it is and can do.
    gets["alignmentmode"] = fixed(0);    // alt-azimuth
    gets["equatorialsystem"] = fixed(1); // coordinates of date
    gets["trackingrate"] = fixed(0);     // sidereal
    gets["trackingrates"] = fixed(json::array({0}));
    // CanSlew is for GoTos that block. ASCOM advises against them here, but N.I.N.A. 3.2 only sends its stop command if it is true.
    for (const std::string n : {"canslew", "canslewasync", "cansync", "cansettracking"}) gets[n] = fixed(true);
    for (const std::string n : {"canfindhome", "canpark", "canunpark", "cansetpark", "canpulseguide", "cansetdeclinationrate", "cansetguiderates", "cansetpierside",
                                "cansetrightascensionrate", "canslewaltaz", "canslewaltazasync", "cansyncaltaz", "athome", "atpark"})
        gets[n] = fixed(false);
    gets["declinationrate"] = gets["rightascensionrate"] = fixed(0.0);
    for (const std::string n : {"aperturearea", "aperturediameter", "focallength", "doesrefraction", "guideratedeclination", "guideraterightascension", "ispulseguiding",
                                "sideofpier", "slewsettletime"})
        gets[n] = [online, missing, n]() -> json { online(); throw missing(n); };
    api.queries["canmoveaxis"] = [online](const Parameters& p) { const int a = axisNumber(p); online(); return json(a < 2); };
    api.queries["axisrates"] = [online](const Parameters& p) {
        const int a = axisNumber(p);
        online();
        json rates = json::array();
        if (a < 2)
            for (const double r : Telescope::kSpeeds) rates.push_back({{"Minimum", r}, {"Maximum", r}});
        return rates;
    };
    api.queries["destinationsideofpier"] = [online, missing](const Parameters& p) -> json {
        p.number<double>("RightAscension");
        p.number<double>("Declination");
        online();
        throw missing("destinationsideofpier");
    };

    // Where it is and what it does.
    gets["rightascension"] = [&mount] { return json(mount.position().ra); };
    gets["declination"] = [&mount] { return json(mount.position().dec); };
    gets["azimuth"] = [&mount] { return json(mount.direction().azimuth); };
    gets["altitude"] = [&mount] { return json(mount.direction().altitude); };
    gets["siderealtime"] = [&mount] { return json(mount.siderealTime()); };
    gets["utcdate"] = [&mount] { return json(iso(mount.time())); };
    gets["sitelatitude"] = [&mount] { return json(mount.site().latitude); };
    gets["sitelongitude"] = [&mount] { return json(mount.site().longitude); };
    // The hand control does not know its elevation. Nothing here depends on it: it is kept for clients, and starts at sea level.
    const auto elevation = std::make_shared<std::atomic<double>>(0.0);
    gets["siteelevation"] = [online, elevation] { online(); return json(elevation->load()); };
    puts["siteelevation"] = [online, elevation](const Parameters& p) {
        const double v = p.number<double>("SiteElevation");
        online();
        if (!(v >= -300 && v <= 10'000)) throw DeviceError(kInvalidValue, "the elevation must be from -300 to 10000 metres");
        *elevation = v;
        return json();
    };
    gets["slewing"] = [&mount] { return json(mount.slewing()); };
    gets["tracking"] = [&mount] { return json(mount.tracking()); };
    gets["targetrightascension"] = [&mount] { return json(mount.targetRa()); };
    gets["targetdeclination"] = [&mount] { return json(mount.targetDec()); };
    gets["devicestate"] = [&mount] {
        json list = json::array();
        const auto add = [&](const char* name, const json& v) { list.push_back({{"Name", name}, {"Value", v}}); };
        const auto e = mount.position();
        const auto h = mount.direction();
        add("Altitude", h.altitude);
        add("AtHome", false);
        add("AtPark", false);
        add("Azimuth", h.azimuth);
        add("Declination", e.dec);
        add("RightAscension", e.ra);
        add("SiderealTime", mount.siderealTime());
        add("Tracking", mount.tracking());
        add("UTCDate", iso(mount.time()));
        try {
            add("Slewing", mount.slewing());
        } catch (const DeviceError& x) {
            if (x.number == kNotConnected) throw; // after a failed GoTo, leave it out
        }
        return list;
    };

    // Commands.
    puts["tracking"] = [&mount](const Parameters& p) { mount.setTracking(p.boolean("Tracking")); return json(); };
    puts["targetrightascension"] = [&mount](const Parameters& p) { mount.setTargetRa(p.number<double>("TargetRightAscension")); return json(); };
    puts["targetdeclination"] = [&mount](const Parameters& p) { mount.setTargetDec(p.number<double>("TargetDeclination")); return json(); };
    const auto place = [](const Parameters& p) {
        const double ra = p.number<double>("RightAscension");
        return celestron::Equatorial{ra, p.number<double>("Declination")};
    };
    puts["slewtocoordinatesasync"] = [&mount, place](const Parameters& p) { mount.goTo(place(p)); return json(); };
    puts["slewtocoordinates"] = [&mount, place](const Parameters& p) { mount.goToAndWait(place(p)); return json(); };
    puts["slewtotargetasync"] = [&mount](const Parameters&) { mount.goTo(mount.target()); return json(); };
    puts["slewtotarget"] = [&mount](const Parameters&) { mount.goToAndWait(mount.target()); return json(); };
    puts["synctocoordinates"] = [&mount, place](const Parameters& p) { mount.sync(place(p)); return json(); };
    puts["synctotarget"] = [&mount](const Parameters&) { mount.sync(mount.target()); return json(); };
    puts["abortslew"] = [&mount](const Parameters&) { mount.stop(); return json(); };
    puts["moveaxis"] = [&mount, online, missing](const Parameters& p) {
        const int a = axisNumber(p);
        const double rate = p.number<double>("Rate");
        online();
        if (a == 2) throw missing("a third axis");
        mount.move(a == 0 ? Axis::Azimuth : Axis::Altitude, rate);
        return json();
    };

    // What it cannot do. The hand control keeps the time and place: changing them would spoil its alignment.
    const auto refuse = [&](const std::string& n, std::function<void(const Parameters&)> check) {
        puts[n] = [online, missing, n, check](const Parameters& p) -> json { check(p); online(); throw missing(n); };
    };
    for (const std::string n : {"findhome", "park", "setpark", "unpark"}) refuse(n, [](const Parameters&) {});
    refuse("pulseguide", [](const Parameters& p) { p.number<int>("Direction"); p.number<int>("Duration"); });
    puts["trackingrate"] = [online](const Parameters& p) {
        const int r = p.number<int>("TrackingRate");
        online();
        if (r != 0) throw DeviceError(kInvalidValue, "only the sidereal rate is available");
        return json();
    };
    refuse("sideofpier", [](const Parameters& p) { p.number<int>("SideOfPier"); });
    refuse("utcdate", [](const Parameters& p) { p.text("UTCDate"); });
    refuse("slewsettletime", [](const Parameters& p) { p.number<int>("SlewSettleTime"); });
    refuse("doesrefraction", [](const Parameters& p) { p.boolean("DoesRefraction"); });
    const std::pair<const char*, const char*> numbers[] = {
        {"declinationrate", "DeclinationRate"}, {"rightascensionrate", "RightAscensionRate"}, {"guideratedeclination", "GuideRateDeclination"},
        {"guideraterightascension", "GuideRateRightAscension"}, {"sitelatitude", "SiteLatitude"}, {"sitelongitude", "SiteLongitude"}};
    for (const auto& [n, parameter] : numbers) refuse(n, [key = std::string(parameter)](const Parameters& p) { p.number<double>(key); });
    for (const std::string n : {"slewtoaltaz", "slewtoaltazasync", "synctoaltaz"})
        refuse(n, [](const Parameters& p) { p.number<double>("Azimuth"); p.number<double>("Altitude"); });

    api.setup = [&mount, saveLimits](const std::string* form, const std::string& address) {
        std::string s = "<h1>Mount setup</h1>";
        if (form) {
            const Parameters p(*form, true);
            const Limits wanted{p.number<double>("lowest"), p.number<double>("highest")};
            try {
                mount.setLimits(wanted);
                if (saveLimits) saveLimits(wanted.lowest, wanted.highest);
                s += "<p><strong>Saved.</strong></p>";
            } catch (const DeviceError& e) {
                s += "<p><strong>Nothing was changed: " + std::string(e.what()) + ".</strong></p>";
            }
        }
        try {
            s += "<p>Azimuth " + text(mount.direction().azimuth) + "°, altitude " + text(mount.direction().altitude) + "°. Tracking is " + (mount.tracking() ? "on" : "off") +
                 ". Turned " + text(mount.turned()) + "° in azimuth since connecting. Hand control " + mount.firmware() + ".</p>";
        } catch (const DeviceError& e) {
            s += "<p>" + std::string(e.what()) + ".</p>";
        }
        if (const auto n = mount.notice(); !n.empty()) s += "<p>Last problem: " + n + ".</p>";
        const auto l = mount.limits();
        const auto field = [](const std::string& label, const char* name, double v) {
            return "<p><label>" + label + " <input name=\"" + name + "\" type=\"number\" min=\"-10\" max=\"90\" step=\"any\" required value=\"" + text(v) + "\"></label></p>";
        };
        return s + "<form method=\"post\" action=\"" + address + "\">" + field("Highest altitude, in degrees:", "highest", l.highest) +
               field("Lowest altitude, in degrees:", "lowest", l.lowest) +
               "<button>Save</button></form><p>To find the highest: with the camera and all cables attached, raise the tube slowly with the hand control and stop well "
               "before anything touches the mount. GoTos beyond the limits are refused, and tracking is switched off when it leads beyond them.</p>"
               "<p>Align the mount on its hand control before connecting, and close CPWI. Setting Cordwrap on the hand control also protects the cables.</p>";
    };
    return api;
}

} // namespace alpaca
