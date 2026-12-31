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

DeviceApi telescopeApi(Telescope& mount, std::string uniqueId, std::function<void()> save) {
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
    gets["sitelatitude"] = [&mount, online] { online(); return json(mount.site()->latitude); };
    gets["sitelongitude"] = [&mount, online] { online(); return json(mount.site()->longitude); };
    const auto setSite = [&mount, online, save](std::optional<double> latitude, std::optional<double> longitude) {
        online(); // so there is a site already
        const auto s = *mount.site();
        mount.setSite({latitude.value_or(s.latitude), longitude.value_or(s.longitude)});
        if (save) save();
        return json();
    };
    puts["sitelatitude"] = [setSite](const Parameters& p) { return setSite(p.number<double>("SiteLatitude"), std::nullopt); };
    puts["sitelongitude"] = [setSite](const Parameters& p) { return setSite(std::nullopt, p.number<double>("SiteLongitude")); };
    // Nothing here depends on the elevation: it is kept for clients, and starts at sea level.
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

    // What it cannot do. The time is this computer's.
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
        {"guideraterightascension", "GuideRateRightAscension"}};
    for (const auto& [n, parameter] : numbers) refuse(n, [key = std::string(parameter)](const Parameters& p) { p.number<double>(key); });
    for (const std::string n : {"slewtoaltaz", "slewtoaltazasync", "synctoaltaz"})
        refuse(n, [](const Parameters& p) { p.number<double>("Azimuth"); p.number<double>("Altitude"); });

    api.setup = [&mount, save](const std::string* form, const std::string& address) {
        std::string s = "<h1>Mount setup</h1>";
        if (form) {
            const Parameters p(*form, true);
            const auto action = p.text("action");
            std::string done;
            try {
                if (action == "connect") mount.connect();
                else if (action == "align") mount.align();
                else if (action == "stop") mount.stop();
                else if (action == "startover") mount.startOver();
                else if (action == "save") {
                    const celestron::Site site{p.number<double>("latitude"), p.number<double>("longitude")};
                    const Limits limits{p.number<double>("lowest"), p.number<double>("highest")};
                    mount.setLimits(limits);
                    const auto old = mount.site();
                    if (!old || old->latitude != site.latitude || old->longitude != site.longitude) mount.setSite(site);
                    if (save) save();
                    done = "Saved.";
                } else throw BadRequest("unknown action");
                if (!done.empty()) s += "<p><strong>" + done + "</strong></p>";
            } catch (const DeviceError& e) {
                s += "<p><strong>That did not work: " + std::string(e.what()) + ".</strong></p>";
            }
        }
        const auto button = [&](const char* action, const std::string& label) {
            return "<form method=\"post\" action=\"" + address + "\"><button name=\"action\" value=\"" + action + "\">" + label + "</button></form>";
        };
        const bool aligning = mount.aligning(), connected = mount.connected();
        s += "<h2>Alignment</h2>";
        if (connected) {
            try {
                s += "<p><strong>The mount is " + std::string(aligning ? "being aligned: " : "") + mount.alignment() + ".</strong></p><p>Azimuth " + text(mount.direction().azimuth) + "°, altitude " +
                     text(mount.direction().altitude) + "°. Tracking is " + (mount.tracking() ? "on" : "off") + ". Turned " + text(mount.turned()) + "° in azimuth. Motors " + mount.firmware() + ".</p>";
            } catch (const DeviceError& e) {
                s += "<p>" + std::string(e.what()) + ".</p>";
            }
            s += button("stop", "Stop");
            if (!aligning) {
                if (mount.canAlign()) s += "<p>The mount turns to about four parts of the sky and takes a picture in each. Make sure that nothing is in its way.</p>" + button("align", "Start the alignment");
                else s += "<p>To align: in N.I.N.A., go to a target and centre it by plate solving. Do this in about four different parts of the sky.</p>";
                s += "<p>Every sync from N.I.N.A. or another program, as when it centres a target, also adds to the alignment.</p>";
                s += "<p>Has the mount been moved, or was the tube not level when it was switched on? Level it, point it roughly north, then:</p>" + button("startover", "Forget the alignment");
            }
        } else {
            s += "<p>Level the tripod and the tube, point the tube roughly north, and only then switch the mount on. The hand control is not needed. Then connect here or in your program.</p>" + button("connect", "Connect");
        }
        if (const auto n = mount.notice(); !n.empty()) s += "<p>Last problem: " + n + ".</p>";
        const auto l = mount.limits();
        const auto site = mount.site();
        const auto field = [](const std::string& label, const char* name, int limit, const std::string& v) {
            return "<p><label>" + label + " <input name=\"" + name + "\" type=\"number\" min=\"-" + std::to_string(limit) + "\" max=\"" + std::to_string(limit) + "\" step=\"any\" required value=\"" + v + "\"></label></p>";
        };
        const auto exact = [](double v) {
            char t[32];
            std::snprintf(t, sizeof t, "%.6g", v);
            return std::string(t);
        };
        s += "<h2>Settings</h2><form method=\"post\" action=\"" + address + "\">" + field("Your latitude, in degrees, north positive:", "latitude", 90, site ? exact(site->latitude) : "") +
             field("Your longitude, in degrees, east positive (the Americas are negative):", "longitude", 180, site ? exact(site->longitude) : "") +
             field("Highest altitude, in degrees:", "highest", 90, exact(l.highest)) + field("Lowest altitude, in degrees:", "lowest", 90, exact(l.lowest)) +
             "<button name=\"action\" value=\"save\">Save</button></form><p>The location stays on this computer. To find the highest altitude: with the cameras, the focus motor and all "
             "cables attached, raise the tube slowly and stop well before anything touches the mount. GoTos beyond the limits are refused, and tracking is switched off when it leads beyond them.</p>";
        if (aligning) s += "<script>setTimeout(() => location.replace(\"" + address + "\"), 2000)</script>";
        return s;
    };
    return api;
}

} // namespace alpaca
