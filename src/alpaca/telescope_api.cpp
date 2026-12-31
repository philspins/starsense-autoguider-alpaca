// The mount's Alpaca methods and setup page.
#include "alpaca/device.hpp"
#include "alpaca/page.hpp"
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
    api.label = "Mount";
    api.uniqueId = std::move(uniqueId);
    addCommonMethods(api, mount, "Celestron NexStar SE",
                     "NexStar SE driver " SSAG_ALPACA_VERSION ", part of " + kAppName + ". Not made by Celestron.", SSAG_ALPACA_VERSION);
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

    const auto state = [&mount] { return (mount.aligning() ? "being aligned: " : "") + mount.alignment(); };
    api.summary = [&mount, state] { return state() + (mount.tracking() && !mount.aligning() ? ". Tracking" : ""); };
    api.setup = [&mount, save, state, name = api.name](const std::string* form, const std::string& address) {
        std::string note;
        if (form) {
            const Parameters p(*form, true);
            const auto action = p.text("action");
            try {
                if (action == "connect") mount.connect();
                else if (action == "align") mount.align();
                else if (action == "stop") mount.stop();
                else if (action == "startover") mount.startOver();
                else if (action == "save") {
                    const celestron::Site site{p.number<double>("latitude"), p.number<double>("longitude")};
                    const Limits limits{p.number<double>("lowest"), p.number<double>("highest"),
                                        p.find("rotation") ? p.number<double>("rotation") : mount.limits().rotation};
                    mount.setLimits(limits);
                    const auto old = mount.site();
                    if (!old || old->latitude != site.latitude || old->longitude != site.longitude) mount.setSite(site);
                    if (save) save();
                    note = page::good("Saved");
                } else throw BadRequest("unknown action");
            } catch (const DeviceError& e) {
                note = page::bad("That did not work: " + std::string(e.what()));
            }
        }
        const auto l = mount.limits();
        const bool aligning = mount.aligning();
        // The button to stop is apart and comes first, so that it is not replaced or shifted while it is being pressed.
        std::string stop, now, details, actions;
        if (mount.connected()) {
            try {
                const auto h = mount.direction();
                const bool known = mount.aligned();
                now = page::state(state(), true);
                details = "<div class=\"dials\">" + page::dial(page::altitudeScale(h.altitude, l.lowest, l.highest), "Altitude", page::number(h.altitude) + "°") +
                          page::dial(page::rotationScale(mount.turned(), l.rotation), "Rotation since switch-on", page::rotated(mount.turned())) +
                          page::dial(page::compassScale(h.azimuth, known), "Compass", known ? page::number(h.azimuth) + "°" : "Not known yet") + "</div>" +
                          (known ? "" : "<p class=\"hint\">The mount cannot feel where north is, so the compass starts with the first solved picture. Until then, the altitude assumes that the tube was level when the mount was switched on.</p>") +
                      page::readings({{"Tracking", mount.tracking() ? "On" : "Off"}, {"Motor firmware", page::escape(mount.firmware())}});
            } catch (const DeviceError& e) {
                now = page::state(e.what(), false);
            }
            stop = page::button(address, "stop", "Stop", "stop");
            if (mount.tracking()) stop += "<p class=\"hint\">This stops a GoTo, a move or an alignment. The mount goes on tracking until you switch that off in your astronomy program.</p>";
            if (!aligning) {
                actions += "<section><h2>Align the mount</h2>";
                if (mount.canAlign()) actions += "<p>The mount turns to about four parts of the sky and takes a picture in each. Make sure that nothing is in its way.</p>" + page::button(address, "align", "Start the alignment", "go");
                else actions += "<p>In N.I.N.A., go to a target and centre it by plate solving. Do this in about four different parts of the sky.</p>";
                actions += "<p>Every later sync, as when a program centres a target, also adds to the alignment.</p></section><section><h2>Start again</h2>"
                           "<p>Has the mount been moved, or was the tube not level when it was switched on? Level the tube, point it roughly north, then forget the alignment.</p>" +
                           page::button(address, "startover", "Forget the alignment") + "</section>";
            }
        } else {
            now = page::state("not connected", false);
            actions = "<ol><li>Level the tripod and the tube.</li><li>Point the tube roughly north.</li><li>Only then switch the mount on.</li>"
                      "<li>Connect it here or in your astronomy program. The hand control is not needed.</li></ol>" + page::button(address, "connect", "Connect", "go");
        }
        if (mount.ownCordwrap())
            details += "<p class=\"note bad\">The mount's own cordwrap prevention is switched on. Together with the rotation limit here, it can make long GoTos fail. "
                       "Switch it off in CPWI: in the mount configuration, click “Disable Cordwrap”.</p>";
        if (const auto n = mount.notice(); !n.empty()) details += "<p class=\"note bad\">Last problem: " + page::escape(n) + ".</p>";
        const auto site = mount.site();
        const auto field = [](const std::string& label, const std::string& hint, const std::string& id, int least, int most, const std::string& v) {
            return "<div><label for=\"" + id + "\">" + label + "</label><input id=\"" + id + "\" name=\"" + id + "\" type=\"number\" min=\"" + std::to_string(least) + "\" max=\"" + std::to_string(most) +
                   "\" step=\"any\" required aria-describedby=\"" + id + "-hint\" value=\"" + v + "\"><span class=\"hint\" id=\"" + id + "-hint\">" + hint + "</span></div>";
        };
        const auto exact = [](double v) {
            char t[32];
            std::snprintf(t, sizeof t, "%.6g", v);
            return std::string(t);
        };
        const auto start = "<form method=\"post\" action=\"" + address + "\">";
        return "<h1>" + name + "</h1>" + note + page::live("stop", stop) + page::live("state", now) + page::live("details", details) + page::live("actions", actions) + "<section><h2>Location and limits</h2>" + start + "<div class=\"fields\">" +
               field("Latitude, in degrees", "North is positive.", "latitude", -90, 90, site ? exact(site->latitude) : "") +
               field("Longitude, in degrees", "East is positive. The Americas are negative.", "longitude", -180, 180, site ? exact(site->longitude) : "") +
               field("Lowest altitude, in degrees", "0 is level.", "lowest", -10, 80, exact(l.lowest)) + field("Highest altitude, in degrees", "90 is straight up.", "highest", 0, 90, exact(l.highest)) +
               field("Rotation either way, in degrees", "180 to 360, from where the mount was switched on.", "rotation", 180, 360, exact(l.rotation)) +
               "</div><button class=\"go\" name=\"action\" value=\"save\">Save</button></form><p class=\"hint\">Your location stays on this computer.</p>"
               "<p class=\"hint\">To find the highest altitude, attach the cameras, the focus motor and all cables, raise the tube slowly, and stop well before anything touches the mount. "
               "GoTos beyond the altitude limits are refused, and tracking is switched off when it leads beyond them.</p>"
               "<p class=\"hint\">The rotation limit protects cables that do not rotate with the mount, such as USB to a computer beside it. GoTos turn back the other way in time. "
               "It counts from 0 each time the mount is switched on, so check first that these cables hang free.</p></section>";
    };
    return api;
}

} // namespace alpaca
