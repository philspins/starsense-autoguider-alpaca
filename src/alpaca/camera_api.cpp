// The camera's Alpaca methods and setup page.
#include "alpaca/camera.hpp"
#include "alpaca/device.hpp"
#include "alpaca/page.hpp"

namespace alpaca {

using json = nlohmann::json;

DeviceApi cameraApi(Camera& camera, std::string uniqueId, std::function<void(int)> saveGain) {
    DeviceApi api;
    api.type = "camera";
    api.name = "StarSense Autoguider";
    api.label = "Camera";
    api.uniqueId = std::move(uniqueId);
    addCommonMethods(api, camera, "Celestron StarSense Autoguider",
                     kAppName + " " SSAG_ALPACA_VERSION ". Uses the autoguider's own web interface; not made by Celestron.", SSAG_ALPACA_VERSION);
    auto& gets = api.gets;
    auto& puts = api.puts;
    const auto online = [&camera] {
        if (!camera.connected()) throw DeviceError(kNotConnected, "the camera is not connected");
    };
    const auto fixed = [online](json v) { return [online, v] { online(); return v; }; };
    const auto missing = [](const std::string& what) { return DeviceError(kNotImplemented, what + " is not available on this camera"); };

    gets["devicestate"] = [&camera, online] {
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
    gets["gain"] = [&camera] { return json(camera.gain()); };
    puts["gain"] = [&camera](const Parameters& p) { camera.setGain(p.number<int>("Gain")); return json(); };
    gets["readoutmode"] = [&camera] { return json(camera.readoutMode()); };
    puts["readoutmode"] = [&camera](const Parameters& p) { camera.setReadoutMode(p.number<int>("ReadoutMode")); return json(); };
    gets["binx"] = gets["biny"] = [&camera] { return json(camera.binning()); };
    puts["binx"] = [&camera](const Parameters& p) { camera.setBinning(p.number<int>("BinX")); return json(); };
    puts["biny"] = [&camera](const Parameters& p) { camera.setBinning(p.number<int>("BinY")); return json(); };
    const auto area = [&camera, &gets, &puts](const std::string& name, int Camera::Area::* field) {
        gets[lower(name)] = [&camera, field] { return json(camera.area().*field); };
        puts[lower(name)] = [&camera, name, field](const Parameters& p) { camera.setArea(field, p.number<int>(name)); return json(); };
    };
    area("StartX", &Camera::Area::x);
    area("StartY", &Camera::Area::y);
    area("NumX", &Camera::Area::w);
    area("NumY", &Camera::Area::h);

    // Exposures. The image itself is handled separately, because of its size.
    puts["startexposure"] = [&camera](const Parameters& p) {
        const auto seconds = p.number<double>("Duration");
        camera.startExposure(seconds, p.boolean("Light"));
        return json();
    };
    puts["abortexposure"] = [&camera](const Parameters&) { camera.abortExposure(); return json(); };
    gets["camerastate"] = [&camera] { return json(static_cast<int>(camera.state())); };
    gets["imageready"] = [&camera] { return json(camera.imageReady()); };
    gets["percentcompleted"] = [&camera] {
        const auto p = camera.percentCompleted();
        if (!p) throw DeviceError(kInvalidOperation, "no exposure is running");
        return json(*p);
    };
    gets["lastexposureduration"] = [&camera] { return json(camera.lastExposureSeconds()); };
    gets["lastexposurestarttime"] = [&camera] { return json(camera.lastExposureStart()); };

    // The image itself is handled by the server, because of its size.
    api.image = [&camera] { return camera.image(); };
    api.summary = [&camera] {
        const auto s = camera.state();
        return s == CameraState::Error ? std::string("the last picture failed") : s == CameraState::Idle ? "ready, gain " + std::to_string(camera.gain()) : "taking a picture, gain " + std::to_string(camera.gain());
    };
    api.setup = [&camera, saveGain, name = api.name, summary = api.summary](const std::string* form, const std::string& address) {
        std::string note;
        if (form) {
            const int gain = Parameters(*form, true).number<int>("gain");
            if (gain < ssag::kMinGain || gain > ssag::kMaxGain) {
                note = page::bad("Gain must be 0 to 200. Nothing was changed");
            } else {
                camera.setStartingGain(gain);
                if (saveGain) saveGain(gain);
                note = page::good("Saved. It takes effect at the next exposure");
            }
        }
        std::string state = "not connected";
        const bool on = camera.connected();
        try {
            if (on) state = summary();
        } catch (const DeviceError& e) {
            state = e.what();
        }
        return "<h1>" + name + "</h1>" + page::live("state", page::state(state, on)) + note +
               "<section><h2>Starting gain</h2><p>For programs that do not set the gain themselves, such as PHD2.</p><form method=\"post\" action=\"" + address +
               "\"><div class=\"fields\"><div><label for=\"gain\">Gain, 0 to 200</label><input id=\"gain\" name=\"gain\" type=\"number\" min=\"0\" max=\"200\" required aria-describedby=\"about\" value=\"" +
               std::to_string(camera.startingGain()) + "\"></div></div><button class=\"go\">Save</button></form><p class=\"hint\" id=\"about\">Up to 100, every 20 steps make stars twice as bright. More gain "
               "also means more noise, and bright stars may be overexposed.</p></section><section><h2>While the camera is in use</h2>"
               "<p>Keep the autoguider's own web page closed, and do not start guiding from the hand control. They change the same settings.</p></section>";
    };
    return api;
}

} // namespace alpaca
