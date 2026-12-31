#include "alpaca/page.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>

namespace alpaca::page {

namespace {

// Little blue light, because the reader's eyes are used to the dark. No fonts are loaded: there may be no internet.
const char* const kStyle = R"css(
:root{color-scheme:dark;--dusk:#1b1720;--case:#28212c;--line:#54485a;--edge:#8d7d90;--ink:#efe4d6;--soft:#bcadad;--lamp:#f0a63c;--stop:#c23b2b;--bad:#ff9d8a;
--scale:Bahnschrift,"DIN Alternate","Roboto Condensed",system-ui,sans-serif}
*{box-sizing:border-box}
body{margin:0;background:var(--dusk);color:var(--ink);font:1rem/1.55 "Segoe UI",system-ui,sans-serif}
header,main,footer{max-width:44rem;margin:0 auto;padding:0 1.25rem}
h1,h2,nav,dl,button,.name,.state,svg,input{font-family:var(--scale)}
h1{font-size:2rem;font-weight:600;line-height:1.15;margin:0 0 .4rem}
h2{font-size:1.3rem;font-weight:600;line-height:1.25;margin:0 0 .6rem}
p,ol{margin:0 0 1rem;max-width:38rem}
ol{padding-left:1.4rem}
li+li{margin-top:.25rem}
a{color:var(--lamp);text-underline-offset:.2em}
:focus-visible{outline:3px solid var(--lamp);outline-offset:3px;border-radius:2px}
[hidden]{display:none!important}
.top{display:flex;flex-wrap:wrap;align-items:baseline;gap:.25rem 2rem;padding-top:1.1rem;padding-bottom:1.1rem}
.top .name{color:var(--ink);font-weight:600;font-size:1.1rem;text-decoration:none;padding:.4rem 0}
nav{display:flex;flex-wrap:wrap;gap:0 1.4rem}
nav a{color:var(--soft);text-decoration:none;padding:.4rem 0;border-bottom:2px solid transparent}
nav a:hover{color:var(--ink)}
nav a[aria-current]{color:var(--ink);border-color:var(--lamp)}
main{padding-top:1.5rem;padding-bottom:1rem}
section{margin-top:2.5rem}
.lead{color:var(--soft);font-size:1.1rem}
.hint{color:var(--soft);font-size:.92rem}
.state{font-size:1.2rem;color:var(--lamp);margin-bottom:1.25rem}
.off{color:var(--soft)}
.note{border-left:4px solid var(--lamp);background:var(--case);padding:.7rem 1rem;margin:1rem 0}
.note.bad{border-color:var(--bad);color:var(--bad)}
.devices{list-style:none;padding:0;margin:2rem 0;max-width:none;border-top:1px solid var(--line)}
.devices li{margin:0;border-bottom:1px solid var(--line)}
.devices a{display:grid;grid-template-columns:1fr auto;gap:.1rem 1rem;padding:1.1rem 0;color:inherit;text-decoration:none}
.devices .name{font-size:1.35rem;font-weight:600;text-decoration:underline var(--edge) 1px;text-underline-offset:.25em}
.devices a:hover .name{text-decoration:underline var(--lamp) 2px}
.devices .state{font-size:1rem;margin:0;align-self:center;color:var(--soft)}
.devices .on{color:var(--lamp)}
.devices .hint{grid-column:1/-1}
.dials{display:grid;grid-template-columns:repeat(auto-fit,minmax(8.5rem,1fr));gap:1.5rem;margin:1.75rem 0 1.25rem}
figure{margin:0}
figcaption{margin-top:.6rem;color:var(--soft);font:.95rem/1.35 var(--scale)}
figcaption strong{display:block;color:var(--ink);font-size:1.45rem;font-weight:400}
svg{display:block;width:100%;height:auto;overflow:visible;fill:none;stroke-linecap:butt}
svg text{fill:var(--soft);font-size:15px;text-anchor:middle;dominant-baseline:central}
.fine{stroke:var(--edge);stroke-width:1}
.main{stroke:var(--ink);stroke-width:1.8}
.zone{stroke:var(--lamp);stroke-width:9;opacity:.38}
.wound{stroke:var(--lamp);stroke-width:9}
.hand{stroke:var(--lamp);stroke-width:4}
.hub{fill:var(--lamp)}
.ends{display:flex;justify-content:space-between;margin:.3rem 0 1.25rem;max-width:none}
dl{display:grid;grid-template-columns:repeat(auto-fit,minmax(6.6rem,1fr));gap:1rem 1.25rem;margin:0 0 1.5rem}
dt{color:var(--soft);font-size:.95rem}
dd{margin:0;font-size:1.45rem;line-height:1.2}
form{margin:0 0 1rem}
.fields{display:grid;grid-template-columns:repeat(auto-fit,minmax(15rem,1fr));gap:1.25rem 1.5rem;margin-bottom:1.25rem}
label{display:block;font-weight:600}
.fields .hint{display:block;margin-top:.3rem}
input{font-size:1.15rem;width:100%;max-width:15rem;min-height:2.75rem;margin-top:.35rem;padding:.4rem .7rem;color:var(--ink);background:var(--case);border:1px solid var(--edge);border-radius:3px}
button{font-size:1.05rem;font-weight:600;min-height:2.75rem;padding:.5rem 1.3rem;border-radius:3px;border:1px solid var(--edge);background:transparent;color:var(--ink);cursor:pointer}
button:hover{border-color:var(--ink)}
.go{background:var(--lamp);border-color:var(--lamp);color:#1b1720}
.stop{background:var(--stop);border-color:var(--stop);color:#fff;font-size:1.3rem;min-width:min(100%,14rem);min-height:3.4rem;margin-top:.5rem}
footer{color:var(--soft);font-size:.92rem;padding-top:1rem;padding-bottom:2.5rem}
.lost [data-live]{opacity:.4}
@media(max-width:26rem){.dials{gap:1rem}svg text{font-size:18px}}
)css";

// Fetches this page again and replaces the live parts, so that what is being typed stays. The first line makes the
// browser's reload button open the page, instead of sending the last command to the telescope once more.
const char* const kScript = R"js(
history.replaceState(null, '', location.pathname);
let busy = false;
async function refresh() {
  if (busy || document.hidden) return;
  busy = true;
  let lost = false;
  try {
    const reply = await fetch(location.pathname, {cache: 'no-store', signal: AbortSignal.timeout(5000)});
    if (!reply.ok) throw 0;
    const fresh = new DOMParser().parseFromString(await reply.text(), 'text/html');
    for (const old of document.querySelectorAll('[data-live]')) {
      const now = fresh.getElementById(old.id);
      if (!now || now.innerHTML === old.innerHTML) continue;
      const pressed = old.contains(document.activeElement) ? document.activeElement.value : '';
      old.innerHTML = now.innerHTML;
      if (pressed) old.querySelector('button[value="' + pressed + '"]')?.focus();
    }
  } catch { lost = true; }
  document.body.classList.toggle('lost', lost);
  document.getElementById('lost').hidden = !lost;
  busy = false;
}
setInterval(refresh, 2000);
document.addEventListener('visibilitychange', refresh);
)js";

const char* const kIcon = "data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32' fill='none'%3E%3Crect width='32' height='32' rx='5' fill='%231b1720'/%3E"
                          "%3Cpath d='M6 5A21 21 0 0 1 27 26' stroke='%23efe4d6' stroke-width='3' stroke-dasharray='2 2.7'/%3E%3Cpath d='M6 26L19 13' stroke='%23f0a63c' stroke-width='4'/%3E%3C/svg%3E";

// Places on a drawing. The angle counts clockwise from the top.
struct Dial {
    double x, y;
    std::string at(double angle, double radius) const {
        const double a = angle * std::numbers::pi / 180;
        return number(x + radius * std::sin(a), 2) + " " + number(y - radius * std::cos(a), 2);
    }
    std::string line(double angle, double from, double to) const { return "M" + at(angle, from) + "L" + at(angle, to); }
    std::string arc(double from, double to, double radius) const {
        std::string s = "M" + at(from, radius);
        const auto r = number(radius, 0);
        const int parts = static_cast<int>(std::ceil(std::abs(to - from) / 90));
        for (int i = 1; i <= parts; ++i) s += "A" + r + " " + r + (to < from ? " 0 0 0 " : " 0 0 1 ") + at(from + (to - from) * i / parts, radius);
        return s;
    }
    std::string label(double angle, double radius, const std::string& text) const {
        const auto place = at(angle, radius);
        const auto gap = place.find(' ');
        return "<text x=\"" + place.substr(0, gap) + "\" y=\"" + place.substr(gap + 1) + "\">" + text + "</text>";
    }
};

const Dial kRound{100, 100};

std::string path(const char* kind, const std::string& d) { return std::string("<path class=\"") + kind + "\" d=\"" + d + "\"/>"; }
std::string drawing(const std::string& size, const std::string& description, const std::string& content) {
    return "<svg viewBox=\"" + size + "\" role=\"img\" aria-label=\"" + description + "\">" + content + "</svg>";
}

// The marks around a whole circle, with four names from the top clockwise.
std::string circle(const std::array<const char*, 4>& names) {
    std::string fine, main, labels;
    for (int a = 0; a < 360; a += 5) (a % 30 ? fine : main) += kRound.line(a, a % 30 ? 63 : 58, 70);
    for (int i = 0; i < 4; ++i) labels += kRound.label(i * 90, i % 2 ? std::string_view(names[1]).size() > 1 ? 92 : 84 : 83, names[static_cast<std::size_t>(i)]);
    return path("fine", fine) + path("main", main) + labels;
}

} // namespace

std::string escape(std::string_view s) {
    std::string out;
    for (const char c : s) {
        if (c == '&') out += "&amp;";
        else if (c == '<') out += "&lt;";
        else if (c == '>') out += "&gt;";
        else if (c == '"') out += "&quot;";
        else out += c;
    }
    return out;
}
std::string sentence(std::string_view s) {
    std::string out(s);
    if (!out.empty() && out[0] >= 'a' && out[0] <= 'z') out[0] = static_cast<char>(out[0] - 'a' + 'A');
    if (!out.empty() && out.back() != '.') out += '.';
    return escape(out);
}
std::string good(std::string_view message) { return "<p class=\"note\" role=\"status\">" + sentence(message) + "</p>"; }
std::string bad(std::string_view message) { return "<p class=\"note bad\" role=\"alert\">" + sentence(message) + "</p>"; }

std::string number(double value, int decimals) {
    const double unit = std::pow(10, decimals);
    value = std::round(value * unit) / unit + 0.0; // never "-0.0"
    char s[32];
    std::snprintf(s, sizeof s, "%.*f", decimals, value);
    return s;
}
std::string rotated(double v) {
    const auto s = number(std::abs(v));
    return s + "°" + (s == "0.0" ? "" : v > 0 ? " right" : " left");
}
std::string steps(int n) {
    auto s = std::to_string(std::abs(n));
    for (int i = static_cast<int>(s.size()) - 3; i > 0; i -= 3) s.insert(static_cast<std::size_t>(i), ",");
    return n < 0 ? "-" + s : s;
}

std::string state(std::string_view what, bool on) { return std::string("<p class=\"state") + (on ? "" : " off") + "\">" + sentence(what) + "</p>"; }
std::string live(const std::string& id, const std::string& content) { return "<div id=\"" + id + "\" data-live>" + content + "</div>"; }

std::string readings(const std::vector<std::pair<std::string, std::string>>& list) {
    std::string s = "<dl>";
    for (const auto& [name, value] : list) s += "<div><dt>" + name + "</dt><dd>" + value + "</dd></div>";
    return s + "</dl>";
}

std::string button(const std::string& address, const std::string& action, const std::string& label, const std::string& kind) {
    return "<form method=\"post\" action=\"" + address + "\"><button class=\"" + kind + "\" name=\"action\" value=\"" + action + "\">" + label + "</button></form>";
}

std::string altitudeScale(double altitude, double lowest, double highest) {
    const Dial dial{22, 172};
    const auto up = [](double a) { return 90 - a; }; // level points to the right
    std::string fine, main, labels;
    for (int a = -10; a <= 90; a += 2) (a % 10 ? fine : main) += dial.line(up(a), a % 10 ? 143 : 138, 150);
    for (int a = 0; a <= 90; a += 30) labels += dial.label(up(a), 164, std::to_string(a) + "°");
    const auto zone = "M" + dial.at(up(lowest), 130) + "A130 130 0 0 0 " + dial.at(up(highest), 130);
    return drawing("0 0 200 200", "Altitude " + number(altitude) + " degrees. " + number(lowest, 0) + " to " + number(highest, 0) + " is allowed.",
                   path("zone", zone) + path("fine", fine) + path("main", main) + labels + path("hand", dial.line(up(std::clamp(altitude, -20.0, 95.0)), 0, 134)) +
                       "<circle class=\"hub\" cx=\"22\" cy=\"172\" r=\"7\"/>");
}

std::string rotationScale(double turned, double most) {
    const double way = turned < -0.05 ? -1 : 1, wound = std::min(std::abs(turned), 360.0) * way;
    return drawing("0 0 200 200", "Rotated by " + rotated(turned) + " since the mount was switched on. " + number(most, 0) + " degrees either way are allowed.",
                   path("zone", kRound.arc(0, most * way, 50)) + path("wound", kRound.arc(0, wound, 50)) + circle({"0°", "90°", "180°", "270°"}) +
                       path("hand", kRound.line(turned, 0, 55)) + "<circle class=\"hub\" cx=\"100\" cy=\"100\" r=\"7\"/>");
}

std::string compassScale(double azimuth, bool known) {
    const auto letters = circle({"N", "E", "S", "W"});
    if (!known) return drawing("0 0 200 200", "Compass: not known yet", "<g opacity=\".45\">" + letters + "</g>");
    return drawing("0 0 200 200", "Azimuth " + number(azimuth) + " degrees, clockwise from north",
                   letters + path("hand", kRound.line(azimuth, 0, 55)) + "<circle class=\"hub\" cx=\"100\" cy=\"100\" r=\"7\"/>");
}

std::string dial(const std::string& scale, const std::string& name, const std::string& value) {
    return "<figure>" + scale + "<figcaption>" + name + "<strong>" + value + "</strong></figcaption></figure>";
}

std::string travelScale(int position, int most) {
    std::string fine, main;
    for (int i = 0; i <= 100; ++i) (i % 10 ? fine : main) += "M" + std::to_string(10 + i * 7) + " " + (i % 10 ? "38" : "30") + "V54";
    const auto x = number(10 + 700.0 * std::clamp(most > 0 ? static_cast<double>(position) / most : 0.0, 0.0, 1.0));
    return drawing("0 0 720 64", "Position " + steps(position) + " of " + steps(most) + " steps",
                   path("fine", fine) + path("main", main) + path("hand", "M" + x + " 14V62") + "<path class=\"hub\" d=\"M" + x + " 24l-10 -20h20z\"/>") +
           "<p class=\"hint ends\"><span>In</span><span>Out</span></p>";
}

std::string whole(const std::string& title, const std::vector<Link>& devices, const std::string& here, const std::string& body) {
    std::string top;
    if (!devices.empty()) {
        top = "<header class=\"top\"><a class=\"name\" href=\"/setup\">" + kAppName + "</a><nav aria-label=\"Devices\">";
        for (const auto& d : devices) top += "<a href=\"" + d.address + "\"" + (d.address == here ? " aria-current=\"page\"" : "") + ">" + d.label + "</a>";
        top += "</nav></header>";
    }
    return "<!doctype html><html lang=\"en\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>" + title +
           "</title><link rel=\"icon\" href=\"" + kIcon + "\"><style>" + kStyle + "</style></head><body>" + top + "<main><p id=\"lost\" class=\"note bad\" role=\"alert\" hidden>" + kAppName +
           " is not answering, so what you see here is old. Check that the program is still running.</p>" + body + "</main><footer>Version " SSAG_ALPACA_VERSION
           ". An independent project, not made by Celestron.</footer><script>" + kScript + "</script></body></html>";
}

} // namespace alpaca::page
