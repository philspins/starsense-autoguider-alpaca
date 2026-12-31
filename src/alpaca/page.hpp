// The look of the setup pages: one style for all, and scales drawn like the setting circles on a telescope.
#pragma once
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpaca {

// The name that people and programs see. "Not made by Celestron" stands on every page.
inline const std::string kAppName = "Celestron Alpaca";

namespace page {

struct Link { std::string address, label; };

// A whole page. Elements with an id and "data-live" are kept up to date while the page is open.
std::string whole(const std::string& title, const std::vector<Link>& devices, const std::string& here, const std::string& body);

std::string escape(std::string_view);
std::string sentence(std::string_view);           // escaped, with a capital and a full stop
std::string good(std::string_view message);
std::string bad(std::string_view message);
std::string number(double value, int decimals = 1);
std::string rotated(double degrees);               // 12.3° right
std::string steps(int);                           // 42,806
std::string state(std::string_view what, bool connected);
std::string live(const std::string& id, const std::string& content);
std::string readings(const std::vector<std::pair<std::string, std::string>>&); // name and value, as HTML
std::string button(const std::string& address, const std::string& action, const std::string& label, const std::string& kind = "");

std::string altitudeScale(double altitude, double lowest, double highest); // with the allowed part marked
std::string rotationScale(double turned, double most); // since the mount was switched on, positive to the right
std::string compassScale(double azimuth, bool known);
std::string dial(const std::string& scale, const std::string& name, const std::string& value); // with its name and value below it
std::string travelScale(int position, int most);

} // namespace page
} // namespace alpaca
