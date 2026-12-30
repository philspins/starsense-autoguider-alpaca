#include "ssag/fits.hpp"

#include <cstdlib>

namespace ssag {
namespace {

constexpr std::size_t kBlock = 2880, kCard = 80;

std::string trim(std::string_view s) {
    const auto a = s.find_first_not_of(' ');
    if (a == std::string_view::npos) return {};
    return std::string(s.substr(a, s.find_last_not_of(' ') - a + 1));
}

} // namespace

double FitsImage::number(const std::string& key) const {
    const auto it = header.find(key);
    if (it == header.end()) throw FitsError("FITS header has no " + key);
    char* end = nullptr;
    const double v = std::strtod(it->second.c_str(), &end);
    if (end == it->second.c_str()) throw FitsError("FITS header value is not a number: " + key);
    return v;
}

FitsImage decodeFits(std::string_view bytes) {
    FitsImage img;
    std::size_t pos = 0;
    for (bool end = false; !end; pos += kCard) {
        if (pos + kCard > bytes.size()) throw FitsError("FITS header is incomplete");
        const auto card = bytes.substr(pos, kCard);
        if (pos == 0 && card.substr(0, 9) != "SIMPLE  =") throw FitsError("not a FITS file");
        auto key = trim(card.substr(0, 8));
        std::string_view rest;
        if (key == "END") {
            end = true;
        } else if (key == "HIERARCH") {
            const auto eq = card.find('=');
            if (eq == std::string_view::npos) continue;
            key = trim(card.substr(8, eq - 8));
            rest = card.substr(eq + 1);
        } else if (card.substr(8, 2) == "= ") {
            rest = card.substr(10);
        } else {
            continue; // COMMENT, HISTORY, blank
        }
        if (!end) img.header[key] = trim(rest.substr(0, rest.find('/')));
    }
    pos = (pos + kBlock - 1) / kBlock * kBlock;

    if (img.number("BITPIX") != 16 || img.number("NAXIS") != 2) throw FitsError("expected a 16-bit 2D FITS image");
    const double w = img.number("NAXIS1"), h = img.number("NAXIS2");
    if (!(w >= 1 && h >= 1 && w <= 10000 && h <= 10000)) throw FitsError("unreasonable FITS image size");
    if (img.header.contains("BSCALE") && img.number("BSCALE") != 1) throw FitsError("unsupported FITS BSCALE");
    if (img.number("BZERO") != 32768) throw FitsError("unsupported FITS BZERO");
    img.width = static_cast<int>(w);
    img.height = static_cast<int>(h);

    const auto count = static_cast<std::size_t>(img.width) * static_cast<std::size_t>(img.height);
    if (pos > bytes.size() || bytes.size() - pos < count * 2) throw FitsError("FITS image data is incomplete");
    img.pixels.resize(count);
    const auto* p = reinterpret_cast<const unsigned char*>(bytes.data()) + pos;
    // Stored big-endian and signed, offset by 32768: flipping the top bit undoes the offset.
    for (std::size_t i = 0; i < count; ++i)
        img.pixels[i] = static_cast<std::uint16_t>(((p[2 * i] << 8) | p[2 * i + 1]) ^ 0x8000);
    return img;
}

std::string encodeFits(int width, int height, const std::vector<std::uint16_t>& pixels, const FitsCards& cards) {
    if (width < 1 || height < 1 || pixels.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
        throw FitsError("image size does not match its data");
    std::string out;
    out.reserve(kBlock * 2 + pixels.size() * 2 + kBlock);
    const auto card = [&](const std::string& key, const std::string& value) {
        std::string c = key.size() > 8 ? "HIERARCH " + key + " = " : key + std::string(8 - key.size(), ' ') + "= ";
        if (key.size() <= 8 && value.size() < 20) c.append(20 - value.size(), ' ');
        c += value;
        if (c.size() > kCard) throw FitsError("FITS card too long: " + key);
        out += c + std::string(kCard - c.size(), ' ');
    };
    const auto pad = [&](char fill) { out.append((kBlock - out.size() % kBlock) % kBlock, fill); };
    card("SIMPLE", "T");
    card("BITPIX", "16");
    card("NAXIS", "2");
    card("NAXIS1", std::to_string(width));
    card("NAXIS2", std::to_string(height));
    card("BZERO", "32768");
    card("BSCALE", "1");
    for (const auto& [k, v] : cards) card(k, v);
    out += "END" + std::string(kCard - 3, ' ');
    pad(' ');
    for (const auto v : pixels) {
        const unsigned s = v ^ 0x8000u;
        out += static_cast<char>(s >> 8);
        out += static_cast<char>(s & 0xff);
    }
    pad('\0');
    return out;
}

} // namespace ssag
