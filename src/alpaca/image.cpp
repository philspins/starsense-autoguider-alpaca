#include "alpaca/image.hpp"

#include <algorithm>
#include <charconv>

namespace alpaca {
namespace {

constexpr std::int32_t kInt32 = 2, kUInt16 = 8; // ImageArrayElementTypes
constexpr std::int32_t kHeaderSize = 44;

void put32(std::string& out, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) out += static_cast<char>((v >> (8 * i)) & 0xff); // little-endian
}

std::string header(int error, std::uint32_t client, std::uint32_t server, int type, int sentAs, int rank, int w, int h) {
    std::string out;
    for (const auto v : {std::uint32_t{1}, static_cast<std::uint32_t>(error), client, server, static_cast<std::uint32_t>(kHeaderSize),
                         static_cast<std::uint32_t>(type), static_cast<std::uint32_t>(sentAs), static_cast<std::uint32_t>(rank),
                         static_cast<std::uint32_t>(w), static_cast<std::uint32_t>(h), std::uint32_t{0}})
        put32(out, v);
    return out;
}

} // namespace

Image cut(const std::vector<std::uint16_t>& pixels, int width, int x, int y, int w, int h) {
    Image out{w, h, {}};
    out.pixels.reserve(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    for (int r = y; r < y + h; ++r) {
        const auto row = pixels.begin() + static_cast<std::ptrdiff_t>(r) * width + x;
        out.pixels.insert(out.pixels.end(), row, row + w);
    }
    return out;
}

std::string toImageBytes(const Image& im, std::uint32_t client, std::uint32_t server) {
    auto out = header(0, client, server, kInt32, kUInt16, 2, im.width, im.height);
    const auto w = static_cast<std::size_t>(im.width), h = static_cast<std::size_t>(im.height);
    out.resize(kHeaderSize + w * h * 2);
    auto* data = reinterpret_cast<unsigned char*>(out.data()) + kHeaderSize;
    // In blocks, because jumping between rows for every pixel is slow.
    constexpr std::size_t kBlock = 64;
    for (std::size_t y0 = 0; y0 < h; y0 += kBlock)
        for (std::size_t x0 = 0; x0 < w; x0 += kBlock)
            for (std::size_t x = x0; x < std::min(w, x0 + kBlock); ++x)
                for (std::size_t y = y0; y < std::min(h, y0 + kBlock); ++y) {
                    const auto v = im.pixels[y * w + x];
                    auto* p = data + (x * h + y) * 2;
                    p[0] = static_cast<unsigned char>(v & 0xff);
                    p[1] = static_cast<unsigned char>(v >> 8);
                }
    return out;
}

std::string toImageJson(const Image& im, std::uint32_t client, std::uint32_t server) {
    std::string out;
    out.reserve(im.pixels.size() * 6 + 200);
    out += "{\"Type\":2,\"Rank\":2,\"ClientTransactionID\":" + std::to_string(client) +
           ",\"ServerTransactionID\":" + std::to_string(server) + ",\"ErrorNumber\":0,\"ErrorMessage\":\"\",\"Value\":[";
    char number[8];
    for (int x = 0; x < im.width; ++x) {
        out += x ? ",[" : "[";
        for (int y = 0; y < im.height; ++y) {
            if (y) out += ',';
            const auto v = im.pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(im.width) + static_cast<std::size_t>(x)];
            out.append(number, std::to_chars(number, number + sizeof number, static_cast<unsigned>(v)).ptr);
        }
        out += ']';
    }
    return out += "]}";
}

std::string errorImageBytes(int number, const std::string& message, std::uint32_t client, std::uint32_t server) {
    return header(number, client, server, 0, 0, 0, 0, 0) + message;
}

} // namespace alpaca
