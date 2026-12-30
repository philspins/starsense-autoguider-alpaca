// The two ways Alpaca sends an image: a fast binary form, and JSON for programs without it.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace alpaca {

struct Image {
    int width = 0, height = 0;
    std::vector<std::uint16_t> pixels; // row by row, top-left first
};

// Cuts a rectangle out of an image stored row by row. The rectangle must be inside it.
Image cut(const std::vector<std::uint16_t>& pixels, int width, int x, int y, int w, int h);

// Both list the image column by column, as ASCOM's [x, y] arrays require.
std::string toImageBytes(const Image&, std::uint32_t clientTransaction, std::uint32_t serverTransaction);
std::string toImageJson(const Image&, std::uint32_t clientTransaction, std::uint32_t serverTransaction);
std::string errorImageBytes(int number, const std::string& message, std::uint32_t clientTransaction, std::uint32_t serverTransaction);

} // namespace alpaca
