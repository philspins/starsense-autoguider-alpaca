// Reads the 16-bit FITS files the SSAG produces, and writes the same kind.
#pragma once
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace ssag {

struct FitsError : std::runtime_error { using std::runtime_error::runtime_error; };

struct FitsImage {
    int width = 0, height = 0;
    std::vector<std::uint16_t> pixels;           // row by row, top-left first, as stored
    std::map<std::string, std::string> header;   // "HIERARCH X" is stored as "X"

    double number(const std::string& key) const; // throws FitsError if missing or not a number
};

using FitsCards = std::vector<std::pair<std::string, std::string>>;

FitsImage decodeFits(std::string_view bytes);
// Keys longer than 8 characters are written as HIERARCH cards.
std::string encodeFits(int width, int height, const std::vector<std::uint16_t>& pixels, const FitsCards& cards);

} // namespace ssag
