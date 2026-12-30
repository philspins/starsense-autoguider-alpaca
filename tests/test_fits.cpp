#include "ssag/fits.hpp"

#include <doctest/doctest.h>

#include <fstream>
#include <iterator>

using namespace ssag;

TEST_SUITE("fits") {

TEST_CASE("an image survives being written and read") {
    const std::vector<std::uint16_t> px{0, 1, 32767, 32768, 65520, 65535};
    const auto bytes = encodeFits(3, 2, px, {{"SENSOR_GAIN", "42"}, {"GAIN", "7"}});
    CHECK(bytes.size() == 2 * 2880);
    const auto img = decodeFits(bytes);
    CHECK(img.width == 3);
    CHECK(img.height == 2);
    CHECK(img.pixels == px);
    CHECK(img.number("SENSOR_GAIN") == 42);
    CHECK(img.number("GAIN") == 7);
}

TEST_CASE("a frame from a real SSAG reads as measured") {
    std::ifstream f(SAMPLE_FITS, std::ios::binary);
    REQUIRE(f);
    const std::string bytes{std::istreambuf_iterator<char>(f), {}};
    const auto img = decodeFits(bytes);
    CHECK(img.width == 1928);
    CHECK(img.height == 1096);
    CHECK(img.number("SENSOR_EXPOSURE_TIME") == 19980);
    CHECK(img.number("SENSOR_GAIN") == 0);
    CHECK(img.number("VALID_X") == 32);
    const auto at = [&](int x, int y) { return img.pixels[static_cast<std::size_t>(y) * 1928 + static_cast<std::size_t>(x)]; };
    // The usable area is 1864x1032 from (32,32); everything outside it is 0.
    CHECK(at(31, 500) == 0);
    CHECK(at(32, 500) > 0);
    CHECK(at(1895, 500) > 0);
    CHECK(at(1896, 500) == 0);
    CHECK(at(900, 31) == 0);
    CHECK(at(900, 32) > 0);
    CHECK(at(900, 1063) > 0);
    CHECK(at(900, 1064) == 0);
}

TEST_CASE("damaged files are refused") {
    const auto good = encodeFits(100, 50, std::vector<std::uint16_t>(5000, 9), {});
    CHECK_THROWS_AS(decodeFits(""), FitsError);
    CHECK_THROWS_AS(decodeFits("<html>404</html>"), FitsError);
    CHECK_THROWS_AS(decodeFits(good.substr(0, 400)), FitsError);
    CHECK_THROWS_AS(decodeFits(good.substr(0, 2880 + 9999)), FitsError);
    auto bits = good;
    bits.replace(bits.find("16"), 2, "32");
    CHECK_THROWS_AS(decodeFits(bits), FitsError);
    CHECK_THROWS_AS(decodeFits(good).number("NOT_THERE"), FitsError);
}
}
