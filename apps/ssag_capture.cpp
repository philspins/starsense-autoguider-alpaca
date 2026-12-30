// Takes frames from an SSAG (or the simulator) and reports how each one went.
#include "ssag/client.hpp"
#include "ssag/fits.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

namespace {

std::stop_source stopper;

const char* const kUsage =
    "usage: ssag-capture [options]\n"
    "  --exposure S   seconds, 0.0002 to 5 (default 1)\n"
    "  --gain N       0 to 200 (default 0)\n"
    "  --count N      number of frames (default 1)\n"
    "  --overlap      faster, but a frame may have started before it was asked for\n"
    "  --out DIR      save the frames there as FITS files\n"
    "  --host H       default 169.254.54.1\n"
    "  --port N       default 80 (the simulator uses 8054)\n";

} // namespace

int main(int argc, char** argv) {
    ssag::ClientOptions options;
    ssag::CaptureRequest request;
    int count = 1;
    std::string out;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            const auto value = [&]() -> std::string {
                if (i + 1 >= argc) throw std::invalid_argument(a);
                return argv[++i];
            };
            if (a == "--exposure") request.exposureUs = std::llround(std::stod(value()) * 1e6);
            else if (a == "--gain") request.gain = std::stoi(value());
            else if (a == "--count") count = std::stoi(value());
            else if (a == "--overlap") request.fresh = false;
            else if (a == "--out") out = value();
            else if (a == "--host") options.host = value();
            else if (a == "--port") options.port = std::stoi(value());
            else throw std::invalid_argument(a);
        }
    } catch (const std::exception&) {
        std::cerr << kUsage;
        return 2;
    }
    std::signal(SIGINT, [](int) { stopper.request_stop(); });

    ssag::Client client(options);
    try {
        if (!out.empty()) std::filesystem::create_directories(out);
        client.connect(stopper.get_token());
        std::printf("connected to %s:%d\n", options.host.c_str(), options.port);
        using Clock = std::chrono::steady_clock;
        for (int n = 1; n <= count; ++n) {
            const auto start = Clock::now();
            auto f = client.capture(request, stopper.get_token());
            const double took = std::chrono::duration<double>(Clock::now() - start).count();
            if (!out.empty()) {
                char name[32];
                std::snprintf(name, sizeof name, "frame_%04d.fits", n);
                const auto data = ssag::encodeFits(f.width, f.height, f.pixels,
                    {{"EXPTIME", std::to_string(static_cast<double>(f.exposureUs) / 1e6)}, {"GAIN", std::to_string(f.gain)}});
                std::ofstream file(std::filesystem::path(out) / name, std::ios::binary);
                file.write(data.data(), static_cast<std::streamsize>(data.size()));
                if (!file) throw std::runtime_error("could not save " + std::string(name));
            }
            auto& p = f.pixels;
            const auto brightest = *std::max_element(p.begin(), p.end());
            const auto mid = p.begin() + static_cast<std::ptrdiff_t>(p.size() / 2);
            std::nth_element(p.begin(), mid, p.end());
            std::printf("%4d  %dx%d  %.6fs gain %d  took %.2fs  started %+.2fs after request  tries %d  median %d  max %d\n",
                        n, f.width, f.height, static_cast<double>(f.exposureUs) / 1e6, f.gain, took, f.startedAfterRequest, f.attempts, *mid, brightest);
            std::fflush(stdout);
        }
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1; // the client puts the SSAG's settings back
    }
}
