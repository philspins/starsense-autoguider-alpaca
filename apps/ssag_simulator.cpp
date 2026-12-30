// Runs the simulated SSAG on its own, so other programs can connect to it.
#include "sim/simulator.hpp"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

namespace {
std::atomic<bool> stopping{false};
}

int main(int argc, char** argv) {
    ssag::sim::Options options;
    options.port = 8054;
    if (argc == 3 && std::string(argv[1]) == "--port") options.port = std::atoi(argv[2]);
    else if (argc != 1) {
        std::cerr << "usage: ssag-simulator [--port N]   (default 8054, this computer only)\n";
        return 2;
    }
    std::signal(SIGINT, [](int) { stopping = true; });
    std::signal(SIGTERM, [](int) { stopping = true; });
    try {
        ssag::sim::Simulator simulator(options);
        simulator.start();
        std::cout << "Simulated SSAG on 127.0.0.1:" << simulator.port() << ". Press Ctrl+C to stop." << std::endl;
        while (!stopping) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
