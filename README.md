# celestron-autoguider-driver
A custom driver for the Celestron StarSense Autoguider that allows it to be used as a USB guide camera in NINA

## Status
Working: the SSAG client, a simulated SSAG, and a command-line capture tool.
Next: the Alpaca camera, so that N.I.N.A. and PHD2 can use it. Not yet tested on stars.

How the SSAG behaves, and what was measured, is in [docs/ssag-protocol.md](docs/ssag-protocol.md).

## Build
Needs CMake 3.24 or later, Git, and a C++20 compiler. Libraries are downloaded on the first run.

    cmake -S . -B build
    cmake --build build --config Release --parallel
    ctest --test-dir build -C Release -j 6

## Take frames
On Windows, install Celestron's SSAG driver first. Connect the SSAG by USB-C, close its web page
and stop guiding, then:

    build/Release/ssag-capture --exposure 1 --gain 10 --count 5 --out captures

Without the hardware, run `ssag-simulator` in another window and add `--host 127.0.0.1 --port 8054`.

## Libraries
[IXWebSocket](https://github.com/machinezone/IXWebSocket) (BSD-3-Clause),
[JSON for Modern C++](https://github.com/nlohmann/json) (MIT) and, for the tests,
[doctest](https://github.com/doctest/doctest) (MIT).
