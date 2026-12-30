# celestron-autoguider-driver
A custom driver for the Celestron StarSense Autoguider that allows it to be used as a USB guide camera in NINA

## Status
Working: `ssag-alpaca`, which presents the SSAG as an ASCOM Alpaca camera; a simulated SSAG; and a
command-line capture tool. Checked with a real SSAG and ASCOM's Python client.
Not yet tested: ConformU, PHD2, N.I.N.A., stars, and Linux.

How the SSAG behaves, and what was measured, is in [docs/ssag-protocol.md](docs/ssag-protocol.md).

## Build
Needs CMake 3.24 or later, Git, and a C++20 compiler. Libraries are downloaded on the first run.

    cmake -S . -B build
    cmake --build build --config Release --parallel
    ctest --test-dir build -C Release -j 10

## Use it as a camera
On Windows, install Celestron's SSAG driver first. Connect the SSAG by USB-C, close its web page
and stop guiding (they share the same settings), then run this and leave it open:

    build/Release/ssag-alpaca

Programs that support Alpaca should find "StarSense Autoguider" by themselves. If one does not, give it
the address `127.0.0.1` and port `11121`. The setup page, <http://127.0.0.1:11121/setup>, sets the starting gain.

- Exposures are 0.0002 to 5 seconds and gain is 0 to 200. There is no cooling or binning.
- In the default readout mode every frame starts after it was asked for, so a 1 s frame takes about 2 s.
  "Overlapping frames" takes about 1 s, but a frame may include light from before the request.
- Only programs on this computer can connect. `--lan` allows others in your network; Alpaca has no password.

## Take frames without Alpaca
With the SSAG connected as above:

    build/Release/ssag-capture --exposure 1 --gain 10 --count 5 --out captures

Without the hardware, run `ssag-simulator` in another window and add `--host 127.0.0.1 --port 8054`
(for `ssag-alpaca`: `--ssag-host 127.0.0.1 --ssag-port 8054`).

## Libraries
[IXWebSocket](https://github.com/machinezone/IXWebSocket) (BSD-3-Clause),
[JSON for Modern C++](https://github.com/nlohmann/json) (MIT) and, for the tests,
[doctest](https://github.com/doctest/doctest) (MIT).
