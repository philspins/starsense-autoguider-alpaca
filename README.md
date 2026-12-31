# celestron-autoguider-driver
A custom driver for the Celestron StarSense Autoguider that allows it to be used as a USB guide camera in NINA

## Status
Working: `ssag-alpaca`, which presents the SSAG as an ASCOM Alpaca camera; a simulated SSAG; and a
command-line capture tool. ConformU 4.5.3, ASCOM's official checker, finds no errors or issues: its
camera check was run on a real SSAG, its Alpaca protocol check on the simulated one. PHD2 2.6.14,
N.I.N.A. 3.2 and N.I.N.A. Polaris take pictures with a real SSAG. Not yet tested: guiding, stars, and Linux.
One connection attempt got no answer from the SSAG, for an unknown reason, so logging in is tried up to 5 times.

How the SSAG behaves, and what was measured, is in [docs/ssag-protocol.md](docs/ssag-protocol.md).

## Build
Needs CMake 3.24 or later, Git, and a C++20 compiler. Libraries are downloaded on the first run.

    cmake -S . -B build
    cmake --build build --config Release --parallel
    ctest --test-dir build -C Release -j 12

## Use it as a camera
On Windows, install Celestron's SSAG driver first. Connect the SSAG by USB-C, close its web page
and stop guiding (they share the same settings), then run this and leave it open:

    build/Release/ssag-alpaca

Programs that support Alpaca should find "StarSense Autoguider" by themselves. If one does not, give it
the address `127.0.0.1` and port `11121`. The setup page, <http://127.0.0.1:11121/setup>, sets the gain that
every connection begins with (50 at first).

PHD2 2.6.14 needs the [ASCOM Platform](https://ascom-standards.org/) in between. Once only: open any ASCOM
camera chooser, turn on discovery in its Alpaca menu, choose the new "StarSense Autoguider" device and
accept the prompts. PHD2 then lists "StarSense Autoguider (ASCOM)". Enter a pixel size of 2.9 µm and a focal
length of 120 mm. PHD2's own gain setting has no effect on this camera: use the setup page.

- Exposures are 0.0002 to 5 seconds. Gain is 0 to 200, and up to 100 every 20 steps double the brightness. There is no cooling or binning.
- N.I.N.A. Polaris does not send a gain of 0, so the previous gain stays in use. Use 1 instead.
- Let one program use the camera at a time. If two do, disconnecting one disconnects the other.
- In the default readout mode every frame starts after it was asked for, so a 1 s frame takes about 2 s.
  "Overlapping frames" takes about 1 s, but a frame may include light from before the request.
- Only programs on this computer can connect. `--lan` allows others in your network; Alpaca has no password.

On Windows it can start by itself at sign-in, without a window (run this again after each build; `-Off` undoes it):

    powershell -ExecutionPolicy Bypass -File tools\autostart.ps1

## Focus motor
The same program offers a "Celestron Focus Motor" focuser, for the Celestron focus motor on its own USB cable.
Positions count from 0 at the inward end. CPWI shows the same count plus the motor's inward limit, which calibration sets
(2,378 on the motor tested), so its numbers are higher by that much. The motor must have been calibrated once with the hand control, CPWI or Celestron's Focuser Utility; close
those programs before connecting. On a real motor small moves and stops work, and end exactly on target;
ConformU has only been run with a simulated one. Moving inward and outward can leave a different focus because of play in the
focuser: in N.I.N.A. choose the backlash method "Overshoot" with 500 steps inward and 0 outward, as Celestron's manual describes for its programs.
To try it without the hardware:

    build/Release/ssag-alpaca --simulate-focuser --port 11122 --settings build/simulated.json

## Mount (tried indoors, not yet under the stars)
It also offers a "NexStar SE Mount" telescope, for a NexStar 6SE or 8SE without a wedge. It aligns from
plate-solved pictures and turns the motors itself, so nothing has to be done on the hand control. It passes ConformU's
conformance check with a simulated mount. On a real 6SE connecting, GoTo, tracking and stop work indoors; aligning
from pictures has only been tried on the simulated one.

**Cable.** Plug the focus motor into the mount's AUX port, or into the port the hand control normally uses, and its USB
cable into the computer: one cable then serves both. On a 6SE with motor version 5.14 the motors answer that way
without a hand control. The hand control's USB cable is the alternative. If both are there and you want that one, name its port with `--mount-port`. Close CPWI first.

The focus motor and the SSAG can share the USB hub of a ZWO ASI585MC Pro, with one cable to the computer: in a
one-minute test 50 pictures and 2,328 motor readings arrived without a loss. The ZWO camera was not taking pictures then.

**An evening with it**
1. Once only: enter your location and the highest safe altitude on the mount's [setup page](http://127.0.0.1:11121/setup).
2. Level the tripod and the tube, point the tube roughly north, then switch the mount on and connect. Check that the cables hang free.
3. In N.I.N.A., go to a target and centre it by plate solving, in about four parts of the sky. A button on the
   setup page will do this by itself; for now it exists for the simulated mount only, because it still needs
   something to solve the pictures.
4. GoTo and tracking work, and every later sync adds to the alignment. It lasts until the mount is switched off or moved.

It offers position, tracking, GoTo, sync, stop and arrow-button moves of up to 1° per second. Protections:

- GoTos and moves stay between altitudes of 5° and 60°, and tracking is switched off when it leads beyond them.
  Set the highest altitude at which neither the camera nor the focus motor touches the mount.
- It turns at most 270° to either side of where it was switched on, to protect the cables, and unwinds
  them by itself on the way to a target. Turning the mount by hand is not counted.
- Disconnecting stops the mount, tracking included. If the USB cable comes loose, the motors keep their last speed
  until it is back. After a minute it gives up: then switch the mount off.

It cannot park, find home or guide, so the arrow buttons in N.I.N.A. Polaris, which use guide pulses, do nothing.
Polaris gives up on a GoTo after 60 seconds.

To try it without the hardware, with the button, run this and open <http://127.0.0.1:11122/setup>:

    build/Release/ssag-alpaca --simulate-mount --simulate-focuser --port 11122 --settings build/simulated.json

`celestron-probe` reads what the focus motor and the mount report, without moving anything (`--simulate` to try it
without them). The next steps are in [docs/mount-and-focuser-plan.md](docs/mount-and-focuser-plan.md).

## Take frames without Alpaca
With the SSAG connected as above:

    build/Release/ssag-capture --exposure 1 --gain 10 --count 5 --out captures

Without the hardware, run `ssag-simulator` in another window and add `--host 127.0.0.1 --port 8054`
(for `ssag-alpaca`: `--ssag-host 127.0.0.1 --ssag-port 8054`).

## Libraries
[IXWebSocket](https://github.com/machinezone/IXWebSocket) (BSD-3-Clause),
[JSON for Modern C++](https://github.com/nlohmann/json) (MIT) and, for the tests,
[doctest](https://github.com/doctest/doctest) (MIT). The commands of the focus motor and
the mount's motors follow [INDI](https://github.com/indilib/indi)'s Celestron drivers (LGPL 2.1 or later).
