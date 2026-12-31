# Celestron Alpaca
One small background program that lets N.I.N.A. and other astronomy programs use these devices directly, without
CPWI, without a hand control and without changing any firmware:

| Device | Appears as | Tried on a real one |
|---|---|---|
| StarSense Autoguider (SSAG) | Camera "StarSense Autoguider" | Takes pictures in N.I.N.A., N.I.N.A. Polaris and PHD2. Not yet: guiding, stars |
| Focus Motor for SCT and EdgeHD | Focuser "Celestron Focus Motor" | Exact moves and stops, indoors. Not yet: N.I.N.A., autofocus |
| NexStar 6SE or 8SE, without a wedge | Telescope "NexStar SE Mount" | On a 6SE: GoTo, tracking and stop, indoors. Not yet: N.I.N.A., aligning, stars |

It speaks [ASCOM Alpaca](https://ascom-standards.org/) and is written in C++ for Windows; Linux is not yet tested.
Each device also has a simulated version, to try it without the hardware. This is a private project, not made or
supported by Celestron. **It moves a real telescope: stay near the power switch until you trust it.**

ConformU 4.5.3, ASCOM's official checker, finds no errors in its conformance check of any of the three (the camera was real, the others
simulated). Its separate protocol check passes for the camera and the focuser. For the mount it stops at one question about guide pulses,
where it contradicts the conformance check.

## Build
Needs CMake 3.24 or later, Git, and a C++20 compiler. Libraries are downloaded on the first run.

    cmake -S . -B build
    cmake --build build --config Release --parallel
    ctest --test-dir build -C Release -j 12

## Connect the cables
| Cable | From | To |
|---|---|---|
| USB | SSAG | Computer, or a USB hub on the telescope |
| USB | Focus motor | Computer, or the same hub |
| AUX | Focus motor | The mount's AUX port, or the port the hand control normally uses |

The focus motor's USB cable then also reaches the mount, so neither a hand control nor a cable of its own is needed.
**Never plug the SSAG into the mount's autoguider port: that can damage it.** The USB hub of a ZWO ASI585MC Pro
works, with one cable to the computer: in a one-minute test 50 pictures and 2,328 motor readings arrived without a
loss. The ZWO camera was not taking pictures then.

Without a focus motor, the hand control's USB cable reaches the mount; no alignment is done on it. If both are
connected and you want that one, name its port with `--mount-port`.

## Run it
Close CPWI, then run this and leave it open:

    build/Release/celestron-alpaca

On Windows it can start by itself at sign-in, without a window (run this again after each build; `-Off` undoes it):

    powershell -ExecutionPolicy Bypass -File tools\autostart.ps1

Programs that support Alpaca should find the devices by themselves. If one does not, give it the address `127.0.0.1`
and port `11121`. Settings are on the setup page, <http://127.0.0.1:11121/setup>. Only programs on this computer can
connect. `--lan` allows others in your network; Alpaca has no password.

To try the focus motor and the mount without the hardware, run this and open <http://127.0.0.1:11122/setup>:

    build/Release/celestron-alpaca --simulate-mount --simulate-focuser --port 11122 --settings build/simulated.json

## StarSense Autoguider as a camera
On Windows, install Celestron's SSAG driver first. Close the SSAG's web page and stop its own guiding, because they
share the same settings. The setup page sets the gain that every connection begins with (50 at first).

- Exposures are 0.0002 to 5 seconds. Gain is 0 to 200, and up to 100 every 20 steps double the brightness. There is no cooling or binning.
- N.I.N.A. Polaris does not send a gain of 0, so the previous gain stays in use. Use 1 instead.
- Let one program use the camera at a time. If two do, disconnecting one disconnects the other.
- In the default readout mode every frame starts after it was asked for, so a 1 s frame takes about 2 s.
  "Overlapping frames" takes about 1 s, but a frame may include light from before the request.
- Logging in to the SSAG is tried up to 5 times, because one attempt once got no answer, for an unknown reason.

PHD2 2.6.14 needs the [ASCOM Platform](https://ascom-standards.org/) in between. Once only: open any ASCOM
camera chooser, turn on discovery in its Alpaca menu, choose the new "StarSense Autoguider" device and
accept the prompts. PHD2 then lists "StarSense Autoguider (ASCOM)". Enter a pixel size of 2.9 µm and a focal
length of 120 mm. PHD2's own gain setting has no effect on this camera: use the setup page.

How the SSAG behaves, and what was measured, is in [docs/ssag-protocol.md](docs/ssag-protocol.md).

## Focus motor
It must have been calibrated once, with CPWI, Celestron's Focuser Utility or a hand control. It remembers that.

- Positions count from 0 at the inward end. CPWI shows the same count plus the motor's inward limit, which calibration
  sets (2,378 on the motor tested), so its numbers are higher by that much.
- It turns about 355 steps per second, so its whole range takes about two minutes.
- Because of play in the focuser, arriving from the other side can give a different focus. In N.I.N.A. choose the
  backlash method "Overshoot" with 500 steps inward and 0 outward. This is how Celestron's manual describes "Move To".

## Mount
It aligns from plate-solved pictures and steers both motors itself. The mount only knows how far it has turned since it
was switched on, not where north is. So the setup page shows this rotation, and a compass that starts with the first
solved picture.

**An evening with it**
1. Once only: enter your location and the highest safe altitude on the mount's [setup page](http://127.0.0.1:11121/setup).
2. Level the tripod and the tube, point the tube roughly north, then switch the mount on and connect. Check that the cables hang free.
3. In N.I.N.A., go to a target and centre it by plate solving, in about four parts of the sky. A button on the
   setup page will do this by itself; for now it exists for the simulated mount only, because it still needs
   something to solve the pictures.
4. GoTo and tracking work, and every later sync adds to the alignment. It lasts until the mount is switched off or
   moved, or this program is started again.

It offers position, tracking, GoTo, sync, stop and arrow-button moves of up to 1° per second. Protections:

- GoTos and moves stay between altitudes of 5° and 60°, and tracking is switched off when it leads beyond them.
  Set the highest altitude at which neither the camera nor the focus motor touches the mount.
- Like Celestron's cordwrap prevention, but always on: it turns at most 270° to either side of where it was switched
  on, and unwinds by itself on the way to a target. Tracking may go 60° further before it is switched off. The limit can
  be set to 180° to 360°. Turning the mount by hand is not counted, and neither are cables already wound up at switch-on.
- When connecting, it checks whether the mount's own cordwrap prevention is on, because the two can get in each other's
  way. If so, the setup page says how to switch it off.
- Disconnecting stops the mount, tracking included. If the USB cable comes loose, the motors keep their last speed
  until it is back. After a minute it gives up: then switch the mount off.

It cannot park, find home or guide, so the arrow buttons in N.I.N.A. Polaris, which use guide pulses, do nothing.
Polaris gives up on a GoTo after 60 seconds.

## Tools
- `celestron-probe` reads what the focus motor and the mount report, without moving anything.
- `ssag-capture` takes pictures without Alpaca: `build/Release/ssag-capture --exposure 1 --gain 10 --count 5 --out captures`
- `ssag-simulator` is a simulated SSAG. Run it in another window and add `--host 127.0.0.1 --port 8054` to
  `ssag-capture`, or `--ssag-host 127.0.0.1 --ssag-port 8054` to `celestron-alpaca`.

What was measured on the real devices, and the next steps, are in
[docs/mount-and-focuser-plan.md](docs/mount-and-focuser-plan.md).

## Libraries
[IXWebSocket](https://github.com/machinezone/IXWebSocket) (BSD-3-Clause),
[JSON for Modern C++](https://github.com/nlohmann/json) (MIT) and, for the tests,
[doctest](https://github.com/doctest/doctest) (MIT). The commands of the focus motor and
the mount's motors follow [INDI](https://github.com/indilib/indi)'s Celestron drivers (LGPL 2.1 or later).

## Licence
This project is under the GPLv3, see [LICENSE](LICENSE). Celestron's manuals, which it was written with, are not included:
[docs/reference](docs/reference/README.md) says where to get them.
