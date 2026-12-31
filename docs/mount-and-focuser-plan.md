# Plan: focus motor and mount drivers

Goal: one background program that offers the guide camera, the focus motor and the NexStar 6SE to
N.I.N.A. and Polaris over Alpaca, so CPWI does not have to run.

## What is known
| | Focus motor | Mount |
|---|---|---|
| Connection | Its own USB cable: a serial port, USB ID 15A2:A50F, "Celestron Focuser" | USB on the hand control: a serial port, USB ID 067B:23A3 |
| Commands | Celestron's AUX packets, 9600 baud. Working example: INDI's `drivers/focuser/celestron.cpp` | Celestron's published NexStar commands, 9600 baud, plus AUX packets passed on to the motors |
| Before use | Must have been calibrated once (hand control, CPWI or Celestron's Focuser Utility) | Must be aligned on the hand control each time |
| Alternative | Celestron has its own ASCOM driver for the USB cable. N.I.N.A. users have reported wrong positions and lost connections with it | CPWI |

INDI's code is LGPL 2.1 or later, which this project's GPLv3 permits. Files based on it say so.

## Safety rules, both devices
1. Only open a port whose USB ID matches, or one named by the user. Never send test messages to other ports.
2. Reading comes first. A command that moves something is sent only after a client asks for it.
3. Stop always works: it is repeated until the device confirms it, also after a lost connection.
4. "Stopped" is reported only when the position no longer changes.
5. No firmware, factory-reset or unknown commands. No calibration without someone starting it by hand.
6. Every new command is tried on a simulated device before the real one.

## Part 1: focus motor
| Step | Work | Needs the telescope |
|---|---|---|
| 1.1 | Serial port and packet format, tested against published example packets | no |
| 1.2 | Simulated focus motor, including faults: lost and damaged replies, wrong positions, unplugging, a stuck motor | no |
| 1.3 | The driver: limits read from the motor, confirmed positions, stop, reconnect | no |
| 1.4 | Alpaca focuser next to the camera; ConformU; N.I.N.A. and Polaris with the simulated motor | no |
| 1.5 | Real motor, reading only: version, limits, position | yes, indoors is fine |
| 1.6 | Real motor, small moves (100, then 1,000 steps), stop halfway, then ConformU | yes, indoors is fine |
| 1.7 | Autofocus on stars | yes, clear sky |

Status on 30 December 2026: 1.1 to 1.3 are done, and ConformU passes with the simulated motor. Left in 1.4:
N.I.N.A. and Polaris with the simulated motor.

Done when ConformU has no errors on the real motor and N.I.N.A. completes an autofocus run.

To find out in 1.5 and 1.6: speed in steps per second, how closely it stops at the target, whether it answers
while moving, and what the "finished" flag says after a stop.

## Part 2: mount
| Step | Work | Needs the telescope |
|---|---|---|
| 2.1 | Read-only probe: hand control and motor versions, aligned or not, tracking mode, position | yes, indoors is fine |
| 2.2 | Simulated hand control and mount | no |
| 2.3 | Alpaca telescope: position, tracking, GoTo, sync, stop, slow moves | no |
| 2.4 | ConformU and N.I.N.A. on the simulated mount | no |
| 2.5 | Real mount: small moves with a hand on the power switch, stop, then GoTo | yes, indoors is fine |
| 2.6 | GoTo and plate-solved centring on stars | yes, clear sky |

Status on 30 December 2026: 2.2 is done (`src/sim/mount.*`), with the hand control's commands
(`src/celestron/hand_control.*`). The program for 2.1, `celestron-probe`, is ready; it reads the mount and the
focus motor, and moves nothing. The simulator guesses what Celestron's document leaves open: that a refused GoTo
is answered like an accepted one, and how a move upsets the tracking. The arrow-button speeds are from the manual.

2.3 is done (`src/alpaca/telescope.*`), and ConformU's conformance check passes on the simulated mount. Its
protocol check stops at IsPulseGuiding: it expects a value where ASCOM's rules, and the conformance check, want
"not implemented" from a mount without guide pulses. With a value there, it passes. Left in 2.4: N.I.N.A. and Polaris.

To find out in 2.5: whether tracking resumes by itself after a stop, whether "GoTo in progress" is true at once and
until the end, how close GoTos end (0.5° counts as arrived), how fast it stops, and which way round GoTos turn.

For the driver, from Celestron's document:
- Answers can take 3.5 s, so programs must be served from remembered values, as with the focus motor.
- Cancelling a GoTo does not stop a slow move, so a stop must do both.
- With alt-azimuth tracking on, slow moves upset the tracking. Switch it off, move, and switch it on again.
- Sync needs hand control version 4.10 or later.
- The hand control's USB chip is a common one, so the port is only chosen by itself if there is exactly one.

Extra limits for the mount: a highest altitude, so that the camera cannot hit the base near the zenith; a GoTo is
refused when the mount is not aligned; turning is limited so that the cables do not wind up.

Done when N.I.N.A. can go to a target, centre it by plate solving and take a sequence without CPWI.

## Part 3: guiding, only if it proves useful
On an alt-azimuth mount the image rotates whatever the guiding does, so exposures stay at about 10 to 20 s.
Guiding would mainly stop slow drift; N.I.N.A.'s centring between exposures may already be enough.

- The mount's built-in guide pulses need motor firmware 6.12 or later (INDI's rule). The versions listed for the
  6SE are 5.12 and 5.14, so they are probably missing. Step 2.1 settles this.
- Without them, a correction is a short move at the slowest speed. Celestron's document says that such moves
  conflict with alt-azimuth tracking, so this may not work well. It must be measured.
- Programs ask for corrections in right ascension and declination. This mount moves in altitude and azimuth,
  so the driver must convert them for the part of the sky it points at.

Decide after 2.6, from the drift measured between exposures.

## Order
Part 1, then 2.1 at the next indoor session, then the rest of part 2. Part 3 is decided later.

## Sources
- INDI: <https://github.com/indilib/indi/tree/master/drivers/focuser>, `drivers/telescope/celestrondriver.cpp`
- Celestron's NexStar Communication Protocol 1.2: <https://s3.amazonaws.com/celestron-site-support-files/support_files/1154108406_nexstarcommprot.pdf>
- NexStar AUX command set, A. Paquette, 2003: <https://www.astro.louisville.edu/software/xmtel/archive/xmtel-indi-6.0/xmtel-6.0l/support/nexstar/NexStar_AUX_commands_10.pdf>
- 6SE firmware versions: <https://nexstarsite.com/Firmware/SE68Firmware.htm>
- Focus motor: <https://nexstarsite.com/Book2/Updates/CelestronFocusMotor.htm>
- ASCOM focuser and telescope rules: <https://ascom-standards.org/newdocs/focuser.html>, <https://ascom-standards.org/newdocs/telescope.html>
