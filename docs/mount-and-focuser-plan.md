# Plan: focus motor and mount drivers

Goal: one background program that offers the guide camera, the focus motor and the NexStar 6SE to
N.I.N.A. and Polaris over Alpaca, so CPWI does not have to run. The hand control must not be needed either:
the mount is aligned from plate-solved pictures.

## What is known
| | Focus motor | Mount |
|---|---|---|
| Connection | Its own USB cable: a serial port, USB ID 15A2:A50F, "Celestron Focuser" | USB on the hand control: a serial port, USB ID 067B:23A3 |
| Commands | Celestron's AUX packets, 9600 baud. Working example: INDI's `drivers/focuser/celestron.cpp` | Celestron's published NexStar commands, 9600 baud, plus AUX packets passed on to the motors |
| Before use | Must have been calibrated once (hand control, CPWI or Celestron's Focuser Utility) | Nothing with part 3. Without it: aligned on the hand control each time |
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

From Celestron's manual for the focus motor: positions count from 0 at the inward end, about 1,000 per turn of the knob.
"Move To" always arrives moving outward: an inward move goes 500 steps too far and comes back. On an SE mount the
motor may hit the base when the tube points straight up. By USB alone it needs a port that supplies 900 mA.

Measured in 1.6, on 31 December 2026, through our driver: moves of 100 and 1,000 steps, both ways, ended exactly on
target and stayed there. The speed is about 355 steps per second, so the whole range takes about two minutes. After a stop
the motor runs on by about 240 steps, and is still after 1.6 seconds. It answers while moving. It does not make the
500-step overshoot by itself, so that is done by the programs: in N.I.N.A. it has to be set as backlash compensation.
Left in 1.6: ConformU on the real motor, which uses the whole range.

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

## Part 3: alignment from pictures, without the hand control
The mount's motors know nothing about the sky. They take simple commands: report your angle, go to an angle, turn at
this speed, stop. So far the hand control turns the sky into angles. In this part the driver does that itself, as
CPWI and INDI's celestronaux driver do.

**Cable.** Celestron's CPWI manual says that the mount can be reached through the focus motor's USB port when the
focus motor is plugged into the mount's AUX port. An INDI user moved an AVX mount that way with no hand control
attached. Then one USB cable serves both, and the hand control can stay in its box. If this fails on the 6SE, the
hand control's USB cable can pass the same commands on; it would only have to be plugged in.

**An evening with it**
1. Set up the tripod level and the tube level, pointing roughly north, as for CPWI. Time comes from the computer, the
   place from the setup page (entered once).
2. Start the alignment. The mount goes to about four places in the sky, takes a picture at each and solves it.
3. GoTo and tracking work. Every later sync by N.I.N.A. or Polaris, as when centring a target, improves the alignment.

| Step | Work | Needs the telescope |
|---|---|---|
| 3.1 | `celestron-probe` reads the motors through the focus motor's cable, with the hand control unplugged too | yes, indoors is fine |
| 3.2 | Commands for the motors over either cable; simulated motors on a mount that is neither level nor facing north | no |
| 3.3 | Alignment model from one or more solved positions, rejecting ones that do not fit | no |
| 3.4 | Tracking: turning speeds for both motors, corrected all the time from their angles | no |
| 3.5 | Alignment by sync from N.I.N.A. and Polaris; ConformU | no |
| 3.6 | Real motors: small moves, stop, tracking speeds | yes, indoors is fine |
| 3.7 | One-button alignment with the guide camera; measure the angle between it and the main camera | yes, clear sky |

Status on 30 December 2026: 3.2 to 3.4 are done (`src/celestron/motors.*`, `alignment.*`, `src/alpaca/telescope.*`),
and in 3.5 ConformU's conformance check passes; N.I.N.A. and Polaris with the simulated mount are left. The one-button
alignment is written and works with a simulated solver. On a simulated mount turned by 12° and leaning by 1°, four
solved places bring GoTos and tracking within 0.03° everywhere. This replaces the driver of 2.3.

Not in the simulation, so real results will be worse: play in the gears, bending, and refraction (0.1° at an altitude of 10°).

To find out in 3.6: which way each motor counts and turns, whether speeds are in the expected unit, how close slow
GoTos end, and whether the motors move without the start-up commands that INDI sends when there is no hand control.

3.1 is done, on 31 December 2026: with the focus motor on the hand control's port and no hand control, both motors
(version 5.14) answer through the focus motor's USB cable, in about 9 ms, also through the USB hub of an ASI585MC Pro.
Their angles were 0 after switching on. The focus motor (version 7.16) reported limits of 0 and 0 until it was
calibrated with CPWI; since then 2,378 to 45,184, which makes 42,806 steps. That completes 1.5.

3.6 has begun, the same day, without a hand control and without start-up commands. The arrow-button command moves both
motors. Positive is clockwise seen from above, and upwards, as assumed; this was checked by eye. Measured speeds are
0.2675 and 1.000 degrees per second, as in the manual. After a stop at 1 degree per second the mount runs on by about 0.1 degree.
The tracking command gives 0.1000 degrees per second when asked for 0.1, both ways, and slow GoTos (1 degree per second) end within 0.006 degree.

Fast GoTos (5 degrees per second) are rough. They take about 2 degrees to brake and end 0.2 to 0.6 degree from the target.
Two of five first ran 3.6 and 3.9 degrees too far and came back, and "finished" is reported while the mount is still running
out. So the driver uses them for longer ways only, aims them 5 degrees short and does the rest slowly, and the
simulated mount now behaves the same way.

3.6 is done, on 31 December 2026: the driver moved the real mount over Alpaca, indoors. GoTos of 30 and 45 degrees took 15 and 17
seconds, ended within 7 arcseconds by the motors' own count and never went more than 0.04 degree past the target. Tracking for a minute stayed
within 1 arcsecond typically. A stop in the middle of a fast GoTo took 1.5 seconds and 2.6 degrees. None of
this says how well it follows the sky: that needs stars.

The same day the mount also answered the question whether its own cordwrap prevention is on (command 0x3B): it was off.
The driver's rotation limit has been reached on the simulated mount only.

What must be decided or found out:
- **Who solves the pictures for the one-button alignment.** The SSAG has its own sky recognition, which would need no
  extra program, but how to use it must be worked out under the stars. Otherwise ASTAP, which N.I.N.A. can use too.
- **Losing the connection matters more.** Without the hand control nothing else corrects the tracking: the motors keep
  their last speed. The driver must get the link back quickly, and stop the mount when it exits.
- The altitude limits, cable protection and confirmed stops of part 2 stay. Before the first solved picture the
  altitude is only known if the tube started level, so that is asked for.
- Loosening a clutch or carrying the mount ends the alignment.

Steps 2.5 and 2.6 are replaced by 3.6 and 3.7. The driver from 2.3 keeps its Alpaca side and its protections.

## Part 4: guiding, only if it proves useful
On an alt-azimuth mount the image rotates whatever the guiding does, so exposures stay at about 10 to 20 s.
Guiding would mainly stop slow drift; N.I.N.A.'s centring between exposures may already be enough.

- The mount's built-in guide pulses need motor firmware 6.12 or later (INDI's rule). The versions listed for the
  6SE are 5.12 and 5.14, so they are probably missing. Step 2.1 settles this.
- Without them, a correction is a short move at the slowest speed. Celestron's document says that such moves
  conflict with alt-azimuth tracking, so this may not work well. It must be measured.
- Programs ask for corrections in right ascension and declination. This mount moves in altitude and azimuth,
  so the driver must convert them for the part of the sky it points at.

Decide after 3.7, from the drift measured between exposures.

## Order
3.1 and 1.5 at the next indoor session, 3.2 to 3.5 without the telescope, then 1.6, 3.6 and 3.7. Part 4 is decided later.

## Sources
- INDI: <https://github.com/indilib/indi/tree/master/drivers/focuser>, `drivers/telescope/celestrondriver.cpp`
- Celestron's NexStar Communication Protocol 1.2: <https://s3.amazonaws.com/celestron-site-support-files/support_files/1154108406_nexstarcommprot.pdf>
- CPWI manual, page 3 (USB through the focus motor) and pages 7 to 12 (alignment): <https://globes-and-maps.com/Produktdownloads/52295_2_Celestron-PWI-EN.pdf>
- INDI's driver for the motors: <https://github.com/indilib/indi-3rdparty/tree/master/indi-celestronaux>
- Moving an AVX through the focus motor: <https://forum.indilib.org/t/celestron-aux-driver-via-focus-motor-usb/12142>
- NexStar AUX command set, A. Paquette, 2003: <https://www.astro.louisville.edu/software/xmtel/archive/xmtel-indi-6.0/xmtel-6.0l/support/nexstar/NexStar_AUX_commands_10.pdf>
- 6SE firmware versions: <https://nexstarsite.com/Firmware/SE68Firmware.htm>
- Focus motor manual: "Focus Motor for SCT & EdgeHD", model 94155, from Celestron's product page
- Focus motor: <https://nexstarsite.com/Book2/Updates/CelestronFocusMotor.htm>
- ASCOM focuser and telescope rules: <https://ascom-standards.org/newdocs/focuser.html>, <https://ascom-standards.org/newdocs/telescope.html>
