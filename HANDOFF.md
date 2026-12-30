# StarSense Autoguider Alpaca bridge: handoff

## Goal
Control mount, imaging camera, focus motor and guide camera through N.I.N.A. or
Polaris (https://github.com/DanWBR/NINA.Polaris). This project covers the guide
camera: expose a Celestron StarSense Autoguider (SSAG) as an ASCOM Alpaca camera,
using its stock firmware.

Host is undecided: Windows laptop, a spare Raspberry Pi 4, or a dedicated astro computer.

## Known (from manuals and forum posts, not yet tested on the device)
- Over USB-C, the SSAG serves a web page at http://169.254.54.1/ with Live View
  and firmware update. Celestron supplies a Windows driver for the connection.
- The newer manual (94040) describes auto/manual camera settings and TIFF capture.
  An older manual (94008) says Live View has no controls and adjusts itself.
- Live View is not available while the SSAG is guiding.
- The sensor is a Sony IMX462 (mono).
- The manual says to keep the SSAG connected to the mount by AUX during Live View.
  Use an AUX port only: the mount's autoguider port can damage it.
- No existing ASCOM, Alpaca or INDI camera driver was found.
- Polaris accepts INDI and ASCOM/Alpaca cameras, and has a built-in guider.

## Unknown: settle these first
1. Can exposure and gain be fixed through the web interface?
2. What do the settings, preview and TIFF requests look like?
3. Bit depth, resolution, and whether TIFF frames are raw.
4. Can it deliver a frame every 1-3 seconds?
5. Does the USB network connection work on Linux (Pi 4) without Celestron's driver?
6. Does it work as a camera without the mount's AUX connection?

## Step 1: capture the interface
1. Connect by USB-C and open http://169.254.54.1/ with browser dev tools on Network.
2. Start Live View, change exposure and gain, capture a TIFF.
3. Export the session as a HAR file and keep a sample TIFF. Put both in this folder.

Do not touch the Software Update page or send requests to its endpoints.

## Step 2: decide
Go ahead only if exposure can be fixed and usable frames arrive fast enough.
Otherwise stop and use a supported USB guide camera.

## Step 3: prototype
- Client for the SSAG web interface: settings, start capture, fetch frame.
- Alpaca Camera device: connect, exposure, gain, image-ready, image array.
- Alpaca discovery, so client apps can find it.
- A simulated SSAG for development without the hardware.
- Check with ASCOM ConformU, then PHD2, then N.I.N.A. or Polaris.

## Out of scope
Custom firmware: no published teardown, root access or recovery method was found,
update signing is unknown, and a bad flash could brick the device.

## Fallback
With a Celestron mount on CPWI, its PHD2 Server lets N.I.N.A. start, stop and dither
SSAG guiding. N.I.N.A. does not see the camera images. Untested with Polaris.
