# SSAG web interface: what was measured

Tested 2026-12-30 over USB-C from Windows 11, indoors on a flat, out-of-focus field.
Not yet tested on stars.

## Connection
- USB ID `0525:A4A2`, an RNDIS network device. Windows 11 loads it as a serial port until
  Celestron's `ssag.inf` driver is installed. The SSAG is at 169.254.54.1.
- MQTT over WebSocket: `ws://169.254.54.1/streamapi`, user `app`, password `staraid`
  (both are in the page's own script). Payloads are JSON.
- Current settings are retained on `staraid/settings/<group>/<name>`.
- To change one, publish to `staraid/settings/<group>/<name>/<uuid>`. The reply arrives on
  the same topic plus `/response`, as `{"accepted": true}`.
- Message definitions are served at `/static/proto/*.proto`.

## Power
Works as a camera with only USB-C connected: it was cold-started with AUX unplugged, and
delivered raw frames at fixed exposures from 5 ms to 5 s.

## Settings used
| Topic (after `staraid/settings/`) | Payload |
|---|---|
| `mode/operation` | `{"OperatingMode":{"mode":"LIVEVIEW"}}`, or `IDLE` to stop |
| `sensorcontrol/autoexposure` | `{"SensorAutoExposure":{"enabled":false}}` |
| `sensorcontrol/exposure` | `{"SensorExposureTime":{"exposure_us":1000000}}` (documented 200 to 5000000) |
| `sensorcontrol/gain` | `{"SensorGain":{"gain":50}}` (0-100 analog, 101-200 digital). Measured from 1 to 100: 0.3 dB per step, so 20 steps double the brightness |
| `liveview/control` | `{"CaptureControl":{"control":"RAW","capture_raw":true,"capture_full":true,"remove_raw":true}}` |

A finished frame is announced on `staraid/liveview/stream` with `"raw": true` and a `path`.
Replace `/tmp/apex` in the path with `http://169.254.54.1/static` and GET it.

## Frames
- FITS, 16-bit container, 12-bit data (every value is a multiple of 16), saturating at 65520.
- `capture_full: true` gives 1928x1096. `false` gives the 1024x768 subframe (1.5 MB file).
- In a full frame the image occupies x 32-1895, y 32-1063 (1864x1032), with zeros on all
  four sides. The header's `VALID_X`/`VALID_Y` of 32 match this, but its
  `VALID_W`/`VALID_H` (1896x1064) are 32 too large: crop to 1864x1032.
- Exposure and gain used are in `SENSOR_EXPOSURE_TIME` (microseconds) and `SENSOR_GAIN`.

## Behaviour a client must handle
- **A raw request returns the frame in progress.** In Live View the SSAG exposes back to back.
  The frame's `timestamp` (milliseconds of SSAG uptime, same clock as `staraid/core`) marks the
  end of the exposure, and the notice arrives about 0.2 s later. So the frame may have started
  almost a full exposure before the request. For one that starts after a mount correction, wait
  for a notice of a frame that ended after the request, then ask.
- A new exposure time takes one or two more frames to appear.
- **Always send `remove_raw: true`.** Without it, raw frames (4.2 MB each) stay in the
  SSAG's memory, which had about 240 MB free. With it, each capture deletes the earlier ones.
- **Let auto-exposure settle before setting exposure and gain.** A late automatic adjustment
  can overwrite values sent straight after turning it off (seen about 0.6 s later). Waiting
  1.5 s first gave the requested exposure and gain (by their headers) in 12 of 12 frames over three starts.
- **Do not trust the gain in a header just after changing it.** It shows the new gain at once, but
  the frame can still have the old one: in 11 of 14 changes the first frame did. All of those had
  started before, or up to 0.24 s after, the change was accepted; every frame that started 0.28 s
  or more after it was right. The client skips frames that start within 0.5 s, and then 31 of 31
  first frames had the right brightness. Headers were right after all 8 exposure changes.
- **Check exposure and gain in every frame's header.** Settings are shared by all clients, so
  an open copy of the SSAG web page can change them mid-session. Keep that page closed.
- **Allow for startup.** About 15 s after power-on, some commands got no reply within 1.5 s.
- Exposure is rounded slightly: 20000 us becomes 19980 us.
- Live View cannot run while the SSAG is guiding (from the manual).

## Speed
| Exposure | Time between full raw frames, including download |
|---|---|
| 0.1 s (auto-exposure on) | 0.6 to 1.0 s |
| 1 s | 0.98 to 1.02 s |
| 2 s | 2.00 to 2.05 s |
| 5 s (USB only) | 5.05 to 5.06 s |

These are back-to-back frames. The C++ client measured, at 1 s:

| Mode | Time per frame |
|---|---|
| Overlapping (may have started before the request) | 1.0 s |
| Fresh (started after the request) | 2.0 s |

## Still open
- Star sensitivity and noise at guiding exposures.
- Whether it works on Linux.
- Runs longer than a minute.

`samples/flat-20ms-gain0.fits` is a full raw frame. Do not commit a full MQTT dump:
it includes the saved GPS location and serial number.
