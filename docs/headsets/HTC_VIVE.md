# HTC Vive, Vive Pro and Vive Pro 2

**Tried on hardware:** the Vive Pro, in part (see [On a Vive Pro](#on-a-vive-pro)); the Vive and the Vive Pro 2, no.
Built from the open Lighthouse drivers (Monado's, OpenHMD's, libsurvive, and the community Vive Pro 2 driver) and
checked without the headsets. Reports from owners are very welcome.

The Vives use the `lighthouse` driver, shared with the [Valve Index](VALVE_INDEX.md), and the `metalvr-lighthouse`
script, which finds which one is on USB. Their position and their controllers' come from your base stations through
libsurvive, which the release includes.

| | Vive | Vive Pro | Vive Pro 2 |
|---|---|---|---|
| Video into the Mac | HDMI (the Mac's own HDMI port) or mini DisplayPort | DisplayPort (USB-C or Thunderbolt to DisplayPort) | DisplayPort; its sharpest modes need DisplayPort's compression (DSC) |
| USB | `0bb4:2c87` with `28de:2000` | `0bb4:0309` or `030e` with `28de:2300` | `0bb4:0342` with `28de:2300` |
| Display macOS hides as a headset's | `22d2:aa01` | `22d2:aa02` (seen on one; `aa03` is a guess for other revisions) | `22d2:aa04` |
| Base stations | 1.0 | 1.0 or 2.0 | 1.0 or 2.0 |
| Controllers | Vive wands (or Index controllers) | Vive wands or Index controllers | Vive wands or Index controllers |

## What you need

- An Apple silicon Mac with the video output in the table, the headset's link box (Vive, Vive Pro) or its adapter
  (Vive Pro 2), its USB in a USB 3 port, and its power.
- Base stations, and controllers already paired with the headset (pairing is done once in SteamVR on Windows or
  Linux; the pairing lives in the headset's receivers).
- MetalSharp, its Windows Steam, and SteamVR there for SteamVR games.

## Setting up and playing

As for the Index ([VALVE_INDEX.md](VALVE_INDEX.md#setting-up-and-playing)): `metalvr-lighthouse install`, `display`,
`setup`, then `steamvr` or `game APPID`. `metalvr-lighthouse status` names the Vive it finds on USB.

**The Vive Pro 2's modes.** `metalvr-lighthouse start --pro2-mode N` switches the headset to a mode first:

| N | Size | Rate |
|---|---|---|
| 0 | 2448×1224 | 90 Hz |
| 1 | 2448×1224 | 120 Hz |
| 2 | 3264×1632 | 90 Hz |
| 3 | 3680×1836 | 90 Hz |
| 4 | 4896×2448 | 90 Hz (needs DSC) |
| 5 | 4896×2448 | 120 Hz (needs DSC) |

Mode 2 is the largest an Apple silicon Mac is expected to drive without DSC.

`--passthrough` shows the room through the headset's front camera (or the Vive Pro's two) in MetalVR's home.

When using libsurvive, MetalVR reads each paired controller's configuration first. The two readers share a
Watchman receiver, and simultaneous reads can split one reply between them. The controller serial in the
configuration links a wand's tracked pose to its inputs even if the receivers are discovered in a different order.

## What works, checked without the headset

| | Checked by |
|---|---|
| Finding each on USB and telling them apart (Vive, Vive Pro, Vive Pro 2, Index; a Rift is never taken for one) | `headset-protocols` |
| Their configuration from their firmware: lenses, IMU calibration | `headset-protocols` |
| Each one's lens correction, the Vive Pro 2's upside-down image, drawn offscreen | `panel-vive`, `panel-vive-pro`, `panel-vive-pro-2` |
| Head rotation from the IMU; the Vive Pro's and Pro 2's IPD and proximity | `headset-protocols` |
| The Vive Pro 2's mode commands | `headset-protocols` |
| Vive wands through their Watchman radio: buttons, trackpad, trigger, rotation, battery, haptics | `headset-protocols` |
| The Vive controller profile in OpenXR | `native-vive-wands` |
| Positions from the base stations, through libsurvive | `libsurvive` (libsurvive's own simulated room) |
| The display overrides the script writes, including the Vive Pro 2's EDID patches copied from Apple's | `metalvr display` with `METALVR_DISPLAY_DRY_RUN=1`, by hand |

Built, but not covered by a test: SteamVR's Vive wands from MetalVR's SteamVR driver.

## On a Vive Pro

One Vive Pro (`0bb4:0309` with `28de:2300`, Lighthouse 1.0 base stations, Vive wands) on an Apple silicon MacBook
Pro, December 2026:

| | |
|---|---|
| Display | macOS reads it as "VIVE Pro", `22d2:aa02`, 2880×1600, and hides it as a headset's. After `display`, MetalVR draws on it at 90 Hz (refresh measured at 11.106 ms). |
| USB | Through the link box's USB-A with an A-to-A cable and a USB-C adapter into the Mac. A USB-A-to-C cable with its C end in the Mac does not work: nothing appears. |
| Configuration | The Lighthouse receiver (`28de:2300`) stalls every other feature request on macOS (`0xe0005000`); the request after a stall succeeds. `hid::getFeature` tries a stalled request again, and with that the configuration is read and the headset is named with its serial number. |
| Head rotation | From the IMU, the right way up. |
| Native OpenXR applications | Two Metal applications ran on it through the macOS runtime. |
| Positions from the base stations | On a Vive Pro close to a Lighthouse 1.0 station, long sweeps can look like sync flashes. Counting distinct flashes in their expected time slots restored tracking in three recorded sessions. A timing lock does not guarantee accurate poses. Live calibration and motion still need testing. |
| Vive wands | Two paired Vive wands on a Vive Pro were identified and stayed on until manually switched off in a short macOS hardware test. The receiver can take several seconds to return a wand’s configuration. |

Not tried on it: SteamVR games, the cameras and `--passthrough`, the IPD and proximity sensors, haptics.

## Unknown until tried on one

- Whether macOS shows the Vive's and the Vive Pro 2's display and in which modes; the pixel-clock limit; DSC for the
  Vive Pro 2.
- Power-on, the IMU's axes, and USB access to the Vive's and the Vive Pro 2's interfaces on macOS.
- Whether any Vive Pro's display is `aa03`.
- The Vive Pro 2's `chipreset` re-enumeration after a mode change.
- libsurvive's tracking with real base stations on a Mac, and Lighthouse 1.0 tracking quality.
- The lens correction on real lenses, and haptics.

## Not supported

- The original Vive's cameras through anything but MetalVR's home; eye tracking (the Vive Pro Eye's).
- Without base stations, rotation only.

## When it doesn't work

As for the Index ([VALVE_INDEX.md](VALVE_INDEX.md#when-it-doesnt-work)). A Vive's HDMI must go into the Mac's own
HDMI port: through a hub or adapter, macOS may read the display and never turn it on.

The research and sources: [HEADSETS.md](../HEADSETS.md#phase-g-htc-vive) and
[HEADSETS.md](../HEADSETS.md#phase-h-htc-vive-pro-and-vive-pro-2).
