# Revopoint POP 4: USB protocol for third-party software

A host program can drive the POP 4 entirely over USB. It can pick any of the five scan modes, switch every light, set exposure and gain, and read raw stereo IR and colour frames. The scanner sends raw images, not depth. The host reconstructs depth itself, using calibration stored on the scanner.

This was reverse-engineered from Revopoint's own SDK library and its logs, then tested on one scanner. Revopoint publishes no documentation for this protocol. Status as of December 2026.

Not affiliated with or endorsed by Revopoint. These are interoperability notes from independent testing; use them at your own risk.

Figures, all from one POP 4 on its calibration board: [scan modes](figures/1_scan_modes.jpg), [buffer layouts](figures/2_buffer_layouts.jpg), [lights](figures/3_lights.jpg), [exposure, gain and emitter controls](figures/4_controls.jpg).

## Contents

1. [Evidence levels and safety](#1-evidence-levels-and-safety)
2. [USB layout](#2-usb-layout)
3. [Control channel (HID)](#3-control-channel-hid)
4. [Registers](#4-registers)
5. [Video formats](#5-video-formats)
6. [Scan modes](#6-scan-modes)
7. [Lights](#7-lights)
8. [Exposure, gain and frame rate](#8-exposure-gain-and-frame-rate)
9. [Colour camera](#9-colour-camera)
10. [Calibration on the scanner](#10-calibration-on-the-scanner)
11. [Scanner resets](#11-scanner-resets)
12. [Bring-up sequence](#12-bring-up-sequence)
13. [Claims that circulate but are wrong](#13-claims-that-circulate-but-are-wrong)
14. [Unknowns](#14-unknowns)

---

## 1. Evidence levels and safety

Every fact carries one of three tags:

| Tag | Meaning |
|---|---|
| **[M] Measured** | Observed on a POP 4: the command was sent, the frames were captured, the result was seen. |
| **[S] SDK** | Read from the vendor's SDK library (`3DCamera.dll` 3.2.441.0, shipped with Revo Scan 6.4.5) or from the log it writes. Not exercised directly. |
| **[I] Inferred** | A reasoned guess from names, numbers or images. Treat it as a hypothesis. |

- **Tested firmware:** `v5.3.99.20261010|v102.0.4.0930` (internal version `v1.0.01.20251106`). Other firmware may differ.
- **Tested host:** all tests used a Windows host. Nothing in the protocol depends on it, but Linux (V4L2) and macOS camera stacks are untested.

> **Opening an IR video stream fires the lasers.** No command is needed: the projector starts with the stream and stops when the stream closes. Point the scanner away from people before opening any stream. [M]

> **Stay volatile.**
> - Every register value in this document is one the vendor software itself sends, and register writes clear on reboot.
> - The control channel is a root shell, and the vendor software uses it to write files and flash firmware. Never write under `/data`, where the factory calibration lives. Never remount filesystems, and never run the flash or OTA tools.
> - Avoid register values you haven't seen the vendor send.

---

## 2. USB layout

The POP 4 is one composite device, VID `0x2207` (Rockchip), PID `0x110C`, with three interfaces. [M]

| Interface | Class | Carries |
|---|---|---|
| 0 | UVC video | The two IR cameras: raw 8-bit stereo images, several packed into one buffer per frame. Not a depth map. |
| 2 | UVC video | The colour camera, MJPEG 1280×1024. |
| 4 | HID | Control: shell commands (which write registers) and typed getters. |

- **Hardware:** a Rockchip SoC with 4× Cortex-A7 and about 450 MB RAM, running Linux 6.1 and BusyBox 1.36. The root filesystem is read-only; `/tmp` is in RAM. [M]
- **Camera name:** the IR camera's UVC name is `POP4-REVO-DepthCam` **followed by a newline character**. Tools that open cameras by exact name fail; open the device by path instead. [M]
- **HID interface:** it uses usage page `0x8C`, the standard bar-code-scanner page, so the OS may list it as a bar code reader. Its serial-number string is empty; the serial is on the USB device. [M]
- **Wi-Fi:** the scanner also has a Wi-Fi access-point mode. It is not covered here.

---

## 3. Control channel (HID)

Every exchange is one request and one reply: write one 1025-byte output report, then read one 1025-byte input report. There are no feature reports. [M] The layout is also confirmed in the SDK's frame builder. [S]

### Request layout

| Offset | Size | Content |
|---|---|---|
| 0 | 1 | Report ID, `0` |
| 1 | 4 | Magic `5A 5A 5A 5A` |
| 5 | 1 | Type |
| 6 | 1 | Subtype |
| 7 | 1 | Status, `0` |
| 8–40 | 33 | Zero |
| 41 | 4 | Payload length, u32 little-endian |
| 45 | n | Payload |

The reply has the same layout without the report-ID byte:

| Reply offset | Content |
|---|---|
| 0 | Magic |
| 4 | Type |
| 5 | Subtype |
| 6 | **Status:** `1` = success, `3` = not supported |
| 40 | Payload length |
| 44 | Payload |

The SDK writes only the bytes it uses and lets the HID layer pad the report. Most OS APIs require the full 1025 bytes. [S]

### Frame types

| Type/sub | Purpose | Payload | Evidence |
|---|---|---|---|
| `01/01` | Run a shell command on the scanner | Command text, NUL-terminated, at most 485 bytes. The reply payload is the command's output text, NUL-terminated. | [M] |
| `06/05` | Typed getter | 256 bytes: int32 getter ID, int32 subtype (`1` = current value, `0x1111` = range), rest zero. The reply echoes the two ints, then gives the values. | [M] |
| `03/05` | "Face flag", a boolean (0 on POP 4) | none | [M] |

- **Long commands:** for commands longer than 485 bytes, the SDK writes the command to `/tmp/.longCmd.sh` and runs `sh /tmp/.longCmd.sh`. [S]
- **Long output:** we never received output longer than one report, so it is unknown how longer output is split across reports.

### Getters

All values below were read from the device. [M]

| ID | Returns | Example reply values |
|---|---|---|
| 7 | Firmware version string, at payload + 8 | `v5.3.99.20261010\|v102.0.4.0930` |
| 19 | Temperatures: a count, then the CPU and NTC sensors in m°C | `[4, 25570, 23349, 23240, 23403]` = CPU 25.6 °C |
| 110 | Depth exposure: current, min, max | `[5001, 1, 50000]` |
| 111 | Colour exposure: current, min, max (log2 seconds) | range −13 to 2 |
| 116 | Colour white balance in K: current, min, max | `[6194, 2800, 7500]` |
| 0xCC | Internal version string | `v1.0.01.20251106` |
| 0xD1 | Power supply | `[0, 0, 5000, 1500]`, probably mV and mA |
| 14 | Buffer read | all zero |
| 0xCB, 0xCE | Clock, battery | status 3: unsupported on POP 4 |

- **Health check:** getter 7 is a cheap way to check the scanner is responding.
- **Property map:** the SDK maps colour-camera property indexes 0–5 to getters 114, 111, 102, 113, 103, 116, and depth property indexes 0, 1, 3, 4, 5, 7 to getters 115, 110, 112, 104, 117, 101. [S]

### Python sketch

Works with any hidapi-style binding.

```python
import struct, time

def frame(typ, sub, payload=b"", buflen=None):
    b = bytearray(1025)
    b[1:5] = b"\x5a\x5a\x5a\x5a"
    b[5], b[6] = typ, sub
    b[41:45] = struct.pack("<I", len(payload) if buflen is None else buflen)
    b[45:45 + len(payload)] = payload
    return bytes(b)

def request(dev, typ, sub, payload=b"", buflen=None):
    dev.write(frame(typ, sub, payload, buflen))
    r = bytes(dev.read(1025, timeout_ms=1500))
    if r[:4] != b"\x5a" * 4:          # some APIs keep the report-ID byte
        r = r[1:]
    status = r[6]
    n = struct.unpack_from("<I", r, 40)[0]
    time.sleep(0.3)                    # pacing used in all tests; never wedged
    return status, r[44:44 + n]

def shell(dev, cmd):
    return request(dev, 1, 1, cmd.encode() + b"\0")

def getter(dev, gid, sub=1):
    return request(dev, 6, 5, struct.pack("<ii", gid, sub) + bytes(248), buflen=256)

def reg(dev, *vals):                   # e.g. reg(dev, "0x3001", 7)
    return shell(dev, "echo s " + " ".join(map(str, vals)) + " > /dev/rk_preisp")
```

---

## 4. Registers

Almost every setting is one shell line, sent through the `01/01` frame:

```
echo s 0x<REG> <values> > /dev/rk_preisp
```

It writes to the image co-processor. A reply status of 1 means the write was accepted. Writes are volatile. [M]

| Register | Meaning | Values the vendor sends | Evidence |
|---|---|---|---|
| `0x3001` | Scan mode (projector sequence) | 7 cross lines, 9 single line, 12 VCSEL, 14 hybrid. No other value ever seen. | [M] |
| `0x903` | IR camera analog gain; value = 16 × gain | `0x10`–`0xA0` (gain 1–10) | [M] |
| `0x911` | IR camera exposure, probably µs | 500, 666, 900–1450, 3000 | [M] |
| `0x910` | Frame period in µs; the floor is about 10 ms | 7000, 10000, 30000, 35000, 50000 | [M] |
| `0xb04` | Blue laser on/off | 1 / 0 | [M] |
| `0x48d` | Laser brightness | 80, 100, 155, 255 (mode 14 sends `255 1`) | [M] |
| `0xb08` | Laser pulse length (unit unknown) | 720, 759, 927, 951, 1100, 1366 | [M] |
| `0xb01` | Fill LEDs on/off | 1 / 0 | [M] |
| `0xb13` | Fill LED type: 0 = blue, 1 = infrared | 0 / 1 | [M] |
| `0xb07` | Fill LED brightness | 10, 40 (default), 180 | [M] |
| `0xb00` | Fill LEDs pulsed (0) or steady (1); the SDK calls these "twinkle" and "often bright" | 0 / 1 | [S] |
| `0xb03` | White lights on/off (the SDK calls them the "RGB LED") | 1 / 0 | [M] |
| `0xb02` | White lights pulsed (0) or steady (1) | 0 in scan modes | [S] |
| `0xb12` | White light brightness | 255 | [M] |
| `0xb11` | "Laser times" (SDK name) | 6000, 8000 | [S] |
| `0xb06` | "IR LED times" (SDK name) | never seen sent | [S] |
| `0xb1c` | Probably the projector frame period in µs, in Hybrid and Full-field (33333 matches mode 14's 33 ms frames) | 18000, 33333 | [I] |
| `0xb1b` | A fringe/dot projector setting, likely brightness | 65, 150, 200 | [I] |
| `0x707` | "Depth range" (2019 SDK name); no visible effect on the images | `200 350`, `200 600` | [S] |
| `0x488` | Unknown; no visible effect | 0 / 1 | [M] |
| `0x701` | Sent a few seconds after a stream starts; no visible effect | 1 | [M] |
| `0x48b` | Sent near stream stop | 10 | [S] |
| `0x913` | Depth ROI (2019 SDK name), default `10 10 80 80` | untested | [S] |

Several of these names come from the 2019 public SDK header (`Types.hpp`, in Revopoint's GPL-licensed 3DViewer repository), which uses register numbers as property IDs. Its other enums no longer match current firmware.

---

## 5. Video formats

The IR interface advertises YUY2, Y16 and MJPEG formats, but **every buffer is a stack of plain 8-bit greyscale images**. Never let the OS colour-convert these frames: generic camera libraries do, and the result is a flat green image. Request the native format and read the raw bytes. [M]

| Format (as advertised) | Buffer bytes | Contents, top to bottom | Used by |
|---|---|---|---|
| YUY2 640×512 | 655,360 | 2 × 640×512: left IR, right IR | VCSEL Rapid |
| YUY2 1280×1024 | 2,621,440 | 2 × 1280×1024: left, right | Cross lines, single line |
| Y16 2560×1024 (SDK name SLY8Y8) | 5,242,880 | 4 × 1280×1024: left dots, left lines, right dots, right lines | Hybrid HD |
| Y16 640×2560 (SDK name S64Y8Y8) | 3,276,800 | 10 × 640×512: left fringes 1–4, left dots, right fringes 1–4, right dots | Full-field HD |
| Y16 640×1024 | 1,310,720 | 4 × 640×512: empty, empty, left flood-lit, right flood-lit | — |
| Y16 1920×512 | 1,966,080 | 6 × 640×512: empty, empty, left, right, dark, dark | — |
| Y16 640×512 | 655,360 | all zero | — |
| MJPEG 1280×1024 | JPEG | decodes to 1280×2048: left over right | — |

- **Y16 FourCC:** `"Y16 "` (`0x20363159`). Some capture tools have no mapping for it.
- **Left/right order:** established from parallax, since matching points sit 60–90 px further left in the second image. [M] The order inside Hybrid's four blocks is assumed to follow the same pattern. [I]

### Per-frame header

The first row of each buffer is a header, not pixels. [M]

| Bytes | Content |
|---|---|
| 0–3 | `"abcd"` magic |
| 4–7 | Changes every frame; meaning unknown |
| 18 | Projector pattern index. It alternates 0/1 in cross and hybrid modes, stays at 2 in single line and at 0 in VCSEL. It follows the true frame count, so a dropped frame shows as a break in the alternation. |
| 20–23 | u32 little-endian device timestamp in ms. Use the differences for the real frame interval and to detect dropped frames. |

### Timing

- The first frame arrives 3.4–5.4 s after a stream opens. [M]
- The advertised frame rates are ignored. Cross mode delivers about 88 fps (a 10 ms device interval). The real rate is set by `0x910`. [M]
- Stereo images arrive unrectified, with small vertical offsets that vary across the image. The rectification maps are on the scanner. [M]

---

## 6. Scan modes

Four modes are selected by a `0x3001` value; Full-field HD is selected by its stream format.

**Arming a mode:**
1. Open the IR stream in that mode's format.
2. Wait for frames.
3. Send the register sequence the vendor software sends.

Closing the stream turns everything off; the vendor sends no stop command. [M] All five modes were armed this way, twice each, and lit-pixel counts agreed within about 1% between runs.

| Official mode | Selector | IR stream | What the cameras see | Measured frame interval |
|---|---|---|---|---|
| 30 cross blue lines | `0x3001 7` | YUY2 1280×1024 | Parallel blue lines whose direction flips every frame, so two frames make the cross. Blue fill LEDs on. | ~10 ms |
| Single line (deep holes) | `0x3001 9` | YUY2 1280×1024 | One near-vertical blue line. Blue fill LEDs on. | ~10 ms |
| VCSEL Rapid | `0x3001 12` | YUY2 640×512 | Near-infrared dot field over the whole view. | 52 ms with `0x910 50000` |
| Hybrid HD (name inferred) | `0x3001 14` | Y16 2560×1024 | Dot images and blue-line images interleaved in one buffer. White lights on. | 33 ms |
| Full-field HD | No `0x3001`; opening the stream selects it | Y16 640×2560 | Per camera: four vertical fringe images phase-stepped 0°, −90°, 180°, +90° with about a 10 px period, plus one dot image. | 46–48 ms |

### Arming sequences

These are the most frequent sequence for each mode in the vendor's log, sent verbatim and in order. Each `|`-separated item becomes one `echo s <item> > /dev/rk_preisp` command. Revo Scan varies some values with its settings and the object type, and repeats a few writes; the repeats are harmless.

```
# mode 7, cross lines (stream YUY2 1280x1024)
0x707 200 600 | 0x3001 7 | 0xb03 0 | 0x488 0 | 0xb07 40 | 0xb03 0 | 0xb13 0 | 0xb01 1 | 0xb04 1 | 0x910 7000 | 0x911 500 | 0x48d 255 | 0xb08 951 | 0xb07 40 | 0xb04 1

# mode 9, single line (stream YUY2 1280x1024)
0x707 200 350 | 0x3001 9 | 0xb03 0 | 0xb03 0 | 0xb13 0 | 0xb01 1 | 0xb04 1 | 0x910 7000 | 0x911 500 | 0x48d 155 | 0xb08 720 | 0xb07 40 | 0x488 0 | 0xb07 40

# mode 12, VCSEL Rapid (stream YUY2 640x512)
0x707 200 600 | 0x3001 12 | 0x48d 80 | 0x488 1 | 0x911 666 | 0xb08 1366 | 0xb11 8000 | 0x910 50000 | 0x911 666 | 0x48d 100 | 0xb08 1366 | 0xb04 1 | 0xb03 0 | 0xb04 1

# mode 14, Hybrid HD (stream Y16 2560x1024)
0x707 200 600 | 0x3001 14 | 0x488 0 | 0xb11 6000 | 0xb03 1 | 0xb01 0 | 0x910 10000 | 0x911 500 | 0xb1b 200 | 0x48d 255 1 | 0xb08 951 | 0xb1c 33333 | 0xb04 1 | 0xb03 1 | 0xb02 0 | 0xb12 255 | 0xb04 1

# Full-field HD (stream Y16 640x2560; no 0x3001)
0x911 3000 | 0xb1b 65 | 0x910 7000 | 0x911 3000 | 0xb1b 65 | 0xb1c 18000
```

- **VCSEL at 30 fps:** the arming sequence sets a 50 ms frame period. A few seconds later Revo Scan lowers `0x910` to 35000 and then 30000. [S]
- **State carries over** when the same stream format is reopened. Switching to another format resets the projector to its default faint pattern. [M]
- **Full-field HD phase:** with fringe images I1–I4, the wrapped phase of each pixel is `atan2(I4 − I2, I1 − I3)`, and low modulation marks unusable pixels. The phase steps are measured [M]. The dot image probably helps work out which fringe is which [I].

---

## 7. Lights

The scanner has a blue laser, fill LEDs that can be blue or infrared, and white lights. Each light was switched on its own with the vendor's values, and watched by both the IR cameras and the colour camera. [M]

| Light | Commands | Colour camera sees | IR cameras see |
|---|---|---|---|
| Blue laser | on/off `0xb04 1` / `0`; brightness `0x48d`; pulse length `0xb08` | Blue lines | Lines, peak 107 / 165 / 216 at brightness 80 / 155 / 255 |
| Blue fill LEDs | `0xb13 0`, then `0xb01 1`; brightness `0xb07` | Strong blue cast | Scene lit |
| Infrared fill LEDs | `0xb13 1`, then `0xb01 1` | Nothing | Scene lit, brighter |
| White lights | `0xb03 1`, `0xb02 0`, `0xb12 255`; off with `0xb03 0` | Neutral light | Almost nothing |
| VCSEL dots, fringe projector | No separate switch found; they follow the mode and the stream | — | Dots / fringes |

- **Blue fill in laser modes:** the laser modes run with the blue fill on. It most likely lights reflective tracking markers in the same colour band, and at the same exposure, as the laser lines. [I]
- **Laser pulse length (`0xb08`):** on a white surface, 720 gives dim lines, 951 normal lines, and 1366 saturates them. [M]

---

## 8. Exposure, gain and frame rate

Gain brightens the image, exposure barely does, and the frame period sets the speed. Measured in cross mode with the laser off and the blue fill on, changing one register at a time. [M]

| Change | IR mean brightness | Frame interval |
|---|---|---|
| Gain `0x903 0x10` (×1) | 21 | 10 ms |
| Gain `0x903 0x40` (×4) | 37 | 10 ms |
| Gain `0x903 0xA0` (×10) | 70 | 10 ms |
| Exposure `0x911` 500 → 1450 → 3000 | 21 → 24 → 24 | 10 → 11 → 12 ms |
| Frame period `0x910` 7000 / 10000 / 50000 | 21 (unchanged) | 10 / 12 / 52 ms |
| Fill brightness `0xb07` 10 / 40 / 180 | 17 / 21 / 39 | 10 ms |

- **Gain:** the dark level is about 16, and gain scales the signal above it almost linearly.
- **Exposure:** it adds little because the lights are pulsed (`0xb08`) inside the exposure. A longer exposure mainly adds ambient light and stretches the frame.
- **Dark objects:** raise the gain or fill brightness, or the laser brightness and pulse length.
- **Speed:** lower `0x910`, down to about 7000.

---

## 9. Colour camera

The colour camera is a standard UVC camera, but **it only streams while the IR stream is open**. Open the IR stream first; opened alone, the colour camera sends no frames. [M] It is set through ordinary UVC controls, not registers. [M]

| Control | Result |
|---|---|
| Exposure (log2 seconds, −13 to 2; auto by default) | Works. Manual −9 and −7 darken as expected. A request for −5 read back −6. |
| White balance: auto, or 2800–7500 K | Works. 2800 K is strongly blue, 7500 K strongly red. |
| Gain (default 8) | Unclear. Requests for 32 and 64 read back 0, with no brightening. |
| Brightness, contrast, sharpness (default 127), backlight | Present, not tested. |
| Focus, zoom, gamma | Not supported. |

- **Format:** MJPEG 1280×1024 at 10, 20 or 30 fps; it delivered 19–35 fps.
- **Tint:** in the laser modes the blue fill tints the colour image heavily. For texture, use the white lights or capture colour separately. [M]

---

## 10. Calibration on the scanner

The factory calibration is stored on the scanner, and Revo Scan downloads it over USB at every connect. The directory listing is measured [M]; the download is from the SDK [S].

| Path | Files (sizes on the tested unit) |
|---|---|
| `/data/camparam/` | `camparam.yaml` 2059 B, `LC_RT.bin` 48, `Distort.bin` 20, `Pl.bin` 40, `Prgb.bin` 40, `mapparam` 148, `activation` 453. Symlinks `0 → /data/far/camparam` and `1 → /data/near/camparam`. |
| `/data/camparam_blue/` | `camparam.yaml` 2058 B, `Pl` 40, `mapparamL` / `mapparamR` 148, `camparamLR/`, `metroExtra.bin` (its size changes after recalibration) |

- **Two sets:** `camparam` is likely the IR/VCSEL path, with near and far sets; `camparam_blue` is likely the blue-laser path. [I]
- **Reading them:** the SDK fetches these files with its `getUserData` call, whose frame format isn't decoded. A text file such as `camparam.yaml` can be read with `cat` through the shell frame. Binary files would need an encoder on the device (BusyBox may provide `base64` or `od`); this is untested.
- **Recalibration rewrites them:** Revo Scan's calibration wizard rewrites `metroExtra.bin` and reboots the scanner, even when it reports the existing calibration as good. Copy the calibration off before experimenting. This is from the SDK log [S], confirmed by the changed file on the device.
- **Stereo matching:** for reference, Revo Scan's log shows stereo matching with 256 disparities, starting from a minimum disparity of 200. [S] (log only)

---

## 11. Scanner resets

**The scanner sometimes reboots itself as an IR stream opens.** During one day of testing it rebooted five times. Four of those happened at the moment an IR stream was opened, before any register write in that session. The exact trigger is not known.

### When it happened

| # | What the host was doing | Recent history |
|---|---|---|
| 1 | Nothing: no command had been sent yet | The scanner had just been plugged in and was still booting |
| 2 | Opening a Y16 stream (first 640×1024, then another Y16 size) | Seconds after a YUY2 1280×1024 capture closed. The Y16 opens failed with I/O errors, then the scanner rebooted. |
| 3 | Opening Y16 640×1024 for a quick look | A few minutes after the mode tests had finished |
| 4 | Opening YUY2 1280×1024 plus the colour stream | About 1–2 minutes after a session that used the same format and the colour stream |
| 5 | Opening YUY2 640×512 | About 60 s after a session that used YUY2 1280×1024 plus colour. Scanner uptime was about 19 minutes. |

### What never triggered it

- **Register writes:** several hundred, including every mode, light and exposure change in this document.
- **Format changes:** switching between all five modes' formats, closing one stream and opening the next 20 s later, in one session.
- **Colour camera:** changing its UVC controls while streaming.
- **Closing streams.**

### What was ruled out or observed

- **Temperature:** about 32 °C after the resets, so it is probably not thermal.
- **Uptime:** reset 5 happened at about 19 minutes of uptime, so it is not only a "too soon after boot" problem.
- **Crash log:** the device keeps none (no pstore), and `dmesg` showed nothing relevant after the reboots.
- **Load average:** about 10 even when the scanner is idle. That is normal for this firmware, not a sign of trouble.
- **Damage:** a reset clears only volatile state. The scanner always came back on its own.
- **Signature on the host:** the USB device disappears, HID writes fail with a device-gone error, and the scanner re-enumerates by itself once it has rebooted.

### Working hypothesis

Opening a stream, especially in a **different format or size than the last one**, shortly (within about a minute) after another stream closed, sometimes crashes the camera pipeline and the scanner reboots. [I] This fits resets 2–5, but format changes with 20 s gaps also worked several times, so it is incomplete.

### Practices that kept a long session reset-free

The session covered all five modes, the light test, the exposure sweep and the colour-camera test.

1. After power-on or a reboot, wait until the scanner's uptime is at least 120 s, by running `cat /proc/uptime` through the shell frame. The firmware answers about 25 s after the HID interface appears, but streams opened early are risky.
2. Leave 12–20 s between closing one stream and opening the next, and avoid rapid format switching.
3. Open the IR stream first, then the colour stream.
4. Pace HID requests at least 300 ms apart.
   - Others have reported that pacing down to 80 ms works, and that pacing under 150 ms wedges the channel. Neither is confirmed here.
5. After each step, check health with getter 7. If the device disappears from USB, stop. Wait for it to return and for 120 s of uptime before continuing.
6. Expect a reset anyway. Design the host so that losing the device mid-stream is a normal, recoverable event.

---

## 12. Bring-up sequence

```
1.  Find VID 0x2207 / PID 0x110C. Open HID interface 4 (1025-byte reports).
2.  getter(7) until status 1: firmware is up. Log the version.
3.  shell("cat /proc/uptime") until uptime >= 120 s.
4.  Optional: shell("cat /data/camparam/camparam.yaml") and keep a copy.
5.  Point the scanner away from people. Open IR interface 0 in the mode's
    native format (e.g. YUY2 1280x1024 for cross lines). No colour conversion.
6.  Wait for the first frame (3-6 s). Check "abcd" at the start of the buffer.
7.  Send the mode's arming sequence, one register per shell frame, 300 ms apart.
8.  Optional: open colour interface 2, MJPEG 1280x1024.
9.  Per frame: split the buffer into 8-bit images (section 5), skip row 0
    (header), read byte 18 (pattern) and bytes 20-23 (ms timestamp).
10. To stop: close the colour stream, then the IR stream. No stop command.
```

---

## 13. Claims that circulate but are wrong

| Claim | What is true |
|---|---|
| The IR frame is a 2×2 mosaic of 320×256 images | That comes from decoding 8-bit grey as YUYV. The buffer holds two full images, stacked. |
| The IR camera outputs a green image | That is the OS converting a fake-YUY2 buffer. Read the raw bytes. |
| `0x701 1` turns the emitters on | Opening the stream does. `0x701` had no visible effect. |
| `0x3001 1` (or 1–6) stops the laser | The vendor never sends these values. Closing the stream stops everything. |
| Full-field HD can't be lit over USB | It needs the Y16 640×2560 stream plus its short burst of writes. |
| `0x913` is depth exposure and `0x922` is depth gain | By the SDK header's names, `0x913` is a depth ROI and `0x922` is laser on/off. Exposure is `0x911`; gain is `0x903`. |
| The shell has only builtins | It is BusyBox with about 130 applets, including `cat`, `ls`, `md5sum`, `v4l2-ctl` and flash tools. Only `uname` is missing. |
| Getter 19 returns unknown counters | It returns temperatures: a count, then values in m°C. |
| Getter replies have a count prefix | Only getter 19 does. Property getters return the echoed ID and subtype, then current, min, max. |

---

## 14. Unknowns

### Device behaviour

- **Reset trigger:** see section 11. The cause is unknown, and there is no crash log to read.
- **HID pacing limit:** the real minimum gap between HID requests is untested; 300 ms always worked.
- **Readiness:** how the boot LED colour relates to the firmware being ready.
- **Long output:** how shell output longer than one report is returned.

### Modes and projectors

- **Hybrid HD:** mode 14 gives dots plus blue lines. Revopoint describes Hybrid HD as Full-field plus VCSEL, so either the mode-to-name mapping or the replayed sequence is incomplete. Revo Scan's internal name for it is `speckle_stripe`.
- **Other mode values:** whether the firmware accepts any `0x3001` values besides 7, 9, 12 and 14. Don't probe by writing them; look for a list in the firmware's files, read-only.
- **Projector controls:** whether the VCSEL dot projector and the fringe projector have their own on/off or brightness registers.
- **Full-field variants:** Revo Scan sends about 20 variants of the Full-field burst. Only the most common one was tested.

### Registers

- **Meanings and units:** the meaning or unit of `0xb08` (pulse length unit), `0xb1b`, `0xb1c` (frame period is inferred), `0xb11`, `0xb06`, `0x488`, `0x707`, `0x701` and `0x48b`.
- **`0x913` (depth ROI):** untested.
- **`0xb00` and `0xb02`:** whether pulsed or steady changes anything visible during scanning.

### Video

- **Header bytes 4–7:** they change every frame; their meaning is unknown.
- **Y16 640×512:** it is all zero. Possibly a depth map the scanner can compute in some state.
- **Y16 640×1024 and 1920×512:** their purpose, and what fills the empty blocks.
- **Hybrid block order:** the left/right order inside Hybrid's four blocks is assumed, not proven.

### Colour camera

- **Gain:** its valid range, and whether auto-exposure overrides it.
- **Why it needs the IR stream:** why it sends no frames unless the IR stream is open.

### Calibration and reconstruction

- **File formats:** the layout of `camparam.yaml`, `LC_RT.bin`, `Distort.bin`, `Pl.bin`, `Prgb.bin`, `mapparam*` and `metroExtra.bin`.
- **Near and far sets:** which set applies when.
- **Reading binaries:** how to read the binary calibration files safely, and the frame format of the SDK's `getUserData` call.
- **Geometry:** the stereo baseline and focal lengths, which should be in the calibration files.
- **Fringe unwrapping:** how Full-field HD resolves which fringe a pixel is on (the dot image is the likely aid).

### Platforms and other features

- **Linux and macOS:** whether Linux UVC accepts the Y16 sizes and the newline in the camera name; macOS is untested.
- **Wi-Fi:** the Wi-Fi mode and its web interface were not examined.
- **Other frame types:** the `04/05` and `07/05` HID frame types were not examined.
