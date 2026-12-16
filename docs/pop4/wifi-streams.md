# POP 4 over Wi-Fi: streams and frame formats

The POP 4 (firmware `v5.3.99.20261010`) uses the same HTTP interface as the MetroY Pro: commands go to `zx_cmd.cgi` and
streams come from `zx_media.cgi`, framed by `FrameReader` (`44 33 22 11` + 32-bit little-endian length + payload).
What differs is the format settings sent before a stream is opened, and the size of the images.

Everything in the table below was tested live on 2026-12-15 with a probe script. Every stream sent frames and the
scanner stayed up through all tests. The settings for hybrid, full-field and VCSEL are the ones Revo Scan itself
sends to a POP 4 (from its SDK log). The settings for cross and single line were inferred and then confirmed.

## Stream settings per mode

All three settings commands use `cam_type=mipi`:
`set_display_reso=1&&set_display_width=W&&set_display_height=H&&set_display_type=T`, then `set_depth_output_fmt=F`.

| Mode (`0x3001`) | W × H | T | F | Stream URL | Payload | Decoded image |
|---|---|---|---|---|---|---|
| Cross lines (7) | 1280 × 1024 | 2 | 1 | `camera_id=33&type_id=20` | JPEG | 1280 × 2048: two 1280 × 1024 images stacked |
| Single line (9) | 1280 × 1024 | 2 | 1 | `camera_id=33&type_id=20` | JPEG | 1280 × 2048: two 1280 × 1024 images stacked |
| VCSEL Rapid (12) | 640 × 512 | 6 | 3 | `camera_id=21` | QuickLZ level 1 | 640 × 512 × 6, 8-bit, 1,966,080 bytes |
| Hybrid HD (14) | 1280 × 1024 | 4 | 7 | `camera_id=33&type_id=22` | JPEG | 1280 × 4096: four 1280 × 1024 images stacked |
| Full-field HD (no `0x3001`; `0xb1b`/`0xb1c` timing) | 640 × 512 | 10 | 5 | `camera_id=33&type_id=21` | JPEG | 640 × 5120: ten 640 × 512 images stacked |
| Colour camera (Revo Scan, all modes; not tested) | `cam_type=usb&set_resolution=1&width=1280&height=1024` | | | `camera_id=50&type_id=20` | | |

## Image layout inside a frame

Images are stacked top to bottom. The layouts are the same as the USB buffers described in `POP4_USB_PROTOCOL.md`, section 5:

- **Cross and single line.** Image 1 is the left camera, image 2 the right camera. In cross mode, consecutive frames alternate between the two line directions; over USB we saw the same `0x3001 7` pattern.
- **Hybrid.** Images 1–4: left dots, left lines, right dots, right lines.
- **Full-field.** Images 1–4 are the left camera's fringe images and image 5 its dot image. Images 6–10 are the same for the right camera.
- **VCSEL Rapid** (after decompression):
  - Images 1–2 are empty. They are probably the slots for depth computed on the scanner.
  - Images 3–4 are the two IR cameras.
  - Images 5–6 are dark.
  - Image 1 begins with the `abcd` frame header.
- **Frame header pixels.** Every image starts with a small header written into its first pixels: `abcd`; byte 18 = pattern index; bytes 20–23 = millisecond counter. It shows up as bright pixels in the top-left corner, so laser-line detection must skip the first row.

The first frame after a format change can still have the previous format's size: in the full-field test, frame 0 was 1280 × 4096. Check every frame's size instead of assuming it.

## Arming: wait for the first frame

While a stream is starting up, `zx_cmd.cgi` answers `503 ... please wait for a moment by tank`. This lasts until the stream's first bytes arrive, which took between 0.5 s and 5 s:
- When arming commands were sent 0.5 s after the stream request, the mode write (`0x3001`) was refused, even with 4 retries 300 ms apart.
- Sending them after the first bytes arrived, as Revo Scan does, worked every time.

The order that works:

1. `close_stream_all`
2. the two settings commands above
3. open the stream
4. wait for the first bytes
5. `set_trigger_mode=0`
6. the arming registers

Arming values are the POP 4 values Revo Scan sends, listed in `POP4_USB_PROTOCOL.md`, section 6. Do not use MetroY Pro values. `0x3001 11` (MetroY Pro parallel lines) has never been seen on a POP 4.

To end a scan: close the stream connection, then send `echo s 0x483 >/dev/rk_preisp`. Every test ended this way, and the scanner kept answering.

## Bandwidth

The streams are fast. Each test hit the probe's 48 MB cap within 4–6 seconds:

| Stream | Frame size | Rate |
|---|---|---|
| Single line | ~200 KB | ~80 frames/s |
| Cross | ~240–370 KB | not measured |
| Full-field | ~490 KB | not measured |
| VCSEL | ~630–1060 KB | about 2 frames/s |

The PC was on Wi-Fi 6 (802.11ax).

## Still open

- **Colour camera stream** (`camera_id=50&type_id=20`): not tested.
- **On-scanner depth.** Whether format 3 or 5 can carry depth computed by the scanner, as format 3 does on the MetroY Pro. In these tests, the slots that could hold it were empty.
- **Exact frame rates per mode**, and which arming registers control them.
- **Reboots.** None happened in 7 Wi-Fi stream tests. Over USB, the POP 4 sometimes reboots as a stream opens (`POP4_USB_PROTOCOL.md`, section 11).

## Light presets (from Revo Scan's log, 2026-12-15)

Revo Scan's object types for the POP 4 are Normal (0), Dark/Black (4) and Metallic/Shiny (5). In Cross mode it writes:

| Object type | Gain `0x903` | Laser pulse `0xb08` | Laser `0x48d` | Fill `0xb07` |
|---|---|---|---|---|
| Normal | ×1 | 951 | 255 | 40 |
| Dark/Black | ×3 | 1100 | 255 | 6 |
| Metallic/Shiny | ×1 | 1151 | 255 | 40 |

- **Laser power:** Revo Scan's laser power changes only `0xb08`, between 704 and 1202 in the line modes. It never dims `0x48d` in Cross (255); Single Line always uses 155.
- **Fill and gain:** the fill brightness follows the gain through the scanner's own `brightnessGainMap.json` (tables `lineGeneral`, `lineDark`, `lineReflect`, `lineOutdoor`), so markers stay about as bright.
- **Laser auto-exposure:** Revo Scan has one for the line modes (`LaserAutoExposure`), which adjusts the laser during a scan.
- **Scanning range:** 170–370 mm, with the bands too near (below 230), excellent (230–280), good (280–320), far (320–350) and too far (above 350).

## Pause and resume

Revo Scan pauses with `0x483` and resumes with `0x701 1`, then `0xb04 1` (laser on); its sdk.log, 2026-12-15. The
HTTP stream stays open. `0x483` alone stops the frames: re-sending the arming registers does not bring them back, only
`0x701 1` does (tested in the app on 2026-12-15).

## Shape tracking

Not used on the POP 4 yet: the app falls back to markers. In Cross the line direction flips every frame, and tracking on
the shape needs consecutive frames whose lines cross. Live, the PC drops about half the frames, so neighbours often
have the same direction. On one recorded scan: 7 of 758 frames tracked live; offline 793 of 1,648 with every frame,
2 of 824 with every second frame.

## Frame trailer and the scanner's button (not implemented)

- **Trailer:** over Wi-Fi each frame's JPEG is followed by a 100-byte trailer. It starts with `abcd`; byte 18 is the pattern index and bytes 20–23 the millisecond counter. Bytes 24–99 were zero in every frame recorded so far.
- **Button events:** Revo Scan learns of a button press from the frame data, with no command from the PC. Its SDK parses an "extension addition key info" block with a key number, a key level (0 down, 1 up) and a key time, and its handler starts or pauses the scan when the level changes.
- **Next step:** which trailer bytes carry the key is not known yet. A recording made while pressing the button would show it.
