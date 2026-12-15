# POP 4 over Wi-Fi: stream settings used by Revo Scan

Revo Scan's SDK log records its own Wi-Fi sessions with a POP 4 (firmware `v5.3.99.20261010`). It uses the same HTTP interface as the MetroY Pro: commands go to `zx_cmd.cgi` and streams come from `zx_media.cgi`. What differs from the MetroY Pro is the format settings it sends before opening a stream.

## Stream settings per mode

| Mode (how identified) | `set_display_width × height` | `set_display_type` | `set_depth_output_fmt` | Stream URL | First frame | Frame rate in the log |
|---|---|---|---|---|---|---|
| Hybrid HD (`0x3001 14` written right after) | 1280 × 1024 | 4 | 7 | `zx_media.cgi?camera_id=33&type_id=22` | ~5.0 s | low; varies |
| Full-field HD (SDK logs `surface`; `0x48d 80`) | 640 × 512 | 10 | 5 | `zx_media.cgi?camera_id=33&type_id=21` | ~5.0 s | ~3.0 fps |
| Not identified; probably VCSEL Rapid (no laser writes) | 640 × 512 | 6 | 3 | `zx_media.cgi?camera_id=21` | ~3.6 s | ~1.3 fps |
| Colour camera (all modes) | `cam_type=usb&set_resolution=1&width=1280&height=1024` | — | — | `zx_media.cgi?camera_id=50&type_id=20` | — | — |

**`set_display_type` is the number of images per frame.** It matches the `xN` suffix in the POP 4's own `get_depth_reso` reply, and the block counts decoded over USB (see `POP4_USB_PROTOCOL.md`, section 5):

| `get_depth_reso` entry | `set_display_type` | USB equivalent | Contents |
|---|---|---|---|
| 1280x1024x4 (depth+sp+ls) | 4 | Y16 2560×1024 | left dots, left lines, right dots, right lines |
| 640x512x10 (depth+st+sp) | 10 | Y16 640×2560 | 4 fringe images + 1 dot image, per camera |
| 640x512x6 (depth+ir+p) | 6 | Y16 1920×512 | 2 empty, left, right, 2 dark |
| 1280x1024x2 (cali) | 2 (inferred) | YUY2 1280×1024 | left and right IR |

## What is still unknown

- **Cross lines and single line over Wi-Fi.** The log has no Wi-Fi session in modes 7 or 9. The most likely settings are 1280 × 1024 with display type 2, by analogy with the MetroY Pro's 1600 × 1200 type 2 and the POP 4's `1280x1024x2` entry. The `camera_id`/`type_id` and `set_depth_output_fmt` values are not known; the MetroY Pro uses `camera_id=33&type_id=20` and format 1. This needs a live test.
- **Frame encoding.** The MetroY Pro sends JPEG for laser modes and QuickLZ-compressed depth + IR for Full Field (`docs/protocollo.md`). How the POP 4 encodes each stream over Wi-Fi is unknown. The SDK logs `Dual MJPEG mode: 0`, and the POP 4 lists `mjpg-resolution` entries, so JPEG is likely for at least some formats.
- **On-scanner depth.** Format 3 on the MetroY Pro carries a depth map computed by the scanner. Whether the POP 4's `camera_id=21` stream does the same is unknown.

## Notes for testing

- **Command pacing.** Commands sent within a few milliseconds of a stream request got `503 Service Unavailable ----please wait for a moment by tank`. YProScan retries after 300 ms.
- **Unexpected reboots.** On the MetroY Pro, `close_stream_all` with no stream opened afterwards made the scanner reboot about 70 s later (`ScannerClient.CloseAllStreamsAsync`). The POP 4 also reboots unexpectedly, over USB as streams open (`POP4_USB_PROTOCOL.md`, section 11). Watch for the same Wi-Fi behaviour.
- **Arming values.** Send POP 4 values, not MetroY Pro values. They are listed in `POP4_USB_PROTOCOL.md`, section 6. On the POP 4, `0x3001` 11 (MetroY Pro "parallel lines") has never been seen.
