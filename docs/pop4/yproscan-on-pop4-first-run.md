# YProScan 0.3.3-alpha (Windows test build) on a POP 4: what the first run shows

> **History.** This is the first run of the unmodified app on a POP 4, before POP 4 support. The open questions
> below were answered later: see [wifi-streams.md](wifi-streams.md) for the stream formats and arming, and
> [laser-calibration.md](laser-calibration.md) for the laser planes.

**Result.** YProScan connected to the POP 4 over Wi-Fi and downloaded its camera calibration. The POP 4 accepted every command the app sent. But the scan and the laser calibration received **0 frames**, so no laser fired and no camera showed a picture.

**Most likely cause.** The app asks for the MetroY Pro's stream format (1600×1200, display type 2), which is not in the POP 4's own list of formats. On the POP 4 the projector only runs while a stream is running (the same thing we saw over USB).

**Sources.** The app's log, its saved files, and its README and licence.

## Where things are on Windows

| What | Path |
|---|---|
| Log | `%USERPROFILE%\.cache\YProScan\app.log`: the Linux path `~/.cache/YProScan` carried over unchanged |
| Settings | `%APPDATA%\YProScan\settings.json` |
| Calibration downloaded from the scanner | `%APPDATA%\YProScan\scanner\data\` |
| Scans and recordings | `Documents\YProScan` (the `CaptureDirectory` setting) |
| Unpacked app libraries | `%TEMP%\.net\YProScan\<random>\`: `YProScan.dll`, `MetroYPro.Core.dll`, and `calib\laser_planes*.json` (the developer's MetroY Pro laser planes) |

## The Wi-Fi control interface

The scanner serves HTTP at `192.168.179.1`. Every command is a GET to `zx_cmd.cgi`, in one of three forms. All three worked on the POP 4.

| Form | Example | Reply |
|---|---|---|
| Shell command | `zx_cmd.cgi?system_cmd=echo s 0x903 0x10 > /dev/rk_preisp` | `{"return":0}` |
| Camera command | `zx_cmd.cgi?cam_type=mipi&set_depth_output_fmt=1`, `cam_type=usb&get_gain` | `{"result":…}` |
| Other | `close_stream_all`, `get_ntcTemperature` | JSON |

- **Same registers as USB.** `system_cmd=` runs the same `echo s 0x… > /dev/rk_preisp` register writes we mapped over USB.
- **Two more device nodes:** `/dev/rk_preisp_1` and `/dev/rk_preisp_2`, probably one per IR camera. Also `/dev/zx_misc` and a `SetCmd` tool.
- **`cam_type=mipi`** addresses the IR cameras.
- **`cam_type=usb`** addresses the colour camera: exposure, gain, auto-exposure (`set_aa_mode`), white balance.
- **Rate limit:** commands sent about 6 ms apart, right after a stream request, got `503 Service Unavailable ----please wait for a moment by tank`. On the next attempt the same sequence went through.

### The POP 4's own list of stream formats

From `cam_type=mipi&get_depth_reso`:

```
curr-resolution        800x600x6          (after the app set 800x600, type 6)
depth-resolution       640x512x2
cali-resolution        1280x1024x2 - 640x512x2 - 640x1024x2 - 640x3072x2
depth+ir-resolution    640x512x4
depth+ir+p-resolution  640x512x6
depth+st+sp-resolution 640x512x10
depth+sp+ls-resolution 1280x1024x4
mjpg-resolution        1280x1024x2 - 640x512x2 - 640x1024x2 - 640x3072x2
```

The last number is how many images make up each frame. The list matches the USB formats we decoded image for image:

| Wi-Fi name | USB format | Frame contents (from the USB captures) | Scan mode |
|---|---|---|---|
| 1280x1024x2 (cali) | YUY2 1280×1024 | left and right IR | Cross lines, single line |
| 640x512x2 (cali / depth) | YUY2 640×512 | left and right IR | VCSEL Rapid |
| 1280x1024x4 (depth+sp+ls) | Y16 2560×1024 | dots and line images, left and right | Hybrid HD |
| 640x512x10 (depth+st+sp) | Y16 640×2560 | 4 stripe images + 1 dot image, per camera | Full-field HD |
| 640x512x4 (depth+ir) | Y16 640×1024 | 2 empty images, then left and right IR | — |
| 640x512x6 (depth+ir+p) | Y16 1920×512 | 2 empty, left, right, 2 dark | — |

So the empty blocks we saw over USB are slots for a depth map the scanner could compute itself; it leaves them empty. `640x3072x2` has not been seen over USB.

### Why nothing fired

The scan asked for `set_display_width=1600&set_display_height=1200&set_display_type=2`, the MetroY Pro's format. The POP 4 replied `{"result":0}` but lists no 1600×1200 format, and no frames came. Calibration tried `800×600, type 6`, which was also not in the list, with the same result.

**The first change the app needs** is to request the POP 4's formats: for cross lines, 1280×1024 with 2 images. Which `display_type` number selects each format is unknown.

## What else the app sent the POP 4

- **Different values.** It sent the MetroY Pro's arming values, not the POP 4's:

  | Register | MetroY Pro value sent | POP 4 value |
  |---|---|---|
  | `0x910` | 16000 | 7000 |
  | `0x911` | 200 | 500 |
  | `0xb08` | 217 | 951 |
  | `0x707` | `230 630` | `200 600` |
  | `0xb07` | 26 / 30 | 40 |

- **Commands we never saw Revo Scan send the POP 4:** `0x483`, `0x904 0`, `0x481 1`, `0xa00 1`, `0xa04 0`, `0xa05 1` (fringe pattern), `0x705 5`, `0x702 800 600` and `0x4010 0x1006 0` (each to both `rk_preisp_1` and `_2`), `SetCmd s 0x103 0`, `echo 1 > /dev/zx_misc`.
- **No harm seen.** The scanner accepted all of them and nothing looked persistent. A power cycle clears register state. A POP 4 version of the app should send POP 4 values only.
- **Calibration download (`/data/camparam`):** worked. `metroExtra.bin` and `calibTemperature.json` came back as `{download:-3}`, i.e. not found. On the POP 4, `metroExtra.bin` lives in `/data/camparam_blue/`.
- **Laser calibration:** it loaded the developer's 43 MetroY Pro laser planes. The POP 4 needs its own; the app's *Calibrate lasers…* would measure them once frames arrive.

## POP 4 stereo calibration (from the downloaded `camparam.yaml`)

| Quantity | Value |
|---|---|
| Image size | 1280×1024 |
| Focal length | 1486.5 px (left), 1484.1 px (right) |
| Principal point, left | (654.3, 498.6) |
| Baseline | 118.6 mm (from the rectified `pR` and `Q`) |
| Convergence | cameras toed in about 20° (stereo rotation) |
| Rectified focal length | 1485.3 px |

`camparam.yaml` holds the scanner's serial number (`deviceID`). Remove that line before sharing the file. The log itself doesn't contain it.

## Still unknown

- **Video transport:** how the video stream travels over Wi-Fi (port, protocol, framing). The log only says "stream requested".
- **Format selection:** which `set_display_type` / `set_depth_output_fmt` values select each POP 4 format.
- **The empty `algo_get_cmd_buf=1168/2328` replies.**
- **New registers:** the meaning of `0x483`, `0x481`, `0x4010 0x1006` and `0x103`.
