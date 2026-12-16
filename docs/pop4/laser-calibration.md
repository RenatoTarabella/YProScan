# POP 4 laser calibration

The POP 4 uses YProScan's own laser calibration, the same as the MetroY Pro: **Calibrate lasers…**, then move the
scanner over the board that came with it. Nothing is written to the scanner. The result is saved on the computer
for that scanner, under `calib/<scanner key>/` in the settings folder.

## Starting planes

The fit (`LaserCalibrator.Fit`) starts from a calibration of the same mode. It takes from it the line families,
each family's fan axis, and the number of lasers. The MetroY Pro's planes do not fit the POP 4:

- From the MetroY Pro's cross planes, the fit finds the POP 4's 30 lasers but expects 43, so it rates the result as failed.
- The POP 4 therefore has its own starting planes in `calib/pop4/`:
  - `laser_planes.json` (Cross)
  - `laser_planes_single.json` (Single Line)
- The app picks the folder from the connected model (`ScannerModels.CalibFolder`).

Unlike the MetroY Pro's, these planes are **never used for 3D**. An uncalibrated POP 4 only previews and records. The MetroY Pro's bundled planes are those of the developer's own scanner, and they are used for 3D until a MetroY Pro is calibrated in the app.

## How the starting planes were made (2026-12-15)

They come from one POP 4 and its board, from recordings made with YProScan (Cross 2,108 frames, Single Line 1,766):

| Mode | Lasers | Board distance | Depth error, held-out frames | Points explained | Board dot spacing |
|---|---|---|---|---|---|
| Cross | 15 + 15, 1.7° apart | 27–43 cm | 0.128 mm median, 0.225 mm rms | 79.4% | 24.908 mm |
| Single Line | 1 | 26–44 cm | 0.090 mm median, 0.145 mm rms | 95.9% | 24.928 mm |

How each set was produced:

- **Cross:** fitted from the MetroY Pro's planes, then refitted four times, each time starting from the previous result. It was stable after the second pass. The two families' fan axes are near mirror images, and they put the projector between the cameras at about x = 50 mm.
- **Single Line:** fits directly from any one starting plane.

Cross frames alternate between the two families. An offline fit must use every frame, or alternate even and odd frames, as the app does live. Taking every second frame sees only one family.

## Open points

- **Cross misses the 80% "points explained" threshold** of `Result.Good` on the recording above, by 0.6 points, so the app warns before saving it. A later live calibration in the app (2026-12-15) was rated good: all 30 lasers, 0.244 mm rms on held-out frames (Single Line 0.148 mm). The planes themselves are complete and evenly spaced.
- **The two Cross families disagree slightly.** After that live calibration, a scan rebuilt from family A's lines alone and from family B's alone gives two surfaces about 0.04 mm apart (median), below the 0.25 mm grid.
- **Calibration distances.** The POP 4 asks for 17–37 cm, Revo Scan's range. The board may not fit in view at the near end; the result's rating does not depend on distance coverage.
