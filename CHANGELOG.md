# Changelog

## 0.4.1-alpha (2026-12-30)

### Fixed

- **False layers in Cross Lines scans.** The default laser calibration was wrong for the outer laser lines near the top
  of the image: points there could be off by several millimetres, and a smooth surface came out with false layers above
  and below it. The depth correction has been measured again up to the edges of the image for 34 of the 43 lines; the
  other 9 did not have enough data and are unchanged. On a test scan not used for the calibration, the points of a
  curved surface that were off by more than 0.5 mm went from 32% to 5%.

### Good to know

- This changes only the **default** Cross Lines calibration, measured on the developer's scanner. If you have already
  used *Calibrate lasers...* in the app, your own calibration is used instead and this version does not change it.
  Every scanner is different, so calibrating yours is still recommended.
- If you saved the frames of a scan made with the default calibration, you do not have to scan again: use
  *Play recording...* with this version.

## 0.4.0-alpha (2026-12-30)

### New

- **Dark glossy / flat faces.** New option for black glossy objects with flat faces (handles, cases), where the laser
  lines come back very faint and the faces stayed empty. It accepts much fainter lines and keeps a point only after it
  has been seen 5 times instead of 3. On our test handle the flat faces went from 38% to 60% covered. It works with
  object type Dark, in Cross Lines and Parallel Lines. It is off by default.
- **Colour by coverage.** While scanning, each point is coloured by how many times it has been seen: dark means only a
  few times, bright means enough. Go over the dark areas until they turn bright. The colours differ in lightness, so
  they can be read by colour-blind people too.
- **Smoother live view.** The cloud now only grows while you scan, without points disappearing and coming back, and the
  view from the scanner moves smoothly instead of in steps.
- **Select noise**, with a slider. It selects the points floating alone and the ones sticking out of the surface.
  It replaces *Remove noise*.
- **Loose pieces** slider for the mesh: choose how small a detached piece must be to be removed (0 keeps them all).
  Small detached parts of the object are no longer lost.
- Points are drawn at the size that suits the spacing of the cloud, and the mesh uses the same spacing.

### Faster

- Laser line extraction: about 2 times faster per frame.
- *Optimizing scan*: the slowest step now runs on several cores (28 s to 20 s on our test scan).
- Opening and saving projects: about 7 times faster on a large project (12 s to under 2 s).
- STL export: about 10 times faster.

On our test recordings the resulting point cloud is identical to the one made before the speed-ups.

### Good to know

- Projects made with *Dark glossy / flat faces* cannot be opened by older versions. All the others still can.

### Thanks

The mesh, noise selection and point size improvements come from, or are based on, the work of
[Ubermeisters](https://github.com/Ubermeisters) (pull requests 3 and 4).

## Earlier versions

See the notes of each [release](https://github.com/RenatoTarabella/YProScan/releases).
