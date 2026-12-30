# Changelog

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
