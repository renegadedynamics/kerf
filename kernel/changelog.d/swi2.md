### Fixed: wrong results given as successes (issues 108 to 110, lane SWI2)

- **`Shell.FromSurface` with bounds on a periodic surface is the piece asked for** (issue 108, decision 82901; this is what
  `ShapeFactory.FromSurface(surface, bounds)` calls). Part of a torus, sphere, cylinder, cone or surface of revolution had
  its two ends made one edge: 44.0 for a torus patch of 104.9, invalid, and a success. OCCT's `BRepLib_MakeShell` does it.
- **It checks what it made, and bounds wider than a period are refused** (decision 82902), by `Face.FromSurface` too, which
  gave 0 to 7 about an axis as 0 to 0.717, valid and a success: `construction.shell-parameters-out-of-range` and
  `construction.parameters-out-of-range`.
- **A solid whose openings face each other has no volume** (issue 109, decision 82903): a cylinder without its side, a pipe
  without its ends or a box without two opposite faces measured a figure with nothing said, as the openings cancelled in the
  test of decision 3409. `IntegrateVolume` and `Measure(Dimension.Volume)` now fail `measurement.accuracy-unconfirmed`. Faces
  that meet without sharing their edges still close.
