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
  that meet without sharing their edges still close, and so do faces a slit apart that is too narrow to matter to the
  `MassOptions.Tolerance` asked for.
- **`Moved` and `Located` with a placement that mirrors make a sound solid** (issue 110, decision 82904): a mirrored box
  measured -6000 where its mesh measured 6000. The mirror now goes into the geometry of a shape with faces, as OCCT's
  `BRepBuilderAPI_Transform` puts it, so **such a copy no longer shares geometry with the original** (`SharesGeometryWith`,
  `IsSame`). Edges, wires and vertices, and placements that don't mirror, are as before; so is `throwOnInvalid`.
  **Upgrade notes.** These change without an error or a warning in code that mirrors with `Moved`, `Located` or `placement * shape`:
  - **`mirroredByPlacement.Reversed()` now turns the solid inside out.** It was the way round the fault. The volume is negative,
    `IsValid` is still true, and a later Boolean gives a wrong result with nothing said. Remove the `Reversed()`, and any
    `Math.Abs` on the volume.
  - **`Located(Placement.Identity)` no longer undoes a mirror.** The mirror is in the geometry. Keep the original, or mirror again.
  - **`shape.Placement` no longer holds the mirror**, so `other.Moved(shape.Placement)`, or a placement relative to it, doesn't
    mirror. Keep the mirroring placement in a variable of its own and use that.
  - **`Located(p)` after a mirror puts the part somewhere else.** It moves the part by the difference from the placement it has, and
    that no longer holds the mirror: after `Moved(mirror)` it is the one from before the mirror, and after `Located(mirror)` the
    identity (Kerf.Modeling's objects keep the one from before in both).
    A part at (30, 0, 0), mirrored across x = 0 by `Moved` and then `Located` at the identity, was at (0, 0, 0) and is at (-60, 0, 0). The
    old `part.Moved(mirror).Located(p)` gave the part at `p` *not* mirrored: write `part.Located(p)` for that. For a mirrored copy at `p`
    write `part.Located(Placement.Identity).Moved(mirror).Located(p)`. `part.Located(p).Moved(mirror)` mirrors `p` too.
  - **Two `Moved` by one mirror aren't equal** (`IsSame`, or as a key), and a face or edge of the original, moved, isn't found in the
    mirrored solid. Mirror once and reuse the result, and take faces from the mirrored solid itself.
  - **Each mirrored copy costs a copy.** 200 mirrored `Moved` of a 406-face plate took 0.1 ms and take 2.9 s and 202 MB; a STEP
    file of 50 of them went from 1.6 MB to 110 MB. Mirror the part once, then move that copy to each place: those share.
  - **`Moved` and `Located` refuse a mirror they can't make exactly** with an `ArgumentException`: a face with an offset curve
    whose range isn't its edge's, which only an approximation past its tolerance could carry. Use `Transformed`, which warns.
  - A lone `Face` faces the way it did, but a mirrored solid's faces now face out, and a face in a compound turns with it.
- **BREP, STEP and model trees that place a part by a mirror read as sound solids**; a face mirrored inside a shell, which
  can't be parted from its neighbours, is read as it is with the new warning `exchange.mirror-inside`.
