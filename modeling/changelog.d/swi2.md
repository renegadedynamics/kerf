### Fixed: mirrored placements and open solids (issues 109 and 110, lane SWI2)

- **`Moved`, `Located` and `placement * shape` with a placement that mirrors give a sound part** (kernel decision 82904), with
  the original's volume, not its negative: the faces are mirrored, as `Mirrored` mirrors them. Tags and what made each face are
  kept. The copy's geometry is its own, no longer shared with the original.
  **Upgrade notes.** These change without an error or a warning in code that mirrors with `Moved`, `Located` or `placement * shape`:
  - **`mirroredByPlacement.Reversed()` now turns the solid inside out.** It was the way round the fault. The volume is negative,
    `IsValid` is still true, and a later Boolean gives a wrong result with nothing said. Remove the `Reversed()`, and any
    `Math.Abs` on the volume.
  - **`Located(Placement.Identity)` no longer undoes a mirror.** The mirror is in the geometry. Keep the original, or mirror again.
  - **`shape.Placement` no longer holds the mirror**, so `other.Moved(shape.Placement)`, or a placement relative to it, doesn't
    mirror. Keep the mirroring placement in a variable of its own and use that.
  - **`Located(p)` after a mirror moves from another place.** After `Moved(mirror)` the placement is the one from before the
    mirror, and after `Located(mirror)` it is the identity. A part made at the origin, moved to (30, 0, 0), mirrored to (-30, 0, 0)
    and then `Located` at the identity was at (0, 0, 0) and is at (-60, 0, 0). Give the place first and mirror last, or use `Moved`.
  - **A mirrored sketch extrudes the other way.** A sketch mirrored by a placement across a plane square to its own, and extruded by
    5, went to z = -5 and goes to z = +5, as one from `Mirrored` does. Extrude by the negative amount to keep the old side.
  - **Two `Moved` by one mirror aren't equal**, and a face or edge of the original, moved, isn't found in the mirrored part.
    Mirror once and reuse the result; use tags or `FacesMadeBy`, which are kept, or the mirrored part's own faces.
  - **Each mirrored copy costs a copy.** 200 mirrored `Moved` of a 406-face plate took 0.1 ms and take 2.9 s and 202 MB; a STEP
    file of 50 of them went from 1.6 MB to 110 MB. Mirror the part once, then move that copy to each place: those share. A
    mirrored `Assembly` does so itself for the parts it holds more than once.
- **`Assembly.WithChildren` on an assembly of wires under a mirror mirrors the children it is given** where one has faces, so
  the parts and the shape are in one place.
- **`Volume`, `Center` and the moments of a solid whose openings face each other fail** (kernel decision 82903), such as a pipe
  without its ends, where they gave a figure; as those of a solid open on one side did. Unsewn faces that meet still have a volume.
