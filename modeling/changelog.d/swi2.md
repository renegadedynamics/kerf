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
  - **`Located(p)` after a mirror puts the part somewhere else.** It moves the part by the difference from the placement it has, and
    that no longer holds the mirror: after `Moved(mirror)` and `Located(mirror)` it is the one from before the mirror (a kernel
    shape's is the identity after `Located(mirror)`).
    A part at (30, 0, 0), mirrored across x = 0 by `Moved` and then `Located` at the identity, was at (0, 0, 0) and is at (-60, 0, 0). The
    old `part.Moved(mirror).Located(p)` gave the part at `p` *not* mirrored: write `part.Located(p)` for that. For a mirrored copy at `p`
    write `part.Located(Placement.Identity).Moved(mirror).Located(p)`. `part.Located(p).Moved(mirror)` mirrors `p` too.
  - **Most mirrored sketches extrude the other way.** A `Rectangle`, sums and differences of sketches, and those moved or cleaned, turn
    over with the mirror, as `Mirrored` turns them. Extruded by 5 after a mirror across a plane square to its own, a `Rectangle` went to
    z = -5 and goes to z = +5; after one across its own plane it went to z = +5 and goes to z = -5; a slanted mirror changes it too.
    `new Sketch(face)` and a bare `Face` go the way they did. To be sure of the side for any of them, give it:
    `Extrude(sketch, 5, new ModelExtrudeOptions { Direction = new Vector3D(0, 0, 1) })`.
  - **In a mirrored `Assembly`, a part held twice or more has another placement than one held once.** Repeated parts are mirrored once and
    placed, so each one's `Placement` is its mirrored place, with a turn; a part held once keeps its placement from before. At (30, 0, 0), mirrored
    across x = 0, that is (-30, 0, 0) against (30, 0, 0), and `Located(Placement.Identity)` takes them to x = 0 and x = -60. Read a
    part's position from its shape (`Center()`), not from `Placement`.
  - **Two `Moved` by one mirror aren't equal**, and a face or edge of the original, moved, isn't found in the mirrored part.
    Mirror once and reuse the result; use tags or `FacesMadeBy`, which are kept, or the mirrored part's own faces.
  - **Each mirrored copy costs a copy.** 200 mirrored `Moved` of a 406-face plate took 0.1 ms and take 2.9 s and 202 MB; a STEP
    file of 50 of them went from 1.6 MB to 110 MB. Mirror the part once, then move that copy to each place: those share. A
    mirrored `Assembly` does so itself for the parts it holds more than once.
- **`Assembly.WithChildren` on an assembly of wires under a mirror mirrors the children it is given** where one has faces, so
  the parts and the shape are in one place.
- **`Volume`, `Center` and the moments of a solid whose openings face each other fail** (kernel decision 82903), such as a pipe
  without its ends, where they gave a figure; as those of a solid open on one side did. Unsewn faces that meet still have a volume.
