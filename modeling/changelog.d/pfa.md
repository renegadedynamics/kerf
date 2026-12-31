### Changed

- **`Extrude(profile, Until, target)` refuses a target that covers only part of the profile** (4033), with
  `modeling.extent-not-reached`. It used to return the uncovered part run on past the target, with no message. The new
  `ModelExtrudeOptions.ExtendTarget` ends the extrusion on the face reached carried on past its edges (planes, cylinders, cones and
  spheres; of a round one, the side that is met). A body in front of the face that stops the rest now stops what is over it.
- `Extrude` up to a target with a `Taper` on a side that ends there is an argument error (4034); the taper was ignored (issue 270).
- An extrusion up to a target whose cleaning would make it invalid is kept uncleaned, with `modeling.not-cleaned` (4041).
- An extrusion or a revolution both ways, or with a second amount or angle, that ends at a target has the profile's tag on both end
  faces (4045). It was lost, or on one of them.
- New warning `modeling.extent-sampled` (4046): the target has a free-form face that may have an undercut, looked for only by samples.

### Fixed

- `Extrude` up to the last face along a slanted direction left out a separate body further on that wasn't straight above the
  profile, with no message (4047).
- `CommonPlane` saw a wire by eight points along it, and missed a short bend on a long line (4035).

### New

- **Extrude: two sides, offsets and thin walls** (kernel decisions 4021 to 4024). `ModelExtrudeOptions` gains `SecondAmount` and
  `SecondTaper` (the other side's own length and taper), `StartOffset`, `EndOffset` (past or short of the face an
  extrusion runs up to) and `Thin`: `ThinWall.Inside(t)`, `Outside(t)`, `Centered(t)` or `TwoSided(inside, outside)`
  extrudes a wall along open or closed curves, or a face's outlines, instead of filling them. A wall too thick for its
  curve is refused with `modeling.thin-wall-failed` and the thickest that builds.
- **Revolve: two angles, both ways, and up to a face** (4025). `ModelRevolveOptions.SecondAngle` and `BothDirections`, and
  `Revolve(profile, axis, Until.Next, target)`, each part of the profile stopping at the first face it meets. A target that doesn't stop the whole profile is refused.
- **`Rib` and `Web`** (4026, 4037): walls along open lines, filled out to the part's faces, with `ModelRibOptions` for both ways, a
  depth and extended ends. A rib some of which meets nothing is refused (`modeling.rib-not-reached`), never left short.
- **Drill points and far-side heads** (4027, 4028): `ModelHoleOptions { DrillPoint, FarSide }` on `CutHole`,
  `CutCounterBoreHole` and `CutCounterSinkHole`. The warning `modeling.hole-point-breaks-through` says when only the point comes out.
- **`CurvePlacements`** (4029): placements along a curve by count or spacing, turned to it or not.
- **Corners of solids** (4030): `Chamfer(part, vertices, distance)` cuts them off flat.
- **`Pipe(path, radius, wall)`** and **`BoundingBox(shape, margin)`** (4031).
- **`Frame3D.TangentTo(face, point)`** and **`Frame3D.Between(face, face)`** (4032): datum planes touching a face, and midway between two.
- **New codes for what these can't make:** `modeling.revolve-failed`, `modeling.rib-failed`, `modeling.pattern-failed` (`CurvePlacements`),
  `modeling.pipe-failed` and `modeling.datum-failed`, and the warning `modeling.rib-end-short` where a rib's line ends just short of the part.
- **Recompile:** `CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole` take a further optional argument, so code built against 0.13.1 needs building again. No source changes.
