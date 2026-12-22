### New

- **Extrude: two sides, offsets and thin walls** (kernel decisions 81201 to 81204). `ModelExtrudeOptions` gains `SecondAmount` and
  `SecondTaper` (the other side's own length and taper), `StartOffset`, `EndOffset` (past or short of the face an
  extrusion runs up to) and `Thin`: `ThinWall.Inside(t)`, `Outside(t)`, `Centered(t)` or `TwoSided(inside, outside)`
  extrudes a wall along open or closed curves, or a face's outlines, instead of filling them. A wall too thick for its
  curve is refused with `modeling.thin-wall-failed` and the thickest that builds.
- **Revolve: two angles, both ways, and up to a face** (81205). `ModelRevolveOptions.SecondAngle` and `BothDirections`, and
  `Revolve(profile, axis, Until.Next, target)`. A target that doesn't stop the whole profile is refused.
- **`Rib` and `Web`** (81206): walls along open lines, filled out to the part's faces, with `ModelRibOptions` for both ways, a
  depth and extended ends. A rib some of which meets nothing is refused (`modeling.rib-not-reached`), never left short.
- **Drill points and far-side heads** (81207, 81208): `ModelHoleOptions { DrillPoint, FarSide }` on `CutHole`,
  `CutCounterBoreHole` and `CutCounterSinkHole`. The warning `modeling.hole-point-breaks-through` says when only the point comes out.
- **`CurvePlacements`** (81209): placements along a curve by count or spacing, turned to it or not.
- **Corners of solids** (81210): `Chamfer(part, vertices, distance)` cuts them off flat.
- **`Pipe(path, radius, wall)`** and **`BoundingBox(shape, margin)`** (81211).
- **`Frame3D.TangentTo(face, point)`** and **`Frame3D.Between(face, face)`** (81212): datum planes touching a face, and midway between two.
