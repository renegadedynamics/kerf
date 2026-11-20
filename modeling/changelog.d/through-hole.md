- **Holes into a part: `Operations.CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole`** (decisions 9901, 9902 and
  9903).
  New public API: `CutHole(part, at, radius, depth = null)`, `CutCounterBoreHole(part, at, radius, counterBoreRadius,
  counterBoreDepth, depth = null)` and `CutCounterSinkHole(part, at, radius, counterSinkRadius, counterSinkAngle, depth
  = null)`, each returning the drilled part as a `Result<Part>`; the depth comes last, and the countersink's angle has
  no default. Each location (on the part's surface, its Z out of the part, as `face.LocationAt(point)` gives) is the
  hole's start plane, square to its Z, and its axis, down its −Z; depths are measured from the start plane. The hole's
  start face is the face whose surface passes through the start and which its outline meets there, so in the mouth of an
  existing hole it is the face round the mouth. Ahead of the start plane a hole removes everything inside its outline,
  to its depth, or with none through all of the part along its axis, on past any gap or cavity. Behind it, it removes
  only what lies between the plane and the start face's surface, on its material side (the wedge of a tilted or curved
  start face, at any angle on flat, cylindrical and spherical faces, on a fillet narrower than the hole where only it
  and the faces it runs smoothly into stand behind the plane, and on a cone where nothing else stands there), so a
  hole at any angle short of along the face comes out whole, and nothing that stands proud of the face: not the far arm
  across a slot, not a boss or a riser beside the hole, even inside its mouth. On a torus or a free-form face, what
  behind the plane doesn't meet the face (a far arm) is left alone. A start on a convex edge or corner cuts
  what lies under all its faces (square to the top, the half or quarter that is there); a start in the mouth of an
  existing hole, tilted or not, enlarges or counterbores it. A counterbore needs a floor (a flat face facing the start
  within its ring) and a countersink some of its cone with the hole carrying on below it. A hole that can't be cut as
  asked fails with the new `modeling.hole-failed` (`ModelingDiagnostics.HoleFailed`), saying which hole and what to
  change: it starts inside the part, on no face's surface (saying how far off it is; so too a start level with a face
  but over a pocket wider than the hole), or in a concave corner; its Z points into the part or lies along the face; it
  would remove nothing; its head has no seat (saying how thick the material is, or that a hole as wide as the head is
  already there); its mouth runs off a curved face narrower than it (something else stands behind the start plane, or
  a face beside it rises beyond its surface), never leaving material in the mouth; it starts on a torus or a free-form
  face with some of the part behind its start plane meeting the face; it would remove all of the part; or a size is
  wrong. A hole that takes away a
  whole solid of the part, or splits one, succeeds with the new warning `modeling.hole-changed-solids`
  (`ModelingDiagnostics.HoleChangedSolids`) in its result. The result records what it made as a cut does: `Select.Last`
  gives the holes' walls and floors, `Select.New` their rims. A null location is an `ArgumentNullException` naming
  which.
- **Breaking: `Hole`, `CounterBoreHole` and `CounterSinkHole` (and `MakeHole`, `MakeCounterBoreHole`,
  `MakeCounterSinkHole`) take a depth, `double` where it was `double?` defaulting to null** (decision 9901). Given no
  depth, they always threw `ArgumentException` "No depth provided", their `Make…` twins too, though documented as going
  through "the builder's part", which Kerf doesn't have. **What to do:** code that gave a depth is unchanged; for a hole
  through a part, call `CutHole(part, [location], radius)` (or the counterbored or countersunk one) with no depth, in
  place of `part - location * new Hole(radius, depth)`. A hole cut by hand to a depth of the bounding box's diagonal
  goes on through material behind its start, as the object cuts as far above its origin as below: drilled into one arm
  of a U channel, it went through both, and a counterbore bored the far arm out at its radius.
