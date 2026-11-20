- **Holes into a part: `Operations.CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole`** (decision 9901).
  New public API: `CutHole(part, at, radius, depth = null)`, `CutCounterBoreHole(part, at, radius, counterBoreRadius,
  counterBoreDepth, depth = null)` and `CutCounterSinkHole(part, at, radius, counterSinkRadius, counterSinkAngle,
  depth = null)`, each returning the drilled part as a `Result<Part>`; the depth comes last, and the countersink's angle
  has no default. Each location (on the part's surface, its Z out of the part, as `face.LocationAt(point)` gives) is the
  hole's start plane, square to its Z, and its axis, down its −Z; depths are measured from the start plane. Ahead of the
  start plane a hole removes everything inside its outline, to its depth, or with none through all of the part along its
  axis, on past any gap or cavity. Behind it, it removes only the piece of the part the start point is on, the sliver of
  a tilted or curved start face, so a hole at any angle short of along the face comes out whole, and nothing else: not
  the far arm across a slot, not a boss beside the hole. A start on an edge or at a corner cuts the half or quarter that
  is there; a start in the mouth of an existing hole enlarges or counterbores it. A hole that can't be cut as asked fails
  with the new `modeling.hole-failed` (`ModelingDiagnostics.HoleFailed`), saying which hole and what to change: it starts
  inside the part, or in the air off it (saying how far); its Z points into the part or lies along the face; it would
  remove nothing; its counterbore's floor or countersink's ring lands on no material (saying how thick the material is);
  it would remove all of the part; or a size is wrong. A hole that takes away a whole solid of the part, or splits one,
  succeeds with the new warning `modeling.hole-changed-solids` (`ModelingDiagnostics.HoleChangedSolids`) in its result.
  The result records what it made as a cut does: `Select.Last` gives the holes' walls and floors, `Select.New` their
  rims. A null location is an `ArgumentNullException` naming which.
- **Breaking: `Hole`, `CounterBoreHole` and `CounterSinkHole` (and `MakeHole`, `MakeCounterBoreHole`,
  `MakeCounterSinkHole`) take a depth, `double` where it was `double?` defaulting to null** (decision 9901). Given no
  depth, they always threw `ArgumentException` "No depth provided", their `Make…` twins too, though documented as going
  through "the builder's part", which Kerf doesn't have. **What to do:** code that gave a depth is unchanged; for a hole
  through a part, call `CutHole(part, [location], radius)` (or the counterbored or countersunk one) with no depth,
  in place of `part - location * new Hole(radius, depth)`. A hole cut by hand to a depth of the bounding box's
  diagonal goes on through material behind its start, as the object cuts as far above its origin as below:
  drilled into one arm of a U channel, it went through both, and a counterbore bored the far arm out at its radius.
