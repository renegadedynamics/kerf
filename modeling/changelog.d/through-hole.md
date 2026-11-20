- **Holes right through a part: `Operations.CutHole`, `CutCounterBoreHole` and `CutCounterSinkHole`** (decision 9901).
  New public API. Each takes the part, where each hole starts (a location on the part's surface, its Z out of the
  part) and the hole's sizes, and returns the drilled part as a `Result<Part>`. With no depth a hole goes through all
  of the part ahead of its start along its axis, on past any gap or cavity, at any angle to the face, for parts of any
  size and anywhere; nothing behind the start is cut beyond a clearance of the hole's widest radius. A hole that can't
  be cut as asked fails with the new `modeling.hole-failed` (`ModelingDiagnostics.HoleFailed`), saying which hole and
  what to change: it starts inside the part or points into it, misses it or doesn't reach it, would remove all of it,
  or has a counterbore or countersink no wider than the hole or as deep as it. The result records what it made as a
  cut does: `Select.Last` gives the holes' walls and floors, `Select.New` their rims.
- **Breaking: `Hole`, `CounterBoreHole` and `CounterSinkHole` (and `MakeHole`, `MakeCounterBoreHole`,
  `MakeCounterSinkHole`) take a depth, `double` where it was `double?` defaulting to null** (decision 9901). Given no
  depth, they always threw `ArgumentException` "No depth provided", their `Make…` twins too, though documented as going
  through "the builder's part", which Kerf doesn't have. **What to do:** code that gave a depth is unchanged; for a hole
  through a part, call `CutHole(part, [location], radius)` (or the counterbored or countersunk one) with no depth,
  in place of `part - location * new Hole(radius, depth)`. A hole cut by hand to a depth of the bounding box's
  diagonal goes on through material behind its start, as the object cuts as far above its origin as below:
  drilled into one arm of a U channel, it went through both, and a counterbore bored the far arm out at its radius.
