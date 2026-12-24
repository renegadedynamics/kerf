### Fixed: sketches made from curves, and wrappers, say how sure they are (lane ASR)

- **Fixed: everything made from a drawn sketch read `Unverified`** (kernel decision 84501): `FindRegions` and `FillOutline`
  stated nothing. A flat face whose edges are lines and arcs lying on the curves given and meeting to rounding is now
  `Exact`, and an extrusion of it too. Anything less stays `Unverified` and its `Reason` says why: edges that only nearly
  meet (a gap of 2e-12 on a sketch 10 long is seen), splines, a tolerance above the default, a curve off the plane.
  `Verify()` then reads `Proved` where the edges are pieces of the curves given and it proves them.
- **Fixed: a wrapper lost the class** (84502). `new Part(part.Solids())`, `new Sketch(sketch.Faces())`, `new Curve(…)` and
  `new Assembly(parts)` are as sure as the least sure of the objects their shapes came from, where the list still says
  (a selection, or selections joined with `AddRange`). A shape picked out of its list, or from elsewhere, stays
  `Unverified`.
- **`Verify()` says what is missing** (84503): where something the shape was made from holds its class down, the `Reason`
  ends with "no surer than what it was made from" and that input's reason.
- **Class changes only:** no geometry changes. With `AssuranceOptions.Require`, results refused before may now pass.

### Fixed: a vertex's `Position`, overlapping parts beside a warning, a closed curve's corner (lane ASR)

- **Breaking: `Position` on a vertex is the vertex's own point** (84504), as `Center()` gives it. It was the origin of the
  shape's placement, the same for all eight corners of a box. Every other shape's `Position` is unchanged.
  *Upgrading:* code that wants the old value asks `vertex.Placement.Origin`. `WithPosition` still replaces that origin.
  `ShowTopology(showCenter: false)` of a vertex shows its point.
- **Breaking: `Assembly.FindIntersectingChildren` returns an `IntersectingChildren`** (84505) with `Intersect`, `Shapes`,
  `Volume` and `Warnings`. A pair whose check warned (a loose input, a common made again) threw the warning as a
  failure, so the assembly got no answer; now it answers, with the warnings beside it. A check that fails still throws.
  *Upgrading:* `var (intersect, shapes, volume) = …`, `.Intersect`, `.Shapes` and `.Volume` compile as before; `.Item1` to
  `.Item3`, and storing the result in a tuple, don't. Recompile.
- **New: the one corner of a single closed curve can be filleted** (84506; 2D `Fillet`, on a face, a sketch or a curve): a
  drop or a leaf drawn as one spline. It was refused, asking for the outline to be cut in two. What comes back is the
  curve, trimmed, and the arc. Chamfering such a corner is still refused.
