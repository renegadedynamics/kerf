- **Breaking: `ControlledLoft` takes faces with holes** (decisions 88001 and 88002; the guide's `ControlledLoft`). A face
  with holes was an `ArgumentException`; each hole is now carried through every section as a hole through the solid,
  lofted by the outer's rule, spacing and end conditions, and each cap is a face with the holes; a ring's holes run
  right round it. Holes are matched section to section by their centres carried along the outer wires' own pairing, so
  they follow an outer that moves, turns, grows or leans. Where the sections' hole counts differ the loft fails with
  `construction.loft-sections-differ` (its value `holes` saying so); where a hole can't be told from another, with the
  new `modeling.loft-holes-ambiguous`, and a connector between the two holes says which is which. A hole that runs into
  the outer between sections is refused as the loft running into itself (or not shown not to). `LoftReport.Holes` gives
  each hole's chain: its inner wire in each face, its seams, connectors and face count (not required: a `LoftReport` made
  without it has none). Lofts without holes build as
  before, to the bit.
- **`ControlledLoft` starts or ends at a point** (decisions 88004 and 88005; the guide's `ControlledLoft`). A section
  given as `ShapeFactory.VertexAt(p)`, first or last, closes the loft to a tip: sharp with no condition there, a
  tangent-continuous nose square to an axis with `Perpendicular` or `Along`. New code `modeling.loft-nose-off-axis`
  where the section next to the point doesn't wind once round it along the axis. A point elsewhere, or only points, is
  an `ArgumentException`; a ring, a `Tangent` end or a connector at a point fails with `modeling.loft-options-conflict`.
  `LoftReport.Seams` gives a point's own position, and a pair with a point twists 0; at a sharp tip
  `AngleFromNormal` and `AngleFromRequested` are null, at a nose both are the angle to its axis.
  A nose's weight is the section's own size, not the loft's speed: with two sections to a tip, weight 1 is as
  round at any height (by `Smooth`, a paraboloid, half its cylinder; decision 88006). A seam given for a point that isn't the point
  warns with the new `modeling.loft-seam-ignored`.
- **New `ControlledSurfaceLoft`, open sections and `LoftedSurface`** (decision 88003; the guide's `ControlledLoft`).
  Lofts open or closed wires, and points at either end, into one shell, returned as `Result<LoftedSurface>` (a
  `Sketch` and the report). An open section runs whichever way pairs nearer with the one before, by at least twice;
  else the new `modeling.loft-direction-ambiguous`, and a seam at an end says which. Open and closed together fail
  with `construction.loft-sections-differ`, its value `open`; a ring of open sections turned over (a Möbius band) with
  `modeling.loft-ring-twisted`.
- **Breaking: `ControlledLoft`'s `modeling.loop-not-closed` message** now names `ControlledSurfaceLoft` for open
  sections; the code and value are as before.
- **Fix: a controlled loft whose side left a cap the wrong way and came back up through it is refused** (decision 88006).
  The fold proof passed over the side's patches on each cap's own row, so a side that set off from the rim under the cap
  was built, reported valid and proved, with its side through its cap: three circles by `Smooth`, r 10 at z 0, r 4 at
  z 0.3 and r 4 at z 10, dipped 0.41 below the first cap and crossed it all round, as did a circle to a small tilted
  circle near its edge, square at its end. Those patches are now proved to leave the cap on the solid's side, or to pass through its plane only
  off the cap; where that can't be shown the loft fails with `modeling.loft-not-proved` (or `construction.loft-folds`
  where the crossing is found). Lofts that leave their caps cleanly build to the bit as before.
