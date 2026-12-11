- **Breaking: positions along a reversed wire follow its orientation** (decision 89301). `PositionAt`, `TangentAt`,
  `PlacementAt`, `Placements`, `DistributePlacements`, `ParameterAt`, `ParameterAtPoint`, `StartPoint`, `EndPoint`,
  `Trim`, `OrderEdges` and a selection's `OrderBy(path)` walk a wire as `Edges()` gives its edges, each the way it runs
  in the wire, as `ReferencePoints.Along` and `Positions(deflection)` already did. **Only reversed wires change**
  (`IsForward` false), but they are common: **the wires of faces reversed in their solid are reversed, about half a
  solid's faces (3 of the 6 outer wires of a `Box`, 4 of 7 and 1 of 2 inner wires of a box with a hole through it), so
  code that walks `face.OuterWire()` or `face.InnerWires()` sees the change**; so do a mirrored sketch's wires, the outer
  wire of a flipped face and `wire.Reversed()`. For example `new Box(3, 4, 5).Faces()[0].OuterWire().Trim(0.2, 0.7)`
  ran from (-1.5, 1.6, -2.5) to (-1.5, -1.6, 2.5) and now runs from (-1.5, -2, 1.1) to (-1.5, 2, -1.1), the same loop
  walked the way its edges run. Forward wires, those holding reversed edges included, and edges give the same points
  and tangents as before. On a reversed open wire
  the start and end swap and positions run from the other end: `PositionAt(f)` is what `PositionAt(1 - f)` was, and
  `TangentAt(f)` what `-TangentAt(1 - f)` was. A reversed closed wire keeps its start (where `Edges()` begins, which
  needn't be the forward wire's start) and runs the other way round; to walk it from the forward wire's start, offset by
  that point's position: `var s = reversed.ParameterAtPoint(forward.StartPoint());` then
  `reversed.PositionAt((s + f) % 1)`. Seen through them: `Offset2D` with `Side.Left` or `Side.Right` of a reversed wire is to that
  side as the wire now runs, as it already was for a reversed edge; text along a reversed path, and a pattern of
  placements along one, run the other way. To keep the old positions of a reversed open wire, walk it turned back to
  forward: `((Wire)wire.Reversed()).PositionAt(f)`. build123d (0.13) still walks a reversed wire as if it
  weren't reversed (the name map's "Deliberate differences").
- **Results change: were wrong. `PlacementAt` with the Frenet frame (the default) on a wire holding a reversed edge**
  (decision 89301): its Z ran against the wire's tangent along that edge, on a forward wire too; it now points the way
  the wire runs, as `TangentAt` does. And on a closed wire, `ParameterAt(1)` gave the start's parameter, so
  `PlacementAt(1, frameMode: CurveFrameMode.CorrectedFrenet)` had the tangent the wire starts with; it now ends as the
  wire does. `ParameterAtPoint` of a closed wire's start is 0, never 1, and so is any point on the wire
  within `Constants.Tolerance` (of length) before its end, the very end included (`Trim(0.5, closed.EndPoint())` is the piece from 0 to
  0.5). A forward closed wire holding a reversed ellipse gave its start as 1.0000000003, so
  `Trim(w.PositionAt(0), w.PositionAt(0.6))` gave the piece from 0.6 to the end; it now gives the piece from 0 to 0.6.
- **Results change: were wrong. A wire that starts or ends with a degenerate edge** (the outer wire of a cone's
  side face, which starts at the apex) gave NaN from `PositionAt` and `TangentAt` at 0 or 1, and `PlacementAt` and
  `DistributePlacements` threw there; the walk's ends are now those of the first and last edges with a length, so 0 is
  `StartPoint()` (decision 89301).
- **Breaking: a reversed edge's `Positions(deflection)` and `Placements(deflection)` run from its start** (decision
  89301), as its positions do: `[0]` is `StartPoint()` and the last `EndPoint()`. They ran from the end of its curve,
  the edge's end, with each frame already turned to the edge's direction. Forward edges and every wire are unchanged.
  To keep the old order, reverse the list.
