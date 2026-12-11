- **Breaking: positions along a reversed wire follow its orientation** (decision 89301). `PositionAt`, `TangentAt`,
  `PlacementAt`, `Placements`, `DistributePlacements`, `ParameterAt`, `ParameterAtPoint`, `StartPoint`, `EndPoint`,
  `Trim`, `OrderEdges` and a selection's `OrderBy(path)` walk a wire as `Edges()` gives its edges, each the way it runs
  in the wire, as `ReferencePoints.Along` and `Positions(deflection)` already did. **Only reversed wires change**
  (`IsForward` false: a mirrored sketch's wires, the outer wire of a flipped face, `wire.Reversed()`); forward wires,
  those holding reversed edges included, and edges give the same points and tangents as before. On a reversed open wire
  the start and end swap and positions run from the other end: `PositionAt(f)` is what `PositionAt(1 - f)` was, and
  `TangentAt(f)` what `-TangentAt(1 - f)` was. A reversed closed wire keeps its start (where `Edges()` begins) and runs
  the other way round. Seen through them: `Offset2D` with `Side.Left` or `Side.Right` of a reversed wire is to that
  side as the wire now runs, as it already was for a reversed edge; text along a reversed path, and a pattern of
  placements along one, run the other way. To keep the old positions of a reversed open wire, walk it turned back to
  forward: `((Wire)wire.Reversed()).PositionAt(f)`. build123d (0.13) still walks a reversed wire as if it
  weren't reversed (the name map's "Deliberate differences").
- **Results change: were wrong. `PlacementAt` with the Frenet frame (the default) on a wire holding a reversed edge**
  (decision 89301): its Z ran against the wire's tangent along that edge, on a forward wire too; it now points the way
  the wire runs, as `TangentAt` does. And on a closed wire, `ParameterAt(1)` gave the start's parameter, so
  `PlacementAt(1, frameMode: CurveFrameMode.CorrectedFrenet)` had the tangent the wire starts with; it now ends as the
  wire does. `ParameterAtPoint` of a closed wire's start is 0, never 1.
