### Objects that stay true; one meaning of `==` (unit OPS-B)

- **Breaking: an object's `==`, `!=` and `Equals` count the orientation, as the kernel's `Shape ==` does**
  (decision 67005). A reversed copy of an object is no longer equal to it; `IsSame` still answers "the same shape in
  either orientation", and is what to call where orientation shouldn't count. Empty objects of one class are still
  equal, and label, colour and warnings still aren't compared. `LoftedPart`, a record holding a `Part`, compares
  it the same way.
- **Breaking: `Scaled`, `TransformGeometry`, `TransformShape` and `ToSplines` return the base kind** (decision 67006).
  A `Box` scaled is a `Part`, a `Circle` a `Sketch`, a `Line` a `Curve`, typed so; their constructor values no longer
  describe the result, so they aren't kept. Label, colour, `ForConstruction`, history and warnings are kept. Moves,
  rotations and mirrors keep the class.
- **Breaking: a chamfer has no time limit by default** (kernel decision 67003). `ChamferOptions.Timeout` was 20 s.
  `Operations.Chamfer`, `Shape.Chamfer` and `FindMaximumChamferDistance` take no cancellation token: bound them with
  `using (Kerf.Cancellation.Use(token)) { … }` around the call, or pass
  `new ChamferOptions { Timeout = TimeSpan.FromSeconds(20) }` where the options are taken to keep the old limit.
- **Breaking: `Mirrored` takes its plane** (decision 67009). `.Mirrored()` meant `Frame3D.XY`; write
  `.Mirrored(Frame3D.XY)`.
- **Fixed: an object's stored positions follow it** (decision 67007). After `Moved`, `Located`, `Rotated`, `Translated`,
  `Mirrored`, `*` by a placement or `ToLocalCoordinates`/`FromLocalCoordinates`, `Polygon.Points`, `SlotCurve.Curve`,
  `SlotCenterPoint.Point`/`SlotCenter`, `TangentRadiusArc`'s points, `Airfoil.CamberLine` and `Triangle`'s edges and
  vertices are where the moved object is, not where it was built.
- **Fixed: they are right from construction too** (decision 67008). A `Polygon`, `SlotCurve` or `SlotCenterPoint`
  built with a `rotation` (or an alignment that moves it) gave the points before the turn; they now lie on the shape.
- **Fixed: an assembly's children follow its mirror, scale and other transforms** (decision 67010). They were left
  where they were while the compound moved.
