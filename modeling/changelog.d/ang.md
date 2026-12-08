### Every public angle is an `Angle` (unit ANG)

Kerf.Modeling's angles were numbers of degrees and the kernel's numbers of radians; both are now `Kerf.Geometry.Angle`,
made by `Angle.FromDegrees(30)` (or `FromRadians`) and read by `.Degrees` or `.Radians` (decision 41004). Every call that
gave a number fails to compile, so none is misread; the numbers Kerf.Modeling computes with are the ones it computed with
before, to the bit, for an angle given in degrees.

```csharp
var cone = new Cone(10, 4, 20, sweepAngle: Angle.FromDegrees(270));      // was arcSize: 270
var turned = plate.Rotated(Axis.Z, Angle.FromDegrees(30));               // was Rotated(Axis.Z, 30)
Angle a = v.AngleTo(w);                                                  // was v.AngleInDegreesTo(w)
Angle s = v.SignedAngleTo(w, new Vector3D(0, 0, 1));                     // the reference is given: no hidden -Z
```

- **What takes an `Angle`:** every object's angles (`Cone`, `Cylinder`, `Sphere`, `Torus`, `CounterSinkHole`, the sketch
  objects' `rotation`, `Trapezoid`, `Triangle`, `Circle`, the arcs' start and sweep, `Helix.coneAngle`, `PolarLine`,
  `PolarLocations`, `ConstrainedLines`, `Text`), the operations (`Revolve`, `Chamfer`, `Draft`, `CutCounterSinkHole`,
  `ModelExtrudeOptions.Taper`, `ExtrudeLinearWithRotation`, `DraftPrism`, `ExtrudeTaper`), `Rotated(axis, angle)` on
  shapes and transforms, `ParametersWithTangentAngle`, the selectors' parallel tolerance (`ParallelTo(Axis.Z,
  Angle.FromDegrees(0.5))`, its text written the same way), and the mesh's angular deflection (`Tessellate`,
  `Triangulate`, `MeshOptions.For`). Optional angles that defaulted to a number are `Angle?`, null for the old default
  (a full turn, 82° for a countersink, 90° for an arc).
- **What gives an `Angle`:** the objects' angle properties, `TangentAngleAt`, `Face.SemiAngle`, `Axis.AngleTo`,
  `LoftReport.Twists` and `EndReport`'s angles. `EndReport.AngleFromNormal` is null for a section that isn't planar
  (it was NaN).
- **Removed:** `AngleInDegreesTo`, `SignedAngleInDegreesTo` (and with it the hidden −Z default of the signed angle) and
  `Vector3D.Rotated(Axis, double)`, for the kernel's `AngleTo`, `SignedAngleTo(other, reference)` and
  `Rotated(Axis3D, Angle)`.
- **Unchanged until R2:** `Location`, `Rotation`, `Plane.Rotated`, `Orientation`/`WithOrientation`/`OrientationAngles`,
  `Transformed` and `Axis`'s `IsParallel` family keep their degrees; R2 replaces them with the kernel's `Placement`,
  `Frame3D` and `Axis3D`, in `Angle`.
- **The selectors' tolerance is in degrees**, as faces and lines always read it (its documentation said radians;
  decision 41003). For an edge in `ParallelTo(plane)` it is still, as before, ignored for a line or a conic (exact to
  1e-7) and read as a distance in millimetres for a spline; a follow-up will judge edges by the angle.

| Kind | Old | New |
|---|---|---|
| Member | `Kerf.Modeling.Axis.AngleInDegreesTo` | `AngleTo` (returns `Angle`) |
| Remove | `Kerf.Modeling.PointExtensions.AngleInDegreesTo` | `Vector3D.AngleTo` / `Direction3D.AngleTo`; a direction and a vector: `d.ToVector().AngleTo(v)` |
| Remove | `Kerf.Modeling.PointExtensions.SignedAngleInDegreesTo` | `Vector3D.SignedAngleTo(other, reference)` (no −Z default) |
| Remove | `Kerf.Modeling.PointExtensions.Rotated` | `Vector3D.Rotated(Axis3D, Angle)` |
| Parameter | `Cone`, `Cylinder`, `Circle`, `CenterArc`, `EllipticalCenterArc`, `EllipticalStartArc`, `HyperbolicCenterArc`, `ParabolicCenterArc`, `TangentRadiusArc` (`arcSize`) and their `Operations.Make…` | `sweepAngle` |
| Member | `Circle.ArcSize`, `Cone.ArcSize`, `Cylinder.ArcSize` | `SweepAngle` |
| Parameter | `PolarLocations(angularRange)` | `sweepAngle` |
| Parameter | `Operations.Revolve(revolutionArc)` | `angle` |
| Retype | every angle above, a `double` of degrees (radians for the mesh's deflection) | the same member, an `Angle` |
