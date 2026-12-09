### `IsNear` is a distance and an angle; the selector's plane test is an angle for every edge (unit NEAR)

`IsNear` was the five-decimal-place rounding the layer's old `Vector` called equality, kept by R2 as a stopgap: two
points 2e-10 apart either side of a rounding boundary weren't near, and two that rounded alike could be 1.7e-5 apart. It
is now a tolerance test with named defaults (decision 53001):

```csharp
a.IsNear(b);                                   // points within Constants.NearTolerance, 1e-5
a.IsNear(b, 0.01);                             // within 0.01 (the kernel's member; was IsEqual)
d.IsNear(e, Angle.FromDegrees(0.1));           // directions within 0.1°; by default Constants.NearAngularTolerance, 1e-5 rad
axis.IsNear(other, 1e-3, Angle.FromDegrees(1));  // origin within 1e-3 and direction within 1°; frames and placements alike
```

- **Points and vectors** compare by distance (a vector by the length of the difference); **directions** by the angle
  between them (opposite directions aren't near); **axes** by origin and direction; **frames** by origin, X and Z;
  **placements** by origin, by how they turn X, Y and Z (a mirrored placement isn't near its unmirrored twin; the
  rounded key called a point mirror near the identity) and by the size of their scale, within the linear tolerance. A
  negative or NaN tolerance throws.
- **The defaults** are the reach of the rounding they replace: `Constants.NearTolerance` (1e-5) and
  `Constants.NearAngularTolerance` (1e-5 radians, the turn that moves a unit direction's tip by 1e-5). Every call compiles
  unchanged; a pair within a hair of 1e-5 apart may answer differently.
- **One name in the kernel too** (the owner): the kernel's `Point3D`, `Point2D`, `Direction3D` and `Direction2D`
  `.IsEqual(other, tolerance)` are **`IsNear(other, tolerance)`**, the same tests, now refusing a negative or NaN
  tolerance; Kerf.Modeling's `IsNear(other)` is the default form of each. The vectors' `IsEqual(other, linear, angle)`
  (OCCT's lengths-and-directions test, another concept) goes for `IsNear(other, tolerance)`, the length of the
  difference.
- **`IsNear` can't key a set:** a tolerance test isn't transitive. `PointComparer.Near` is **`PointComparer.Rounded`**
  (and R2's `PlacementComparer.Near` is `PlacementComparer.Rounded`), still the five-place rounding, an equality whose hash
  agrees, and documented as not `IsNear` (decision 53002). The placement comparer also keys the sign of the scale, so a
  point mirror isn't the identity in a set.
- **`Edge.IsGeometricallyEqual(other, tolerance)`** compares its ends, centers and control points within its own
  `tolerance` (1e-6 by default), where it rounded them to five places, and so does `Wire.IsGeometricallyEqual`. Edges
  whose points differ by 1e-6 to 1e-5 were equal and now aren't: `Touch`, which drops an edge equal to one it found,
  may list an edge twice that it listed once. A larger tolerance given now loosens the points too.
- **`ParallelTo(frame)` and `NotParallelTo(frame)` judge an edge by the angle** (decision 53003). An edge is parallel when
  it lies in a plane, to within the new `planarTolerance` (a distance, `Constants.Tolerance`, 1e-6, by default), whose
  normal is within the angle of the frame's; a straight edge when its direction is within the angle of the plane. Before,
  the angle was ignored for a line or a conic (exact to 1e-7 radians) and its number of degrees read as millimeters of
  pole spread for a spline. Now a line or circle tilted 1° is parallel at 5° and not at 0.5°, and a spline wobbling
  0.3 mm out of the plane isn't parallel at any angle, unless `planarTolerance` takes it in. A spline's distance is its
  poles', which may stand a little further out than the curve. With the defaults, a circle edge tilted by up to 1e-5°
  is now parallel, as its faces always were, and a spline whose poles stand more than 1e-6 mm out of the plane (where
  1e-5 mm passed) isn't.
- **A negative angle** given to `ParallelTo` or `NotParallelTo` (an axis or a frame) throws `ArgumentOutOfRangeException`,
  where it selected nothing.
- **`Selector.Apply` fails, rather than throws,** when a convexity step can't measure a vertex or a lone edge: it threw
  `InvalidOperationException` ("this selection was not taken from a shape"), and now the failure
  `modeling.selector-not-applicable`, as it promises.
- **Saved selectors:** text without `planarTolerance:` reads as before, the default, and its tolerance (written
  `Angle.FromDegrees(…)`, or a bare number of degrees in 0.10's text) is the same angle. Only an edge step's selection can
  change, as above; face steps and `ParallelTo(axis)` are untouched. A step with a planar tolerance that isn't the
  default writes it: `ParallelTo(Frame3D.XY, planarTolerance: 0.001)`. The two plane steps' `Deconstruct` has a third
  out parameter, so `step is Selector.ParallelToPlane(var f, var t)` and `var (f, t) = step` take a third variable.

| Kind | Old | New |
|---|---|---|
| Member | `Kerf.Modeling.PointComparer.Near` | `Rounded` |
| Member | `Kerf.Geometry.Point3D.IsEqual`, `Point2D.IsEqual`, `Direction3D.IsEqual`, `Direction2D.IsEqual` | `IsNear` (parameter `tolerance`) |
| Remove | `Kerf.Geometry.Vector3D.IsEqual`, `Vector2D.IsEqual` | `IsNear(other, tolerance)`, the length of the difference (another test: hand work) |
| Member | `Kerf.Modeling.PlacementComparer.Near` (new in 0.11) | `Rounded` |
| Parameters | `IsNear(other)` on points, vectors, directions, axes, frames and placements | `IsNear(other, tolerance)` / `IsNear(other, linearTolerance, angularTolerance)`, optional |
| Parameter | `ParallelTo(frame, tolerance)`, `NotParallelTo(frame, tolerance)` and the two plane steps | `planarTolerance` added, optional |
| Deconstruct | `Selector.ParallelToPlane`, `NotParallelToPlane` (frame, tolerance) | (frame, tolerance, planarTolerance) |
