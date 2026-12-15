- **Results change: were wrong. `Bounds()` of a part with a trimmed sphere, torus, revolved or lofted face is tight**
  (kernel decision 90651): `new Box(40, 40, 40) & new Sphere(25)` gave ±25 in x and y where the part is ±20, and
  `CheckedBounds` called it known; a sphere with a hole that misses its seam (`new Sphere(25) - Ry(new Cylinder(5, 60))`)
  was ±25 in y where it is ±24.49. Where the tight box can't be proved, `CheckedBounds` says so and `Bounds()` measures it.
- **Results change: were measured. A torus face that wraps round both its periods** (a torus with a hole through its tube) **has a known, tight box** (decision 90651, round 3): it was reported and measured from a mesh, about 140 times slower. A sphere octant's box, whose extremes lie at its corners, is known too.
- **Breaking: `new Torus(r1, r2, minorStartAngle, minorEndAngle)` throws `ArgumentException` unless the minor arc runs
  forward by more than nothing and at most 360°** (kernel decision 90652): `new Torus(20, 5, Angle.FromDegrees(360))`
  made an empty solid, silently. Give 360° to 720° for a whole tube from 360°.
