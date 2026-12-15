- **Results change: were wrong. `Bounds()` of a part with a trimmed sphere, torus, revolved or lofted face is tight**
  (kernel decision 90651): `new Box(40, 40, 40) & new Sphere(25)` gave ±25 in x and y where the part is ±20, and
  `CheckedBounds` called it known. Where the tight box can't be proved, `CheckedBounds` says so and `Bounds()` measures it.
- **Breaking: `new Torus(r1, r2, minorStartAngle, minorEndAngle)` throws `ArgumentException` unless the minor arc runs
  forward by more than nothing and at most 360°** (kernel decision 90652): `new Torus(20, 5, Angle.FromDegrees(360))`
  made an empty solid, silently. Give 360° to 720° for a whole tube from 360°.
