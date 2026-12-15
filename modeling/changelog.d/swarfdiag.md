- **The layers' argument exceptions are Kerf's own, the caller's by `Diagnostic.Whose`** (decision 91052; Swarf's
  requests 70, 80 and 81). Every argument exception Kerf.Modeling and Kerf.Sketching throw is now their own type,
  derived from .NET's `ArgumentException`, `ArgumentOutOfRangeException` or `ArgumentNullException` with the same
  message, parameter name and value, so code catching those still catches it; `Diagnostic.Whose` says `Whose.Caller` of
  it, as of the kernel's (`new Box(-1, 1, 1)`, `new Cylinder(0, 5)`, `new Sphere(-1)`, `new Polyline(onePoint)`). Only a
  test of the exact type (xUnit's `Assert.Throws<ArgumentException>`) sees the change: use `Assert.ThrowsAny`, or test
  `Whose`. KERF0004 now makes a layer source that throws .NET's own an error.
- **Clearer words** for three argument errors: `new Polyline(onePoint)` says "A polyline needs at least two points."
  (was "Polyline requires two or more pts"), `FilletPolyline` "A filleted polyline needs at least two points.", and
  `new Line(points)` of other than two "A line through points needs exactly two, not n."; each names `points`.
- **An info is carried as a warning is, and never thrown** (decision 91055): `boolean.made-again-closed` with `exact` 1
  is now `Severity.Info` on the result, `ModelShape.Warnings` and `WarningHistory`; where nothing carries a diagnostic
  (a measure, a kernel shape asked alone), a warning is still thrown as a failure (decision 3031), an info only traced.
- **A carried warning is the same `Diagnostic` instance on every object that carries it** (decision 91056; request 78),
  so "the same warning" may be told by reference; documented on `WarningHistory.Own` and `ModelShape.Warnings`.
