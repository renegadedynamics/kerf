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
- **An info is carried as a warning is, and never thrown** (decisions 91055 and 91057): `boolean.made-again-closed` with
  `exact` 1, or with every gap left within tolerance (`gaps-left-within-tolerance` equal to `gaps-left`, as the leaning
  bowl's Boolean of Swarf's request 75), is now `Severity.Info` on the result, `ModelShape.Warnings` and `WarningHistory`; where nothing carries a diagnostic
  (a measure, a kernel shape asked alone), a warning is still thrown as a failure (decision 3031), an info only traced.
- **A carried warning is the same `Diagnostic` instance on every object that carries it** (decision 91056; request 78),
  so "the same warning" may be told by reference; documented on `WarningHistory.Own` and `ModelShape.Warnings`.
- **A result operation gives what the geometry decides as a failed result, not an exception** (decision 91061): from
  `Operations.BoundingBox` a shape with no extent along an axis or an empty box is `modeling.construction-failed`, and
  unbounded geometry `modeling.box-not-finite`; `Operations.Extrude` of a face that isn't planar, with no direction,
  `modeling.not-planar`; `Operations.Fillet` of a sketch or curve whose wire isn't planar, `modeling.not-planar`.
- **A default `CurveExtent` is refused as the caller's** (decision 91061): `Edge.TrimToOther`, `PolarLine` and the
  arcs with a limit (`CenterArc`, `EllipticalCenterArc`, `ParabolicCenterArc`, `HyperbolicCenterArc`,
  `TangentRadiusArc`) checked it late (a `NullReferenceException`, or a failure of the build); now an
  `ArgumentException`, `Whose.Caller`, from each constructor and its `Make` alike.
- **A curve of loose edges can be filleted and chamfered**: `Operations.Fillet`/`Chamfer` of a `Curve` and
  `Curve.Fillet2D` on a curve whose edges aren't in a wire threw .NET's `ArgumentOutOfRangeException` (out of a result
  operation); the edges are now joined end to end into wires and edited as those.
- **Clearer words** for two more argument errors: the chamfer's reference edge that doesn't meet a corner chamfered
  ("reference edge not in edges"), and `ConstrainedLines` of two points ("Internal error - 1st tangency can't be an Axis
  | point", now the caller's, documented on the constructor).

### Breaking changes (catch behavior)

These threw an `ArgumentException` and now throw a `ModelingException` (an `InvalidOperationException`, `Whose.Refusal`)
or return a failed result, so a `catch (ArgumentException)` round them no longer catches them (decision 91061):
- `Operations.BoundingBox`, `Operations.Extrude` (a face that isn't planar, no direction) and `Operations.Fillet` (a
  sketch's or curve's wire that isn't planar): a failed result now, where the exception escaped the result before.
- `Curve.Fillet2D` and `Sketch.Fillet2D` of a wire that isn't planar: a `ModelingException`, `modeling.not-planar`,
  `Whose.Refusal`.
- Constructors that build through the layer's own step threw a `ModelingException` (`modeling.construction-failed`)
  for these already; only the code is new where one is reached.

The open-wire and unsewable-faces checks changed too, but internally: no public member's exception changes
(`Shape3D.DraftPrism` and `Face.Make` check closure first, and adding sheets rethrows its own `ArgumentException`).
