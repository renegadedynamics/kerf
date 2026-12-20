### New: the tolerance policy (lane TOL)

- **`ToleranceRule(FeatureFactor, PartFactor, Floor)` and `ModelingTolerances`** (decisions 97801, 97809): every default
  tolerance is `max(Floor, 50 ε × the largest coordinate, min(PartFactor × part size, FeatureFactor × feature size))`, one
  rule per operation type (`Sewing`, `Fillet`, `Chamfer`, `Sweep`, `Patch`, `Network`, `Curve`, `Offset`, `Loft`, `Query`,
  `ExportDeflection`, `Search`), with no ceiling: a default over `WarningThreshold` (1e-3 mm) is applied with the warning
  `modeling.tolerance-large`. `ModelingTolerances.Use(tolerances)` sets them for a block, as `Cancellation.Use` (async-local;
  other callers never see it); a tolerance given to a call wins over the scope, the scope over `ModelingTolerances.Default`.
- **`AppliedTolerance(Value, ToleranceTerm Term)`** (decision 97803): what a result applied and which term set it
  (`Given`, `Floor`, `NumericFloor`, `Inputs`, `Part`, `Feature`). Operations with no report (fillet, offset, hollow,
  thicken, `Enclose`, `Sew`, `Openings`) state a default in the info `modeling.tolerance-applied`;
  `AppliedTolerance.From(diagnostic)` reads it back.
- **Per-call tolerances** (decisions 97805, 97806): `ModelLoftOptions.Tolerance` (the loft's inner fits),
  `ModelOffsetOptions.Tolerance` (3D offsets and hollows), `ModelThickenOptions.Tolerance`.
- **`ModelingTolerances.Chamfer`** (decision 97810): the guide a chamfer is built again along is kept to 1e-9 of the
  edges' size (floor 1e-7, as before under 100 mm); set per call with the kernel's `ChamferOptions.Tolerance`. Chamfers
  state it in the info `modeling.tolerance-applied`. The tube a hundred and a thousand times the size now builds right.
- **`SweepReport.AppliedTolerance`, `LoftReport.AppliedTolerance`.**
- **`modeling.curve-tolerance-unmet`** (decision 97804): a section of two faces asked tighter than it reaches, but within the
  default, is given as close as it reaches, with this warning, where it was refused.

### Changed (breaking)

- **`PatchReport`, `NetworkSurfaceReport`, `ProjectionReport`, `SectionCurveReport`: `AppliedTolerance` is an
  `AppliedTolerance`**, from a double: read `.Value`. `PatchOptions.DefaultTolerance`, `NetworkSurfaceOptions.DefaultTolerance`
  and `ProjectionOptions.DefaultTolerance` are removed (they were the 1e-4 ceiling).
- **Defaults that changed** (decisions 97804 to 97808):
  - patch, network, projected and section curves: `max(1e-6, 1e-5 × size)`, no ceiling, from `min(1e-4, 1e-5 × size)`;
    loops over 10 mm are held looser (a 28 mm curve to 2.8e-4), under 0.1 mm to 1e-6 where they asked less, and the ×1e3
    network and plate build (with `modeling.tolerance-large`) where every tolerance was refused;
  - fillet: `max(1e-7, min(1e-7 × part, 1e-5 × radius))` from 1e-5: parts under 100 mm are fitted more closely
    (a 10 mm part to 1.7e-6), at more poles;
  - sweep: `max(1e-6, min(1e-7 × part, 1e-5 × reach))` from `clamp(1e-5 × reach, 1e-6, 1e-5)`;
  - 3D offset and hollow: the offset rule (feature the thickness) from OCCT's 1e-4; thicken from 1e-5;
  - loft inner fits: `max(1e-7, 1e-9 × size)` from 1e-7: unchanged under 100 mm;
  - queries (`WithValue`/`WithoutValue`, `ParallelTo`'s planar tolerance, the `BoundingBox` predicates, `IsInside`,
    `Touch`, `ConnectEdges`, `Edge`/`Wire.IsGeometricallyEqual`, `Edge.FindIntersections`/`FindIntersectionPoints`,
    `CommonPlane`, `Frame3D.Contains`): `double?`, null for `max(1e-6, 1e-9 × size)`; unchanged under 1 m but `ConnectEdges`
    (was 1e-9) and `WithValue`/`WithoutValue`, whose size is the value compared (areas over 1000 mm², volumes over
    1000 mm³ matched within 1e-9 of the value, was 1e-6); `IsNear` (points, vectors, axes, frames, placements; its
    `linearTolerance` now `double?`), `FacesIntersectedByAxis` and `FindIntersectingChildren` keep 1e-5, 1e-4 and 1e-5 mm³
    as floors and grow with the size past 10 m, 100 m and 1e4 mm³; the `Selector` records alike;
  - `ToSplines`: `tolerance` is `double?`, null for the curve rule (1e-5 of the shape's size, at least 1e-6), from 1e-3;
  - mesh exports (STL, glTF, 3MF): `max(0.01 mm, 1e-5 × diagonal)` where no deflection is given;
  - `FindMaximumFilletRadius` / `FindMaximumChamferDistance`: `tolerance` and `maxIterations` are nullable; by default the
    search runs to `max(1e-6, 1e-3 ×` the size found`)` in up to 40 halvings, from 0.1 mm in 10;
  - `Shape.Hollow(faces, thickness, tolerance)`: `tolerance` is `double?`, null for the rule, from 1e-4.

### Known regression

- **A sweep the tighter default refuses falsely** (the review of TOL, F4): the square 0.2 offset 0.6 from the closed loop
  spline (SweepWireTests) built at the old default (4.636855) and is now refused `construction.sweep-folds` at the
  rule's default, as it is at 5e-6 and 1.5e-6 given; it builds at 1e-5, 7e-6, 3e-6 and below. The kernel's crossing check
  (decision 3386) names a crossing near one stretch of the path only. Until its fix (backlog), give
  `ModelSweepOptions.Tolerance` (1e-5 builds it).

