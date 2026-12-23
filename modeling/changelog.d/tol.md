### New: the tolerance policy

- **`ToleranceRule(FeatureFactor, PartFactor, Floor)` and `ModelingTolerances`** (decisions 97801, 97809): every default
  tolerance is `max(Floor, 50 ε × the largest coordinate, min(PartFactor × part size, FeatureFactor × feature size))`, one
  rule per operation type (`Sewing`, `Fillet`, `Chamfer`, `Sweep`, `Patch`, `Network`, `Curve`, `Offset`, `Loft`, `Query`,
  `ExportDeflection`, `Search`), with no ceiling. `ModelingTolerances.Use(tolerances)` sets them for a block, as
  `Cancellation.Use` (async-local; other callers never see it); a tolerance given to a call wins over the scope, the scope
  over `ModelingTolerances.Default`.
- **`modeling.tolerance-large`** (decision 99101): a default over `WarningThreshold` (1e-3 mm) is warned of where the
  result's measured deviation doesn't show it held closer, or the operation states none; it carries `deviation` where one
  is stated. A tolerance given is never warned of.
- **`AppliedTolerance(Value, ToleranceTerm Term)`** (decision 97803): what a result applied and which term set it
  (`Given`, `Floor`, `NumericFloor`, `Inputs`, `Part`, `Feature`), on the patch, sweep, loft, network and curve reports.
  Operations with no report (fillet, chamfer, offset, hollow, thicken, `Enclose`, `Sew`, `Openings`) state a default in
  the info `modeling.tolerance-applied`; `AppliedTolerance.From(diagnostic)` reads it back.
- **Per-call tolerances** (decisions 97805, 97806, 93203): `ModelFilletOptions` (new, on `Operations.Fillet` and
  `part.Fillet`), `ModelSweepOptions`, `ModelLoftOptions` (its inner fits), `ModelOffsetOptions` (3D offsets and hollows)
  and `ModelThickenOptions` each have a `Tolerance`, honored as given; null for the default. A chamfer's is the kernel's
  `ChamferOptions.Tolerance` (97810). A round between curved faces stops improving near 1e-6 and fails, loudly, when asked
  much tighter.

### Breaking changes: tolerances

- **`PatchReport.AppliedTolerance` is an `AppliedTolerance`**, from a double: read `.Value`.
- **`PatchOptions.Tolerance` is a `double?`, and a tolerance you give is used as given** (decision 92912). It was capped
  at 1e-5 of the loop's size, so `Tolerance = 0.1` on a 10 mm loop applied 1.4e-4 and refused a gap it should have
  closed.
- **Defaults that changed** (decisions 97804 to 97808):
  - patches: `max(1e-6, 1e-5 × size)`, no ceiling, from `min(1e-4, 1e-5 × size)`: loops over 10 mm are held looser (a
    28 mm loop to 2.8e-4), under 0.1 mm to 1e-6 where they asked less;
  - fillets: `max(1e-7, min(1e-7 × part, 1e-5 × radius))`, from 1e-4 (a 10 mm part to 1.7e-6), at more poles;
  - sweeps: `max(1e-6, min(1e-7 × part, 1e-5 × reach))`, from 1e-4 of the sections' reach;
  - 3D offsets and hollows: the offset rule (its feature the thickness), from OCCT's 1e-4; thicken from 1e-5;
  - lofts' inner fits: `max(1e-7, 1e-9 × size)`, from 1e-7: unchanged under 100 mm;
  - queries (`WithValue`/`WithoutValue`, `ParallelTo`'s planar tolerance, the `BoundingBox` predicates, `IsInside`,
    `Touch`, `ConnectEdges`, `Edge`/`Wire.IsGeometricallyEqual`, `Edge.FindIntersections`/`FindIntersectionPoints`,
    `CommonPlane`, `Frame3D.Contains`): `double?`, null for `max(1e-6, 1e-9 × size)`; unchanged under 1 m but
    `ConnectEdges` (was 1e-9) and `WithValue`/`WithoutValue`, whose size is the value compared (areas over 1000 mm²,
    volumes over 1000 mm³ matched within 1e-9 of the value, was 1e-6). `IsNear`, `FacesIntersectedByAxis` and
    `FindIntersectingChildren` keep 1e-5, 1e-4 and 1e-5 mm³ as floors and grow with the size past 10 m, 100 m and
    1e4 mm³; the `Selector` records alike;
  - `ToSplines`: `double?`, null for 1e-5 of the shape's size, at least 1e-6, from 1e-3;
  - mesh exports (STL, glTF, 3MF): `max(0.01 mm, 1e-5 × diagonal)` where no deflection is given;
  - `FindMaximumFilletRadius` and `FindMaximumChamferDistance`: `tolerance` and `maxIterations` are nullable; by default
    the search runs to `max(1e-6, 1e-3 ×` the size found`)` in up to 40 halvings, from 0.1 mm in 10;
  - `shape.Hollow(faces, thickness, tolerance)`: `double?`, null for the rule, from 1e-4.
