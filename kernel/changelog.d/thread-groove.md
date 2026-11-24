- **A point near a B-spline or Bézier face is classified on its side: the solid classifier can no longer miss where its
  line crosses such a face** (decision 9501; Swarf's request 43; the owner's "wrong must be loud"). The classifier reads
  the nearest crossing of a line from the point with the solid's faces, and found a free-form face's crossings from a
  polyhedron of it; a line grazing a thin face (a thread's flank, at 5°) passed between its facets, the crossing was
  missed, and the point was put on the wrong side. Each B-spline or Bézier face's crossings nearer than the one that
  decided, or along the whole line where none was found, are now proved from the surface's poles (Bézier patches halved
  until each is clear of the line or shown to cross it once, then Newton's method), with every rounding guard absolute,
  so the proof holds as well far from the origin as near it. **Behaviour changes, each a wrong answer that is now
  right:** on a plate tapped M5 (faces ruled between helices, as Swarf cuts a thread), `ClassifyPoint` of a point 0.01
  into the groove was IN and is OUT, and one exactly on a flank was OUT and is ON; `Common` of the plate and a bolt
  through it with a 0.1 gap failed ("The common's result is wrong: it's empty, but the point … and others are inside
  both inputs") and now succeeds, empty, and `Cut` likewise. **Cost,** measured: nothing on solids of planes and
  quadrics; on B-spline solids up to 27% more bytes per point classified (a helical thread of 174 faces), and up to 46%
  more time on a loaded machine; the Booleans of a tapped plate and its bolt within 6%, or, where they were refused,
  +38% bytes for the right result. Faces of other free-form kinds (offset, extrusion, revolution) are classified as
  before.
- **Breaking: `ClassifyPoint` and `Classify` can return `Containment.Unknown`** (decision 9502). Where every line the
  classifier tries touches a B-spline or Bézier face too closely to prove where it crosses (tangent to it, or lying in
  it), or proving it takes more than 200,000 patches for the point, they say so, where before they gave an answer that
  might be wrong; a point outside a solid's box is still `Out`. No test Kerf runs reaches it but by a test switch.
  **What a caller does:** treat `Unknown` as undecided, never as `Out`: classify another point that serves, or fail.
  Code that tests `state == Containment.In` alone reads `Unknown` as "not inside", which may be wrong.
- **Breaking: operations that classify points fail with the new `measurement.classification-unknown` where a point can't
  be decided, and `IsOnFace` throws** (decision 9502). No caller inside the kernel reads an undecided point as outside.
  Booleans and their checks, distances, offsets, thickening and shelling, fillets, chamfers, features and healing fail
  with the code, naming the point, after trying another point where they can (a face's state from another of its points;
  the Boolean check's points a hair beside). `IsOnFace` throws an `ArithmeticException` whose `Diagnostic.FromException`
  is the code, as an unconfirmed measure's does. `Validate` never throws for it: a point the solid check can't decide (a
  point of one shell against another) is a `ShapeProblem` with the code and the point, and the shape isn't valid, as the
  check can't vouch for it. A Boolean that fails so names its inputs that aren't valid, with the first of their
  problems, after the error. **A change Kerf's tests show:** `Cut` of a 20 mm box over-filleted at 11 (its broken faces
  reach some 1e20 out, made with `CheckResult = false`) by a cylinder failed with `result.invalid`, carrying the invalid
  result, and with `CheckResult = false` succeeded with it; it now fails with `measurement.classification-unknown`
  either way, as the builder must classify a point about 1e20 out, which no line can place near the box to better than
  about 1e4, and names the box as invalid. **What a caller does:** nothing, unless it relies on an operation never
  failing for this reason: such a failure means the result couldn't be shown right. New public API:
  `MeasureOperations.ClassificationUnknown`.
