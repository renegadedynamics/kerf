# A proved optimal box (unit K-40b)

*1 December 2026. A design note for review before code, on branch `fix/optimal-box-proved` off `integration/offline` at
3893948b3. It closes decisions 12403 and 12406 (`decisions.d/seam-box.md`). No code is written yet. The only probes are
the Python ones in section 4, and they're marked as such.*

**In short.** A face's optimal box becomes the largest of two kinds of thing, each bounded with proof: its **edges**
(curves, bounded by refining Bézier hulls) and its **interior critical points** (where a coordinate stops changing).
Finding the critical points means refining the surface's Bézier patches, best first. A patch piece is thrown away only
when that's proved safe: it lies outside the face, or a coordinate's derivative keeps one sign over it, so the
coordinate's extreme can't be inside it. This is the sound form of what OCCT's `AdjustFaceBox` tries to do. Each side
gets an upper bound and a real face point. Where those two are further apart than ε, the box is still the upper bound,
and a warning says it isn't proved tight. **The box is never short.**

## 1. Root causes, in the code

**12403: the cut (`Bounds.AddCurvedFaceOptimal` → `AdjustFaceBox` → `IsModifySize`, in
`ModelingAlgorithms/BRepBndLib/Bounds.cs`).** A face that isn't a natural restriction starts from its surface's optimal
box over the rectangle of its parameters (`FindExactUVBounds`, then `AddSurface.AddOptimal`). On each side where the
edges' box is smaller, `IsModifySize` runs `ExtSS` (OCCT's `Extrema_GenExtSS`, a grid of samples followed by a Newton
step) between the side's plane and the surface over the rectangle. It cuts the side back to the edges' box in two cases:

- **The search finds no extremum** (`ExtCount == 0`, "extrema point seems to be out of face UV bounds").
- **The nearest extremum classifies outside the face** (`FClass2d`).

Neither case says where the face's own extreme is. A sampled search that finds nothing proves nothing, and that's 98
of K-40's 100 cuts. The nearest extremum being outside the face doesn't stop another one from being inside it. Even
the sweep's "inside" faces are cut: they're plain parameter rectangles, which `FindExactUVBounds` doesn't recognise as
natural restrictions because they're smaller than the surface's bounds. So the gap isn't about trims at all. The
theorem behind `AdjustFaceBox` is sound: over the face, a coordinate's extreme is either at an interior critical point
or on the boundary. What's wrong is that the critical points are only searched for, never proved absent. There are
two lesser causes in the same path:

- `FindExactUVBounds` takes the rectangle from `Add2dCurve.AddOptimal`, the same kind of sampled search as 12406. So
  the rectangle itself can fall short of the pcurves.
- `CanUseEdges` faces (planes, cylinders, cones, extrusions, revolved lines) are bounded by their edges' optimal
  boxes, which are searched for (`SplineHelpers.CurveBoxOptimal`). That's 12406's mistake again, on edges.

**12406: the search (`BezierSurfaceBounds.SurfaceBoxOptimal`, shared by `BSplineSurfaceBounds.BoxOptimal`;
`SplineHelpers.CurveBoxOptimal` for curves).**

1. It samples a uniform grid sized from the knot count (`SamplingHelpers.ComputeNbUSamples`). The grid doesn't follow
   the knots, so a short span can get no sample at all.
2. It estimates the gap between samples by the largest midpoint deviation (`deflMax`).
3. It runs PSO and Powell (`OptimizationHelpers.AdjustExtrSurf`) only in cells whose samples come within that estimate
   of the best so far.
4. It grows the box by `eps` (Confusion).

`deflMax` is an estimate, not a bound. With weights from 0.01 to 100, a bulge narrower than one cell barely moves the
midpoints, so its cell is never searched. And PSO stops at local optima. Nothing in the method bounds what lies
between samples.

## 2. The design

**Where it plugs in.** There are three layers, all of them internal:

- **A shared core.** It goes in ModelingData's `Geometry.Bounds`, next to `PoleWindow`. It holds weighted Bézier
  pieces (patches and segments, 2D and 3D), halved by de Casteljau's construction on the weighted poles. ProvedBoxes
  already does this exactly. Each piece has:
  - a hull box;
  - a derivative-sign test (below);
  - for offsets, a normal cone.

  The core runs a best-first search for each of the six sides. It takes a region oracle (in, out or undecided for a
  rectangle of parameters) and a budget. It returns `Outer` and `Inner` boxes, plus a flag saying whether every side
  is within ε.
- **The geometry's own optimal boxes call the core over a whole rectangle.** These are `BSplineSurfaceBounds`,
  `BezierSurfaceBounds`, the B-spline and Bézier curve bounds (3D and 2D), and offset surfaces and curves with a
  B-spline or Bézier basis. This closes 12406 for surfaces, curves and edges.
- **`AddCurvedFaceOptimal` calls a new `FaceBounds.Proved(face)`.** It handles the trim, so `AdjustFaceBox`,
  `IsModifySize` and their `ExtSS` go. `ProvedBoxes`, the offset size check from decision 12101, is rebuilt on the
  same core. That removes its private copy of the patch code. It also lets it refuse on `Inner` (real points) and
  pass on `Outer`, where today it reads the sampled optimal box as if it were real points.

**The search for a free-form face.**

1. The surface becomes Bézier patches over the face's parameters, as ProvedBoxes does it:
   - non-periodic first;
   - a range across the seam split in two (`Ranges`);
   - GeomConvert's split;
   - each patch's corners checked against the surface.

   A patch that fails the check falls back to the loose `PoleWindow` box. That box is enclosing, and the face is
   flagged as unproved.
2. For side *d*, take the piece with the highest hull value. Stop when that value is no more than ε above the best real
   point. Otherwise test the piece:
   - **Out:** proved outside the face. Drop it.
   - **No critical point:** f = d·S has a partial derivative of one sign all over the piece. Drop it.
   - **Otherwise:** if the piece is wholly in, its four corner poles (real surface points) raise the lower bound. Halve
     it across its longer direction.

   For a rational patch the derivative's numerator, X_u·W − X·W_u, is a polynomial. Its Bernstein coefficients come
   from the product formula, and the sign test reads them. So with weights from 0.01 to 100 the test is exact up to
   rounding: there's no sampling anywhere.
3. The lower bound also takes points of the edges, which the edges' own 1D search finds (the same core, on segments).
   The 1D drop rule is simpler: a segment whose derivative keeps one sign has its extreme at an end, which is a real
   point, so the segment closes at once.

**Why dropping is sound.** f is continuous on the closed region F of parameters, so it reaches its maximum at some
point x\*:

- If x\* is inside F and f is C¹ there, then ∇f(x\*) = 0, so no dropped piece contains x\*.
- Otherwise x\* is on the boundary, which the edges bound.

Two kinds of line break "C¹ there", and both are treated as boundary:

- **Knot lines of continuity below C¹** (multiplicity at least the degree), inside the face.
- **The seam split**, where the surface is less than C¹ across it.

Along such a line, the side of the patch is bounded as a curve (its row of poles), clipped by the same oracle. A seam
where the periodic surface is C¹ needs none of this, because ∇f is continuous across it.

**Handling the trim without bounding the untrimmed surface.** Each pcurve becomes 2D Bézier segments:

- B-spline and Bézier pcurves are split.
- Lines are trivial.
- Conics are converted exactly to rational form.

The oracle answers **out** or **in** for a rectangle only when two things hold. First, no segment's hull box meets the
rectangle, with the segments refined lazily until they're smaller than the rectangle. Second, a ray from its centre
crosses the segments an odd or even number of times, counted with the same hulls (a crossing is decided only once a
piece is monotone in v across the ray and clearly to one side). Anything else is **undecided**, and an undecided piece
is kept.

The rule is that **every drop is proved and every keep is safe**. A small trim on a big surface costs little:

- Pieces outside the trim are dropped as soon as they clear the pcurves' hulls.
- Pieces inside it that have no critical point are dropped whatever the trim.
- Pieces that straddle the trim are dropped by the derivative test where the extreme runs along an edge, and the edges
  carry it.

Refinement goes deep only near a genuine critical point. There f is flat, so the hull converges quadratically. The
untrimmed surface's extreme, outside the face, drops out at the first level that separates it from the pcurves.

**Rational weights** are handled exactly in the homogeneous poles, which ProvedBoxes already does. A weight that isn't
positive means the hull proves nothing, so the face falls back and is flagged.

**Poles of the parametrisation** (degenerate edges, a cone's apex) are lines of the UV boundary that map to a vertex.
The vertex counts as an edge point, and the theorem holds in (u, v) whatever the geometry does.

**Spheres and tori keep their closed forms.** The theorem picks out the candidates:

- A sphere's critical points are C ± R·d.
- A torus has the closed-form points where the normal is ±d, which decision 1671 already works out. When d lies along
  the axis, these are whole circles (iso-lines in v).

A point counts if the proved oracle says its (u, v) is in F, or can't decide. Counting an undecided point overshoots by
at most ½·κ·δ², because f is stationary there (δ is the oracle's resolution, κ the curvature). That's well under ε. A
critical circle v = v\* counts if v\* lies in the face's v-range, taken from the pcurves' proved bounds (a connected
face's projection is an interval). The side is the larger of the edges' value and the candidates that count. The
values are exact and there's no refinement at all. This keeps `box_and_sphere` at −2 (not −2.5) and the angle bracket at −19 (not −23)
right without `AdjustFaceBox`.

**Planes, cylinders, cones, extrusions and revolved lines** keep `CanUseEdges`, which is sound: f is linear along a
ruling, so its extreme is at the ends of the ruling, on the boundary. Their edges move to proved curve bounds. Lines,
circles and ellipses keep their closed forms.

**Offsets.** An offset whose `Surface()` is analytic is bounded as that kind of surface. Any other offset of a
B-spline or Bézier surface is refined on its basis's patches:

- **Upper bound per piece:** max d·S + r·max d·N. The bound on d·N comes from a cone round the coefficients of the
  normal's numerator, S_u × S_v, which is polynomial for a rational patch too. The cone narrows as the pieces shrink,
  so the bound converges.
- **The drop rule carries over:** where the offset is regular, its critical points are those of its basis (both are
  where N = ±d).
- **Lower bound:** real offset points, evaluated.

**Other derived surfaces.** Surfaces of revolution of B-spline, Bézier and conic meridians are converted exactly to
rational B-spline (checked at corners) and take the free-form path. A trimmed surface is its basis over its range. A
surface with no exact form keeps today's search for its value, and is always flagged unproved. That covers
`OtherSurface`, offsets of offsets, and revolutions or extrusions of offset curves.

## 3. What is proved, and the tolerance

For each face with `useShapeTolerance = false` (modelling's `Bounds()` case), two things are proved.

**Enclosing.** Every point of every edge's 3D curve lies in the box. So does every point S(u, v) of the region the
pcurves bound, except that next to an edge, where a piece was dropped because the edge carries the extreme, the claim
is "within that edge's tolerance". That's what BRep means by the boundary: S∘pcurve lies within the edge's tolerance of
its curve. With `useShapeTolerance` the box grows by those tolerances, as today, and then holds S(F) whole. Rounding is
covered by growing each side by δ = 64·u·M·ρ:

- u is the unit roundoff, 2⁻⁵³;
- M is the largest pole coordinate;
- ρ is the patch's ratio of largest to smallest weight.

That's about 1e-12 on millimetre parts, and the only rounding claim.

**Tight.** Each side's `Outer` − `Inner` ≤ ε, with ε = `Precision::Confusion()` = 1e-7 model units, and `Inner` is
reached by an evaluated point of the face (an edge point or a corner inside the face).

Then, as OCCT does today for searched surfaces, the box is grown by Confusion (open question 1). That keeps
build123d's 1e-7 figures and the mesh's tolerance where they are. A side that isn't closed to ε within the budget still
returns `Outer`, which is never short, and it's flagged.

## 4. Cost

**A probe** (Python, `scratchpad/probe*.py`, not in the branch). It ran a best-first search with the out and
derivative drops on random rational Bézier patches:

- degrees 2, 3 and 5;
- weights 1, 0.3 to 4, and 0.01 to 100 (log-uniform);
- trimmed by a disc in UV;
- domes whose top lies inside, on and outside the trim;
- to a gap of 1e-7 of the part's size.

The results, in pieces per side:

| Cases | Median | Largest |
|---|---|---|
| All, untrimmed | 1 to 7 | 64 |
| All, trimmed | 9 to 42 | 89 (degree 3, weights 0.01 to 100, top inside) |
| Top on the trim (the worst case for the oracle) | 11 to 15 | 36 |

No case failed. Going from a gap of 1e-4 to 1e-7 roughly doubles the count, which is the quadratic convergence. An
exact ruled ridge took 4 pieces.

**Per face.** Each piece is one halving and one sign test. For a bicubic that's a few hundred multiplications, about a
microsecond in C#. Six sides, ~50 pieces each, and one hull per initial patch comes to **about 0.1 to 1 ms for a
trimmed free-form face**, plus the oracle's pcurve splitting.

**Today's cost, for comparison.** `SurfaceBoxOptimal` alone evaluates (2n − 1)² grid points, with n ≈ 2·(degree + 1)
per span (16,000 for 8 cubic spans), then runs PSO. `IsModifySize`'s GenExtSS reads 160,000 sample pairs per cut side
(performance.md, unit 11E). Spheres and tori lose their GenExtSS entirely.

**Expected.**

- **The gallery and the build123d checks:** the box takes no longer, and probably less time on curved trimmed faces.
  The bottle's optimal box is 13.5 ms warm today, and its tori and spheres move to closed forms.
- **A large STEP:** each face is capped by its budget. Mostly planes and cylinders cost the same as today.

**The cap.** A face gets 4,096 pieces (ProvedBoxes' figure) and 48 halvings of any one piece. A face that runs out:

- keeps its `Outer`, which is enclosing;
- is counted;
- raises the warning in section 5.

A face whose patches or pcurves can't be read (failed corner check, weight not positive, no pcurve) falls back to its
loose box. That box is enclosing for every B-spline, Bézier and analytic kind (K-40). The face is flagged too.
**Nothing falls back to a short box.** The one exception is the unprovable kinds at the end of section 2, which keep
today's figure, and are always flagged.

**Gates before merge.** Timings against 3893948b3 for:

- the gallery;
- the build123d and Too Tall Toby suites;
- the 1,499-file BRep check from unit 11E;
- a large STEP of the owner's choice. None in the repository is over 1 MB.

Report any slowdown over 20% on any of them.

## 5. What changes for callers

**Public API.** `Bounds()` and `BoundingBox(optimal: true)` keep their signatures. One thing is added, following
decision 10602's `measurement.distance-unproven`: a warning `measurement.box-unproven` (values `gap`, `faces`), raised
by `Bounds()` when a face or edge isn't proved within ε. The kernel's form is open question 2. The public-API record
changes only by that.

**Results that move now.** This should land before 1.0, as one change, with every moved figure listed.

| Where | How |
|---|---|
| Trimmed faces (B-spline, Bézier, offset, revolution) where the cut or the search was short | The optimal box grows to hold them. That's the 118 + 7 known-gap cases, and real STEP imports and Boolean results with trimmed free-form faces |
| Where the cut wasn't made but the box was the rectangle's | The optimal box can shrink, towards the face |
| Every free-form face's and B-spline edge's side | The last digits move, by at most ~1e-7: a proved value in place of PSO's |
| Planes, cylinders and cones with line, circle or ellipse edges; untrimmed spheres and tori; natural restrictions of analytic surfaces | Expected to stay bit for bit. The check says how many do |

What follows downstream:

- **The mesh's tolerance** (`MeshTolerances.For`, 0.1% of the optimal diagonal) is sensitive to 3e-10. So triangle
  counts, display meshes, and STL and 3MF exports move for any model whose diagonal moves at all (open question 3).
- **`Align`** places parts and text by `Bounds()`.
- **Selectors and sorting by `Center()`.**
- **Swarf's Print face** (lowest point) and its assistant.
- **The offset checks** (`OffsetLimits`' fast path and `OffsetVolumes`' `tightIn`), so an offset refused or allowed can
  change. These are all improvements in correctness, but saved models' figures do move. So does `AddOBB(optimal)`'s
  first box.

## 6. Test plan

- **The known gaps become must-pass cases.** Every case in `SeamBoxKnownGaps.AdjustFaceBoxCuts` (118) and
  `OptimalSearches` (7) must hold the face's 121 × 121 points, and the curve's 4,001. Both dictionaries and the
  `cuts` overload of `AddOptimal` are then deleted. `SeamBoxTests` keeps one rule: no box of any kind short by more
  than δ + 1e-10 relative.
- **Tightness.** Every optimal box is within ε + Confusion of the densest sample, or else carries the flag. The test
  counts the flags, pinned at zero for the sweep.
- **The variant sweep**, extending K-40's:
  - periodic in U, V, both, or neither;
  - plain and rational, with weights 1, 0.3 to 4, and 0.01 to 100;
  - degrees 1, 2, 3, 5 and 7, every multiplicity from 1 to the degree (C0 lines inside the face);
  - even and uneven knots;
  - inside the period, across the seam, the whole period, a period from another start.

  New trims on each: a disc, a ring with a hole, a thin sliver along an iso-line, a sliver across a diagonal, and
  tiny trims of 1e-3 and 1e-6 of the surface, placed where the untrimmed extreme is outside, inside and exactly on the
  trim. On top of that come offsets of each (positive and negative, ruled and not), trimmed surfaces, revolutions of
  B-spline meridians, and faces with a degenerate edge (a pole).
- **Analytic cases.**
  - Trimmed spheres and tori with the critical point inside, outside and on the trim, against exact values.
  - `box_and_sphere`, the angle bracket and `MakeSurface` with a hole, at build123d's figures.
  - Planes and cylinders bit for bit.
- **Adversarial.**
  - A face whose `AdjustFaceBox` search finds nothing although its extreme is inside: the 0.0174 case.
  - The review's seed-5 surface: 1.78 short, now enclosing and tight.
  - A non-positive weight, a failed corner check, a budget forced to 8 pieces. Each must be flagged and enclosing.
- **ProvedBoxes.** Its tests pass on the new core, and the tea cup's shell still passes.
- **Regression.** The reference suites, the Oracle's BndLib tests (where Kerf now differs from native, as correct over
  OCCT, each documented), the 1,499-file check with every difference listed, and the gallery's mesh counts, re-baselined.

## 7. Risks and open questions for the reviewer

1. **Grow by Confusion?** Recommended: yes, as OCCT does. Without it boxes are 1e-7 truer, but every build123d figure
   and most mesh deflections of free-form models move.
2. **The kernel's form of the flag.** Options are a `Result<BoundingBox>`-returning `TightBoundingBox()` beside
   `BoundingBox(optimal)`, or a `BoxResult { Outer, Inner, Proved }`. Recommended: the first, with `BoundingBox(optimal:
   true)` returning `Outer` silently for the mesher and other internal callers.
3. **Mesh churn.** The mesh tolerance reads 0.1% of the diagonal to full precision, so any box change moves meshes. One
   option is to round that tolerance to 3 significant figures, which is a redesign of `MeshTolerances.For`, not of the
   box. Is that wanted, in this change or as its own?
4. **Enclosure near edges is to the edge's tolerance**, not exact for S∘pcurve, when a straddling piece is dropped
   because the edge carries the extreme. Bounding S∘pcurve exactly needs composition (degree p·n + q·n), or refining
   straddling pieces to ε/|∇f|, which can cost 10⁴ pieces along an extreme edge. STEP imports have edge tolerances of
   1e-3 or more. Is the tolerance claim acceptable, or should `Bounds()` grow by edge tolerances near such edges?
5. **The offset drop rule assumes the offset is regular** (|r| below the radius of curvature over the piece). Kerf's
   offset construction refuses self-intersecting offsets elsewhere, but here an irregular offset face would need a
   curvature bound per piece, or no drops (correct, but loose and flagged). Recommended: no drops on offset pieces whose
   normal cone is wider than 90°, plus a test with an irregular offset.
6. **The ray-crossing oracle at vertices and tangencies.** Choose another ray, or leave the piece undecided (kept). Is
   connectedness of a face's UV region safe to rely on for critical circles, given faces across the seam?
7. **Budget numbers** (4,096 pieces, 48 halvings) come from the probe and ProvedBoxes, not from the C# yet. The first
   code step is the core plus a timing probe on the gallery, reported before the face layer is built.
