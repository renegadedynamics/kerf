# A proved optimal box (unit K-40b), rev 2

*Rev 2, 1 December 2026. Revised after the design review ("build after these changes to the design"). Rev 1 was
1e9207d94. Branch `fix/optimal-box-proved`, off `integration/offline` at 3893948b3. It closes decisions 12403 and 12406
(`decisions.d/seam-box.md`). No code yet. The probes are throwaway Python, not in the branch.*

**In short.** A face's optimal box becomes the largest of two things, each bounded with proof:

- its **edges**, which are curves, bounded by refining Bézier hulls;
- its **interior critical points**, the points where a coordinate stops changing.

The critical points are found by refining the surface's Bézier patches, best first. A piece is dropped only when that's
proved safe: either it lies outside the trim, or a coordinate's derivative keeps one sign over it with a rounding margin.

This is the sound form of what OCCT's `AdjustFaceBox` tries to do. Each side gets an upper bound (`Outer`) and a real
face point (`Inner`). Where those are more than ε apart, the box is still the upper bound, and a warning says so. The box
is never short. The exceptions are stated in the contract in section 3.

## 1. Root causes, in the code

**12403: the cut.** `Bounds.AddCurvedFaceOptimal` calls `AdjustFaceBox`, which calls `IsModifySize`
(`ModelingAlgorithms/BRepBndLib/Bounds.cs`).

A face that isn't a natural restriction starts from its surface's optimal box over its parameter rectangle. That
rectangle comes from `FindExactUVBounds`, the box from `AddSurface.AddOptimal`. On each side where the edges' box is
smaller, `IsModifySize` runs `ExtSS` between the side's plane and the surface. `ExtSS` is OCCT's `Extrema_GenExtSS`: a
grid of samples, then Newton.

It cuts the side back to the edges' box in three cases:

- The search finds no extremum (`ExtCount == 0`). That's 98 of K-40's 100 cuts.
- The nearest extremum classifies **out**.
- The nearest extremum classifies **on**. The test is `st != In`, so a boundary point cuts too.

None of these cases says where the face's own extreme lies. A sampled search that finds nothing proves nothing. An
extremum nearest the plane that lies outside the face doesn't rule out another one inside it.

Even the sweep's plain "inside" rectangles get cut. `FindExactUVBounds` doesn't recognise a sub-rectangle as a natural
restriction.

The theorem behind the cut is sound: an extreme is either at an interior critical point or on the boundary. The fault is
that critical points are searched for, and never proved absent.

There are two lesser causes on the same path:

- `FindExactUVBounds` takes the rectangle from `Add2dCurve.AddOptimal`, which is sampled. So the rectangle can fall short
  of the pcurves.
- `CanUseEdges` faces take their edges' searched boxes. These are planes, cylinders, cones, extrusions, revolved lines,
  and ruled B-splines and Béziers.

**12406: the search.** The code is `BezierSurfaceBounds.SurfaceBoxOptimal`, shared by `BSplineSurfaceBounds.BoxOptimal`.
Curves use `SplineHelpers.CurveBoxOptimal`. The search does four things:

1. It samples a uniform grid sized from the knot count (`SamplingHelpers.ComputeNbUSamples`). The grid isn't aligned to
   the knots, so a short span can get no sample.
2. It estimates the gap between samples by the largest midpoint deviation, `deflMax`.
3. It runs PSO and Powell (`OptimizationHelpers.AdjustExtrSurf`) only in cells within that estimate of the best value.
   - It skips the search altogether where `deflMax ≤ eps`.
   - Its `if … else if` refines only the minimum in a cell that's near both extremes.
4. It grows the box by Confusion.

`deflMax` is an estimate, not a bound. With weights from 0.01 to 100, a bulge narrower than a cell barely moves the
midpoints. PSO also stops at local optima.

## 2. The design

**Where it plugs in.** There are three layers, all internal.

**The core**, in ModelingData's `Geometry.Bounds`, beside `PoleWindow`:

- It works on weighted Bézier pieces: 2D and 3D, curves and patches. They're halved by de Casteljau on the homogeneous
  poles, as ProvedBoxes does.
- Each piece carries:
  - its hull box;
  - the Bernstein coefficients of the derivative numerators of x, y and z (see "The sign test");
  - for offsets, the bounds that offset pieces need.
- It runs a best-first search for each of the six sides, against a region oracle and a budget.
- It returns `Outer`, `Inner`, and a flag for each side.

**The geometry's own optimal boxes** call the core over a whole rectangle. These are the B-spline and Bézier surface and
curve bounds (3D and 2D), and offsets of those. This layer closes 12406.

**`AddCurvedFaceOptimal`** calls a new `FaceBounds.Proved(face)`. `AdjustFaceBox`, `IsModifySize` and their `ExtSS` go.
ProvedBoxes, the offset size check of decision 12101, is rebuilt on the same core:

- It refuses on `Inner`, which is made of real points, and passes on `Outer`.
- Today it reads a sampled optimal box as if it were real points.

**Enclosing data only.** Every input that a drop or a skip relies on must be an enclosure:

- The patch range comes from the oracle's proved pcurve hulls, not from `FindExactUVBounds`.
- The cheap per-side skip in `AddCurvedFaceOptimal` (Bounds.cs:416–425) stays for cost, but it reads the B-spline pole
  hull over that proved range. That hull is enclosing.
- The 3D B-spline curve's loose box (`BSplineCurveBounds.Box`) is sampled, not proved. So no fallback relies on it. A
  curve's fallback is the pole hull of its Bézier segments (ProvedBoxes' `Segments`). A surface's fallback is the
  `PoleWindow` hull.

**The search for a free-form face.**

1. Split the surface into Bézier patches:
   - It's made non-periodic.
   - GeomConvert splits it.
   - Each patch's corners are checked against the surface.
   - The patches are laid over the **lifted UV range of the pcurves** (see "Periods").

   A patch that fails its corner check falls back to the pole hull, and the face is flagged.
2. For side *d*, take the piece with the highest hull value. Stop when it is within ε of the best real point. Otherwise:
   - **Out** (proved by the oracle): drop it.
   - **No critical point** (proved by the sign test): drop it.
   - **Otherwise:** if the piece is proved **in**, its corner poles raise the lower bound, because they're real surface
     points. Then halve it across its longer direction.
3. The lower bound also takes edge points. Each edge's 1D search finds them on the same core. In 1D, a segment whose
   derivative keeps one sign has its extreme at an end, which is a real point, so the segment closes at once.

**Why dropping is sound.** f = d·S is continuous on the closed parameter region F, so it reaches its maximum at some
x\*:

- If x\* is interior and f is C¹ there, then ∇f(x\*) = 0. So no piece that was dropped by the sign test contains x\*.
- Otherwise x\* lies on the boundary, which the edges bound.

Two kinds of line count as boundary:

- knot lines below C¹, that is, with multiplicity of at least the degree;
- a seam line where the periodic surface is below C¹.

Along such a line, the side of the patch (its row of poles) is bounded as a curve, clipped by the same oracle. A C¹ seam
needs nothing, because ∇f is continuous across it.

**The sign test.** For a rational patch, the partial derivatives have polynomial numerators: X_u·W − X·W_u and
X_v·W − X·W_v, of degree (2p − 1, 2q) and (2p, 2q − 1).

- **Computed once per Bézier patch, for x, y and z, by the product formula.** The reviewer counted 384, 2,160 and 7,168
  multiply-adds at degrees 3, 5 and 7 (`ratderiv.py`). That's 2 to 4 times rev 1's estimate.
- **Subdivided alongside the patch.** Restriction commutes with de Casteljau, so each piece halves these arrays and
  never recomputes them.
- **Dropped only past a rounding margin.** A piece is dropped only when every coefficient has one sign and a magnitude
  above c·u·Σ|terms|:
  - u is the unit roundoff;
  - Σ|terms| is a companion array of absolute values, computed and subdivided the same way;
  - c is a small constant covering the depth of the operations.

  Otherwise the piece is kept.

**The trim oracle.** It answers **in**, **out** or **undecided** for a rectangle in UV. **Every drop is proved, and every
keep is safe.**

- **Pcurves.** Each pcurve becomes 2D Bézier segments:
  - B-spline and Bézier pcurves are split.
  - Lines are trivial.
  - Conics are converted exactly to rational form.

  Any other pcurve stays as an obstacle: a rectangle near it is undecided. Segments are refined lazily. A 2D index (a BVH
  over the segments' hull boxes) finds the ones that meet a rectangle. Faces from STEP files with hundreds of edges need
  it.
- **Wire gaps.** Each wire is walked in order. In UV, the end of one pcurve can be up to its vertex's tolerance away
  from the start of the next. Each gap is closed by a 2D segment from end to start, so the loop is closed exactly and a
  ray's parity holds. The gap's box is also an obstacle, so a rectangle meeting it is undecided. A loop whose gaps exceed
  a bound (the vertex's tolerance in UV, through the surface's resolution) goes to the flagged path.
- **In or out.** These are decided only when two things hold:
  - no segment, gap or obstacle box meets the rectangle;
  - a ray from the rectangle's centre crosses the closed loops a decided number of times. A crossing counts only once a
    piece of a segment is monotone in v across the ray and clearly to one side of the centre.

  Where a ray passes near a vertex or a tangency, another ray is tried once, and after that the rectangle is undecided
  and kept.

**Periods.** Pcurves may be lifted beyond one period, for example to [0, 6π], or shifted, for example to [5, 7] on a
period of 2π. Rev 1's plan folded the patch range by `ProvedBoxes.Ranges`, which folds a range of a period or more into
one period. Folded pieces would then meet no pcurve, and be wrongly proved out.

Instead, the patches are laid over the pcurves' own lifted range, one copy of each period window, with each copy's UV
offset by its whole number of periods. So pieces and pcurves share one set of coordinates, and windows outside the face
drop as out. `Ranges` isn't used for faces. The tests take both the lifted case and the shifted one.

**What a small trim costs.** Pieces outside the trim drop as soon as they clear the pcurves' hulls. Pieces with no
critical point drop whatever the trim. Pieces that straddle the trim drop by the sign test where the extreme runs along
an edge.

Refinement goes deep only near a genuine critical point, where f is flat and the hull converges quadratically. The
untrimmed surface's extreme, outside the face, drops out at the first level that separates it from the pcurves.

**Rational weights** are kept exact in homogeneous form. A weight that isn't positive means the hull proves nothing, so
the face takes the fallback and is flagged.

**Poles of the parametrisation** are degenerate edges and a cone's apex. They're UV boundary lines that map to a vertex,
which counts as an edge point. The theorem holds in (u, v).

**Spheres and tori.**

- **Natural restrictions** keep their closed forms (`SphereBounds`, and `TorusBounds` per decision 1671).
- **Trimmed spheres and tori** are converted exactly to rational B-spline over the face's lifted range, and take the
  free-form path. That removes any special logic for critical circles and seams.

**Ruled faces.** Planes, cylinders, cones, extrusions, revolved lines, and ruled B-splines and Béziers stay on
`CanUseEdges`. That's sound: f is linear along a ruling, so the ruling's extreme is at its ends, on the boundary, and that
covers holes and a cone's apex too. Their edges move to proved curve bounds. Lines, circles and ellipses keep their
closed forms.

**Offsets.** An offset whose `Surface()` is analytic is bounded as that kind of surface. Any other offset of a B-spline
or Bézier is refined on its basis's pieces, S_o = S + r·N.

- **Upper bound per piece:**
  - r > 0: max d·S + r·max d·N;
  - r < 0: max d·S + r·min d·N.

  The bounds on d·N come from a cone around the coefficients of S_u × S_v, which has a polynomial numerator for a
  rational patch too. If that cone isn't proved narrower than 90°, the piece uses d·N ∈ [−1, 1].
- **The sign test drops a piece only where the offset is proved regular**, that is, |r|·κ̄ < 1:
  - κ̄ is an upper bound of the curvature, from hull bounds of S_uu, S_uv and S_vv, divided by a lower bound of
    |S_u × S_v|, through the standard bound on the second fundamental form.
  - Where it's regular, the offset's critical points are its basis's: both are where N = ±d.
  - Elsewhere there's no derivative drop on that piece. It's refined by hull, until it's within ε, or until the budget
    runs out, which flags the face.

  The reviewer's counterexample (`offset_q5.py`) shows why a cone test isn't enough. On S = (u, v, 5u²) with r = 0.5,
  over u ∈ [0.10, 0.18], the cone is only 15.9° wide. Yet the radius of curvature reaches r at the fold, and an edges-plus-basis
  box would be 0.0098 short.
- **The lower bound** comes from evaluated offset points.

**Other derived surfaces.**

- Revolutions of B-spline, Bézier and conic meridians are converted exactly, checked at their corners.
- A trimmed surface is its basis.
- Kinds with no exact form go to the always-flagged path (section 3): `OtherSurface`, offsets of offsets, and revolutions
  and extrusions of offset curves.

**Edges with only a pcurve.** `Tool.IsGeometric` is true for them, and today `EdgeCurveAdaptor` samples them.

- **Composed exactly:** where the surface is a B-spline, Bézier or converted analytic surface and the pcurve is a
  B-spline, Bézier, line or conic. The pcurve is split at the patch knot lines, and each piece of S∘pcurve is composed
  exactly as a rational Bézier curve by blossoming, of degree (p + q)·n. The result is bounded as any edge is.
- **Flagged otherwise.** The edge contributes the pole hull of the patches its pcurve's hull meets, which is enclosing,
  and the face is flagged.

**A cache** keyed by TShape and location keeps each face's and edge's `Outer`, `Inner` and flags. Selectors and Swarf ask
for the same faces' boxes over and over. The cache must not count as shared mutable state that anyone can see (decision
2039): it is a memo whose values are fixed by the key, it's safe across threads, and it can be cleared without changing
any result.

## 3. The contract

The contract goes in the doc comments of modelling's `Bounds()`, the kernel's `BoundingBox(optimal: true)`, and the new
`TightBoundingBox()`.

**Never short, beyond rounding, except within an edge's tolerance near that edge.** Every point of every edge's curve
lies in the box: its 3D curve, or S∘pcurve where it has no 3D curve. So does every point S(u, v) of the region the pcurves
bound, with one exception. Next to an edge, where a piece was dropped because the edge carries the extreme, the claim
holds to that edge's tolerance. That's OCCT's BRep meaning of an edge, and it's accepted here (Q4).

With `useShapeTolerance`, the box grows by those tolerances, as today, and holds S(F) whole.

**Rounding.** Each side is grown by δ = 64·u·M·ρ:

- u is the unit roundoff, 2⁻⁵³;
- M is the largest pole coordinate;
- ρ is the piece's ratio of largest to smallest weight.

That's about 1e-12 on millimetre parts, and still small at coordinates of 1e5.

**Tight.** Each side has an evaluated face point within ε = Confusion (1e-7) of its upper bound. Then the box grows by
Confusion, as OCCT's searched boxes do (Q1).

**When a side isn't tight.** A side that isn't closed to ε within the budget, or at the parameter-width floor, returns its
`Outer`. That's never short, and the side is flagged.

**The always-flagged kinds** return today's searched value, which may be short. The doc comments name them: surfaces and
edges with no exact Bézier form, and edges with only a pcurve that can't be composed and whose hull fallback wasn't
available. These always raise the warning, so the contract's exception is loud.

**The warning, `measurement.box-unproven`, is raised at shape level, for each side.** It is raised only where that side's
`Outer` exceeds the best `Inner` over the whole shape by more than ε. A face that isn't proved tight but lies well inside
the shape's box raises nothing, which stops noise on imports. Its values are the side and the gap.

## 4. Cost

**Rev 1's probe** was a best-first search with both drops on random rational Bézier patches, trimmed by a disc. It ran at
degrees 2, 3 and 5, with weights up to 0.01 to 100, and with the top inside, on and outside the trim. It took 1 to 89
pieces per side to reach 1e-7 of the part's size, with no failures. Going from a gap of 1e-4 to 1e-7 about doubled the
count.

**Per piece:** one halving of the patch and of its six derivative arrays, plus a read of their signs. At degree 3 that's
on the order of a thousand multiply-adds. Add the patch's one-off arrays: 384, 2,160 or 7,168 multiply-adds at degrees 3,
5 or 7, for each of the three coordinates. So expect **about 0.5 to 3 ms for a trimmed free-form face of degree 3 to 5**,
plus the oracle's work.

**Today's costs, for comparison:**

- `SurfaceBoxOptimal` evaluates (2n − 1)² points, which is 16,000 for 8 cubic spans, then runs PSO.
- Each cut side's `GenExtSS` reads 160,000 pairs of samples (performance.md, unit 11E).

**The oracle's costs:**

- the BVH, built once per face, O(segments · log segments);
- one ray per proved decision.

The cache keeps every face from being bounded more than once per shape and location.

**The caps:**

- 4,096 pieces per face (Q7).
- A floor on each piece's parameter width of about 64 ulp of its parameter's magnitude. This replaces rev 1's "48
  halvings": past the floor, halving gains nothing.

A face that reaches either cap returns its `Outer` and is flagged.

**The gates, measured against 3893948b3:**

- the gallery;
- the build123d and Too Tall Toby suites;
- unit 11E's 1,499-file BRep check;
- many-edge, many-span faces;
- a large STEP of the owner's choice. None in the repository is over 1 MB.

Any slowdown over 20% is reported. The first pull request's timing probe gives the C# figures before the face layer is
built.

## 5. What changes for callers

**Public API, as decided by review per decision 10602:**

- A new `Result<BoundingBox>` measurement, `TightBoundingBox()`, carries `measurement.box-unproven`.
- `BoundingBox(optimal: true)` returns `Outer` silently, for the mesher and other internal callers.
- Modelling's `Bounds()` uses the Result form, so the warning reaches `Warnings`.

The public-API record changes by those additions and by the doc comments.

**Results that move.** This all lands before 1.0, and each pull request lists what moved.

| Where | How |
|---|---|
| Faces where the cut or the search was short | Optimal boxes grow. That's the 118 + 7 known-gap cases, plus real imports and Boolean results with trimmed free-form faces |
| Faces where the cut wasn't made | Optimal boxes may shrink, towards the face |
| Every free-form face's and B-spline edge's side | The last digits move, by up to about 1e-7 |
| Edges with only a pcurve | Their sampled boxes become composed ones |
| Planes, cylinders and cones with analytic edges; natural-restriction spheres and tori | Expected to stay bit for bit, and counted |

**Downstream in Kerf.Modeling and Kerf**, from the reviewer's list and rev 1's:

- **Meshes:** `MeshTolerances.For` reads 0.1% of the diagonal. Its rounding to 3 significant figures is a separate change
  that lands first (Q3). With it, meshes move only where a diagonal changes in its third figure.
- **Boxes as results:** the `BoundingBox()` operation and `Solid.FromBoundingBox`.
- **Placement:** `Align`, and glyph layout in `Text`.
- **The extrude-until corners.**
- **Sketch `Prepare`.**
- **The zero-scale check.**
- **Tolerances scaled by the diagonal:** TaperHollow, ShellReferee, the fillet and chamfer brackets, and `GapBetween`.
- **Strings and centres:** `Describe` strings, `Center()`, and selectors and sorting that use them.
- **Offsets:** `OffsetLimits`' fast path and `OffsetVolumes`' `tightIn`, so an offset may now be refused or allowed where
  it wasn't.
- **`AddOBB(optimal)`'s first box.**

**In Swarf:**

- `Holes.ThroughDepth`;
- the saved Fingerprint text;
- the Print face (lowest point) and its assistant.

**Follow-up for Swarf, not part of this change.** Swarf already gathers Kerf's warnings during node work:
`Kerf.Swarf.Core/Values/KerfWarnings.cs:74` wraps `Kerf.Modeling.Warnings.Capture()` round each node's evaluation, and
`SolidMesh.cs:74` and Make editable have their own scopes. Calls outside node work drop the warning. These include
`Kerf.Swarf.State/PrintFace.cs` at lines 191, 195 and 283, which call `Bounds()` directly, and possibly selectors and the
assistant. Swarf should gather warnings for the Print face and its other `Bounds()` callers outside node work.

## 6. Test plan

**The known gaps become must-pass cases.**

- All 118 cases of `SeamBoxKnownGaps.AdjustFaceBoxCuts` and all 7 of `OptimalSearches` must hold the face's 121 × 121
  points, and the curve's 4,001.
- Both dictionaries are then deleted, along with the `cuts` overload of `AddOptimal`.
- `SeamBoxTests` keeps one rule: no box of any kind is short by more than δ + 1e-10, relative.

**Tightness.** Every optimal box is within ε + Confusion of the densest sample, or else it's flagged. Flags are counted
and pinned at zero for the sweep.

**The variant sweep, extending K-40's:**

- periodic in U, V, both, or neither;
- plain and rational, with weights 1, 0.3 to 4, and 0.01 to 100;
- degrees 1, 2, 3, 5 and 7, with every multiplicity from 1 to the degree;
- even and uneven knots;
- inside the period, across the seam, over a whole period, over more than a period, and over a shifted period, with
  pcurves lifted (to [0, 6π]) and shifted (to [5, 7]);
- trims: a disc, a ring, slivers along an iso-line and across a diagonal, and tiny trims of 1e-3 and 1e-6, each with the
  untrimmed extreme outside, inside and exactly on the trim;
- a maximum on a C0 crease.

**The oracle:**

- a ray forced through a UV gap between pcurve ends;
- loops that don't close within the bound, which must be flagged;
- rays through vertices and tangencies.

**Edges:**

- edges with only a pcurve, composed and flagged;
- an edge tolerance of 1e-3 with S∘pcurve bulging past the 3D curve, checked to the stated contract;
- ruled B-splines and Béziers on the edges-only path.

**Offsets:**

- the folded offset (`offset_q5.py`), which must hold the fold;
- r < 0;
- offsets of each sweep surface, positive and negative.

**Analytic:**

- a torus across its v seam;
- sphere caps with and without the pole;
- a cone across both nappes;
- trimmed spheres and tori on the rational path, against exact values;
- `box_and_sphere` at −2, the angle bracket at −19, and `MakeSurface` with a hole, at build123d's figures;
- planes and cylinders, bit for bit.

**Scale:** coordinates at 1e5, and parts of size 1e-3.

**Real faces:** glyph faces, and STEP faces with many edges and many spans, timed.

**End to end:** the warning seen through modelling's `Bounds()` inside a `Warnings.Capture` scope. A face that isn't
proved, set inside a larger box, raises nothing.

**Forced failures:** a weight that isn't positive, a failed corner check, and a budget of 8 pieces. Each must come out
enclosing and flagged.

**ProvedBoxes:** its tests pass on the new core, and the tea cup's shell still passes.

**Regression:**

- the reference suites;
- the Oracle's BndLib tests, with each difference from native documented as correct over OCCT;
- the 1,499-file check, with every difference listed;
- the gallery's meshes, re-baselined.

Baselines tolerate fused multiply-add differences in the last bits.

## 7. Decisions, as adopted from review

These are the defaults, to be put to the owner.

1. **Grow by Confusion**, as OCCT does. Yes.
2. **The flag's form follows decision 10602:** `TightBoundingBox()` returns a `Result<BoundingBox>` carrying
   `measurement.box-unproven`; `BoundingBox(optimal: true)` returns `Outer` silently; `Bounds()` uses the Result.
3. **Rounding `MeshTolerances.For` to 3 significant figures** is a separate change, landed first. It isn't part of K-40b.
4. **OCCT's edge-tolerance meaning is accepted** near edges, and documented in the contract.
5. **Offsets** drop a piece only where |r|·κ̄ < 1 is proved, and use r·min d·N for r < 0.
6. **The oracle** closes wire gaps with segments, treats gap boxes as obstacles, flags loops that don't close, and keeps
   undecided rectangles at vertices and tangencies.
7. **The cap stays at 4,096 pieces** for now, with the parameter-width floor in place of a depth limit.

**Still open:**

- whether the cache's memo passes decision 2039 as written;
- the constant c in the sign test's margin, to be set from the probe's rounding experiments;
- the choice of large STEP.

## 8. The work, in three pull requests before 1.0

Each pull request lists what moved.

1. **The core**, with the C# timing probe and the pcurve hull index (the BVH). The timings are reported before the face
   layer is built. No public results move.
2. **The face layer and `Bounds`:**
   - the oracle;
   - `FaceBounds.Proved`;
   - trimmed spheres and tori;
   - offsets;
   - edges with only a pcurve;
   - ProvedBoxes on the core;
   - the cache;
   - `TightBoundingBox()` and the warning;
   - the doc comments' contract;
   - the known gap of 12403 closed.
3. **The surfaces' and curves' own optimal boxes** (12406), and the edges on `CanUseEdges` faces moved to proved curve
   bounds.
