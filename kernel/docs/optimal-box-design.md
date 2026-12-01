# A proved optimal box (unit K-40b), rev 3

*Rev 3, 1 December 2026. Rev 3 follows the review of rev 2 (eef32c40a), which closed 10 of its 13 findings and
added A to F below; the changes from rev 2 are listed at the end. Rev 2 followed the first review ("build after these changes to the
design"); rev 1 was 1e9207d94. Branch `fix/optimal-box-proved`, off `integration/offline` at 3893948b3. It closes decisions 12403 and 12406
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
- **Dropped only past a derived rounding margin (B).** A piece is dropped only when every coefficient has one sign and
  a magnitude above 2·γ_k·Σ|terms|:
  - γ_k = k·u/(1 − k·u), where u is the unit roundoff, 2⁻⁵³.
  - k = T + 5 + (n_u + n_v)·D:
    - T is the most product terms summed into one coefficient;
    - the 5 covers the differences, the binomial scaling and the subtraction of the two products;
    - D is the most halvings in a direction, taken per patch from its parameter width and the 64-ulp floor, about 45
      for a unit range;
    - n_u and n_v are the array's degrees.

    Each halving runs n de Casteljau levels in its direction, and each level adds one rounding to every coefficient.
  - Σ|terms| is a companion array: the same product formula on the absolute values of the factors' coefficients.

  The margin is computed per patch, because the arrays' degrees reach 25 and more (a degree-7 patch gives arrays of 14
  by 13). The companion array is subdivided by the same de Casteljau steps. That's sound because each subdivided
  coefficient is a convex combination of its parent's, with weights s and 1 − s in [0, 1]. So the companion still
  bounds the absolute values of the exact terms, and each level's rounding stays within the count k already allows.

  Otherwise the piece is kept.

**The trim oracle.** It answers **in**, **out** or **undecided** for a rectangle in UV. **Every drop is proved, and every
keep is safe.**

- **Pcurves.** Each pcurve becomes 2D Bézier segments:
  - B-spline and Bézier pcurves are split.
  - Lines are trivial.
  - Conics are converted exactly to rational form.
  - An `OffsetCurve2D` of a B-spline or Bézier basis gets its basis's segments, each hull grown by |r| (E). Its segments
    serve as obstacles only, because parity can't be counted on a grown hull. A rectangle near one is undecided, and
    the ray test refuses to cross one.
  - **Any other kind** sends the face to the flagged path, with patches over the surface's full range (E). Without a
    proved 2D bound, even the patch range can't be trusted.

  Segments are refined lazily. A 2D index (a BVH
  over the segments' hull boxes) finds the ones that meet a rectangle. Faces from STEP files with hundreds of edges need
  it.
- **Walking the wires (D).**
  - Each pcurve is oriented by its edge's orientation on the face.
  - A seam edge gives both of its pcurves, one for each orientation.
  - A degenerate edge's pcurve is part of its loop, because a pole's iso-line closes the loop in UV. If one is missing,
    the face is flagged.
  - A period jump between consecutive pcurves (one ending at u, the next starting at u ± period) shows up as a gap far
    beyond the bound, so the loop is flagged rather than mended.
- **Lifting across loops (C).** Each inner loop is shifted by whole periods so that it lies inside the outer loop's
  lifted UV box. If no shift fits, the face is flagged.

  Without this, a hole lifted a period away would leave the region round it "in". That region isn't the face. Its
  pieces' corner poles would then raise `Inner` with points that aren't on the face, and the box would be called tight
  wrongly.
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
- **The sign test drops a piece only where the offset is proved regular**, that is, |r|·κ̄ < 1 (A).
  - **The bound.** For a tangent direction t = (a, b), the normal curvature is II(t, t)/I(t, t):
    - |II(t, t)| ≤ |S_uu|a² + 2|S_uv||ab| + |S_vv|b² ≤ B·(a² + b²), where B = |S_uu| + |S_uv| + |S_vv|;
    - I(t, t) ≥ λ_min·(a² + b²), and the least eigenvalue of the first fundamental form is λ_min ≥ det/trace =
      |S_u × S_v|²/(|S_u|² + |S_v|²).

    So κ ≤ κ̄ = B·(|S_u|² + |S_v|²)/|S_u × S_v|². Unlike rev 2's form, this holds however u and v are scaled. A tighter
    form, such as bounding |N·S_uu|, would be allowed, but only if proved.
  - **Each part, for rationals.** S = P/W, with homogeneous numerator P:
    - A_u = P_u·W − P·W_u, so S_u = A_u/W². A_v is alike.
    - M_uu = (A_u)_u·W − 2·A_u·W_u, so S_uu = M_uu/W³. M_uv = (A_u)_v·W − 2·A_u·W_v, and M_vv is alike.
    - C = A_u × A_v, so S_u × S_v = C/W⁴.

    Every one of these is a polynomial, so it lies in the hull of its Bernstein coefficients. Its size is at most the
    largest of its coefficients' lengths. W ≥ W_min, the least weight coefficient, which is positive. Then:
    - B ≤ (max|m_uu| + max|m_uv| + max|m_vv|)/W_min³;
    - |S_u|² + |S_v|² ≤ (max|a_u|² + max|a_v|²)/W_min⁴;
    - |S_u × S_v| ≥ min_i(a·c_i)/W_max⁴, for a chosen unit axis a (the normalised mean of the c_i). This holds only
      where min_i(a·c_i) > 0. If it isn't positive, the piece isn't proved regular.

    The test is |r|·κ̄ < 1 − 1e-9, which leaves room for κ̄'s own rounding.
  - Where it's regular, the offset's critical points are its basis's: both are where N = ±d.
  - Elsewhere there's no derivative drop on that piece. It's refined by hull, until it's within ε, or until the budget
    runs out, which flags the face.

  The reviewer's counterexamples show why a weaker test isn't enough:
  - **A normal-cone test** (`offset_q5.py`). On S = (u, v, 5u²) with r = 0.5, over u ∈ [0.10, 0.18], the cone is only
    15.9° wide. Yet the radius of curvature reaches r at the fold, and an edges-plus-basis box would be 0.0098 short.
  - **Rev 2's κ̄** (`kappa_rev2.py`). On the same surface reparametrised as (u, 100v, 5u²), rev 2's κ̄ was 0.0707 where
    the true maximum is 3.54, so it would drop the piece and lose the same 0.0098. The bound above gives 5.0 at its ends (more over the piece, from hull bounds), which holds
    the true value. Both parametrisations are tests.
- **The bound on d·N** comes from a cone around the c_i, of half-angle θ about the axis a. It's valid when θ < 90°, and
  then max d·N ≤ cos(max(0, ∠(d, a) − θ)) and min d·N ≥ cos(min(π, ∠(d, a) + θ)). Near a critical point both bounds are
  1 − O(h²), so the refinement converges quadratically there, whatever r's sign.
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
  Composition covers B-spline and Bézier surfaces, and analytic surfaces converted exactly, with B-spline, Bézier, line
  or conic pcurves.

  **A rounding note on the knot-line splits.** A pcurve is split where it crosses a knot line, and the crossing
  parameter is computed, so it's rounded. Each composed piece is taken over a parameter interval that overlaps its
  neighbours by the rounding of the crossing. Each patch is evaluated a little past its own edge, where its polynomial
  goes on smoothly. The corner checks hold it to the surface's points there (the same 1e-9 test as ProvedBoxes uses).
  So no stretch of the edge is left out, and nothing past the patch is trusted further than its rounding.
- **Flagged otherwise.** The edge contributes an enclosing fallback, and the face is flagged. The fallback is enclosing
  only when all of these hold:
  - the pcurve has an enclosing hull: its Bézier segments, or a 2D offset's basis grown by |r|;
  - the patches' weights are positive;
  - the patches are taken in the same lifted coordinates as the pcurve;
  - an offset surface uses its basis's patches, grown by |r|.

  The fallback is then the pole hull of the patches that the pcurve's hull meets. It serves three cases:
  - offset surfaces;
  - analytic surfaces not converted, which take their closed-form box over the pcurve hull's UV rectangle;
  - 2D offset pcurves.

  Where any condition fails, the edge has no enclosing bound, and the face is always flagged (section 3).

**A memo on the frozen TShape** keeps each face's and edge's result. Selectors and Swarf ask for the same faces' boxes
over and over. It follows `BSplineCurve2D.KeptArcBox`: no static, and an immutable list hung off the frozen object.
- **Only when `IsFrozen` is set.** An unfrozen face is never memoised, only recomputed.
- **The Location is part of the entry.**
- **Only full per-face results are kept**, never results cut short by the per-side skip. The budget is part of the
  key.
- **Each entry is immutable**, so a thread that loses a race only recomputes.

**Checked in code: are published shapes frozen?** Yes, at the places that publish:
- `MakeShape.Shape()` calls `FreezeGraph`, and `InternalShape` is the unfrozen form for ported code;
- the readers (`FrameworkReader`, `BrepTransferReader`, the STEP translators) freeze what they return;
- modelling freezes what it builds (unit 10B).

An algorithm's working shapes inside the kernel may be unfrozen. They just aren't memoised, which costs time and never
changes a result.

## 3. The contract

The contract goes in the doc comments of modelling's `Bounds()`, the kernel's `BoundingBox(optimal: true)`, and the new
`TightBoundingBox()`.

**Never short, beyond rounding, except within an edge's tolerance near that edge.** Every point of every edge's curve
lies in the box: its 3D curve, or S∘pcurve where it has no 3D curve. So does every point S(u, v) of the region the pcurves
bound, with one exception. Next to an edge, where a piece was dropped because the edge carries the extreme, the claim
holds to that edge's tolerance. That's OCCT's BRep meaning of an edge, and it's accepted here (Q4).

With `useShapeTolerance`, the box grows by those tolerances, as today, and holds S(F) whole.

**Rounding (PR 1, after its second review).** Each side is grown by δ, derived from companions of sizes, as the sign test
is. Rev 3's δ = 2·(p·D_u + q·D_v + 16)·u·M·ρ guessed the counts: restricting and halving take about three roundings a
level, and blossoming on uneven knots uses affine ratios above one, so its errors grow past the poles' sizes.

- **The companion.** Each number of each coefficient of a piece carries the sum of the sizes of the terms it was worked
  from. It is carried through the blossoming (a level takes (1 − α)·d + α·d′, its companion |1 − α|·e + |α|·e′) and
  through the restriction to the range (convex weights, the same steps). Each number is then within 2·γ_K of its
  companion, γ_K = K·u/(1 − K·u), with K = 1 + 5·(p + q) + 6·(p + q) + 3·(p·D_u + q·D_v) + 4:
  - 1 for the weighting;
  - 5 a blossom level, as α is rounded too;
  - two restrictions a direction at three a level;
  - the halvings at three a level;
  - 4 for the division by the weight.
- **Pointwise.** The error of x/w is at most (max e_x + |x/w|·max e_w)/w_min, the Bernstein weights summing to one. A
  halving's coefficients are convex combinations, so its companions stay within its root's largest, and its weights at
  least its root's least.
- **Slivers.** Each restriction's ends are rounded fractions, and a non-periodic range may overhang its knots by the
  parametric tolerance. The slivers missed are at most 4 ulp of the parameter at each end, plus the overhang, crossed at
  most at the piece's speed: |S_u| ≤ max(|a_i| + margin·c_i)/w_min² over the unit range, from the sign test's own
  numerators.
- **Then 4·u·M**, for the hull's divisions and an offset's additions, M being the largest projected coordinate plus
  |r|.

δ is the largest of these over the roots. It's about 1e-14 to 1e-12 on millimetre parts, and 1e-9 at coordinates of
1e5. The sign test is of each piece's polynomial as computed: how far that is from the geometry is exactly what δ
bounds.

**Coverage of a region's boundary is explicit (PR 1, after its second review).** `IUvRegion` says whether it is the whole
range (`IsWhole`, whose sides the core bounds itself) or gives its boundary (`Boundary`: items covering every point of it,
with their ends). Making a `RegionBoundary` asserts coverage, and an empty one is refused. A region with neither has
pieces across its boundary refined by their hulls alone, never dropped for their derivatives. The face layer's region (PR
2) gives the face's edges.

**Tight.** Each side has an evaluated face point within ε = Confusion (1e-7) of its upper bound. On an offset, a corner
counts as an evaluated point only where its normal's rounding moves it by under ε/1000, so there "tight" means within
about 1.001·ε of a point of the offset. Then the box grows by
Confusion, as OCCT's searched boxes do (Q1).

**When a side isn't tight.** A side that isn't closed to ε within the budget, or at the parameter-width floor, returns its
`Outer`. That's never short, and the side is flagged.

**The always-flagged kinds** return today's searched value, which may be short. The doc comments name them: surfaces and
edges with no exact Bézier form, and edges with only a pcurve that can't be composed and whose hull fallback wasn't
available. These always raise the warning, so the contract's exception is loud.

**The warning, `measurement.box-unproven`, is raised at shape level, for each side.** It is raised only where that side's
`Outer` exceeds the best `Inner` over the whole shape by more than ε. A face that isn't proved tight but lies well inside
the shape's box raises nothing, which stops noise on imports. Its values are the side and the gap.

**An always-flagged face's side always warns (F)**, because its "Outer" is only a searched value. There's one
exception: an enclosing loose bound of that face that lies within the shape's best `Inner` on that side. That loose
bound is the pole hull, or a closed form over the proved UV rectangle, and never the sampled `BSplineCurveBounds.Box`.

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

**Settled since rev 2:**

- **The memo:** on the frozen TShape, as section 2 says.
- **c:** derived, per B.

**Still open:** the large STEP, which is the owner's choice. PR 1 doesn't need it, because it times on the gallery and
the BRep files' faces.

## 8. The work, in three pull requests before 1.0

Each pull request lists what moved.

1. **The core.** It doesn't change `Bounds()` or any result. It adds:
   - **(a)** A and B, as above.
   - **(b)** The core's interface, so PR 2 plugs in without churn:
     - an oracle that returns in, out or undecided for a rectangle;
     - the budget (4,096 pieces) and the floor;
     - `Outer`, `Inner` and a flag for each side;
     - boundary and crease curves, given as curve items. On a whole rectangle the core makes them itself: the four
       sides, and the knot lines below C¹.
   - **(c)** Pcurves turned into 2D Bézier segments (conics included, and 2D offsets as grown obstacles), and the BVH
     over their hulls.
   - **(d)** The probe, which times:
     - the core over whole rectangles, on the surfaces and curves of the gallery's faces and the BRep files' faces;
     - the core against a synthetic disc oracle;
     - building the BVH and querying rectangles, on real pcurves.
   - **(e)** Go or no-go figures: pieces and µs per face at degrees 3, 5 and 7, rational and plain, against today's
     `SurfaceBoxOptimal` per face. The bar is no worse than 1.2× on the gallery.

   Then the rounding of `MeshTolerances.For` (Q3) gets a slot of its own, before PR 2 and outside these three.
   **Memory.** A piece holds its coefficients, its derivative numerators and their companions: about 22 KB at degree 7,
   so 90 MB for an exhausted search if every piece kept them. Once a piece (not a root) is halved, it keeps only what any
   side may still ask of it: its hull, its corners, whether each coordinate has no critical point in it, and an offset's
   normal ranges and regularity. Only the pieces not yet halved hold arrays. The core keeps an account of the bytes they
   hold, and the probe reports its peak.
2. **The face layer and `Bounds`:**
   - **A memory gate before the core is wired into `Bounds`:** allocation no more than 3× today's per face, and peak no
     more than 5 MB per search. PR 1's probe measures 5.0 MB allocated a gallery face against today's 212 KB (24×), and
     21.7 MB peak on one gallery search (43.8 MB at the exhausted degree-7 worst case). Options:
     - `ArrayPool` for the split arrays;
     - one scalar companion maximum per piece in place of full companion arrays;
     - `SearchContext.Hold`'s tracked bytes as part of the budget, so a face past a cap falls back to its flagged hull.
   - **The face layer builds its `RegionBoundary` itself,** from every edge of every wire, degenerate edges included. It
     asserts that the walk closes (decision D), and callers can't pass a hand-built list.
   - **No full-budget search on a face whose boundary isn't covered.** Such a face takes the flagged pole-hull fallback,
     or a budget of about 256. PR 1's probe shows the uncovered path takes the whole budget and is never tight.
   - **PcurveSegments' UV boxes are grown by a rounding allowance** before the oracle proves "out" against them.
   - **Re-timed** with the oracle, the edges and `AdjustFaceBox`'s removal, against today's whole face optimal box.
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
   bounds. The must-pass cases are `SeamBoxKnownGaps.OptimalSearches`' 7 real ones. PR 1's reconstruction of the review's
   probe didn't reproduce the 1.78 shortfall, so it isn't a stand-in.

## Changes from rev 2

- **A:** κ̄ is now B·(|S_u|² + |S_v|²)/|S_u × S_v|², which holds under any scaling of u and v. Each part is bounded for
  rationals. The reparametrised fold is a test.
- **B:** the sign test's margin is derived, 2·γ_k·Σ|terms|, per patch. The companion array is subdivided soundly.
- **C:** inner loops are lifted into the outer loop's box, or the face is flagged.
- **D:** the rules for walking wires: orientation, both pcurves of a seam, degenerate edges, period jumps.
- **E:** a 2D offset pcurve is its basis grown by |r|, as an obstacle only. Any other unbounded pcurve flags the face.
- **F:** an always-flagged face's side always warns, unless an enclosing loose bound of it lies within the shape's best
  `Inner`.
- **The pcurve-only fallback:** when it encloses is written down, along with a rounding note on the knot-line splits.
- **The memo:** decided, on the frozen TShape. The code check of frozen publication is recorded.
- **PR 1:** its scope is written out.
