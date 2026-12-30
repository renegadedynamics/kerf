# Proof inventory: rounding audit (lane RND, 0.13.0)

The owner's ruling of 19 Dec: no existing proof in Kerf may be labelled `Proved` in the assurance vocabulary
(`Figure` / `FigureBasis`, lane FIG) until its rounding allowance is audited rigorously, as SolidCore's are (interval
arithmetic, convex-hull bounds, Taylor forms, Krawczyk). This file lists every proof found, what it claims, where rounding
enters, how its allowance is justified, and whether it is now **rigorous**. FIG and ASR label a figure `Proved` only from a
row marked **yes**; every other proof's figures are `Measured` until its row changes.

Shared machinery (decision 3584): `Kerf.Engine.Numerics.ProofRounding` (γ_n = n·u / (1 − n·u), every bound computed
upward by an ulp; relative pole bounds through de Casteljau cuts, OCCT's Bézier conversion, placement and division;
rigorous angle bounds by atan2) and `Enclosure` (an interval whose every operation's ends are stepped one ulp outward),
in `kernel/src/Kerf.Kernel.Foundation/math/ProofRounding.cs`.

Rigorous means: every floating point step the claim depends on is bounded by a forward error analysis or outward
rounding, with stated assumptions; "reasoned" means a margin chosen as many times a typical rounding, which can be passed
by adversarial inputs (extreme weights, near knots, far from the origin, deep subdivision).

## Rigorous now (decision 3584)

| Proof | Claim | Where rounding enters | Treatment | Rigorous | Decisions |
|---|---|---|---|---|---|
| Ray proof, per face (`RayProof`, `SplinePatches`) | For one B-spline or Bézier face's surface over the face's parameter box: no crossing of the line over [from, to] is missed, and each patch holds at most one. **Not** the point's classification (see below) | OCCT's Bézier conversion (de Boor steps, homogeneous; at the knots around the face's box since review 3 (the whole surface in review 2, 60 to 100 times the cost on one-span faces of large surfaces), as the converter cut at the box's bounds snapped a bound within 5e-10 of a knot inward and Segment ran its steps at a bound while recording the knot), the placement, de Casteljau cuts (halvings, restriction, carrying on past the range), the poles' points (x·w / w), the projection onto the line's frame (E1, E2, D not exactly orthonormal), the Jacobian interval | Each patch carries a relative bound ρ and scale S (`Patch.Error`, `Patch.Scale`): conversion (ProofRounding.ConversionRelative, counting the weights' spread and, periodic, the knots' shift), placement (γ_6), cuts (γ_3 a level, positive combinations; past [0, 1] the absolute combination's ratio). The clear test widens by the points' bound, the projection's γ_4 and the frame's tilt κ (coordinates taken along D exactly, so the line is (0, 0) and one-to-one means one crossing at most); the Jacobian test uses `Enclosure` with each control point widened by its derived bound. The old allowances are kept as floors | **yes** for this per-face claim (review 2: crossings merged by W alone dropped one of two 5e-7 apart; now merged only on two patches' common side, and review 3: never two going opposite ways, which leaves the range unproved); see limits | 2941, 3464, 3465, 3466, 3584 |
| Classifier: carried-on patches' growth (1 + 2r)^n (CLS) | A patch carried past the surface's range has poles whose rounding grew at most (1 + 2r)^n | de Casteljau at t outside [0, 1] | Replaced as the bound by the absolute-combination ratio of the weights (`RayProof.CutBound`), which also covers the points leaving the hull; the (1 + 2r)^n cap (MostGrowth) is kept as a refusal threshold | **yes** | 3465, 3584 |
| `RayProof.MayCross` (face and patches) | A face whose poles' box keeps clear of the ray holds no crossing | the placement of the stored poles, the projection | Placement γ_6 and the frame's bound (`Frame.Reach`) | **yes** | 2702, 3465, 3584 |
| Swept curve proof, per face (`SweptProof`) | For one face on a surface of revolution or extrusion whose curve is a line, a conic, a Bézier or a B-spline, or on the offset of one: no crossing of the line over [from, to] is missed, whatever the line, and each piece of the curve holds at most one. That a crossing is there is Newton's word, taken once both the curve's parameter and the line's have settled. **Not** the point's classification (see below) | The curve's conversion to Bézier arcs, the arcs' poles in the sweep's frame, the products of poles for the distance squared from the axis, every halving's means; for an offset, the slope's products and steps; the line placed back into the surface's space; the bounds on the line's parameter and the Jacobian | The converter's bound (`ConversionRelative`, `PointError`); a conic's and a segment's poles by a bound above the count of their roundings (16u to 128u of their size); the products by γ_(8n+32); every halving's roundings, to the deepest, added once; the placement measured by placing the line out again, plus 16u to 32u; everything after in `Enclosure`s, an offset's unit normal and curvature among it, divided only by what can't be 0. A touch counts as clear of the face only by a thousandth of the face's ranges, with the curve's speed bounded | **yes** | 78002, 78005, 98101 |
| Face fold proof (`FaceFoldProof`, `Surfaces.Folds`; networks, lofts and sweeps through it) | A B-spline surface over the rectangle asked neither folds nor crosses itself (`Proved`); a crossing or fold said is a refusal, not a proof | OCCT's conversion (`Segment` at the knots around the rectangle, `InsertUKnot`), the poles read back as points and weighted again, the end spans' cuts down to the rectangle, de Casteljau's halvings and cuts, the numerators' differences, products and sums, the cones' angles, the boxes' and planes' comparisons, the pieces' labelled ranges | Each piece carries ρ and S (decision 3584's form): conversion (each pole's bound carried through Kerf's own Boehm insertion for a non-periodic surface, decision 3593; `SplinePatches.ConversionError` for a periodic one), the read (`ReadRelative`), every cut (`CutRelative`, 4u for a tip's row). Each control vector bounded (`ControlVectors`: `ProductError` for the products, the weights' differences for the polynomial case, `FactoredBounds` at a tip), its slack asin upward; angles by `AngleUp`/`AngleDown`; boxes, planes and slabs widened by the points' bound (`Reach`) and γ_4; the rectangle covered (cuts stepped outward, by `Enclosure`); the labels' drift (128u) taken by the joined proof. 0.12.1's allowances kept as floors | **yes** (decisions 3587, 3593); see limits | 3624, 3539, 3527, 3587 |
| Curvature ends (`TaylorModel`, `DdBall`, `EndReport.Proved`) | Each span of each column bounded against its face | The Taylor models' coefficients and remainders, the double-double balls, the ranges' ends, the final bound's square root, sums and quotient | Remainders raised 128u past their sums (under a hundred terms each) and then an ulp; γ_n upward (`ProofRounding.Gamma`); ranges' ends stepped outward; the final bound's operations each stepped the side they must err (the 1 ∓ 1e-14 factors kept as floors); the balls' radii raised as before (decision 3208), the quotient's denominator downward; the piece's half-width stepped up so centre ± half holds it; the face's constants as models holding the exact values (−1/R and −1/r within u, the axis A/|A| within 2δ·|A_i| for δ ≥ |1 − A·A|, a cone's sin α and cos α within 16u), `Math.Pow`'s scale within 8u | **yes** (decisions 3589, 3590); `Math.Pow` taken within 4 ulps, `Math.Sin`/`Cos` within 8 | 3207, 3208, 3589, 3590 |
| Booleans' section cones (`SectionPieces`, spline faces) | Two pieces whose boxes, extents or normal cones are apart can't hold a tangential contact | the patches' poles (as above), the hodograph and the rational derivative numerator's sums, the cones' angles (acos lost 3e-8 rad near 0), a × b and its length, the extents' dot products | Boxes widened by the points' bound; control vectors' error derived (`ControlError`: products, binomial factors' γ_5, sums' γ_n); angles bounded above/below by atan2 with their rounding (`AngleAbove`, `AngleBelow`); r and |a × b| bounded outward; extents by γ_4 and the points' bound | **yes** for spline patches; elementary pieces: see limits | 3359, 3465, 3584 |
| Curve on a surface's distance from its 3D curve (`CurveOnSurfaceProof`, `TaylorSpace`; lanes BPE, BPE2) | \|C(t) − S(c(t))\| ≤ the bound for every t of the range: an edge's tolerance, proved | Every evaluation: de Boor's steps on the curves and the surface's patch, the rational division, the frames and radii of elementary surfaces, cosine and sine, the placement, the squared distance | All in Taylor models whose coefficients and remainders are `Enclosure`s (every operation outward); truncation past the order and the series' tails bounded (Lagrange for cosine and sine, the geometric tail for the reciprocal); the curves and surfaces taken as their stored doubles define them, so no evaluator's rounding is assumed; Math.Cos, Math.Sin, Math.Cosh and Math.Sinh within 8 ulps (hyperbolas by cosh and sinh, Lagrange's remainder cosh(\|c\| + reach)·reachⁿ⁺¹/(n + 1)!); BPE2: swept surfaces from their basis curve's model at a model of the parameter (revolution with the unit axis as intervals), periodic B-splines unperiodized with the knots moved by whole periods as intervals, parabolas, offsets' unit normals by an inverse square root series with its tail bounded (refused near a normal of no length and in OCCT's singular-normal branch), Math.Sqrt correctly rounded | **yes** | 3434, 3435, 3436–3439 |
| Loft fold proof (`ControlledLoft.Folds`, `.FoldsJoined`, `.Tips`, Kerf.Modeling) | The loft's faces neither fold, pinch nor cross themselves or each other, nor its caps (a build or a refusal: no figure) | The Bézier conversion (Boehm's steps), the normals' cones, the joined proof, the crossing search's boxes and planes; the tips' directions and their cones and planes; the caps' outline, plane distances, disks and box; the creases' lemma | Each patch carries ρ and S (decision 3591's carried bound); control vectors widened (`VectorBound`, `TipBounds`, `Slack`), cones bounded (`Transverse`), boxes and planes by `Reach` and γ_4. Tips: each direction X − W·T bounded (`DirectionsFrom`), spreads upward, planes parting the exact vectors strictly (`Parts`, `Separated` tilted). Caps: images in the plane bounded (`SeenBounded`), chord strays and distances bounded (`ChordDistance`, crossing rounding), the outline closed, plane distances by `Offset`, the cap's box an enclosure (`CapBox`). Creases: `LemmaBounded`, the share λ + μ bounded. 0.12.1's tests kept as floors | **yes, rigorous for every pair it tests** (decisions 3591, 3592); see limits: columns narrower than 1e-3 of the loft are passed over (decision 2714) | 2714, 3422, 3252, 3254, 3286, 3302, 3580, 3588, 3591, 3592 |
| Overshoot when proved (`OvershootReport.Largest`, `Proved` true) | The loft strays past its sections by at most the figure, everywhere | The ways' knot insertion, the poles read as points, the frames' coordinates, the cell tests' tolerance and arithmetic, the ways' weights equal only within 1e-12 | Each way's poles' bound carried (`HCurve.InsertKnots` with bounds), each frame coordinate bounded (`Offset`), and the cell's figure 3τ + 16δ + (12γ_4 + 32η)·M (`CellBound`), τ = 1e-12·max(1, size); a span of degree 1 exactly 0; a few 1e-12 of the size at scale 1, up to about 1e-9 small or far out | **yes** (decision 3595) where every cell is proved; a cell measured (sampled) leaves the figure `AtLeast` or `Measured` as before | 3301, 3595 |
| STEP end isoline bound (`BSplineSurface.EndIsolinesApart`) | The surface's end isolines lie within the bound of each other | The distances, the weights' ratios | Clamped at both ends (the end rows are the isolines exactly): every distance γ_4 over, the ratios outward, the sum upward | **yes** for a clamped direction (decision 3594); an unclamped one reads its isolines by `Iso`'s de Boor steps, to nearest: no | 3643, 3594 |

### Limits of the rigorous rows (stated, not hidden)

- **The loft fold proof** (decision 3592) is of the faces with their tips' rows, and a column closed to a point's corner
  pole within 1e-12 of the largest direction, identified with the point, and the cap's outline closed where two faces'
  ends meet within 1e-12 of the size (the topology's common vertex): stated steps of the model, not roundings. Its
  claims carry stated shares, as 0.12.1's did: a cap's piece within 1e-9 of the size (and its row's own distance) of the
  plane is taken as on it; two sides of a crease meet within a 1e-9 share of their rulings of the crease. Columns
  narrower than a thousandth of the loft are passed over by the crossing search (decision 2714's slivers), as before.
  Its refusals (a fold, a crossing, a fold back at a crease) are found by sampling, not proved.
  Crossings and near misses under about 1e-6 of the size stay `NotProved` (the searches' depth and the poles' bounds), and
  1e6 from the origin almost no near miss is proved (the review's attack: refused, never proved wrongly); the same holds
  for the face fold proof.
- **The face fold proof's conversion** (decision 3593): a non-periodic surface is cut by Kerf's own Boehm insertion
  with each pole's bound carried; a periodic one still by OCCT's `Segment` and `InsertUKnot`, bounded by decision 3584's
  count of a level for every knot.
- **The overshoot's figure** (decision 3595) is in the loft's own frames, their axes as stored (not square to
  rounding), the definition the measure uses.

- **The face fold proof** (decision 3587) is of the face with its pole rows and seam rows identified (rows within 1e-13 of
  the size of one point, or of each other, taken as the face's topology has them): a change of the surface of at most
  that, stated, not a rounding. Its refusals (`Folds`, `CrossesItself`) aren't proofs: a crossing is where Newton's method
  met within 5e-14 of the size, a fold a sampled pinch. A periodic direction whose knots around the rectangle span more
  than a period is proved whole (a superset: a fold outside the face refuses it). Its conversion bound rests on
  `Segment` and `InsertUKnot` being the de Boor steps decision 3584 read.

- **The point's classification stays `Measured`** (review 2). Besides the per-face claim it rests on:
  - crossing existence: a crossing counted is where Newton's method came within 1e-13 of the size (no Krawczyk or
    quantitative inverse-function test), so a line passing that near a surface may count a crossing that isn't there;
  - the crossing's (u, v) classified in its face by the 2D classifier, with its tolerance;
  - faces that aren't B-spline or Bézier, crossed by OCCT's intersectors, with no proof;
  - the face's parameter box: its reach from the pcurves (`ReachedUVBounds`), `Turns` dropping slivers of up to 1e-9 of
    the range at a seam, `ReachesPast`'s 1e-9 slack, and `Extended`'s cuts at rounded t (`Restricted`'s cuts are stepped
    outward since review 2).
- **The converter's structure is an audited assumption.** The conversion bound rests on reading OCCT's
  `BSplineSurfaceToBezierSurface` (`Segment`, `IncreaseUMultiplicity`, `BSplCLib.InsertKnots` / `BoorScheme` on
  homogeneous poles): each pole is reached by at most degree × (knots + 2·degree + 4) steps per direction, each a
  combination x·p + (1 − x)·q with x in [0, 1]. A change to those routines must revisit the bound.
- **Elementary pieces of the section cones** (plane, cylinder, cone, sphere, torus): their points are the face's box
  corners (`Bounds.Add`, an enclosure only as far as OCCT's box is) and their axes evaluated normals (error about 1e-15
  rad, under the 1e-9 slack of `MayTouch`). Rigorous given the box; the box itself is not audited here.
- **A crossing counted twice.** Two crossings within each other's Newton box (a hair, 1e-9 of the patch, past the
  common side) going the same way are taken as one found twice; where they are two (a crease within the hair), one is
  lost. Of the two, the one with the smaller |W| is kept whichever was found first (decision 3590), so the nearest crossing and
  its way are what the classifier reads; a parity count could be off by one. Two going opposite ways leave the range unproved.
- **The platform's elementary functions.** The angle bounds take Math.Atan, Atan2 and Asin within 8 ulps of the exact
  (measured within 1.23 ulps on .NET 10's Windows runtime by the review); a platform outside that voids them.

## Not rigorous: figures stay `Measured` (with why, and what it would take)

| Proof | Claim | Rounding treatment now | Rigorous | Why not / what it takes | Decisions |
|---|---|---|---|---|---|
| `SurfaceFolds` (sampled caps and rows) | No fold at the caps and rows sampled | Sampling with 1e-7 / 1e-3 clearances | no | A sampled check, not a proof: `Measured` by nature | 3539 |
| Reparametrization within 1e-8 (`LoftFit`) | A section's fit within 1e-8 mm of C(φ(u)) | Span by span, reasoned | no | Audit of its span bound's arithmetic | 3308 |
| Proved distances (`DistanceResult.Allowance`) | A distance is the least to within its allowance | The allowance is the deflection or a thousandth of the value, far above rounding; the lower bounds' own arithmetic (PairNearest's settled tests at 1e-15 relative, parallel tests at 1e-12) is reasoned | no | The allowance dwarfs rounding except at tiny distances; needs γ bounds on the lower bound's evaluation | 2727, 2736, 3030 |
| Boolean check's deep points | A point counted deep is at least the depth from each shell | Rests on proved distances | no | As proved distances | 1866, 2944, 3030 |
| Offset volume bounds (above, below) | A thickening holds no more than thickness × area; a wall no less than its bound | Gauss integration at 1e-3 with a 1 % margin | no | Refutation checks on integration estimates, not enclosures: rigour needs certified integration. `Measured` | 3557, 3693 |
| Offset shell points at proved distances | Points of each offset face lie at the thickness | Proved distances (above) | no | As proved distances; "a pass is not a proof" | 2922 |
| Helicoid least certificates (`Helicoids`) | A ruled B-spline face is within 1e-6 of a helicoid | `rounding = 64 × 1e-16 × (scale² + reach²)`, reasoned against the quadratic's value | no | Derive the quadratic's error by γ_n; small | 2750 |
| Sweep bend and clearance (`SweepMeasures`, `SweepCrossing`) | The tightest bend proved below 1; clearance from itself proved on the spine | Halving to 1e-12 of the edge, roots at 1e-15; reasoned | no | Interval evaluation of the laws | 3384, 3386 |
| Section elementary check | A section of two elementary faces is complete against their equations | Equations evaluated in doubles with tolerances | no | Tolerance-based check; `Measured` | 3717 |
| Chamfer volume proof | The chamfer's volume within its allowance | Allowance from measured errors (1e-10 integrations) | no | Measured terms by design | 2318, 2371, 2374 |
| `MaxFillet` / `MaxChamfer` limits | The proved limit less twice the tolerance | Closed forms in doubles, band of twice the tolerance | no | The tolerance band dwarfs rounding; audit of the closed forms' evaluation would make it yes | 2047, 2905 |
| Fillets proved by the ball (Kerf's own constructions) | The blend lies on the rolling ball | Closed form, checked in doubles | no | Small audit | 2133, 2166, 2245 |
| Box refinement where proved (`ProvedBoxes`, `PoleBounds`) | A refined box holds the face | Pole hulls with ulp slacks in places (`Bounds.cs`) | no | Pole hulls of converted patches need the conversion bound (as RayProof's) | 2826 |
| Curve length (turn by turn, ulp-wide spans) | Length to within its stated figure | Reasoned | no | Audit | 3685, 3687 |
| G2 checks | Curvature continuity to `CurvatureTolerance` | Measured | no | Sampling: `Measured` | 3486, 3522 |
| Boolean check volume rules (`BooleanVolumes.ProvedToOverlap`, `ProvedByInputFaces`, `ProvedInsideTools`, `ProvedOffBoundary`) | A result is wrong where volumes or points proved so contradict it | Volumes by integration estimates; points by proved distances and the classifier | no (not audited) | Refutations on measured volumes and Measured classification | 1866, 2944, 3030 |
| 2D offset's `ProvedApart` (`OffsetWire`) | Offset pieces are apart | Not audited by this lane | no | Audit | — |
| Classifier's distance floor (`DistanceShapeShape.ProvedFloor`, used by `SClassifier`) | A point is at least this far from the boundary | Proved distances (above) | no | As proved distances | 2727, 3030 |

## Measurements (decision 3584)

See the PR body (offline/rnd-pr-body.md) for the cost before and after on the classifier and the section cones.
