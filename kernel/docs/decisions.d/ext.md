## Far feet of the point/surface extrema (lane EXT of 0.13.0, branch fix/extps-far-feet; placeholders 94801+)

94801. **The sampled point/surface extrema (`GenExtPS`, so `ExtPS`, `ProjectPointOnSurface` and `Surface.Project` on a
B-spline, Bézier, offset or other sampled surface, and `ExtPExtS`/`ExtPRevS` on a non-analytic basis curve) add the
nearest point where OCCT's extrema all lie further than a point already in hand** (`GenExtPS.RecoverNearest`,
`GenExtPS.Descended`). OCCT refines each sampled minimum with `math_FunctionSetRoot`, which looks for a zero of the
distance's gradient. From a sample near a minimum on the parameters' boundary, where the gradient need not be zero, it
can climb to a saddle or another critical point, or stop at a bound short of the minimum. That point is recorded as an
extremum even when it is further than the sample it started from (`Extrema_FuncPSNorm::GetStateNumber` records wherever
the search ended), and the grid never samples the boundary itself (its first and last rows are 1/200 of a step inside).
A caller that takes the nearest extremum as the surface's nearest point then has a far foot. On a corner filling of the
tube in `FilletReseamTests` a point of the filling's boundary curve is 1.5e-11 from the surface at (0.5, 1), and the
extrema gave 1.7e-3, from (0.5007, 0.99812); another, 4.0e-4 away at (0.811, 0.019), was given 5.7e-2 at (0.8116, 0), a
point stopped at the bound v = 0. OCCT 8.0.1's source does the same (`Extrema_GenExtPS::FindSolution`,
`Extrema_FuncPSNorm::GetStateNumber`); the port was faithful.

Now, for the MIN and MINMAX flags, after OCCT's search: a descent that never climbs (projected Gauss-Newton on |S(u, v)
- P|^2 with halving until the distance drops, a parameter held at a bound the gradient pushes out of, at most 100 steps,
stopping at a step within the tolerances) runs from the nearest extremum found, and also from the grid's nearest node
(the tree's sample for the tree algorithm) where that node is nearer than the extremum by more than
`Precision.Confusion`. Where the descent from the extremum stays put on a saddle (the distance squared's Hessian there
has a negative eigenvalue: OCCT's search settles on a zero of the gradient, and a point on a bound can have one along
the bound), a step along that eigenvector, either way, halved from a tenth of the range until the distance falls, and
the descent again, leave it (`GenExtPS.OffSaddle`). Where that point is nearer, OCCT's own root search is run from it,
which closes on the minimum faster than the descent (Gauss-Newton leaves out the surface's curvature), and kept where it
ends nearer. The result is added as one more extremum only where it is nearer than every extremum by more than
`Precision.Confusion`. So where OCCT's nearest extremum was right (a minimum within the range, no sample nearer),
nothing is added and the results are OCCT's, bit for bit: the descent from a converged minimum stops at its first step,
which is within the tolerances. The extrema OCCT found are all kept, in their order; an added one comes last, so a
caller taking the minimum over them (ExtPS's callers, `ProjectPointOnSurface.LowerDistance`, `Surface.Project`'s order)
gets it, and a caller reading `Point(1)` only is unchanged.

Not done: a minimum in a basin no sample reaches and no extremum leads to stays missed, as in OCCT. Where OCCT found no
extremum at all nothing is added: that stays a failure the caller sees. Decision 92203's seeded feet in
ConstrainedFilling's proof stay, as they are for speed. This is a known difference from OCCT, checked in the oracle
apart from native rather than listed (`NearerFoot`): where the port has native's extrema and one more, every native
value is compared as before, and the added one must be the surface's point at its parameters, inside the range, at its
distance, and nearer than native's nearest by more than `Precision.Confusion`; the number of such projections is pinned
per test. Tests: `NearestFootTests` (a Bézier patch where OCCT's nearest is 0.5 further than the surface's; a saddle on
a bound left; points where OCCT was right give OCCT's extrema exactly), the oracle's
`ExtPS_through_GeomAPI_ProjectPointOnSurf`, `ProjectPointOnSurf_InitThenPerform` and
`Context_projectors_match_native_projectors_initialised_alike`.

Ruled (lane coordinator, 18 December 2026): the deviation from native is accepted. It is a native defect that the
port fixes (listed in occt-issues.md), checked apart from native rather than listed value by value. Its effect on the
BRepExtrema twin scenes, where `DistShapeShape` reads these extrema: pairs 209 and 309 find a nearer pair than native
(listed known differences), 299 and 324 a nearer one still than decision 2735 alone found; pair 332's known item
finds 39.966 where it found 40.223 (native 40.345); and pair 408, now a known item, finds a fourth solution, 1.7e-7
nearer than its second (4.7820125 against 4.7820126) at a point 5.0e-4 from it on the same face, its least distance
(4.7304802) native's to the bit.

The curve/surface extrema (`GenExtCS`) refine their particle swarm's global minimum with the same root search: on 150
random cubic Bézier curves against bicubic patches, 15 gave a least distance further than a point of the curve projected
onto the surface (by more than 1e-6, at most 2.17: 15.87 against 13.69). The surface/surface extrema (`GenExtSS`)
minimise with BFGS and missed none of 80 pairs. Not changed here: a follow-up.

94802. **A fillet corner's end projected onto an extended face takes the nearest extremum, and fails loudly where there
is none** (`ChFi3d_Builder::PerformIntersectionAtEnd`, at both ends; `ExtPS.NearestIndex`). Where the 2D curve of the
corner's edge on the face before it isn't found, ChFi3d extends that face and projects the end point there with
`Extrema_ExtPS` (MIN), then reads `Point(1)`: the first extremum found, not the nearest, and with no count checked. With
several extrema the end's parameters could be a far foot's; with none, OCCT throws out of range, and where the search
isn't done it keeps the parameters it had (0, 0, or the other end's), unsaid. Now the nearest extremum is read, and
where the search isn't done or found none the corner fails with `StdFail_NotDone` ("the end of the corner's edge isn't
projected onto the extended face"), which the fillet reports as its corner's failure.

94803. **ShapeAnalysis's `ValueOfUV` refines from OCCT's nearest extremum as well as from the added one, and keeps
OCCT's result unless the added foot's is nearer by more than `Precision.Confusion`** (`SurfaceAnalysis.ValueOfUV`,
`ExtPS.AddedCount`, `ExtPExtS`/`ExtPRevS.AddedCount`). `ValueOfUV` takes the nearest extremum and refines it (its
Newton, then the iso-lines). With decision 94801's added foot alone, its oracle found the final distance further than
native's at 9 of 3,984 points, by up to 4.9e-5: from OCCT's far foot the refinement had reached a nearer basin than the
added foot's. And where both reach the same point, the parameters differed from native's in the last digits. Now both
are refined where a foot was added, and the added foot's result is kept only where nearer by more than
`Precision.Confusion`. Its oracle then differs from native at 3 points of the corpus shapes, each nearer than native
(by 2.7e-6, 4.3e-7 and 5.5e-7; listed), and is native's everywhere else. The extra refinement runs only where a foot
was added.

94804. **The solid classifier aims its ray from OCCT's extrema alone, not the nearer foot decision 94801 adds**
(`SolidExplorer.OtherSegment`'s face pass, `ExtPS.AddedCount`). The classifier projects the point onto a face to pick
where its ray goes; any point of the face would do, so the nearer foot is no gain there. Aimed at it, the point
(97.626843, -13.958843, 7.0169254), 1.87 inside the jacket of `BooleanVolumeTests`' jacket less its core, read OUT of
that cut's result once cleaned: the volume check then refused the clean ("would change its result's volume"), and the cut
came back uncleaned, 12 faces for 10, with a warning. The Boolean's split and its clean were the same, bit for bit; only
this ray differed. With OCCT's ray the point reads IN, the clean is kept, and the cut is the one it was. That a ray
through the cleaned faces (B-spline faces merged onto trimmed surfaces) can miscount its crossings is an open item of the
classifier's own, found here, not mended here.
