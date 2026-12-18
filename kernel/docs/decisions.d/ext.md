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
the descent again, leave it (`GenExtPS.OffSaddle`). The result is added as one more extremum only where it is nearer
than every extremum by more than `Precision.Confusion`. So where OCCT's nearest extremum was right (a minimum within the
range, no sample nearer), nothing is added and the results are OCCT's, bit for bit: the descent from a converged minimum
stops at its first step, which is within the tolerances. The extrema OCCT found are all kept, in their order; an added
one comes last, so a caller taking the minimum over them (ExtPS's callers, `ProjectPointOnSurface.LowerDistance`,
`Surface.Project`'s order) gets it, and a caller reading `Point(1)` only is unchanged.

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
