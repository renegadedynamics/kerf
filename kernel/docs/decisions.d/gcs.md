## Far pairs of the curve/surface extrema (lane GCS of 0.13.0, branch fix/extcs-far-feet; placeholders 96201+)

96201. **The sampled curve/surface extrema (`GenExtCS`, so `ExtCS` and `ExtremaCurveSurface` for a B-spline, Bézier,
offset or other sampled curve or surface, and the edge/face pairs of `DistanceShapeShape`, the Booleans' edge/face
intersector and `CompProjectedCurve`) add the nearest pair where OCCT's extrema all lie further than a pair already in
hand** (`GenExtCS.RecoverNearest`, `GenExtCS.Descended`, `GenExtCS.OffSaddle`). OCCT finds the swarm's least sampled
pair (particle swarm optimisation over the curve's and the surface's parameters, over the surface's for a conic or the
curve's for a quadric) and refines it with `math_FunctionSetRoot`, which looks for a zero of the distance's gradient.
From a start near a minimum on the parameters' boundary (an end of the curve, a side of the surface, where the gradient
need not be zero) it can climb to a saddle or another critical point, or stop at a bound short of the minimum; and the
swarm follows one basin, so a crossing it leaves is lost. `Extrema_FuncExtCS::GetStateNumber` records wherever the search
ended, and that is the only extremum (with a closed curve, the nearer of two). A caller taking the nearest extremum as the
least distance then has one too great. On 150 random cubic Bézier curves against bicubic patches, 21 least distances were
too far by more than 1e-6, by up to 2.37 (12.10 for 9.73), and two of them were crossings reported 0.39 and 0.16 apart.
OCCT 8.0.1's source does the same (`Extrema_GenExtCS::Perform`, `Extrema_FuncExtCS::GetStateNumber`); the port was
faithful.

Now, after OCCT's search: a descent that never climbs (projected Gauss-Newton on |C(t) - S(u, v)|^2, its normal equations
damped by 1e-9 of their largest diagonal term, with halving until the distance drops, a parameter held at a bound the
gradient pushes out of, at most 100 steps of at most 30 halvings, stopping at a step within the tolerances) runs from the
nearest extremum, off it along the Hessian's eigenvector where it is a saddle (a step halved from a tenth of the box's
largest side, at most 60 times), from the swarm's minimum, and, for the general case (neither a conic nor a quadric), from
each curve sample whose nearest surface sample is nearer than its neighbours' along the curve (the samples OCCT's swarm
starts from: at most 51). The nearest point reached is polished by OCCT's own root search where that ends nearer and in
the range, and added as one more extremum where it is nearer than every extremum by more than `Precision.Confusion`.
Where OCCT's nearest extremum was right, nothing is added and the results are OCCT's, bit for bit. OCCT's extrema are all
kept, in their order; an added one comes last (appended as it stands: `GetStateNumber` would refuse it where its curve
parameter repeats an extremum's). After it, the 150 pairs above had none too far, and the probe's other families none
either (each against a search apart from the extrema, `NearestCurveSurfaceTests.Searched`; numbers in the PR body).

Not done: a minimum in a basin no start reaches stays missed, as in OCCT; where OCCT found no extremum at all nothing is
added. This is a known difference from OCCT. In the oracle, `DistShapeShape_on_twin_scenes` lists pairs 44, 80, 84, 180,
228 and 275 as nearer than native, and pairs 290 and 344 (decision 2719's) nearer again, each witnessed apart from native
by the port's own points (on their supports, inside their faces, the nearest as far apart as the value); known item pair
332 is nearer again (39.903 for 39.966; native 40.345).

Its other effects on native's recordings, each the port nearer or a contact native missed: the Booleans' edge/face
intersector reports a nearer minimal distance on 647 recorded edge/face runs and finds vertex contacts within tolerance
(2.3e-7 to 3.0e-7) where native found none or one fewer (`IntTools_EdgeIntersectorNativeTests`, listed by hash); one
Pump_Nut pave block gains a vertex where such a touch splits its edge (`BOPAlgo_PaveFillerNativeTests`); a guided sweep
takes the nearer guide contact (`GeomFill_SweepNativeTests` pipe-guide 8); and a pipe's round corner (the oracle's corner
case 23) moves one vertex 1.3e-5 with its area and counts unchanged. No caller reads these extrema only to aim a search,
so none is kept on OCCT's alone. The cost: `ExtCS` on sampled pairs 1.2 to 1.3 times OCCT's (the descents from each
curve sample's local minimum), no measurable change on the Boolean and distance suites.
