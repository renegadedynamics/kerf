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

Now, after OCCT's search: a descent that never climbs (projected Newton on |C(t) - S(u, v)|^2 where the distance's
Hessian is positive definite on the free parameters, else Gauss-Newton with its normal equations damped by 1e-9 of their
largest diagonal term; halving until the distance drops; a parameter held at a bound the gradient pushes out of; at most
100 steps of at most 30 halvings, stopping at a step within the tolerances) runs from the nearest extremum, off it along
the Hessian's lowest eigenvector where it is a saddle (a step halved from a tenth of the box's largest side, at most 60
times each way), from the swarm's minimum, and, for the general case (neither a conic nor a quadric), from each curve
sample whose nearest surface sample is no further than its neighbours' along the curve (the samples OCCT's swarm starts
from). Per start, then, at most 100 steps (each one second-derivative evaluation of the curve and of the surface and at
most 30 distance evaluations), and where it ends at a saddle 120 trials more and a second descent; a start whose descent
ends where an earlier one did (within ten times the tolerances) isn't tried off a saddle again. The starts: one, the
nearest extremum, plus, for each of the curve's intervals (two where the curve is closed or periodic and its range is
more than two thirds of its period, else one), the swarm's minimum and at most as many as OCCT's curve samples (at most
51, or the caller's count plus one where OCCT doesn't resample: at most 14 from `ExtCS`): at most 105 from `ExtCS`. The
start loop honours `Cancellation`. The nearest point reached is polished by OCCT's own root search where that ends nearer
and in the range, and added as one more extremum where it is nearer than every extremum by more than
`Precision.Confusion`. Where OCCT's nearest extremum was right, nothing is added and the results are OCCT's, bit for bit. OCCT's extrema are all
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
takes the nearer guide contact (`GeomFill_SweepNativeTests` pipe-guide 8). One caller reads them only to place a point of a contact
it already has, and keeps OCCT's alone: `IntTools_EdgeFace::CheckTouch` picks the parameter of a touching part's vertex
(any point of the part would do; `ExtCS.IsAdded` marks the added extrema). Given the nearer pair there, the vertex of the
edge of OCC30092 (`bugs/modalg_7/bug30092`) that touches the face over a part fell on the vertex already at its crossing
with the section curve, and the section lost half that edge and the split of the section curve (2 edges and 4 vertices
for native's 4 and 5, its length 0.4 short), with every check passing: a silent wrong, which reading OCCT's extrema there
mends (4 edges, 5 vertices, each edge within 7e-6 of both inputs, but the object edge's free half, as native). One caller
counted them: `BRepFeat_MakeLinearForm`'s sliding test asked for exactly one extremum
within the face's tolerance, which an added nearer pair makes two, and now reads the least of any number (its intent: the
sliding edge touches the face). The cost: `ExtCS` on sampled pairs 1.0 to 1.3 times OCCT's
on every family measured (the worst, a pole patch offset, 1.31; many-span curves and surfaces 1.17), no measurable change
on the Boolean and distance suites. The descent first used Gauss-Newton alone, which converges only linearly away from the
surface: 1.5 to 3.9 times OCCT's on the same inputs. With Newton steps one of 179 measured pairs settles in another basin
than Gauss-Newton's did (1.25 further, still nearer than OCCT's), and six in nearer ones.

Still missed, measured: curves with rational weights 1e-3 to 1e3 against rational patches, 6 of 40 too far (20 with
OCCT's extrema alone; curve samples even in parameter miss where the weights crowd the curve); a curve near a periodic
tube's seam, 2 of 30 (11 before), and over a trimmed range 1 of 30 (22 before).
