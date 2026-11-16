# Diagnostics

What a solve says about a sketch beyond its solved positions (unit 17B; `Diagnostics/`; decisions 31201 to 31219 in
`kernel/docs/decisions.d/17b.md`): the degrees of freedom and what can still move, redundant constraints, conflicting
constraints, a solve that didn't converge, flips, and driven dimensions. Every part follows decision 31003: only
+ − × ÷ and √ on the numbers, every sum in a fixed order, every list in the order of ids (ordinal), ties broken by id.
So the same sketch built in any order gives the same diagnostics, the same ids in the same order and the same numbers to
the bit (`DiagnosticsTests.Every_diagnostic_is_the_same_in_any_order_of_building`).

## What a solve gives back

| | Where | Severity |
|---|---|---|
| Degrees of freedom | `SketchSolution.DegreesOfFreedom`, `IsFullyConstrained` | - |
| What can still move | `SketchSolution.FreeEntities`: each free entity's id and its free coordinates | - |
| Redundant constraints | `sketching.redundant`, one issue for each | warning: the sketch is solved |
| Conflicting constraints | `sketching.conflicting`, the smallest set found | error |
| Not converged | `sketching.not-converged` (17A's), completed | error |
| Flipped | `sketching.flipped`, one issue for all the flips | warning |
| Driven dimensions | `SketchSolution.DrivenValues` (17A's) | - |

Warnings are on a success: in `Result.Diagnostics` (each a `Diagnostic.Warning`) and in `SketchSolution.Issues` with
their ids. An error fails the solve: `Result.Error`, and `Issues` of the solution `TryGetInvalid` gives, the error first.
Every issue's `Ids` lists the constraints and entities concerned, the most concerned first, so Swarf can colour them; the
message names them too, in quotes, in words a maker can read:

> The constraints 'h1', 'tilt' and 'v1' conflict: they can't all hold. Where 'h1' and 'v1' hold, 'tilt' is 6.599 mm
> from holding and can't be brought nearer without breaking them; remove or change one of them.

## The rank tolerance

Degrees of freedom, redundancy and the first certificate of conflict all ask whether a row of the Jacobian is a
combination of others. They share one rule, tied to the one tolerance ([solver.md](solver.md)):

**A row is dependent on others when its distance from their span, relative to its own norm, is no more than
ε = `ConstrainedSketch.Tolerance` / extent**, where the extent is the larger side of the bounding box of the sketch's
points as drawn, or its largest circle's diameter, and at least 1 mm. Every residual is a length and every row's
derivatives are lengths per length, so a row with an independent part of relative size ε can change its residual, across
the whole sketch, by no more than the tolerance: it can't be told from dependent. For the 40 × 20 rectangle, ε is
2.5 × 10⁻⁹. Exact dependencies (a third equal length, a horizontal line fixed at both ends) come out near 10⁻¹⁶.

The rows are taken in a fixed order: **the arcs' own equations first** (they belong to the entities, and are never named
redundant), **then the constraints' rows in the order of their ids** (ordinal). A Householder QR of the rows as columns,
without pivoting (`Diagnostics/RowBasis.cs`), accepts each row whose distance from the span of those accepted is more
than ε, and refuses the rest, so the rows refused are each a combination of rows before them in that order.

## Degrees of freedom and what is free

**DegreesOfFreedom = n − rank**, n the variables (2 for each point, a line's start and end, an arc's centre, start and
end; a circle's centre and radius), the rank the number of rows accepted. 0 is fully constrained.

**Rigid motions count.** A sketch with nothing fixed has at least 3: two translations and a rotation. A free line has 4,
a free point 2, a free circle 3, a free arc 5 (six coordinates less its equal radii). Swarf fixes something (an origin
point) for a sketch to count down to 0.

**What is free:** the null space of the Jacobian at the solution (the motions keeping every constraint, to first order) is
the orthogonal complement of the accepted rows. A coordinate is free when some null-space motion moves it: the norm of
its unit vector's part in the complement is more than ε. An entity is free when one of its coordinates is.
`FreeEntities` lists them in the order of their ids, each with its free coordinates in the entity's order, named by point
and axis: `"p.x"` for a point entity, `"bottom.start.y"`, `"rim.center.x"`, and `"rim.radius"`. So the rectangle without
its height has one freedom, and its left (`left.start.y`), right (`right.end.y`) and top (`top.start.y`, `top.end.y`)
are free: the top moves up and down whole, the sides' upper ends with it.

In a failure's solution both are measured at the last positions reached, and are only a guide.

## Redundant constraints

On a success, **a constraint with a row refused is redundant**: it follows from constraints before it in id order. Of a
dependent set, **the last by id (ordinal) is the one named**: a third equal length `e3` after `e1` and `e2`; and in the
rectangle with a diagonal of √2000 as well as its width and height, `width`, though the diagonal was added last
(the rows run c1…c4, diag, h1, h2, height, origin, v1, v2, width). Ordinal order puts `c10` before `c2`.

The issue names the redundant constraint first, then the constraints its refused rows are combinations of: those whose
coefficient in the combination, times their row's norm, is more than ε times the refused row's norm.

> 'e3' is redundant: it follows from 'e1' and 'e2'. The sketch is solved; remove 'e3' or make it a driven dimension.

A constraint of several rows with only some refused is **partly redundant** ("(1 of its 2 equations)"): a point fixed on
a fixed line, whose fix's y follows from the line.

Redundancy is judged at the solution, to first order. A configuration where constraints happen to be tangent to each
other (two circles meeting at the point where a third line touches them) can make rows dependent there although each is
needed elsewhere; the warning then says so of the sketch as solved.

## Conflicting constraints

When the solve fails as **not converged or degenerate** (17A's codes), the diagnostics look for the smallest set of
constraints that can't all hold. (`sketching.unsatisfied`, every equation holding but a check failing, isn't searched: its
constraint is named already.)

**1. The search.** Junker's QuickXplain (2004) over the driving constraints in id order: it splits the list in halves and
keeps the parts that are needed for the failure, re-solving subsets of the sketch from the drawing, every entity kept,
the arcs' own equations always included. A subset fails when its equations don't converge or its geometry collapses (a
line of no length, as 17A judges it); the checks after the equations (an angle's sense, within ends) aren't judged, since
a conflict is of equations. The result is minimal: it fails, and without any one of its members it solves. It takes about
2k·log₂(n/k) + 2k solves for k constraints in conflict among n.

The search only proposes. **A set is reported as conflicting only when one of two certificates holds:**

**2. First certificate: a member that can't be brought nearer.** For each member c in id order: solve the others (from the
drawing); where they hold, is some row of c unsatisfied (more than the tolerance) and dependent on their rows (by the
rank tolerance)? Then no motion keeping them changes c, to first order. To make sure the point isn't a singular one (three
points in a line, where distances' rows are dependent by accident), the others are solved again from a second start:
their solution moved by 10⁻³ of the extent along a generic combination of their free directions (fixed weights,
1 + frac(k·0.618…), of alternating sign), and c must be dependent and unsatisfied there too. A row that is one angle term,
|u|·sin(φ − θ) (parallel, perpendicular, an angle, a sweep, tangency at end points), is judged divided by |u|, as
sin(φ − θ), a function of the directions alone, so that shrinking u to nothing doesn't count as bringing it nearer. The
first member certified is named first; the message gives its residual where the others hold.

This is the case of a dimension or relation too many: the rectangle with an 80° angle between bottom and left (horizontal
and vertical make 90°), a line both horizontal and at 30° to a fixed horizontal one, a length between two fixed points,
a fixed top that can't be horizontal. It is also 17A's gap: a conflict that collapses a line (horizontal, vertical and at
80°, met by a line of no length) is named as the conflict, not reported as degenerate.

**3. Second certificate: the nearest the set comes is a minimum.** For a clash of sizes rather than of relations (three
lengths 3, 4 and 10 that can't make a triangle; a top too short for the rounded rectangle's width and fillets), no member
is stationary where the others hold, but the set's residuals have a positive minimum. The set's own solve from the drawing
is continued (up to 5 more rounds of the damped phase) until it stalls, no step lowering its residuals, and then:

- nothing has collapsed, and nothing has moved further than the extent from where it was drawn (a stall far away is the
  residuals levelling off towards infinity, such as an arc's centre run off until the arc is nearly a line);
- it is stationary: |Jᵀr| ≤ 10⁻⁸·|J|·|r|, over the set's rows;
- it is a minimum, not a saddle: the Hessian of ½|r|², reduced to the directions the set's Jacobian leaves free (along
  the rest its JᵀJ part is positive), has no eigenvalue below −10⁻⁶ times the larger of its largest diagonal element and
  |r|²/extent². The reduced Hessian is Zᵀ·H·Z by central differences of the gradient Jᵀr along each free direction z,
  with a step of 10⁻⁶ of the extent; its smallest eigenvalue by cyclic Jacobi rotations in a fixed order.

The message says "they can't all hold near the drawing", and names the member furthest from holding first. This
certificate is local: a sketch whose only solution is far from where it was drawn, in another basin, could in principle
be reported as conflicting; the "near the drawing" condition and the stall keep out the cases met in testing.

**4. Neither:** 17A's failure stands. A not-converged message gains a sentence naming the smallest set the search found:

> No conflict among them is certain: 'da', 'db', 'fa' and 'fb' are the fewest constraints the solver can't meet
> together, though they may have a solution it didn't reach from the drawing.

A degenerate failure caused by one constraint alone (a length of 0) stays degenerate.

## Not converged

17A's message gives the steps taken, how many constraints are still more than the tolerance from holding, the furthest
three with their residuals, the furthest first, and how many more; the issue lists them all. 17B adds the smallest set
found and that no conflict is certain (above). Example: a point drawn exactly between two fixed points 10 apart, 6 from
each: from y = 0 nothing in the equations points up or down, and the solve stops at a saddle with 0.5 mm left on each of
the four rows; the second certificate sees the saddle, so it is not converged, not a conflict.

## Flips

On a success, the solution is compared with the drawing by **configuration signs**: quantities whose sign tells apart the
roots of a constraint's equation, or the shape the maker drew. Each is a length (so the one tolerance applies), compared
only where it is more than the tolerance both drawn and solved:

| What | Sign | Says |
|---|---|---|
| Each arc | cross(S − c, E − c)/\|E − c\| (less or more than a half turn) | "'a' bulges the other way (it sweeps 223.6°, drawn 136.4°)" |
| Each `Coincident` of two lines' ends | cross(far₁ − joint₁, far₂ − joint₂)/longer: the turn at the corner | "the corner where 'k1' joins 'ab' and 'bc' turns the other way" (all three corners of a mirrored triangle) |
| `Horizontal`, `Vertical` of a line | its end's x (or y) less its start's | "'l' runs the other way ('h')" |
| `Parallel`, `Collinear` | dot(d₁, d₂)/\|d₂\| | "'a' and 'b' point opposite ways, drawn the same way" |
| `Perpendicular` | cross(d₁, d₂)/\|d₂\| | "'b' turns the other way from 'a'" |
| `Tangent` at end points, a line and an arc | cross(P − c, d)/\|d\| | "'t' joins 'l' and 'a' on the other side (a cusp where the drawing was smooth, or the reverse)" |
| `Tangent` at end points, two arcs | dot(P₁ − c₁, P₂ − c₂)/\|P₂ − c₂\| | the same |
| `Symmetric` about a line | the first point's side of the line | "'s' has 'p' and 'q' swapped across 'axis'" |

Tangency between curves, signed distances and angles keep their side or sense by their equations (decision 31104), so
they can't flip. One `sketching.flipped` warning lists every flip, arcs by id then constraints by id; its ids are the
entities, then the constraints concerned.

## Driven dimensions

A driven dimension has no equation (17A), so it never counts towards the rank, redundancy or a conflict: the rectangle
with a driven length of its right side and a driven diagonal is still fully constrained, with no warning, and measures
20 and √2000. Made to drive with a value that disagrees (`WithValue("rh", 25)`), it conflicts.

## What each costs

Measured on Windows x64, .NET 10, Release, in one process with every depth interleaved, 20 warm-up rounds, medians of 61,
**on a loaded machine** (other builds running: the times wander by 2× between runs; the bytes, allocated on the solving
thread, don't):

| Sketch | Solve alone | With the diagnostics | Allocated, alone → with |
|---|---|---|---|
| Rectangle (success) | 0.41 ms | 0.44 ms | 53 → 67 KB |
| Slot | 0.74 ms | 0.79 ms | 79 → 100 KB |
| L bracket | 1.15 ms | 1.24 ms | 104 → 131 KB |
| Hexagon | (too noisy to give) | | 139 → 170 KB |
| Rounded rectangle | 0.80 ms | 0.87 ms | 284 → 345 KB |
| Rectangle without its height (one freedom) | 0.068 ms | 0.082 ms | 51 → 70 KB |
| Rectangle + 80° (conflict, first certificate) | 0.27 ms | 1.35 ms | 139 → 858 KB; 17 subset solves, 104 steps |
| Triangle 3, 4, 10 (conflict, second certificate) | 0.28 ms | 1.54 ms | 181 → 1133 KB; 20 subset solves, 223 steps |
| Rounded rectangle, top 49 (conflict, 13 constraints) | 5.4 ms | 269 ms | 745 KB → 37 MB; 55 subset solves, 1507 steps |
| Point at a saddle (not converged) | 0.016 ms | 0.11 ms | 28 → 239 KB |

- **On a success:** one evaluation of the Jacobian, the basis of its rows (O(m·n²), about one damped step's QR), the
  combinations of refused rows (O(k²) each), the free coordinates (O(n²·rank), one Qᵀ product for each variable) and the
  flips (O(constraints)): about a tenth to a quarter more bytes than the solve, measured above.
- **On a failure:** the search re-solves subsets, most of the cost; each failing subset runs the solve's 100 damped steps.
  Then the first certificate, up to two solves for each member; then the second, up to 500 more damped steps and
  2·(free directions) evaluations of the Jacobian. Seconds are possible for a large sketch with a large conflict
  (inferred from the counts, not measured). It runs only on a failure (not converged or degenerate), never while a sketch solves.

**For dragging (17C):** `SketchSolver.Solve(sketch, DiagnosticsDepth.Light)` keeps the degrees of freedom, redundancy and
flips but skips the free coordinates and the search for a conflict (a failure stays 17A's); `DiagnosticsDepth.None` skips
everything (`DegreesOfFreedom` is -1). Neither changes a solved number. `DiagnosticsDepth` is internal, for 17C's dragging
API to choose.

## Threads

Nothing is shared: every part works on arrays it makes, from the immutable sketch, so solves on many threads at once give
the same diagnostics (`DiagnosticsTests.Diagnostics_on_two_threads_at_once_are_the_same`).
