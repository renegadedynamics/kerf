# Diagnostics

What a solve says about a sketch beyond its solved positions (unit 17B, made cheap and given tangency at shared points
in 17E, singular configurations and a cheaper search for a conflict in 17F; `Diagnostics/`; decisions 2500 to 2510 in
`kernel/docs/decisions.d/17b.md`, 17E's in `17e.md` and 17F's in `17f.md`): the degrees
of freedom and what can still move, redundant constraints, conflicting constraints, a solve that didn't converge, flips,
and driven dimensions. Every part follows decision 2482: only + − × ÷ and √ on the numbers, every sum in a fixed order,
every list in the order of ids (ordinal), ties broken by id. So the same sketch built in any order gives the same
diagnostics, the same ids in the same order and the same numbers to the bit
(`DiagnosticsTests.Every_diagnostic_is_the_same_in_any_order_of_building`).

## What a solve gives back

| | Where | Severity |
|---|---|---|
| Degrees of freedom | `SketchSolution.DegreesOfFreedom`, `IsFullyConstrained` | - |
| What can still move | `SketchSolution.FreeEntities`: each free entity's id and its free coordinates | - |
| Redundant constraints | `sketching.redundant`, one issue for each | warning: the sketch is solved |
| Conflicting constraints | `sketching.conflicting`, the smallest set found | error |
| Not converged | `sketching.not-converged` (17A's), completed; the fewest constraints the solver can't meet, apart, as `sketching.suspected-conflict` | error; the fewest a warning beside it |
| Unsatisfied | `sketching.unsatisfied`: every equation holds but a constraint doesn't, the other way round or outside its ends (an angle met at 210° for 30°, a point left beyond a line's ends) | error |
| Degenerate | `sketching.degenerate`: the solved geometry collapsed (a line of no length, a circle or arc of no radius, an arc whose ends meet, an ellipse of no radius), so no edge can be made of it | error |
| Flipped | `sketching.flipped`, one issue for all the flips | warning |
| Ambiguous | `sketching.ambiguous`, one issue for each pair of tangencies touching at one point (17E), and one for each set of constraints that only just hold together where curves touch (17F) | warning |
| A side chosen | `sketching.side-chosen`, one for each distance met on a side nothing was drawn on (K4) | warning |
| Another answer near | `sketching.other-answer-near`, with `SketchSolveOptions.AlternativeSolutionDistance` only, one at most (request 24) | warning |
| A line shrunk | `sketching.line-shrunk`, one for each line shrunk under a quarter of its drawn length to meet an angle drawn far from holding (K4) | warning |
| Projected geometry degenerated | `sketching.projection-degenerate`, one issue for all such entities, from every solve of the sketch: reference geometry projected end-on or edge-on (a straight edge seen end-on is a point, a circle or arc seen edge-on a line); its ids the entities (19D3) | warning |
| Driven dimensions | `SketchSolution.DrivenValues` (17A's) | - |
| A tag with nothing to be on | `sketching.tag-not-on-curve`, from `SketchSolution.ToCurve`, not the solve: one for each tag on a point no curve ends at (a center, a spline's inner control point, a point entity) or on a curve left out of the `Curve`; its ids the tag, then the point or curve (decision 3405) | warning |
| A derived point not found | `sketching.derived-point-failed`, one for each `PointBetween` whose `from` or `to` isn't on its curve once solved (within 1e-6); its id the point's; asking for the point then throws (decision 3417) | warning |

Every finding is one of Kerf's diagnostics (K4: Kerf.Sketching's own `SketchIssue` is gone). Warnings are in
`Result.Diagnostics`; an error fails the solve, as `Result.Error`, after the warnings. `SketchSolution.Diagnostics`, on a
success's solution or the one `TryGetInvalid` gives, is the same list in the same order, held with the solution. Every
diagnostic's `Ids` (`Diagnostic.Ids`) lists the constraints and entities concerned, the most concerned first, so Swarf can
colour them, and its `Values` carry the numbers a program needs (below): **nothing a program needs is only in the words**.
The message names them too, in quotes, in words a maker can read:

> The constraints 'h1', 'tilt' and 'v1' conflict: they can't all hold. Where 'h1' and 'v1' hold, 'tilt' is 6.599 mm
> from holding and can't be brought nearer without breaking them; remove or change one of them.

## The values a diagnostic carries (K4)

Read with `Diagnostic.TryGetValue(name, out double value)`, the names in `SketchValues`; lengths in millimetres:

| Code | Values |
|---|---|
| `sketching.redundant` | `equations`, how many the constraint has, and `redundant-equations`, how many of them follow from the others: fewer than all is "partly redundant", and the constraint still takes a freedom away (Swarf's request 17) |
| `sketching.ambiguous` | `within`, how far the positions where the curves touch may be from where they truly do (not where constraints cross, which can't be judged); for two tangencies at one point, also `apart`, how far apart their touching points are (request 23) |
| `sketching.other-answer-near` | `within`, the distance asked; where it can be estimated, `apart`, how far the other answer is, and `found`, 1 where a solve from the estimate reached it (so `apart` is measured), 0 where `apart` is the second-order estimate |
| `sketching.conflicting` | `residual`, how far the constraint named first is from holding where the others hold, or, for a clash of sizes, at the nearest the set comes |

The others carry none; their ids say what they concern.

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

**How it is built cheaply (17E).** 17B's basis was dense, O(m·n²), and on every solve and drag frame: 137 of a 200-line
chain's 139 ms. Now:

1. **The basis is sparse.** Each reflection is held over the variables it touches and maps its row's part outside the
   span onto one of them, its pivot (the lowest-numbered not already a pivot), rather than onto the k-th variable. Which
   variable it maps to changes the coordinates the basis is written in, never a distance from a span, so the rows
   accepted and refused, the combinations and the complement are 17B's to rounding (`RowBasisTests` compares them with
   a dense basis written as 17B's was). A row is reflected only by the reflections that reach it, those whose variables
   meet its own, then those meeting the variables they add, in the order made; the rest would add zero.
2. **The span is built in an order that keeps it sparse:** minimum degree on the rows' own graph (rows neighbours when
   they read a variable in common, ties to the lowest; `Diagnostics/RowOrdering.cs`), the order that keeps the Cholesky
   factor of J·Jᵀ, which is the basis's R, sparse. Rows many others share (lengths all equal to one line's) come last.
   It depends only on which rows read which variables, so it is kept with the sketch's structure, as 17C keeps the
   solve's pattern, and a re-solve or drag frame doesn't work it out again. This basis gives the rank, and the null
   space for the free coordinates: both are the same in any order.
3. **Which rows are refused, and so named, depends on the order**, and the rule is id order. Only rows in some dependency
   can be refused in any order: each row refused in step 2, and the accepted rows it is a combination of (by more than
   10⁻³ of ε, above rounding). A row in no dependency is accepted whatever the order, and has no part in any other row's
   combination. So the basis in id order is built over those rows alone, usually none or a handful, and names what 17B
   would. If its count of refused rows differs from step 2's (rows within ε of dependent in one order and not the
   other: only near a singular configuration), 17B's basis of every row in id order decides everything.

**Groups that share a term (17F).** Rows that all read one line's length or one arc's radius (every side equal to the
first, every radius equal to the first's, with the first's own dimension) are all neighbours of each other, so even in
minimum-degree order each reflection of the group reached the whole group: on the 200-entity profile, 3.0 of the
3.3 ms its diagnostics took per frame (measured). So the first basis takes such a group as a chain: the first row as it
is, each other less the one before it in the group (`Diagnostics/SpreadRows.cs`). The chain spans what the rows span
(each row is the first plus the differences up to it), so the rank and the free coordinates are the rows' own; the shared
term cancels exactly in each difference (the same term at the same point gives the same derivatives, bit for bit), so a
difference reads only two rows' other variables. Rows group when their first term is the same distance or the same single
variable; the chain and its order are worked out from the rows alone and kept with the structure while the rows still
group as they did. It is used only when no difference is refused or comes near it (below): then nothing is redundant and
step 3 has nothing to do. Otherwise the rows themselves are taken, as above. On the profile the diagnostics now take
about a third of a frame, where they took two thirds (the table in [dragging.md](dragging.md)).

## Degrees of freedom and what is free

**DegreesOfFreedom = n − rank**, n the variables (2 for each point, a line's start and end, an arc's centre, start and
end; a circle's centre and radius; an ellipse's centre, major axis's end and minor radius; an elliptical arc's those,
start and end), the rank the number of rows accepted. 0 is fully constrained.

**Rigid motions count.** A sketch with nothing fixed has at least 3: two translations and a rotation. A free line has 4,
a free point 2, a free circle 3, a free arc 5 (six coordinates less its equal radii), a free ellipse 5, a free elliptical
arc 7 (nine coordinates less its ends' two equations). Swarf fixes something (an origin
point) for a sketch to count down to 0.

**What is free:** the null space of the Jacobian at the solution (the motions keeping every constraint, to first order) is
the orthogonal complement of the accepted rows. A coordinate is free when some null-space motion moves it: the norm of
its unit vector's part in the complement is more than ε. An entity is free when one of its coordinates is.
`FreeEntities` lists them in the order of their ids, each with its free coordinates in the entity's order, named by point
and axis: `"p.x"` for a point entity, `"bottom.start.y"`, `"rim.center.x"`, `"rim.radius"`, and an ellipse's
`"e.major.x"` and `"e.minor"`. So the rectangle without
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
a fixed line, whose fix's y follows from the line. The counts are values too, `equations` 2 and `redundant-equations` 1,
so a program tells partly from wholly redundant without the words.

Redundancy is judged at the solution: a row is refused to first order, then tested to second order (17F; "Singular
configurations", below), so a row dependent only because curves touch there is not named redundant.

**Tangency (17E).** A tangency between curves written as a distance has a double root where they touch, and where the
constraints hold a point on both curves its row's derivative there follows from theirs, so 17B counted it redundant and
the sketch one freedom freer: Swarf's slot written with curve tangencies had 5 freedoms and four redundant tangencies,
its end-point form 1 and none. Such a tangency is now written at the shared point ([equations.md](equations.md),
"Tangency between curves that share a point"), so both forms give the same count. Other overlaps found while looking,
which are true redundancies, not double roots, and are named as such: `Collinear` with a coincident joint (one of the
joint's two equations, across the line, follows: "partly redundant"), arcs both concentric and of equal radius sharing an
end (one of the joint's equations), an inscribed circle with its radius dimensioned too.

## Singular configurations (17F)

Rank judged to first order can't tell a constraint that follows from others from one that only just holds where they do.
A point on two fixed circles of radius 5 that touch at (5, 0): at the touching point the two `On` rows' derivatives by the
point are (1, 0) and (−1, 0), dependent, so to first order the point was free up and down and the second `On` redundant;
but the circles meet nowhere else, and the point can't move. A hair off the touching point the rows aren't dependent, so
the count was right or wrong by where the solve happened to stop. The same holds of a triangle whose sides add up (10, 5
and 5: the third corner is on two circles that touch), a point at given distances from two points or curves whose circles
touch, two points on circles at their nearest. Each row, the rows refused and those within a bound of being refused, is
tested to second order (`Diagnostics/SecondOrder.cs`):

- **The test.** A refused row r is a combination Σ aₖ·rₖ of rows accepted, to first order. Moving along a direction z the
  accepted rows leave free (their null space), φ = r − Σ aₖ·rₖ changes by ½·zᵀ(∇²r − Σ aₖ∇²rₖ)z: the Hessian of the
  combination reduced to the null space. Where the dependency is structure (a third equal length, a fix that a line
  implies, angles that add up), the combination is zero near the solution as at it, and so is its reduced Hessian. Where
  it is a touching, the reduced Hessian bends: the row holds only at the point. A curvature counts when moving across the
  whole sketch would change the row by more than the tolerance: an eigenvalue above 2 × tolerance × |∇r| / extent².
  The free directions are those the rows concerned can see, the projections onto the null space of the unit vectors of
  the variables they read, so the work is small however large the sketch.
- **Touching rows aren't redundant, and the freedom is counted to second order.** The null space less the directions the
  reduced Hessians bend along (each semidefinite, so the touching keeps the point to second order): for the point on two
  circles, 0 freedoms, not 1. A warning, `sketching.ambiguous`, names the constraints concerned:

  > The constraints 'f1', 'f2', 'o1' and 'o2' only just hold together here: they meet as curves that touch, at a single
  > point, where a change smaller than the tolerance could give two such points or none. None of them is redundant, and
  > the degrees of freedom are counted for them touching; the positions where they touch are only within about 0.0007071 mm.

  A double root met within the tolerance leaves the position up to √(2 × tolerance / curvature) along the touching, which
  the message gives.
- **A hair off.** A row the first basis accepted, but whose distance from the span is within
  min(0.01, √(32 × tolerance / ρ)) of its norm, ρ the shortest length the rows measure or divide by (the bound a double
  root met within the tolerance stays inside, twice over), is tested along the one direction its independence lies in, w:
  moving along w by t changes its combination by |g|·t + ½·q·t², so it would be dependent a change of |g|²/(2|q|) away. If
  that is within the tolerance, the configuration is within the tolerance of a touching: warned as above. Its first-order
  count is already the touching's (it bends along w alone), so it changes nothing else. Sides 10, 5 and 5.0000001 are
  warned; 10, 5 and 5.000001 are an ordinary triangle. Up to 16 such rows are tested, each with a basis of the others.
- **A crossing can't be told.** Where a reduced Hessian bends both ways (P on one circle at its point nearest another, Q
  on that one at its point farthest from P, the two 20 apart: the positions keeping 20 are two curves crossing there), the
  count of a crossing isn't one number: the first-order count is given, and the warning says it can't be judged:

  > The constraints 'd', 'fa', 'fb', 'op' and 'oq' only just hold together here: their equations depend on one another at
  > this point though not near it, so the degrees of freedom and redundancy can't be judged here for certain.

Cases looked for that a maker could draw, and how they come out (`SingularConfigurationTests`):

| Case | Now | Before 17F |
|---|---|---|
| A point on two fixed circles that touch, outside or inside; on a circle and a line touching it | 0 freedoms, warned | 1 and the second `On` redundant drawn there; 0 a hair off |
| A triangle with one side fixed whose other sides add up to it (10, 5, 5; 10, 3, 7; equal sides) | 0, warned | 1 and the fix partly redundant drawn flat; 0 a hair off |
| The same triangle with nothing fixed | 3 (the rigid motions), warned | 4 and a length redundant drawn flat |
| A point at distances whose circles touch; points on two circles at their nearest | 0, warned | 1 or 2, a constraint redundant |
| Free circles of fixed radii, centres their radii's sum apart, a point on both | 3 (the pair's rigid motions), warned | 4, a radius redundant |
| 17E's three touching curves drawn exactly at the touching point | 0, 17E's warning | 1 and a tangency redundant |
| Three lines through one point with angles that add up | the last angle by id redundant (true) | the same |
| A symmetric pair on its axis; both on a free axis | 2 (1 with a point on the axis); 5, the symmetry partly redundant (true) | the same |
| Parallel and perpendicular to fixed lines that are perpendicular, on lines 10⁻³ and 10⁻⁵ long | 3, the second redundant (true) | the same |
| Parallel and perpendicular together on one pair of lines, of any length | conflicting, certified | not converged or degenerate (below) |
| A distance's saddle (the crossing above) | the first-order count, warned that it can't be judged | the count, a constraint redundant |

**What remains judged to first order:** a row further from dependent than the bound, which for features shorter than
3 µm (ρ below 32 × tolerance / 0.01²) is capped at 0.01, and rows within it past the first 16; a dependency whose
combination is zero to second order but not beyond (a touching of higher order, flatter than two circles: not met in
testing); several rows near dependent together, each tested alone against the rest; a crossing, as above; and 17E's
margin case (a row within the rank tolerance of dependent in id order but in no order the first basis takes it), as
before.

## Conflicting constraints

When the solve fails as **not converged or degenerate** (17A's codes), the diagnostics look for the smallest set of
constraints that can't all hold. (`sketching.unsatisfied`, every equation holding but a check failing, isn't searched: its
constraint is named already.)

**1. The search.** Junker's QuickXplain (2004) over the driving constraints in id order: it splits the list in halves and
keeps the parts that are needed for the failure, re-solving subsets of the sketch from the drawing, every entity kept,
the arcs' own equations always included. **It runs over a few constraints first (17F):** those the failed solve left more
than the tolerance from holding, among which least squares spread the error of a conflict, with the constraints reading
a variable theirs read, a ring at a time (up to three rings), until they fail on their own. QuickXplain's set within a
failing set that holds the set it would find within all the constraints is that set (it finds the conflict whose members
come latest by id least, its "preferred" conflict, and that is the same within any set that holds it), and within the few
every subset solved is small, where within all of them most of the sketch is solved each time. A subset solved alone from
the drawing can fail where the solve would meet it among more constraints, so the set found among the few is reported
only if a certificate holds (below); if not, or no few fail, the search runs over every constraint as before. A set solved
from the drawing gives its verdict once and is remembered for the rest of the search, and each subset is made at once
rather than by removing the others one at a time. A subset fails when its equations don't converge or its geometry collapses (a
line of no length, as 17A judges it); the checks after the equations (an angle's sense, within ends) aren't judged, since
a conflict is of equations. The result is minimal: it fails, and without any one of its members it solves. It takes about
2k·log₂(n/k) + 2k solves for k constraints in conflict among n.

The search only proposes. **A set is reported as conflicting only when one of two certificates holds:**

**2. First certificate: a member that can't be brought nearer.** For each member c in id order: solve the others (from the
drawing); where they hold, is some row of c unsatisfied (more than the tolerance) and dependent on their rows (by the
rank tolerance)? Then no motion keeping them changes c, to first order. To make sure the point isn't a singular one (three
points in a line, where distances' rows are dependent by accident), the others are solved again from a second start:
their solution moved by 10⁻³ of the extent along a generic combination of their free directions (fixed weights,
1 + frac(k·0.618…), of alternating sign), and c must be dependent and unsatisfied there too. A row with no first-order part at all (its gradient would move it by no more
than the tolerance across the sketch; 17F) counts as dependent: perpendicular, where parallel holds, is at its extremum,
its gradient rounding, and before 17F the direction of that rounding was judged, so parallel and perpendicular together
on one pair were never certified (not converged, or degenerate). A row that is one angle term,
|u|·sin(φ − θ) (parallel, perpendicular, an angle, a sweep, tangency at end points), is judged divided by |u|, as
sin(φ − θ), a function of the directions alone, so that shrinking u to nothing doesn't count as bringing it nearer. The
first member certified is named first; the message gives its residual where the others hold, and the diagnostic carries
it as `residual`. A conflict of one constraint alone, with no others to hold first, says so: "The constraint 'p' can't
hold: it is 30 mm from holding and can't be brought nearer; remove or change it." (before K4, "Where  hold, …", the list
of the others empty; Swarf's request 18, where the one constraint was a perpendicular between lines drawn parallel,
which can hold: each subset is now solved with an angle drawn far from holding turned to hold when it fails
([solver.md](solver.md), "A turned start"), so a set that only collapsed a line isn't a conflict).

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

**4. Neither:** 17A's failure stands, its ids the constraints still unmet, and the smallest set the search found is a
warning of its own beside it, `sketching.suspected-conflict`, whose ids are that set in the order of ids (K4, Swarf's
request 28; it was a sentence added to the error's message, and its ids added to the error's after those unmet, told
apart only by the words):

> 'da', 'db', 'fa' and 'fb' are the fewest constraints the solver can't meet together, but no conflict among them is
> certain: they may have a solution it didn't reach from the drawing.

A degenerate failure caused by one constraint alone (a length of 0) stays degenerate.

**Projected geometry (19D3).** Reference geometry is held by rows of its own, belonging to the entity as an arc's equation
does, so the search keeps them in every subset, as it keeps the arcs', and a certificate counts them with the others'
rows. A set whose rows read reference geometry names it, after the constraints, as a conflict with fixes names the fixes:
"The constraint 'd' conflicts with the projected geometry 'corner' and 'front', which doesn't move: they can't all hold.
Where the projected geometry stays, 'd' is 5 mm from holding and can't be brought nearer; remove or change 'd'." (a
distance of 25 from a projected corner to a projected edge 30 away). The issue's ids are the constraints, the one that
can't be met first, then the reference geometry by id. A constraint that follows from reference geometry alone (a `Fix`
of it, `Horizontal` on a projected horizontal edge) is redundant, as one following from fixes is.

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
| Each elliptical arc | the same, c its ellipse's centre | "'ea' bulges the other way (more or less than half its ellipse, the reverse of the drawing)" |
| Each ellipse and elliptical arc | its major radius less its minor (19D1) | "'e' has its minor radius the larger, drawn the smaller: its major axis is now its minor" |
| Each `Coincident` of two lines' ends | cross(far₁ − joint₁, far₂ − joint₂)/longer: the turn at the corner | "the corner where 'k1' joins 'ab' and 'bc' turns the other way" (all three corners of a mirrored triangle) |
| `Horizontal`, `Vertical` of a line (or an ellipse's major axis, from its centre to `id.major`) | its end's x (or y) less its start's | "'l' runs the other way ('h')" |
| `Parallel`, `Collinear` | dot(d₁, d₂)/\|d₂\| | "'a' and 'b' point opposite ways, drawn the same way" |
| `Perpendicular` | cross(d₁, d₂)/\|d₂\| | "'b' turns the other way from 'a'" |
| `Tangent` at end points, a line and an arc | cross(P − c, d)/\|d\| (for an elliptical arc, its normal w there for P − c) | "'t' joins 'l' and 'a' on the other side (a cusp where the drawing was smooth, or the reverse)" |
| `Tangent` at end points, two arcs | dot(P₁ − c₁, P₂ − c₂)/\|P₂ − c₂\| (the same) | the same |
| `Tangent` at end points, a spline (19D2) | its end leg l, in the curve's direction, with a line, dot(d, l)/\|l\|; an arc, cross(P − c, l)/\|l\| (an elliptical arc's normal w for P − c); another spline's end leg v, dot(v, l)/\|l\| | the same |
| `Symmetric` about a line | the first point's side of the line | "'s' has 'p' and 'q' swapped across 'axis'" |

Tangency between curves, signed distances and angles keep their side or sense by their equations (decision 2486), so
they can't flip. One `sketching.flipped` warning lists every flip, arcs by id then constraints by id; its ids are the
entities, then the constraints concerned.

## Ambiguous (17E)

(17F's singular configurations, above, also warn with this code, in words of their own; where both find the same
tangencies, 17E's warning is given.)

Two tangencies between curves written as distances (no point held where they touch), touching a curve they share at the
same point: a circle inside another, both tangent to a line at the point where they touch each other; or a line touching
two circles at the point where they touch. Each distance has a double root there and, together, their rows are dependent
(in the first example each is the other's negative), although both are needed: the only position is isolated, not free.
So the degrees of freedom and redundancy, judged to first order, can't be trusted there (with the solve stopping a hair
off the double root, the count happened to be right; exactly on it, it wouldn't be), and the equations met within the
tolerance leave the touching points up to about √(2 × tolerance × extent) from where they should be (10⁻⁴ mm in the
example). The solve succeeds, with one warning for each such pair:

> 't1' and 't2' touch 'k2' at the same point (0.0001534 mm apart), though no point is held there: the degrees of freedom
> and redundancy can't be judged there for certain, and the curves' positions there are only within about 0.002 mm. If
> they are meant to touch at one point, add a point there on each curve (On), and the tangencies are written at it.

Its ids are the two tangencies, then the curves by id. "The same point" is within twice √(2 × tolerance × extent), how far
a double root met within the tolerance can leave each. The advice works: with a point `On` all three curves, both
tangencies are written at it, the position is exact and nothing is ambiguous (one of the equations is then truly
redundant). Only tangencies are looked for: other singular configurations (three points in a line, two distances' rows
dependent by accident) remain judged to first order, as 17B left them. (17F tests every dependency to second order:
"Singular configurations", above.)

## Another answer near (Swarf's request 24)

A sketch's equations can have answers close together: a hole 5.000001 mm from an edge's start and 5 mm from the edge has
two, 0.006 mm apart, and a program following geometry step by step can step onto either with nothing said. Only within
the tolerance does 17F's `sketching.ambiguous` see it. With **`SketchSolveOptions.AlternativeSolutionDistance`** set to a distance
d (Swarf sets 0.01 mm), a success also says, `sketching.other-answer-near`, where the solve can't rule out another
answer within d. **With the option off (0, the default), nothing is said about other answers beyond
`sketching.ambiguous`.** It is not judged on a failure, nor with `Diagnose` false.

- **The distance** between two answers is that between their vectors of coordinates (every point's x and y, every
  radius): the solver's own measure of nearest.
- **"None within d" is said only where it is proved.** J is the Jacobian of the rows accepted (a redundant row adds no
  answer), every variable a row holds alone (a fix, a dimensioned radius) taken out as a constant. L bounds how fast J
  can change anywhere within d of the solution: each row's Hessian is bounded over that whole ball, term by term (below),
  and L = √(max over variables of Σ Bᵢ² over the rows reading it), so ‖J(y) − J(x)‖ ≤ L·|y − x| for every y within d.
  - The answer is met only within the tolerance, so the exact answer x* is placed first. The variables held are set
    exactly where their rows hold them (x'), and everything (J, the residual, the bounds over the ball) is worked out at
    x', the free variables' bounds covering every step from there. By Kantorovich's theorem from x' (its form for a
    Jacobian of full row rank where there are freedoms) x* is within δ₀ = ε = 2|r(x')|/s₀ of x', valid where
    L·|r(x')| ≤ ½s₀², s₀ = c·L(d)·d; L is taken over the ball of radius d + δ₀ about x'.
  - With no freedoms (c = ½): if every singular value of J is more than L·(d/2 + δ₀), the mean of J along the segment
    from x* to any point within d differs from J(x') by less than that, so stays invertible, and r(y) = J̄·(y − x*) ≠ 0:
    no other answer within d.
  - With freedoms (c = 3/2): if every one is more than L·(3d/2 + δ₀), no other sheet of answers comes within d. At the
    point y of another sheet nearest x*, δ = x* − y is normal to the sheet, so in the rows of J(y);
    0 = r(x*) − r(y) = J(y)·δ + R with |R| ≤ ½L|δ|², while |J(y)·δ| ≥ (σ − L·(d + δ₀))·|δ| (Weyl), which is more. So
    every answer within d is on x*'s own sheet: no other answer within d, as with no freedoms.
- **Every term's curvature, bounded over the ball.** A term is a function of one or two derived vectors u and v,
  combinations of points; moving the variables by δ moves each by at most ‖C‖·|δ|, ‖C‖ the root of the larger axis's sum
  of squared coefficients over the variables not held. So within d, |v| ≥ |v₀| − ‖C_v‖·d and |u| ≤ |u₀| + ‖C_u‖·d.
  - A distance c·|v|: its Hessian is c(I − v̂v̂ᵀ)/|v|, bounded by |c|·‖C_v‖²/|v|min.
  - A point from a line, an angle (a parallel, perpendicular, angle, sweep, tangency at ends) and a bisector are
    uᵀMv/|v| with ‖M‖ = 1 (an angle's √(c² + s²) = 1): h_uv = M/|v| − (Mv)vᵀ/|v|³, at most 2/|v|; h_vv at most 4|u|/|v|²; h_uu = 0. Bounded by
    2‖C_u‖‖C_v‖·2/|v|min + ‖C_v‖²·4|u|max/|v|min².
  - An offset's unit term c·dot(w, v)/|v|: at most 4|c|/|v|², so 4|c|·‖C_v‖²/|v|min².
  - A point on a spline, and an ellipse's terms, have no bound worked out: unless every variable they read is held, it
    **can't be judged**, and the warning says so, naming the constraint. So, too, where |v|min isn't more than zero (the
    distance could bring a length the equations divide by to nothing).
- **The singular values are counted, never estimated.** An estimate by iteration is an upper bound, which errs towards
  "far". The LDLᵀ of J·Jᵀ − s²I (the rows' minimum-degree order, no pivoting) has every pivot positive exactly when every
  singular value is more than s. Its rounding is allowed for: the factor is exact for a matrix within
  |ΔA| ≤ γ₃ₘ·(|A| + |L|·|D|·|L|ᵀ) (Higham, *Accuracy and Stability of Numerical Algorithms*, theorem 9.3, as for LU).
  Silence is read only from a definite factor, every pivot positive, whose |L|·D·|L|ᵀ is at most the scale elementwise,
  so ‖ΔA‖₂ ≤ 3m²·u·2·scale, and the shift is raised by 4m²·u·101·scale; an indefinite factor's error is bounded only by
  about m times its growth, max over k of |Dₖ|·(1 + Σᵢ Lᵢₖ²), and one whose growth passes 100 times the largest
  diagonal is no factor.
  Pivoting (Bunch–Kaufman) would bound the growth but break the sparse pattern and the fixed order; tracking it keeps
  both and rules nothing out where it fails.
- **Where it isn't ruled out**, the warning says so, with a guide to where another answer may be: the weakest combination
  of rows a (inverse iteration on J·Jᵀ, eight steps from fixed weights), its direction w = Jᵀa/σ, and along it the
  combination σ·t + ½q·t², q = Σ aₖ·wᵀHₖw, whose other root is 2σ/|q| away. With no freedoms the solve is run from
  there; if it reaches an answer, the distance is measured (`found` 1). If that is within d, the warning says another
  answer lies there; if not, that it found only that one and there may be others nearer. Where q is about 0 (lines
  crossing at a hair's angle) there's no estimate. The warning names the weakest combination's constraints (weights
  within a tenth of the largest), then the entities w moves:

  > Another answer of the sketch lies 0.006325 mm from this one (found by solving from there), within the 0.01 mm asked:
  > 'd1' and 'd2' only just tell them apart, so a small change could give the other. Move them further apart, or
  > dimension the position directly.

- **How sharp:** on the request's case (a point on a circle of radius R about a fixed point, and on a fixed line, answers
  2a apart), the least singular value is about a/(R√2) and L = 1/(R − d), so at 0.01 mm 5.000001 mm from the edge's start
  (0.0063 apart) is warned and 5.00001 (0.02 apart) isn't; answers under about 1.4·d apart are always warned. It isn't
  given where `sketching.ambiguous` already names the same constraints.
- **What it can't prove:** a long flexible chain or profile has singular values well under L·(d/2 + δ₀) though nothing else is
  near (its weak directions barely bend its equations), and the proof above doesn't reach them: they are warned. Of
  Swarf's timing sketches at 0.01 mm, those of 10 entities and every grid are silent; the chains of 50 and 200 (least
  singular values about 0.0011 and 0.00007, where about 0.0034 is needed) and the profiles of 50 and 200 (about 0.00014
  and 0.00028, where about 0.036 and 0.071 are needed) can't rule another answer out, and say so. A proof that reaches
  them (the weak directions found, their subspace bounded by its residual and a certified gap, the curvature over them
  bounded over the ball to third order) is not attempted here.
- **Cost**, measured 3 December 2026 on the owner's laptop (Apple silicon, .NET 10, Release, a warm solve of the solved
  sketch, medians of 15 interleaved with the option off, **on a loaded machine**; the bytes are exact):

  | Sketch | Off | With 0.01 mm |
  |---|---|---|
  | The request's hole (warned: one solve more) | 0.018 ms, 26 KB | 0.030 ms, 44 KB |
  | The same hole 6 mm from the start | 0.013 ms, 19 KB | 0.017 ms, 27 KB |
  | Chain of 10, 50, 200 | 0.069, 0.43, 1.7 ms | 0.12, 0.97, 4.0 ms |
  | Grid of 10, 50, 200 | 0.057, 0.29, 2.1 ms | 0.084, 0.46, 3.2 ms |
  | Profile of 10, 50, 200 (every side equal to the first: a dense factor) | 0.17, 0.98, 2.5 ms | 0.36, 9.7, 21 ms |

## A side chosen (K4)

A distance from a point or a line to a line, a horizontal or vertical distance, a tangency of a line and a circle, arc
or ellipse written as a distance, and a tangency of circles one inside the other keep the side they were drawn on
([equations.md](equations.md): "s as drawn"). Drawn on neither, within the tolerance (the point on the line, the
circle's centre on the line, the points level for a vertical distance, the circles the same size), with a distance asked
that isn't zero, there is no side to keep: either is as near, and the solve took the one its sign rule gives. It says so,
`sketching.side-chosen`, one warning for each such constraint, its ids the constraint and then the entities it concerns
(Swarf's request 25: a point held on a plate's left edge by a distance of 0, then given 5, landed 5 outside the plate,
with nothing said):

> 'd' is met on a side the solve chose: 'p' was drawn on the line of 'left', so neither side was nearer. If it is meant
> to be on the other side, draw it a little way off on that side.

Solved again from the solution, the geometry is drawn on a side, which is kept, and nothing more is said. A tangency of a
line and a circle written at a shared point keeps its side by a check after the equations (17E); drawn on neither, there
is no check, and the same warning is given.

## A line shrunk, and a line collapsed (K4)

An angle's row, |u|·sin(φ − θ), is met as surely by shrinking a line as by turning it, and the solve finds the solution
nearest the drawing, so an angle drawn far from holding is often met by shrinking ([solver.md](solver.md), "A turned
start"). Two rules follow, each judged on the lines a parallel, perpendicular, collinear, angle, horizontal or vertical
reads, a line sized by a `Length` of its own excepted:

- **Collapsed:** left under 10⁻³ mm (where the tolerance holds its angle only to about 10⁻⁴ radian) and under a
  hundredth of its drawn length, the line has collapsed: `sketching.degenerate`, "'l2' is a line the solve could leave
  only 1.547E-07 mm long (drawn 14.88 mm), too short to hold its angle". A line of 10⁻⁷ mm meets any angle, so before K4
  two angles that contradicted each other solved. A turned start that collapses one isn't taken. The search for a
  conflict doesn't count such a subset as failing: a subset of the constraints is often met nearest the drawing by
  shrinking a line that all of them would turn, and counting it led the search to sets that can hold.
- **Shrunk:** where such a row was drawn more than 45° from holding, and a success left its line under a quarter of its
  drawn length, `sketching.line-shrunk` names the line and the constraints, carrying `drawn-length` and `length` (two
  free lines 30 long drawn 0.001° off parallel and made perpendicular):

  > 'a' has shrunk from 30 mm as drawn to 2.811 mm to meet 'p', drawn more than 45° from holding: the nearest way was to
  > shrink the line rather than turn it. If it is meant to keep its length, give it a Length, or draw it nearer the angle.

  It is judged after the solve and changes no number. In a corpus of 1,912 sketches it fired on none of the classic,
  timing, spline or starter sketches.

## Driven dimensions

A driven dimension has no equation (17A), so it never counts towards the rank, redundancy or a conflict: the rectangle
with a driven length of its right side and a driven diagonal is still fully constrained, with no warning, and measures
20 and √2000. Made to drive with a value that disagrees (`WithValue("rh", 25)`), it conflicts.

## What each costs

Measured for 17B (its dense solver and basis) on Windows x64, .NET 10, Release, in one process with every depth
interleaved, 20 warm-up rounds, medians of 61, **on a loaded machine** (other builds running: the times wander by 2×
between runs; the bytes, allocated on the solving thread, don't); the failures as they cost since 17F follow the table:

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

- **On a success:** one evaluation of the Jacobian, the basis of its rows, the combinations of refused rows (O(k²) each),
  the free coordinates and the flips (O(constraints)): about a tenth to a quarter more bytes than the solve, measured
  above. Since 17E the basis is sparse (above): for 200 entities, under half to three quarters of the solve's own
  allocation, and 0.5 to 4 ms on the desktop where 17B's took over a hundred; below. The free
  coordinates are the norms of each variable's part in the complement, summed over the complement's orthonormal vectors
  (one projection each), so they cost little when few are free.
- **On a failure:** the search re-solves subsets, most of the cost; each failing subset runs the solve's 100 damped steps.
  Then the first certificate, up to two solves for each member; then the second, up to 500 more damped steps and
  2·(free directions the set's rows see) evaluations of their gradient. It runs only on a failure (not converged or
  degenerate), never while a sketch solves, nor in a drag frame.

**Failures, main's code (17E's) against 17F's (unit 17F):** measured 16 November 2026 on the desktop (Windows 11 x64,
.NET 10, Release, `DOTNET_TieredCompilation=0`), **on a loaded machine**, the two builds' processes run alternately twice
(`kerf-tools/work/bench17f/run17f.sh`), two warm-up solves, medians of 15 (5 at 200 entities); the bytes are exact. The
solve alone (`Diagnose = false`) is unchanged, so it is given once. The sets named are the same.

| Failure | Solve alone | Diagnosed, 17E | Diagnosed, 17F |
|---|---|---|---|
| Rectangle + 80° (conflict, first certificate) | 0.03 ms, 35 KB | 0.33 ms, 495 KB | 0.15 ms, 211 KB |
| Triangle 3, 4, 10 (conflict, second certificate) | 0.04 ms, 35 KB | 0.44 ms, 613 KB | 0.28 to 0.32 ms, 386 KB |
| Rounded rectangle, top 49 (conflict, 13 constraints) | 0.11 ms, 78 KB | 6.1 ms, 5.8 MB | 2.9 to 3.1 ms, 3.1 MB |
| Point at a saddle (not converged) | 0.008 ms, 13 KB | 0.095 ms, 225 KB | 0.088 ms, 204 KB |
| Chain of 200, a length 12 where it is 11 | 1.8 ms, 1.4 MB | 29 ms, 61 MB | 2.6 ms, 3.4 MB |
| Grid of 200, a cell's top 20 where its bottom is 10 | 1.0 ms, 1.2 MB | 310 to 327 ms, 281 MB | 8.9 ms, 21 MB |
| Profile of 200, a side 11 where all are 10 | 4.3 to 7.0 ms, 1.9 MB | 194 to 197 ms, 147 MB | 12 to 13 ms, 8.5 MB |

Where 17E's went, measured by counting on the rounded rectangle and the 200-entity sketches: 23 to 91 subset solves,
over most of the sketch each, a seventh (the rounded rectangle) to two thirds (the chain, the grid) of their time in
making each subset by removing the other constraints one at a time (a copy of the list each time), the rest in solving; and on the grid most of the time in the
second certificate's reduced Hessian, built over every free direction of the whole sketch (700 of them) where the set's
rows see a few dozen. 17F's search runs over the few constraints the failed solve left unsatisfied (2 to 15 here, with
one ring of neighbours on the grid), makes each subset at once, remembers verdicts and builds the certificates over the
directions the rows see, each change keeping the answer (above). 17B's 269 ms and 37 MB for the rounded rectangle were
its dense solver's; 17C's sparse solve had brought them to 6 ms and 6 MB.

**For dragging:** a drag frame (17C's `Solve(SketchSolveOptions)` with a drag) is diagnosed at the internal
`DiagnosticsDepth.Light`: since 17E, everything a solve has (degrees of freedom, free entities, redundancy, ambiguity,
flips) but the search for a conflict, so a failed frame stays 17A's failure. `SketchSolveOptions.Diagnose = false` skips
everything (`DiagnosticsDepth.None`: `DegreesOfFreedom` is -1, no free entities, no warnings), for any solve. Neither
changes a solved number. What Swarf should call when is in [dragging.md](dragging.md).

**With the diagnostics, at 200 entities (17E):** a solve's diagnostics allocate 0.44 to 0.77 times what the solve does
(`DiagnosticsSpeedTests`; 17B's: 17 times, 18 MB, for Swarf's chain of 200 lines), and take a third to two thirds of a
re-solve or drag frame on the desktop (Swarf's chain: 0.6 of 2.1 ms; the profile: 3.9 of 6.1 ms). Every case's times,
main's code against 17E's, desktop and browser, are in [dragging.md](dragging.md), "How fast, with the diagnostics".
Since 17F the profile's take about a third (1.2 to 1.4 ms of a 3.5 to 3.6 ms frame), the group of rows equal to the first
taken as a chain (above).

## Threads

Nothing is shared: every part works on arrays it makes, from the immutable sketch, so solves on many threads at once give
the same diagnostics (`DiagnosticsTests.Diagnostics_on_two_threads_at_once_are_the_same`).
