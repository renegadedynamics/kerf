# The equations

Every constraint becomes one or more residual equations, r = 0, each a length in millimetres, so one tolerance
([solver.md](solver.md)) means the same for all of them. They use only + − × ÷ and √ ([determinism.md](determinism.md));
angles are kept as cross and dot products of directions. The derivatives are analytic (`Solving/Equations.cs`), checked
against central differences for every kind of row by `NumericsTests`.

Notation: for vectors u, v in the plane, cross(u, v) = uₓv_y − u_yvₓ and dot(u, v) = uₓvₓ + u_yv_y. A line has start A
and end B, d = B − A; a circle or arc has centre c and radius r (a circle's own variable; an arc's |S − c|, S its
start, E its end). P and Q are points. "s, as drawn" is +1 or −1, fixed from the drawn positions (+1 at zero): the side
a constraint keeps.

## The terms

Each row is a sum of up to three terms and a constant:

| Term | Value |
|---|---|
| Linear | Σ cᵢ·xᵢ over up to three coordinates |
| Distance | k·\|Q − P\| |
| Point–line | s·cross(B − A, X − A)/\|B − A\|, X a point or the middle of two: X's signed distance from the line AB |
| Angle | (cos θ·cross(u, v) − sin θ·dot(u, v))/\|v\|, u = B₁ − A₁, v = B₂ − A₂: \|u\|·sin(φ − θ), φ the angle from u to v |
| Bisector | dot(P − (S + E)/2, S − E)/\|S − E\|: P's signed distance from the perpendicular bisector of SE |
| Spline point | Σₖ Nₖ(t)·Qₖ, one coordinate of a spline's point at its parameter t, itself a variable (below) |

Where a term divides by a length that is zero (a line of no length), it and its derivatives are taken as zero; the
solve then reports the geometry degenerate, as a zero-length line can't be anything else.

## Each constraint's rows

| Constraint | Rows |
|---|---|
| An arc's own equation (under the arc's id) | \|S − c\| − \|E − c\| |
| Coincident(P, Q) | Pₓ − Qₓ; P_y − Q_y |
| On(P, line) | cross(d, P − A)/\|d\| |
| On(P, circle or arc) | \|P − c\| − r |
| Horizontal(line) / (P, Q) | B_y − A_y / Q_y − P_y |
| Vertical(line) / (P, Q) | Bₓ − Aₓ / Qₓ − Pₓ |
| Parallel(L₁, L₂) | cross(d₁, d₂)/\|d₂\| (= \|d₁\|·sin φ) |
| Perpendicular(L₁, L₂) | −dot(d₁, d₂)/\|d₂\| (= −\|d₁\|·cos φ) |
| Collinear(L₁, L₂) | cross(d₁, d₂)/\|d₂\|; cross(d₂, A₁ − A₂)/\|d₂\| (L₁'s start on L₂'s line) |
| Tangent(line, circle or arc) | s·cross(d, c − A)/\|d\| − r, s as drawn; at a shared point P, −dot(P − c, d)/\|d\| (below) |
| Tangent(K₁, K₂), outside each other | \|c₂ − c₁\| − r₁ − r₂; at a shared point, cross(P₁ − c₁, P₂ − c₂)/\|P₂ − c₂\| |
| Tangent(K₁, K₂), one inside the other | \|c₂ − c₁\| − s·(r₁ − r₂), s the sign of r₁ − r₂ as drawn; at a shared point, as outside |
| Tangent(line end, arc end P) | −dot(P − c, d)/\|d\| |
| Tangent(arc end P₁, arc end P₂) | cross(P₁ − c₁, P₂ − c₂)/\|P₂ − c₂\| |
| Tangent(spline end, line end) | cross(d, w)/\|w\|, w the spline's end leg (below) |
| Tangent(spline end, arc end P) | −dot(P − c, w)/\|w\| |
| Tangent(spline end, elliptical arc end P) | −dot(n, w)/\|w\|, n the ellipse's normal at P (its w in "Ellipses", below) |
| Tangent(spline end, spline end) | cross(w₂, w₁)/\|w₁\| |
| Equal(L₁, L₂) | \|d₁\| − \|d₂\| |
| Equal(K₁, K₂) | r₁ − r₂ |
| Concentric(K₁, K₂) | c₁ₓ − c₂ₓ; c₁_y − c₂_y |
| Midpoint(P, line) | Pₓ − Aₓ/2 − Bₓ/2; P_y − A_y/2 − B_y/2 |
| Midpoint(P, arc) | \|P − c\| − \|S − c\|; dot(P − (S + E)/2, S − E)/\|S − E\| |
| Symmetric(P, Q, line) | cross(d, (P + Q)/2 − A)/\|d\|; −dot(Q − P, d)/\|d\| |
| Symmetric(P, Q, point M) | Pₓ/2 + Qₓ/2 − Mₓ; P_y/2 + Q_y/2 − M_y |
| Fix(point) at (x₀, y₀) | Pₓ − x₀; P_y − y₀ |
| Fix(line) | both its points, as above |
| Fix(circle) | its centre, as above; r − r₀ |
| Fix(spline) | each control point, as above |
| On(P, spline) | Σₖ Nₖ(t)·Qₖₓ − Pₓ; Σₖ Nₖ(t)·Qₖ_y − P_y, t the point's parameter (below) |
| Fix(arc) | its centre and start, as above; and its end along the arc's tangent there, t·E − t·E₀ with t = perp(E₀ − c₀)/\|E₀ − c₀\|: the arc's own equation holds the rest, so the fix is as many equations as the arc's freedoms |
| Distance(P, Q) = v | \|Q − P\| − v; for v = 0, a coincidence's two rows (below) |
| Distance(P, line) = v | s·cross(d, P − A)/\|d\| − v, s as drawn |
| Distance(L₁, L₂) = v | s·cross(d₂, A₁ − A₂)/\|d₂\| − v, s as drawn |
| HorizontalDistance(P, Q) = v | s·(Qₓ − Pₓ) − v, s as drawn |
| VerticalDistance(P, Q) = v | s·(Q_y − P_y) − v, s as drawn |
| Length(L) = v | \|d\| − v |
| Radius(K) = v | r − v |
| Diameter(K) = v | r − v/2 |
| Angle(L₁, L₂) = θ | (cos θ·cross(d₁, d₂) − sin θ·dot(d₁, d₂))/\|d₂\| |
| Sweep(arc) = θ | (cos θ·cross(S − c, E − c) − sin θ·dot(S − c, E − c))/\|E − c\| |

cos θ and sin θ are Kerf's own, from the value in degrees, exact at multiples of 90° ([determinism.md](determinism.md)).
Driven dimensions have no rows.

## Splines

A spline (unit 19D2) of control points Q₀ … Qₙ₋₁ and degree p is C(t) = Σₖ Nₖ(t)·Qₖ, the Nₖ its B-spline basis on the
clamped uniform knots u = 0, …, 0, 1, 2, …, s − 1, s, …, s (0 and s = n − p each p + 1 times): whole numbers, exact. The
basis is the Cox–de Boor recursion, Nᵢ,₀ = 1 on its span and

&nbsp;&nbsp;&nbsp;&nbsp;Nᵢ,d(t) = (t − uᵢ)/(uᵢ₊d − uᵢ)·Nᵢ,d−1(t) + (uᵢ₊d₊₁ − t)/(uᵢ₊d₊₁ − uᵢ₊₁)·Nᵢ₊₁,d−1(t),

a term dropped where its knots coincide; its derivatives N′ᵢ,d = d·(Nᵢ,d−1/(uᵢ₊d − uᵢ) − Nᵢ₊₁,d−1/(uᵢ₊d₊₁ − uᵢ₊₁)),
twice for the second. Only + − × ÷, in the order written, and only the p + 1 functions of t's span, found by `Math.Floor`
(exact): t in [k, k + 1) is span k, and before 0 or from s on the first or last span's polynomial is carried on, so a
row stays smooth while a solve passes the ends. Clamped, C(0) = Q₀, C(s) = Qₙ₋₁, and the curve leaves Q₀ along Q₁ − Q₀
and arrives at Qₙ₋₁ along Qₙ₋₁ − Qₙ₋₂: the **end legs**, w = Q₁ − Q₀ at the start and Qₙ₋₁ − Qₙ₋₂ at the end, the
directions a tangency at an end is written with. The rows are those of a line along w: parallel to a line, perpendicular
to an arc's radius at its end, parallel to the other spline's leg, each a length (|d|·sin, r·cos, |w₂|·sin); along an
elliptical arc's tangent at its end, the line's row with the ellipse's normal there for the radius ("Ellipses", below).

**A point on a spline** has a parameter t of its own: a variable after every entity's coordinates, one for each `On` of
a point and a spline, in the order of the constraints' ids, so the variables don't depend on the order the sketch was
built in. Its rows are C(t) − P, a coordinate each, linear in the control points and the point; by t they have
C′(t), and their second derivatives are C″(t) by t twice and N′ₖ(t) by t and Qₖ, none between coordinates. Each row reads
every control point's coordinate on its axis, whichever span t is in, so its pattern doesn't depend on t. t starts at
the drawn point's nearest point on the drawn spline: the nearest of 16 samples in each span, then up to eight Newton
steps on (C(t) − P)·C′(t) = 0 within [0, s]. In the nearest-point phase t is one more coordinate of the distance
measured from the start, a unit of t (one span) counting as a millimetre: for spans of the usual few millimetres or more
it changes little which nearest solution is found, and keeps every variable's weight 1 (decision 2595).

## Ellipses

An ellipse is its centre C, the end M of its major axis and its minor radius b, a variable; m = M − C, a = |m|. A point
P is seen in the ellipse's own frame through s = dot(P − C, m) and t = cross(m, P − C), which are a·X and a·Y for X and
Y its coordinates along the major and minor axes, and **in the frame stretched along the minor axis by a/b, where the
ellipse is the circle of radius a about the origin**, as P' = (s/a, t/b). An affine stretch keeps lines lines and
tangency tangency, so the circle's rows carry over in that frame. The ellipse's **normal** at P, scaled so that it is
P − c on a circle, is w = (s/a²)·m + (t/b²)·m⊥, m⊥ = (−m_y, m_x). No trigonometry: + − × ÷ and √ alone.

| Constraint | Rows |
|---|---|
| An elliptical arc's own equations (under its id) | \|S'\| − a; \|E'\| − a (its start and end on its ellipse) |
| On(P, ellipse or elliptical arc) | \|P'\| − a = √(s²/a² + t²/b²) − a |
| Tangent(line, ellipse) | s·cross(A', B')/\|B' − A'\| − a, s as drawn: the centre a from the line in the stretched frame; at a shared point P, −dot(w, d)/\|d\| |
| Tangent(line end, elliptical arc end P) | −dot(w, d)/\|d\| |
| Tangent(elliptical arc end P₁, arc or elliptical arc end P₂) | cross(w₁, w₂)/\|w₂\|, w₂ = P₂ − c₂ for an arc |
| Tangent(ellipse, circle, arc or ellipse) | at a point the constraints hold on both, cross(w₁, w₂)/\|w₂\|, the ellipse first; with none, no row, and the solve fails (below) |
| Concentric | C₁ₓ − C₂ₓ; C₁_y − C₂_y, as for circles |
| Midpoint(P, elliptical arc) | \|P'\| − a; dot(P' − (S' + E')/2, S' − E')/\|S' − E'\|: P on the ellipse and on the bisector of the chord in the stretched frame, which is the line from the centre through the chord's middle |
| Horizontal, Vertical, Parallel, Perpendicular, Collinear, Angle, Symmetric about it | as for a line from C to M |
| Fix(ellipse) | its centre and major axis's end, as points; b − b₀ |
| Fix(elliptical arc) | its ellipse, as above; its start and its end each along the ellipse's tangent there, t·S − t·S₀ with t = perp(w₀)/\|w₀\|: the arc's own equations hold the rest, so the fix is seven equations, the arc's freedoms |
| MajorRadius(ellipse) = v | \|M − C\| − v |
| MinorRadius(ellipse) = v | b − v |

For a circle (b = a) each row is the circle's: \|P'\| − a is \|P − c\| − r, and w is P − c. **The point-on row is a
length at least the distance from P to the ellipse,** to first order, when b ≤ a (its gradient there is a·|∇ρ|, ρ =
|P'|/a, which is at least 1 on the ellipse), so a residual within the tolerance leaves P within the tolerance of it.
Where an ellipse has no axis (M = C) or no minor radius, its rows and their derivatives are taken as zero, as a line's
of no length are, and the solve reports it degenerate.

The derivatives, first and second, are taken by forward differentiation in the same operations (`Numerics/Jet.cs`;
[determinism.md](determinism.md)).

**Checks:** a tangency of a line and an ellipse written at a shared point keeps the centre on the side of the line
drawn, s·cross(d, C − A) > 0, as for a circle (the centre is inside the ellipse); one of an ellipse and a curve at a
shared point keeps them outside each other or one inside the other, as drawn, by the sign of dot(w₁, w₂) (negative
outside). A tangency of an ellipse and a circle, arc or ellipse with no point held on both has no row: no equation of
+ − × ÷ and √ says where they touch (the distance from a point to an ellipse is a root of a quartic), so it never holds,
and the solve fails, `sketching.unsatisfied`, saying to join an end of each or hold a point on both. `On` within an
elliptical arc's ends is checked as for an arc, by the angle about the centre, which runs round an ellipse in the
order its parameter does. **Collapse:** an ellipse or elliptical arc of major or minor radius no more than the tolerance,
or an elliptical arc whose ends meet.

## Tangency between curves that share a point

A tangency between curves as a distance (the centre a radius from the line, or the centres the sum or difference of the
radii apart) has a **double root** where the curves touch: it is never negative on the side kept, and zero only there,
so its derivative at the root comes from the curves' positions alone, not from where they touch. Where the constraints
also hold a point on both curves, that derivative is a combination of the derivatives of the rows holding the point
there, and the diagnostics, which judge rank at the solution to first order ([diagnostics.md](diagnostics.md)), count
the tangency redundant and one freedom too many: Swarf's slot written with `Tangent("top", "right")` and its kin had 5
freedoms and four redundant tangencies where the end-point form had 1. With every residual within the tolerance, the
point could also stand about √(2 × tolerance × radius), some 10⁻⁴ mm, from where the curves touch.

So (unit 17E), **when the sketch is turned into equations, a tangency between curves that have a point in common by the
constraints is written at that point**, as the end-point form is: the line perpendicular to the radius to the point,
−dot(P − c, d)/|d|, or the two radii to it in line, cross(P₁ − c₁, P₂ − c₂)/|P₂ − c₂|, each a simple root. The row keeps
the constraint's id. A point is on a curve when it is the curve's own end (a line's start or end, an arc's start or
end), or held on it by `On` or `Midpoint`; two points are in common when a chain of `Coincident`s joins them, a
`Distance` of 0, or a `Fix` of each at the same place. If several are, the first by variable (entities by id) is used. A
subset of the constraints (as the search for a conflict solves) is written by the same rule, so a tangency whose
coincidence is left out is a distance again.

The distance's sign kept the side drawn; the row at the point is zero on either side, so the side is a check once the
equations hold (below). Where the curves have no point in common by the constraints (a circle touching a line in its
middle, a circle inscribed in a triangle, two circles touching), the distance is kept: its derivative by the radius is −1
and by the centre the unit normal, never zero, and its rows are dependent only where the geometry makes them so (a circle
of fixed radius between two fixed parallel lines: one tangency follows from the other and the radius). Tangencies that
touch a curve at the same point with no point held there are the exception, reported as ambiguous
([diagnostics.md](diagnostics.md)).

**A distance of 0 between points** is written as a coincidence, Pₓ − Qₓ and P_y − Q_y: |Q − P| has a kink at 0, where
its derivative says nothing, so the diagnostics counted the point free (one freedom where it had none, of two the
constraint took away).

## Copies (Swarf's request 36)

One row for each of the copy's coordinates, in millimetres, owned by the image constraint; the copy's own equations (an
arc's |start − c| = |end − c|, an elliptical arc's ends on its ellipse) are left out of a system holding it, as the
original's give them. P is each point of the copy, P₀ the same point of the original (by position: a line's start, an
arc's centre, start and end, a spline's control points).

| Constraint | Rows |
|---|---|
| Translated by `step` (S to E), k | P − P₀ − k·(E − S) = 0, x and y (`Linear`) |
| Rotated about C by θ, k | P − C − R(k·θ)(P₀ − C) = 0, x and y, cos and sin of k·θ (taken modulo 360°) once by Kerf's own angles (`Linear`) |
| Either, a circle's radius or an ellipse's minor radius | r − r₀ = 0 |
| Offset of a line by d | P − P₀ − d·n = 0 at each end, n = the unit normal to the left of S₀→E₀ (the new `Unit` term: c·dot(w, B − A)/|B − A|) |
| Offset of a circle by d | C − C₀ = 0, r − (r₀ − d) = 0 |
| Offset of an arc by d | C − C₀ = 0; each end P − P₀ + d·(P₀ − C₀)/|P₀ − C₀| = 0 (`Unit`) |
| An offset's end that meets | a line's: its signed distance from the original's line, less d (`PointLine`); an arc's: |P − C| − |P₀ − C₀| + d = 0 |

Checked after: an arc's or circle's r₀ − d more than the tolerance (below).

## Checks after the equations hold

Some constraints say more than an equation can. Once every residual is within the tolerance, the solve checks them, and
fails with `sketching.unsatisfied`, naming them, if any doesn't hold:

- **Angle and Sweep:** the angle met, not its opposite: cos θ·dot(u, v) + sin θ·cross(u, v) > 0 (the angle row is also
  zero at θ + 180°).
- **Midpoint of an arc:** the point within the arc's sweep, not at the opposite point of its circle.
- **On, within ends:** for a line, the point's projection between its ends, within the tolerance; for an arc, the
  point within its sweep, or within the tolerance of an end.
- **On a spline:** the point's parameter in [0, s], always.
- **Tangency written at a shared point** (above): a line and a circle or arc with the centre on the side of the line
  drawn, s·cross(d, c − A) > 0; two circles or arcs outside each other as drawn, dot(P₁ − c₁, P₂ − c₂) < 0, or one inside
  the other, > 0, with the one drawn the larger still the larger.

Before them, every offset of an arc or circle (request 36) is checked to have r₀ − d, its copy's radius, more than the
tolerance: at or past the centre the rows still hold (the copy's points pass through the centre and out the other side),
so it fails with `sketching.degenerate`, naming the offset, the copy and the original. Then every entity is checked for
collapse (`sketching.degenerate`): a line no longer than the tolerance, a circle or arc
of radius no more than it, an arc whose ends are no further apart than it, a spline whose first or last leg is no
longer than it (its tangent there would be undefined, and a tangency there met by nothing).

## Measured values

`Measure` and driven dimensions, on the solved geometry: a distance between points |Q − P|; from a point to a line
|cross(d, P − A)|/|d|; between lines |cross(d₂, A₁ − A₂)|/|d₂|; horizontal and vertical distances |Qₓ − Pₓ| and
|Q_y − P_y|; a length |d|; a radius r; a diameter 2r; an angle atan2(cross(d₁, d₂), dot(d₁, d₂)) in degrees in
(−180°, 180°]; a sweep the same from S − c to E − c, in [0°, 360°); an ellipse's major radius \|M − C\| and minor
radius b. The angles use Kerf's own atan2.
