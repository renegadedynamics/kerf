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
| Tangent(line, circle or arc) | s·cross(d, c − A)/\|d\| − r, s as drawn |
| Tangent(K₁, K₂), outside each other | \|c₂ − c₁\| − r₁ − r₂ |
| Tangent(K₁, K₂), one inside the other | \|c₂ − c₁\| − s·(r₁ − r₂), s the sign of r₁ − r₂ as drawn |
| Tangent(line end, arc end P) | −dot(P − c, d)/\|d\| |
| Tangent(arc end P₁, arc end P₂) | cross(P₁ − c₁, P₂ − c₂)/\|P₂ − c₂\| |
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
| Fix(arc) | its centre and start, as above; and its end along the arc's tangent there, t·E − t·E₀ with t = perp(E₀ − c₀)/\|E₀ − c₀\|: the arc's own equation holds the rest, so the fix is as many equations as the arc's freedoms |
| Distance(P, Q) = v | \|Q − P\| − v |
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

## Checks after the equations hold

Some constraints say more than an equation can. Once every residual is within the tolerance, the solve checks them, and
fails with `sketching.unsatisfied`, naming them, if any doesn't hold:

- **Angle and Sweep:** the angle met, not its opposite: cos θ·dot(u, v) + sin θ·cross(u, v) > 0 (the angle row is also
  zero at θ + 180°).
- **Midpoint of an arc:** the point within the arc's sweep, not at the opposite point of its circle.
- **On, within ends:** for a line, the point's projection between its ends, within the tolerance; for an arc, the
  point within its sweep, or within the tolerance of an end.

Then every entity is checked for collapse (`sketching.degenerate`): a line no longer than the tolerance, a circle or arc
of radius no more than it, an arc whose ends are no further apart than it.

## Measured values

`Measure` and driven dimensions, on the solved geometry: a distance between points |Q − P|; from a point to a line
|cross(d, P − A)|/|d|; between lines |cross(d₂, A₁ − A₂)|/|d₂|; horizontal and vertical distances |Qₓ − Pₓ| and
|Q_y − P_y|; a length |d|; a radius r; a diameter 2r; an angle atan2(cross(d₁, d₂), dot(d₁, d₂)) in degrees in
(−180°, 180°]; a sweep the same from S − c to E − c, in [0°, 360°). The angles use Kerf's own atan2.
