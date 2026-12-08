# The solve

`ConstrainedSketch.Solve()` (unit 17A; `Solving/`) turns the sketch into equations ([equations.md](equations.md)),
moves the entities from where they are drawn to the nearest positions where every equation holds, checks what no
equation can say, and returns a `Result<SketchSolution>` ([model.md](model.md)).

## The system

- **Variables:** the entities in the order of their ids (ordinal), each contributing its points' coordinates in a fixed
  order (a line its start then end; an arc its centre, start, end; an ellipse its centre and major axis's end, an
  elliptical arc those, start, end; a spline its control points), then a circle's radius or an ellipse's minor radius;
  after every entity's, the parameters of the points held on splines, one for each such `On`, in the order of the
  constraints' ids (equations.md, "Splines").
- **Rows:** the driving constraints in the order of their ids (ordinal), each giving its rows; then, entity by entity in
  the order of their ids, reference geometry's rows (model.md, "Reference geometry"), each arc's own equation and each
  elliptical arc's two. Driven dimensions give none.

Neither depends on the order things were added, so two sketches with the same entities and constraints, added in any
order, are the same system and solve to the same bits (`DeterminismTests`). The rows belong to *owners* (a constraint's
id, or an arc's), which is how residuals, and later 17B's redundancies and conflicts, are reported by name.

## The tolerance

**`ConstrainedSketch.Tolerance` = 10⁻⁷ mm**, Kerf's confusion tolerance (two points closer than this are the same point;
the kernel's `Precision.Linear`). Every residual is a length in millimetres, so it means the same for every
constraint: a point within 10⁻⁷ mm of its line, a length within 10⁻⁷ mm of its value, a line's far end within 10⁻⁷ mm
of parallel (for an angle, |u|·sin of the angle's error). **A sketch is satisfied when every residual is within it**, and
it is the one tolerance for whether a solve succeeded, for the checks after it, for collapse, and (from 17B) for which
constraints are redundant or conflict. A success's `MaximumResidual` is never more than it; in practice the solve stops near
10⁻¹⁵ mm.

## The two phases

**1. Damped (Levenberg–Marquardt).** From the drawn positions x₀, each step δ minimises ‖J·δ + r‖² + λ‖δ‖², solved
from the augmented system [λI Jᵀ; J −I]·[δ; y] = [0; −r] by a sparse LDLᵀ (below; unit 17C, which replaced 17A's dense
QR of [J; √λ·I]). The damping follows Madsen, Nielsen and Tingleff, *Methods for Non-Linear Least Squares Problems* (2nd
ed., 2004), section 3.2: λ starts at 10⁻⁶ times the largest diagonal element of JᵀJ (17A started at 10⁻³; their
τ = 10⁻⁶ for a start believed good, which a drawing and a previous solution are); a step is taken when the gain ratio
ρ = (‖r‖² − ‖r'‖²)/(‖r‖² − ‖r + J·δ‖²) is positive, and λ is then multiplied by max(1/3, 1 − (2ρ − 1)³), else λ is
multiplied by ν and ν doubled (ν back to 2 on success). The identity damping, not Marquardt's diagonal scaling, keeps
every coordinate in millimetres alike, which is what "nearest" means. It stops as soon as every residual is within the
tolerance; or after 100 steps; or when λ passes 10²⁰ (no step lowers the residuals: a local minimum, or constraints that
conflict).

**2. Nearest point (unit 17C).** Once the equations hold, Newton's method for the point nearest the drawing on them:
minimise ½‖x − x₀‖² subject to r(x) = 0 (x includes a point's parameter on a spline: equations.md, "Splines"), by steps on its Lagrangian with the rows' second derivatives,

&nbsp;&nbsp;&nbsp;&nbsp;[H + δI, Jᵀ; J, −εI]·[Δx; Δλ] = −[x − x₀ + Jᵀλ; r], &nbsp;H = I + Σ λᵢ∇²rᵢ,

so it converges quadratically where 17A's minimum-norm steps from the drawing (x' = x₀ + J⁺·(J·(x − x₀) − r), the same
step without the curvature) converged linearly when the drawing was far from its shape. Every iterate holds: a step is
brought back onto the equations with the same factorisation, K·[c; ·] = [0; −r] (up to four times, while the residuals
halve), then, if that isn't enough (a long step round a tight curve), with K refactored where it is, and is taken if it
holds and the merit ½‖x − x₀‖² + μ‖r‖₁ (μ twice the largest multiplier) doesn't rise. Otherwise δ grows, as λ does
above, and the step is tried again; δ shrinks by four on success. If K hasn't n positive pivots (the curvature isn't
positive along the equations, so the step might climb), the multipliers are dropped for that step, then δ grows, until it
has. ε = 10⁻¹² regularises the multipliers' step (not the multipliers, so it moves no solution) and keeps K
quasi-definite when rows depend on one another; it falls by a hundred, to 10⁻¹⁴, when a rejected step left the
equations. The phase stops when a step moves nothing by more than 10⁻¹² of the sketch's size (that last step taken,
as a polish), or after 30 steps, or eight rejections in a row, where it is.

**Measured** (unit 17C, against 17A's dense solve): the five classic sketches end within 4 × 10⁻¹⁵ mm of 17A's positions
in four or five steps (17A: six or seven); the arc drawn with radii 4 and 6 within 2 × 10⁻¹³ mm in seven steps (17A:
seventeen, sixteen of them nearest-point steps converging linearly).

**3. A turned start, after a failure (batch K4).** An angle's row, |u|·sin(φ − θ) ([equations.md](equations.md)),
falls as fast by shrinking u as by turning it, and a quarter turn from holding by shrinking alone, so from two lines drawn
parallel and made `Perpendicular` the solve collapsed a line: the nearest way to meet the row, never what was asked. It
failed as `sketching.degenerate` with the other line held level, even from a degree off parallel, and from exactly
parallel the search then certified the perpendicular alone as a conflict, which it isn't (Swarf's request 18). So where
the two phases end without every residual within the tolerance, or with a line collapsed ([diagnostics.md](diagnostics.md),
"A line shrunk, and a line collapsed"), the solve runs again from the drawing with each parallel, perpendicular, collinear,
angle or sweep row drawn more than 45° from holding (|sin(φ − θ)| > |cos(φ − θ)|), or whose line the failed solve
collapsed, turned to hold: its first direction about its middle, keeping its length; failing that, its second. An angle or
a sweep is turned to the angle asked, never its opposite; a parallel, perpendicular or collinear to the nearer of its two,
and where they are as near (an L drawn straight) the choice is said, `sketching.side-chosen`. Tangencies keep the side
drawn and aren't turned. Only the parts of the sketch holding a turned row (the rows connected to it through the
variables they read) are solved again, each apart, the rest kept where the failed solve left them; and as a part's solve
depends on its rows alone, the search for a conflict, which asks the same few rows in many subsets, solves each part
once per solve. The first attempt whose residuals and checks all hold, with no line collapsed, is the solve; otherwise
the drawing's failure stands. The search for a conflict solves its subsets the same way, so a set that only collapsed isn't taken for a
conflict. A sketch that solves from its drawing never reaches this, and solves to the same bits as before.

`SketchSolution.Iterations` counts both phases' steps, accepted or not (and a drag's two, [dragging.md](dragging.md)),
and those of a turned start's solve with them.

## The linear algebra (unit 17C)

Both phases factor a symmetric system over the variables and the rows together, K = [H Jᵀ; J −G], whose pattern is
fixed by the sketch's structure: each row joined to the variables it reads, those variables joined to one another (H
couples them). `Numerics/SparseLdl.cs` orders it by **minimum degree**, eliminating nodes on the graph one at a time, the
node of least degree next and the lowest-numbered on a tie, which gives the factor's columns as the elimination goes
(column k's rows are the neighbours node k has when it is eliminated); then factors it **left-looking**, column by
column in that order, each update in a fixed order, with **no pivoting**: H and G positive definite make K quasi-definite,
which factors in any order (Vanderbei, *Symmetric quasi-definite matrices*, SIAM J. Optim. 5, 1995), and the
nearest-point phase checks the pivots' signs. Sketches are sparse (a row reads at most fourteen coordinates, two ellipses and a point on each, or a spline's control points on one axis and a parameter) and the
factor stays small: the 200-entity timing sketches have 1,000 variables and rows each and factors of 3,000 to 18,000
numbers, where 17A's dense QR worked on 1,000 × 2,000 (decision 2511).

The pattern depends only on which rows read which variables, never on the values, so a solve may take it from an
earlier solve of a sketch with the same structure and do exactly the same arithmetic ([dragging.md](dragging.md)).

## After the solve

1. **Not converged:** any owner's residual over the tolerance (or not a number) fails with `sketching.not-converged`,
   naming the furthest three and how many more, the furthest first; the issue lists them all.
2. **Collapsed:** any line, circle or arc that has collapsed fails with `sketching.degenerate`.
3. **Checks:** the angle senses, arcs' midpoints and points within ends ([equations.md](equations.md)) fail with
   `sketching.unsatisfied`.

A failure carries the solution as it ended (`TryGetInvalid`), with its residuals and its issue.

## For 17B

- **Diagnostics** need the Jacobian and the residuals by constraint: `SketchSystem` holds the rows and their owners,
  and `SketchSolver.Evaluate` fills r and a dense J at any point (the solve itself holds J sparse, `SparseProblem`).
  `DenseQr` gives R's diagonal falling in magnitude, the pivot order and the rank, for J (free coordinates: degrees of
  freedom) or Jᵀ (independent constraints: redundancy). The codes' family and `SketchIssue` are defined.
  `SketchSolver.Damped(SketchSystem, …)` keeps its dense signature, over the sparse phase.
