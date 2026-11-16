# The solve

`ConstrainedSketch.Solve()` (unit 17A; `Solving/`) turns the sketch into equations ([equations.md](equations.md)),
moves the entities from where they are drawn to the nearest positions where every equation holds, checks what no
equation can say, and returns a `Result<SketchSolution>` ([model.md](model.md)).

## The system

- **Variables:** the entities in the order of their ids (ordinal), each contributing its points' coordinates in a fixed
  order (a line its start then end; an arc its centre, start, end), then a circle's radius.
- **Rows:** the driving constraints in the order of their ids (ordinal), each giving its rows; then each arc's own
  equation, arcs in the order of their ids. Driven dimensions give none.

Neither depends on the order things were added, so two sketches with the same entities and constraints, added in any
order, are the same system and solve to the same bits (`DeterminismTests`). The rows belong to *owners* (a constraint's
id, or an arc's), which is how residuals, and later 17B's redundancies and conflicts, are reported by name.

## The tolerance

**`ConstrainedSketch.Tolerance` = 10⁻⁷ mm**, Kerf's confusion tolerance (two points closer than this are the same point;
the kernel's `Precision.Confusion`). Every residual is a length in millimetres, so it means the same for every
constraint: a point within 10⁻⁷ mm of its line, a length within 10⁻⁷ mm of its value, a line's far end within 10⁻⁷ mm
of parallel (for an angle, |u|·sin of the angle's error). **A sketch is satisfied when every residual is within it**, and
it is the one tolerance for whether a solve succeeded, for the checks after it, for collapse, and (from 17B) for which
constraints are redundant or conflict. A success's `MaxResidual` is never more than it; in practice the solve stops near
10⁻¹⁵ mm.

## The two phases

**1. Damped (Levenberg–Marquardt).** From the drawn positions x₀, each step δ minimises ‖J·δ + r‖² + λ‖δ‖²: the
least-squares solution of the augmented system [J; √λ·I]·δ ≈ [−r; 0], by a Householder QR with column pivoting
(`Numerics/DenseQr.cs`; Golub and Van Loan, *Matrix Computations*, 4th ed., 5.4.1). The damping follows Madsen, Nielsen
and Tingleff, *Methods for Non-Linear Least Squares Problems* (2nd ed., 2004), section 3.2: λ starts at 10⁻³ times the
largest diagonal element of JᵀJ; a step is taken when the gain ratio ρ = (‖r‖² − ‖r'‖²)/(‖r‖² − ‖r + J·δ‖²) is positive,
and λ is then multiplied by max(1/3, 1 − (2ρ − 1)³), else λ is multiplied by ν and ν doubled (ν back to 2 on success).
The identity damping, not Marquardt's diagonal scaling, keeps every coordinate in millimetres alike, which is what
"nearest" means. It stops as soon as every residual is within the tolerance; or after 100 steps; or when λ passes 10²⁰
(no step lowers the residuals: a local minimum, or constraints that conflict).

**2. Nearest point.** Once the equations hold, minimum-norm steps from the drawn positions onto the equations
linearised at the current point: x' = x₀ + J⁺·(J·(x − x₀) − r). Its fixed points are where r = 0 and x − x₀ is normal to
the solutions, the first-order conditions for the solution nearest the drawing. J⁺ is applied through a pivoted QR of
Jᵀ: rows of J that are combinations of earlier ones (relative diagonal of R below 10⁻¹⁰) are left to follow from them.
A step may leave residuals up to 10⁻⁴ of the sketch's size for the next to correct; the phase stops when a step moves
nothing by more than 10⁻¹² of the sketch's size, or after 20 steps, and ends at the last point where the equations held.
It is also the final polish: Newton steps from within the tolerance end near rounding. Where the damped phase already
ended at the nearest solution (most sketches drawn near their shape), it takes one or two steps; far from it (an arc drawn
with radii 4 and 6), it converges linearly and may take more.

`SketchSolution.Iterations` counts both phases' steps, accepted or not.

## After the solve

1. **Not converged:** any owner's residual over the tolerance (or not a number) fails with `sketching.not-converged`,
   naming the furthest three and how many more, the furthest first; the issue lists them all.
2. **Collapsed:** any line, circle or arc that has collapsed fails with `sketching.degenerate`.
3. **Checks:** the angle senses, arcs' midpoints and points within ends ([equations.md](equations.md)) fail with
   `sketching.unsatisfied`.

A failure carries the solution as it ended (`TryGetInvalid`), with its residuals and its issue.

## For 17B and 17C

- **Diagnostics (17B)** need the Jacobian and the residuals by constraint: `SketchSystem` holds the rows and their
  owners, and `SketchSolver.Evaluate` fills r and J at any point. `DenseQr` gives R's diagonal falling in magnitude,
  the pivot order and the rank, for J (free coordinates: degrees of freedom) or Jᵀ (independent constraints:
  redundancy); the nearest-point phase already factors Jᵀ. The codes' family and `SketchIssue` are defined.
- **Dragging (17C)** needs soft targets and a warm start. A soft target is more rows, weighted, after the constraints'
  (owned by the dragged point, not counted in "satisfied"): the damped step's least squares takes them as they are, and
  the nearest-point phase becomes a minimum-norm step with them as a second, lower-priority objective. A warm start is
  `solution.Sketch.Solve()` (the solved positions as the drawing), or a structure kept between solves.
