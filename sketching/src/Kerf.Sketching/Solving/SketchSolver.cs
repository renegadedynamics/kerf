using System.Collections.Immutable;
using System.Globalization;
using Kerf.Sketching.Diagnostics;
using Kerf.Sketching.Numerics;

namespace Kerf.Sketching.Solving;

/// <summary>
/// The solve (sketching/docs/solver.md): Newton's method with Levenberg–Marquardt damping from the drawn positions, each
/// step from the augmented system [λI Jᵀ; J −I] by a sparse LDLᵀ (<see cref="SparseLdl"/>), then the nearest-point phase
/// (SketchSolver.Newton.cs), then the checks no equation can make, and the result. Everything in it is deterministic
/// (decision 2482): only + − × ÷ and √ on the numbers solved, each sum in a fixed order, no parallelism, and no
/// dictionary's order deciding anything.
/// </summary>
internal static partial class SketchSolver
{
    /// <summary>The most steps, accepted or not, before the solve gives up.</summary>
    internal const int MaxSteps = 100;

    private const double InitialDamping = 1e-6;   // τ: λ starts at τ·max (JᵀJ)ᵢᵢ (Madsen, Nielsen and Tingleff, 2004; 17C: 10⁻⁶)
    private const double MaxDamping = 1e20;       // past this, no step lowers the residuals: a local minimum

    /// <summary>
    /// Where R's diagonal, relative to its first element, counts as zero in a minimum-norm solve by <see cref="DenseQr"/>:
    /// a row of J that is (to this) a combination of the rows before it in pivot order is left to follow from them.
    /// </summary>
    internal const double RankTolerance = 1e-10;

    public static Result<SketchSolution> Solve(ConstrainedSketch sketch, DiagnosticsDepth depth = DiagnosticsDepth.Full)
    {
        var system = new SketchSystem(sketch);
        var outcome = Run(system, system.Start);
        return Assemble(system, outcome, depth);
    }

    internal readonly record struct Outcome(double[] X, double[] Residuals, int Steps);

    /// <summary>
    /// The solve from <paramref name="start"/> (sketching/docs/solver.md gives the rules): the damped phase until the
    /// equations hold, then the nearest-point phase.
    /// </summary>
    internal static Outcome Run(SketchSystem system, double[] start)
    {
        var outcome = Attempt(system, start);
        if (Held(system.Rows, outcome))
            return outcome;

        // Failed from the drawing: from the drawing with each angle more than 45° from holding turned to hold, its first
        // line, then its second (Turned); the first that holds is the solve's, else the drawing's failure stands. The
        // steps of every attempt are counted
        int steps = outcome.Steps;
        foreach (bool first in (ReadOnlySpan<bool>)[true, false])
        {
            if (Turned(system.Rows, start, first) is not { } turned)
                break;
            var again = Attempt(system, turned);
            steps += again.Steps;
            if (Held(system.Rows, again))
                return again with { Steps = steps };
        }

        return outcome with { Steps = steps };
    }

    private static Outcome Attempt(SketchSystem system, double[] start)
    {
        var problem = Problem(system.Sketch, system.Rows, system.VariableCount, dragged: false);
        int m = problem.RowCount;
        var x = (double[])start.Clone();
        var r = new double[m];
        var jacobian = new double[problem.JacobianCount];
        problem.Evaluate(x, r, jacobian);
        if (m == 0 || MaxAbs(r) == 0)
            return new(x, r, 0);
        int steps = MaxAbs(r) <= ConstrainedSketch.Tolerance ? 0 : Damped(problem, ref x, ref r, ref jacobian);
        if (MaxAbs(r) <= ConstrainedSketch.Tolerance)
            steps += Newton(problem, start, null, 0, Size(start), ref x, ref r, ref jacobian);
        return new(x, r, steps);
    }

    /// <summary>
    /// The start turned for a solve that failed from the drawing, where an angle a row asks for is more than 45° from the
    /// angle drawn (two lines drawn parallel, to be made perpendicular): each such row's first direction turned about its
    /// middle to the nearer angle that holds it (<paramref name="first"/>), or its second (otherwise), keeping its length;
    /// null if no row is so far. The angle's row, (c·cross(u, v) − s·dot(u, v))/|v| = |u|·sin(φ − θ), falls as fast by
    /// shrinking u as by turning it, and from a quarter turn away by shrinking alone, so the solve met it by collapsing a
    /// line: the nearest way, but never what was asked (Swarf's request 18). A turn keeps the lengths, and is tried only
    /// once the solve has failed, so a sketch that solves from its drawing solves to the same bits. Only + − × ÷ and √
    /// (decision 2482).
    /// </summary>
    private static double[]? Turned(Row[] rows, double[] start, bool first)
    {
        double[]? x = null;
        foreach (var row in rows)
        {
            var t = row.T1;
            if (t.Kind != TermKind.Angle || row.T2.Kind != TermKind.None || row.Constant != 0)
                continue;
            var at = x ?? start;
            double ux = at[t.I1] - at[t.I0], uy = at[t.I1 + 1] - at[t.I0 + 1];
            double vx = at[t.I3] - at[t.I2], vy = at[t.I3 + 1] - at[t.I2 + 1];
            double lu = Math.Sqrt(ux * ux + uy * uy), lv = Math.Sqrt(vx * vx + vy * vy);
            if (lu == 0 || lv == 0)
                continue;
            double c = t.D0, s = t.D1;
            double off = c * (ux * vy - uy * vx) - s * (ux * vx + uy * vy);   // |u|·|v|·sin(φ − θ)
            double along = c * (ux * vx + uy * vy) + s * (ux * vy - uy * vx); // |u|·|v|·cos(φ − θ)
            if (!(Math.Abs(off) > Math.Abs(along)))
                continue;
            x ??= (double[])start.Clone();
            if (first)
            {
                // u along v turned back by θ (φ = θ), or the opposite way (φ = θ + 180°), whichever is nearer u's own way
                double wx = (c * vx + s * vy) / lv, wy = (c * vy - s * vx) / lv;
                double sign = wx * ux + wy * uy >= 0 ? 1 : -1;
                Place(x, t.I0, t.I1, sign * wx, sign * wy, lu);
            }
            else
            {
                // v along u turned on by θ, or the opposite way, whichever is nearer v's own way
                double wx = (c * ux - s * uy) / lu, wy = (s * ux + c * uy) / lu;
                double sign = wx * vx + wy * vy >= 0 ? 1 : -1;
                Place(x, t.I2, t.I3, sign * wx, sign * wy, lv);
            }
        }

        return x;

        // The segment from a to b, about its middle, along the unit direction (dx, dy), of the length given
        static void Place(double[] x, int a, int b, double dx, double dy, double length)
        {
            double mx = 0.5 * x[a] + 0.5 * x[b], my = 0.5 * x[a + 1] + 0.5 * x[b + 1];
            double hx = 0.5 * length * dx, hy = 0.5 * length * dy;
            x[a] = mx - hx;
            x[a + 1] = my - hy;
            x[b] = mx + hx;
            x[b + 1] = my + hy;
        }
    }

    // Whether a solve's end holds: every residual within the tolerance, and every direction an angle's row reads of a length
    // (a line collapsed to meet an angle is the failure a turned start is tried for)
    private static bool Held(Row[] rows, Outcome outcome)
    {
        if (!(MaxAbs(outcome.Residuals) <= ConstrainedSketch.Tolerance))
            return false;
        var x = outcome.X;
        foreach (var row in rows)
        {
            var t = row.T1;
            if (t.Kind != TermKind.Angle)
                continue;
            double ux = x[t.I1] - x[t.I0], uy = x[t.I1 + 1] - x[t.I0 + 1];
            double vx = x[t.I3] - x[t.I2], vy = x[t.I3 + 1] - x[t.I2 + 1];
            if (!(Math.Sqrt(ux * ux + uy * uy) > ConstrainedSketch.Tolerance) || !(Math.Sqrt(vx * vx + vy * vy) > ConstrainedSketch.Tolerance))
                return false;
        }

        return true;
    }

    /// <summary>
    /// The damped phase on a dense Jacobian (by rows), for callers that hold one:
    /// <see cref="Damped(SparseProblem, ref double[], ref double[], ref double[])"/>, then the residuals and the Jacobian
    /// where it ended. Its count of steps.
    /// </summary>
    internal static int Damped(SketchSystem system, ref double[] x, ref double[] r, ref double[] jacobian)
    {
        var problem = Problem(system.Sketch, system.Rows, system.VariableCount, dragged: false);
        var sparse = new double[problem.JacobianCount];
        problem.Evaluate(x, r, sparse);
        int steps = Damped(problem, ref x, ref r, ref sparse);
        problem.Densify(sparse, jacobian);
        return steps;
    }

    /// <summary>
    /// The damped phase: Levenberg–Marquardt steps until every residual is within <see cref="ConstrainedSketch.Tolerance"/>,
    /// or no step lowers them, or <see cref="MaxSteps"/>. Each step δ minimises ‖J·δ + r‖² + λ‖δ‖², from the augmented
    /// system [λI Jᵀ; J −I]·[δ; y] = [0; −r], quasi-definite, by a sparse LDLᵀ (unit 17C). Its count of steps.
    /// </summary>
    internal static int Damped(SparseProblem problem, ref double[] x, ref double[] r, ref double[] jacobian)
    {
        int m = problem.RowCount, n = problem.VariableCount;
        double cost = SumOfSquares(r);

        // λ starts at τ·max (JᵀJ)ⱼⱼ, each column's sum over the rows in order
        var columns = new double[n];
        var vars = problem.Pattern.RowVariables;
        for (int i = 0; i < m; i++)
        {
            int s = problem.JacobianStart[i];
            for (int k = 0; k < vars[i].Length; k++)
                columns[vars[i][k]] += jacobian[s + k] * jacobian[s + k];
        }

        double damping = 0;
        for (int j = 0; j < n; j++)
        {
            if (columns[j] > damping)
                damping = columns[j];
        }

        damping = damping > 0 ? InitialDamping * damping : InitialDamping;
        double growth = 2;
        var rNew = new double[m];
        var jNew = new double[jacobian.Length];
        var linear = new double[m];
        var ldl = new SparseLdl(problem.Pattern);
        var hDiagonal = new double[n];
        var rhs = new double[n + m];
        int steps = 0;
        var cancellation = Cancellation.Current;
        while (steps < MaxSteps)
        {
            cancellation.ThrowIfCancellationRequested();
            steps++;
            Array.Fill(hDiagonal, damping);
            problem.Assemble(ldl, jacobian, hDiagonal, 1, null, x);
            if (!ldl.Factor())
            {
                damping *= growth;
                growth *= 2;
                if (damping > MaxDamping)
                    break;
                continue;
            }

            Array.Clear(rhs, 0, n);
            for (int i = 0; i < m; i++)
                rhs[n + i] = -r[i];
            ldl.Solve(rhs);

            // The decrease the linear model predicts: ‖r‖² − ‖r + J·δ‖²
            problem.LinearResiduals(jacobian, r, rhs, linear);
            double predicted = cost - SumOfSquares(linear);
            var xNew = new double[n];
            for (int j = 0; j < n; j++)
                xNew[j] = x[j] + rhs[j];
            problem.Evaluate(xNew, rNew, jNew);
            double costNew = SumOfSquares(rNew);
            double gain = predicted > 0 ? (cost - costNew) / predicted : -1;
            if (gain > 0)
            {
                x = xNew;
                (r, rNew) = (rNew, r);
                (jacobian, jNew) = (jNew, jacobian);
                cost = costNew;
                double t = 2 * gain - 1;
                double shrink = 1 - t * t * t;
                damping *= shrink > 1.0 / 3.0 ? shrink : 1.0 / 3.0;
                growth = 2;
                if (MaxAbs(r) <= ConstrainedSketch.Tolerance)
                    break;   // the equations hold: the nearest-point phase takes it from here
            }
            else
            {
                damping *= growth;
                growth *= 2;
                if (damping > MaxDamping)
                    break;
            }
        }

        return steps;
    }

    /// <summary>The sketch's size for the stopping rules: the largest magnitude of a coordinate, at least 1.</summary>
    internal static double Size(double[] start)
    {
        double size = 1;
        for (int j = 0; j < start.Length; j++)
        {
            double a = Math.Abs(start[j]);
            if (a > size)
                size = a;
        }

        return size;
    }

    // The rows as a sparse problem, its pattern kept with the sketch's structure (unit 17C)
    internal static SparseProblem Problem(ConstrainedSketch sketch, Row[] rows, int n, bool dragged) =>
        new(rows, n, sketch.Structure.For(rows, n, dragged));

    /// <summary>The residuals at <paramref name="x"/> and, if <paramref name="jacobian"/> isn't empty, the Jacobian (by rows).</summary>
    internal static void Evaluate(SketchSystem system, double[] x, double[] r, double[] jacobian)
    {
        int n = system.VariableCount;
        Array.Clear(jacobian);
        var rows = system.Rows;
        for (int i = 0; i < rows.Length; i++)
            r[i] = Equations.Evaluate(rows[i], x, jacobian.Length == 0 ? [] : jacobian.AsSpan(i * n, n));
    }

    private static double SumOfSquares(double[] r)
    {
        double s = 0;
        for (int i = 0; i < r.Length; i++)
            s += r[i] * r[i];
        return s;
    }

    private static double MaxAbs(double[] r)
    {
        double max = 0;
        for (int i = 0; i < r.Length; i++)
        {
            double a = Math.Abs(r[i]);
            if (a > max || double.IsNaN(a))
                max = a;   // a NaN stays the maximum: nothing compares above it
            if (double.IsNaN(max))
                return max;
        }

        return max;
    }

    // ---- The result ----

    private static Result<SketchSolution> Assemble(SketchSystem system, Outcome outcome, DiagnosticsDepth depth)
    {
        outcome = Pinned(system, outcome);

        // The solved entities, in the sketch's order; reference geometry as it was given
        var solvedById = new Dictionary<string, SketchEntity>(StringComparer.Ordinal);
        foreach (var e in system.Entities)
        {
            int o = system.Offset(e.Id);
            int count = e.CoordinateCount;
            solvedById.Add(e.Id, e.IsReference ? e : e.With(outcome.X.AsSpan(o, count)));
        }

        var solved = system.Sketch.WithEntities([.. system.Sketch.Entities.Select(e => solvedById[e.Id])]);

        // Each owner's largest residual
        var largest = new double[system.Owners.Length];
        for (int i = 0; i < system.Rows.Length; i++)
        {
            double a = Math.Abs(outcome.Residuals[i]);
            int owner = system.Rows[i].Owner;
            if (a > largest[owner] || double.IsNaN(a))
                largest[owner] = a;
        }

        var residuals = ImmutableArray.CreateBuilder<SketchResidual>(largest.Length);
        for (int k = 0; k < largest.Length; k++)
            residuals.Add(new SketchResidual(system.Owners[k], largest[k]));

        var driven = ImmutableArray.CreateBuilder<SketchMeasure>();
        foreach (var constraint in solved.Constraints)
        {
            if (constraint.IsDriven)
                driven.Add(new SketchMeasure(constraint.Id, Measures.Of(constraint, solved)));
        }

        // 17B's diagnostics (sketching/docs/diagnostics.md): freedom, redundancy and flips; a conflict named on failure
        var diagnosis = SketchDiagnostics.Analyse(system, outcome, solved, Diagnose(system, outcome, largest, solved), depth);
        var error = diagnosis.Error;
        ImmutableArray<Diagnostic> warnings = [.. diagnosis.Warnings, .. SidesChosen(system)];
        if (Degenerated(system.Sketch) is { } degenerated)
            warnings = warnings.Add(degenerated);
        // The solution holds the result's diagnostics, the same list in the same order: one set, read from either
        ImmutableArray<Diagnostic> issues = error is null ? warnings : [.. warnings, error];
        var solution = new SketchSolution(solved, driven.ToImmutable(), residuals.MoveToImmutable(), outcome.Steps, issues,
                                          diagnosis.DegreesOfFreedom, diagnosis.FreeEntities);
        return error is null
            ? Result<SketchSolution>.Success(solution, issues)
            : Result<SketchSolution>.Invalid(solution, issues);
    }

    /// <summary>
    /// The outcome with reference geometry exactly where it was projected (decision 2601): its rows hold it within the
    /// tolerance, and where a step left it a rounding away, it is put back and the residuals are evaluated there.
    /// </summary>
    private static Outcome Pinned(SketchSystem system, Outcome outcome)
    {
        double[]? x = null;
        foreach (var e in system.Entities)
        {
            if (!e.IsReference)
                continue;
            int o = system.Offset(e.Id);
            int count = e.CoordinateCount;
            for (int j = o; j < o + count; j++)
            {
                if (BitConverter.DoubleToInt64Bits(outcome.X[j]) != BitConverter.DoubleToInt64Bits(system.Start[j]))
                {
                    x ??= (double[])outcome.X.Clone();
                    x[j] = system.Start[j];
                }
            }
        }

        if (x is null)
            return outcome;
        var r = new double[outcome.Residuals.Length];
        Evaluate(system, x, r, []);
        return outcome with { X = x, Residuals = r };
    }

    // The warning that reference geometry's projection degenerated, naming the entities in the sketch's order; null if none did
    private static Diagnostic? Degenerated(ConstrainedSketch sketch)
    {
        var degenerated = sketch.Entities.Where(e => e.Degenerated is not null).ToArray();
        if (degenerated.Length == 0)
            return null;
        string message = "Projected geometry degenerated: " + string.Join("; ", degenerated.Select(e => e.Degenerated)) + ".";
        return Issue.Warning(SketchCodes.ProjectionDegenerate, message, degenerated.Select(e => e.Id));
    }

    // A warning for each constraint drawn on neither side whose side the solve chose (Swarf's request 25), in the rows' order
    private static IEnumerable<Diagnostic> SidesChosen(SketchSystem system) =>
        system.ChosenSides.Select(c =>
        {
            string id = system.Owners[c.Owner];
            string message = $"'{id}' is met on a side the solve chose: {c.Drawn}, so neither side was nearer. If it is meant to be on the other "
                             + "side, draw it a little way off on that side.";
            return Issue.Warning(SketchCodes.SideChosen, message, [id, .. c.Entities]);
        });

    private static Diagnostic? Diagnose(SketchSystem system, Outcome outcome, double[] largest, ConstrainedSketch solved)
    {

        // Not converged: the owners furthest from holding, the furthest first (ties in the solver's order)
        int[] far = [.. Enumerable.Range(0, largest.Length).Where(k => !(largest[k] <= ConstrainedSketch.Tolerance))
                                  .OrderByDescending(k => double.IsNaN(largest[k]) ? double.PositiveInfinity : largest[k]).ThenBy(k => k)];
        if (far.Length > 0)
        {
            string named = string.Join(", ", far.Take(3).Select(k => $"'{system.Owners[k]}' ({Mm(largest[k])})"));
            string more = far.Length > 3 ? $" and {far.Length - 3} more" : "";
            string message = $"The sketch didn't converge: after {outcome.Steps} steps {far.Length} of its constraints were still more than "
                             + $"{Mm(ConstrainedSketch.Tolerance)} from holding, the furthest {named}{more}.";
            return Issue.Error(SketchCodes.NotConverged, message, far.Select(k => system.Owners[k]));
        }

        // Collapsed geometry, in the sketch's order
        var collapsed = new List<(string Id, string Why)>();
        foreach (var e in solved.Entities)
        {
            if (IsDegenerate(e, out string why))
                collapsed.Add((e.Id, why));
        }

        if (collapsed.Count > 0)
        {
            string message = "The solved sketch has collapsed: " + string.Join("; ", collapsed.Select(c => $"'{c.Id}' {c.Why}")) + ".";
            return Issue.Error(SketchCodes.Degenerate, message, collapsed.Select(c => c.Id));
        }

        // What no equation says
        var failed = new List<(string Id, string Why)>();
        foreach (var check in system.Checks)
        {
            if (Holds(check, outcome.X, out string why))
                continue;
            string id = system.Owners[check.Owner];
            if (!failed.Exists(f => f.Id == id))
                failed.Add((id, why));
        }

        if (failed.Count > 0)
        {
            string message = "Every equation holds, but not every constraint: " + string.Join("; ", failed.Select(f => $"'{f.Id}' {f.Why}")) + ".";
            return Issue.Error(SketchCodes.Unsatisfied, message, failed.Select(f => f.Id));
        }

        return null;
    }

    /// <summary>Whether an entity has collapsed, so no edge can be made of it, and how.</summary>
    internal static bool IsDegenerate(SketchEntity entity, out string why)
    {
        const double tolerance = ConstrainedSketch.Tolerance;
        switch (entity)
        {
            case SketchLine line when !(line.Length > tolerance):
                why = $"is a line of length {Mm(line.Length)}";
                return true;
            case SketchCircle circle when !(circle.Radius > tolerance):
                why = $"is a circle of radius {Mm(circle.Radius)}";
                return true;
            case SketchArc arc when !(arc.Radius > tolerance):
                why = $"is an arc of radius {Mm(arc.Radius)}";
                return true;
            case SketchArc arc when !(SketchEntity.Distance(arc.Start, arc.End) > tolerance):
                why = "is an arc whose start and end meet";
                return true;
            case IEllipse ellipse when !(SketchEntity.Distance(ellipse.Center, ellipse.Major) > tolerance):
                why = $"is {ConstrainedSketch.KindName(entity)} of major radius {Mm(SketchEntity.Distance(ellipse.Center, ellipse.Major))}";
                return true;
            case IEllipse ellipse when !(ellipse.MinorRadius > tolerance):
                why = $"is {ConstrainedSketch.KindName(entity)} of minor radius {Mm(ellipse.MinorRadius)}";
                return true;
            case SketchEllipseArc arc when !(SketchEntity.Distance(arc.Start, arc.End) > tolerance):
                why = "is an elliptical arc whose start and end meet";
                return true;
            case SketchSpline spline when !(SketchEntity.Distance(spline.ControlPoints[0], spline.ControlPoints[1]) > tolerance):
                why = "is a spline whose first leg has no length (its tangent at its start is undefined)";
                return true;
            case SketchSpline spline when !(SketchEntity.Distance(spline.ControlPoints[^2], spline.ControlPoints[^1]) > tolerance):
                why = "is a spline whose last leg has no length (its tangent at its end is undefined)";
                return true;
            default:
                why = "";
                return false;
        }
    }

    internal static bool Holds(in Check check, double[] x, out string why)
    {
        switch (check.Kind)
        {
            case CheckKind.AngleSense:
            {
                double ux = x[check.I1] - x[check.I0], uy = x[check.I1 + 1] - x[check.I0 + 1];
                double vx = x[check.I3] - x[check.I2], vy = x[check.I3 + 1] - x[check.I2 + 1];
                double dot = ux * vx + uy * vy, cross = ux * vy - uy * vx;
                double measured = KerfAngles.Atan2Degrees(cross, dot);
                why = $"measures {Degrees(measured)}, the opposite way round";
                return check.C * dot + check.S * cross > 0;
            }

            case CheckKind.InSweep:
            {
                double cx = x[check.I1], cy = x[check.I1 + 1];
                double px = x[check.I0], py = x[check.I0 + 1];
                double sx = x[check.I2], sy = x[check.I2 + 1], ex = x[check.I3], ey = x[check.I3 + 1];
                why = "has its point outside the arc";
                if (Near(px, py, sx, sy) || Near(px, py, ex, ey))
                    return true;
                double sweep = Angle(cx, cy, sx, sy, ex, ey), toPoint = Angle(cx, cy, sx, sy, px, py);
                return toPoint <= sweep;
            }

            case CheckKind.WithinSpline:
            {
                // The parameter within [0, spans], the spline's own ends (unit 19D2)
                double t = x[check.I0];
                why = "has its point beyond the spline's ends";
                return t >= 0 && t <= check.C;
            }

            case CheckKind.TangentSide:
            {
                double ax = x[check.I1], ay = x[check.I1 + 1];
                double cross = (x[check.I2] - ax) * (x[check.I0 + 1] - ay) - (x[check.I2 + 1] - ay) * (x[check.I0] - ax);
                why = "touches on the other side of the line from the one drawn";
                return check.C * cross > 0;
            }

            case CheckKind.TangentTouch:
            {
                double ux = x[check.I1] - x[check.I0], uy = x[check.I1 + 1] - x[check.I0 + 1];
                double vx = x[check.I3] - x[check.I2], vy = x[check.I3 + 1] - x[check.I2 + 1];
                why = check.C < 0 ? "touches with one inside the other, drawn outside each other" : "touches outside, drawn one inside the other";
                if (!(check.C * (ux * vx + uy * vy) > 0))
                    return false;
                why = "touches inside, with the other of the two the larger, the reverse of the drawing";
                return check.C < 0 || check.S * (Math.Sqrt(ux * ux + uy * uy) - Math.Sqrt(vx * vx + vy * vy)) >= 0;
            }

            case CheckKind.NormalTouch:
            {
                var (ux, uy) = SketchSystem.NormalAt(x, check.I0, check.I1, check.I2);
                var (vx, vy) = SketchSystem.NormalAt(x, check.I3, check.I4, check.I5);
                why = check.C < 0 ? "touches with one inside the other, drawn outside each other" : "touches outside, drawn one inside the other";
                return check.C * (ux * vx + uy * vy) > 0;
            }

            case CheckKind.Unwritable:
                why = "is a tangency between an ellipse and a curve with no point held on both, which no equation of the solver's can say: "
                      + "join an end of each (Coincident) or hold a point on both (On), and it is written there";
                return false;

            default:
            {
                double ax = x[check.I1], ay = x[check.I1 + 1], bx = x[check.I2], by = x[check.I2 + 1];
                double px = x[check.I0], py = x[check.I0 + 1];
                double dx = bx - ax, dy = by - ay;
                double length = Math.Sqrt(dx * dx + dy * dy);
                double along = length == 0 ? 0 : ((px - ax) * dx + (py - ay) * dy) / length;
                why = "has its point beyond the line's ends";
                return along >= -ConstrainedSketch.Tolerance && along <= length + ConstrainedSketch.Tolerance;
            }
        }
    }

    private static bool Near(double ax, double ay, double bx, double by)
    {
        double dx = bx - ax, dy = by - ay;
        return dx * dx + dy * dy <= ConstrainedSketch.Tolerance * ConstrainedSketch.Tolerance;
    }

    // The counter-clockwise angle from (a − c) to (b − c), in degrees in [0, 360)
    private static double Angle(double cx, double cy, double ax, double ay, double bx, double by)
    {
        double ux = ax - cx, uy = ay - cy, vx = bx - cx, vy = by - cy;
        double angle = KerfAngles.Atan2Degrees(ux * vy - uy * vx, ux * vx + uy * vy);
        return angle < 0 ? angle + 360.0 : angle;
    }

    private static string Mm(double value) => value.ToString("G4", CultureInfo.InvariantCulture) + " mm";

    private static string Degrees(double value) => value.ToString("G6", CultureInfo.InvariantCulture) + "°";
}
