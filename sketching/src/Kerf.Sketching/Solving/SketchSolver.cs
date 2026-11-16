using System.Collections.Immutable;
using System.Globalization;
using Kerf.Sketching.Diagnostics;
using Kerf.Sketching.Numerics;

namespace Kerf.Sketching.Solving;

/// <summary>
/// The solve (sketching/docs/solver.md): Newton's method with Levenberg–Marquardt damping from the drawn positions, each
/// step the least-squares solution of [J; √λ·I]·δ ≈ [−r; 0] by <see cref="DenseQr"/>, then the checks no equation can
/// make, and the result. Everything in it is deterministic (decision 31003): only + − × ÷ and √ on the numbers solved,
/// each sum in a fixed order, no parallelism, and no dictionary's order deciding anything.
/// </summary>
internal static class SketchSolver
{
    /// <summary>The most steps, accepted or not, before the solve gives up.</summary>
    internal const int MaxSteps = 100;

    private const double InitialDamping = 1e-3;   // τ: λ starts at τ·max (JᵀJ)ᵢᵢ (Madsen, Nielsen and Tingleff, 2004)
    private const double MaxDamping = 1e20;       // past this, no step lowers the residuals: a local minimum

    /// <summary>The most steps of the nearest-point phase, after the equations hold.</summary>
    internal const int MaxNearestSteps = 20;

    /// <summary>How far, relative to the sketch's size, a nearest-point step may leave the residuals for the next to correct.</summary>
    internal const double NearestSlack = 1e-4;

    /// <summary>
    /// Where R's diagonal, relative to its first element, counts as zero in the nearest-point phase's minimum-norm solve:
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
        int m = system.Rows.Length, n = system.VariableCount;
        var x = (double[])start.Clone();
        var r = new double[m];
        var jacobian = new double[m * n];
        Evaluate(system, x, r, jacobian);
        if (m == 0 || MaxAbs(r) == 0)
            return new(x, r, 0);
        int steps = MaxAbs(r) <= ConstrainedSketch.Tolerance ? 0 : Damped(system, ref x, ref r, ref jacobian);
        if (MaxAbs(r) <= ConstrainedSketch.Tolerance)
            steps += Nearest(system, start, ref x, ref r, ref jacobian);
        return new(x, r, steps);
    }

    /// <summary>
    /// The damped phase: Levenberg–Marquardt steps until every residual is within <see cref="ConstrainedSketch.Tolerance"/>,
    /// or no step lowers them, or <see cref="MaxSteps"/>. Its count of steps.
    /// </summary>
    internal static int Damped(SketchSystem system, ref double[] x, ref double[] r, ref double[] jacobian)
    {
        int m = system.Rows.Length, n = system.VariableCount;
        double cost = SumOfSquares(r);
        double damping = 0;
        for (int j = 0; j < n; j++)
        {
            double s = 0;
            for (int i = 0; i < m; i++)
                s += jacobian[i * n + j] * jacobian[i * n + j];
            if (s > damping)
                damping = s;
        }

        damping = damping > 0 ? InitialDamping * damping : InitialDamping;
        double growth = 2;
        var rNew = new double[m];
        var jNew = new double[m * n];
        int steps = 0;
        while (steps < MaxSteps)
        {
            steps++;
            double[] delta = Step(jacobian, r, m, n, damping);

            // The decrease the linear model predicts: ‖r‖² − ‖r + J·δ‖²
            double predictedCost = 0;
            for (int i = 0; i < m; i++)
            {
                double ri = r[i];
                for (int j = 0; j < n; j++)
                    ri += jacobian[i * n + j] * delta[j];
                predictedCost += ri * ri;
            }

            double predicted = cost - predictedCost;
            var xNew = new double[n];
            for (int j = 0; j < n; j++)
                xNew[j] = x[j] + delta[j];
            Evaluate(system, xNew, rNew, jNew);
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

    /// <summary>
    /// The nearest-point phase: once the equations hold, steps to the solution nearest the drawing (sketching/docs/solver.md).
    /// Each step is the minimum-norm move from the drawn positions x₀ onto the equations linearised at x,
    /// x' = x₀ + J⁺·(J·(x − x₀) − r), whose fixed points are where r = 0 and x − x₀ is normal to the solutions (the
    /// first-order conditions for the nearest). A step may leave the residuals off by up to <see cref="NearestSlack"/> of
    /// the sketch's size, for the next to correct; the phase stops when a step moves nothing by more than 10⁻¹² of the
    /// sketch's size and the equations hold, or after <see cref="MaxNearestSteps"/>, or if a step goes past the slack.
    /// It ends at the last iterate where the equations held within the tolerance. Its count of steps.
    /// </summary>
    internal static int Nearest(SketchSystem system, double[] start, ref double[] x, ref double[] r, ref double[] jacobian)
    {
        int m = system.Rows.Length, n = system.VariableCount;
        double size = 1;
        for (int j = 0; j < n; j++)
        {
            double a = Math.Abs(start[j]);
            if (a > size)
                size = a;
        }

        var c = new double[m];
        var rNew = new double[m];
        var jNew = new double[m * n];
        double[] heldX = x, heldR = (double[])r.Clone(), heldJ = (double[])jacobian.Clone();   // the last iterate that held
        int steps = 0;
        while (steps < MaxNearestSteps)
        {
            steps++;
            for (int i = 0; i < m; i++)
            {
                double sum = 0;
                for (int j = 0; j < n; j++)
                    sum += jacobian[i * n + j] * (x[j] - start[j]);
                c[i] = sum - r[i];
            }

            // Jᵀ by columns is J by rows: the factorisation of Jᵀ, pivoting over the equations
            var qr = new DenseQr((double[])jacobian.Clone(), n, m);
            double[] w = qr.MinimumNormTransposedSolve(c, qr.Rank(RankTolerance));
            var xNew = new double[n];
            double moved = 0;
            for (int j = 0; j < n; j++)
            {
                xNew[j] = start[j] + w[j];
                double d = Math.Abs(xNew[j] - x[j]);
                if (d > moved)
                    moved = d;
            }

            Evaluate(system, xNew, rNew, jNew);
            double off = MaxAbs(rNew);
            if (!(off <= NearestSlack * size))
                break;
            x = xNew;
            (r, rNew) = (rNew, r);
            (jacobian, jNew) = (jNew, jacobian);
            if (off <= ConstrainedSketch.Tolerance)
            {
                heldX = x;
                heldR = (double[])r.Clone();
                heldJ = (double[])jacobian.Clone();
                if (moved <= 1e-12 * size)
                    break;
            }
        }

        x = heldX;
        r = heldR;
        jacobian = heldJ;
        return steps;
    }

    /// <summary>δ minimising ‖J·δ + r‖² + λ‖δ‖², as the least-squares solution of the augmented system.</summary>
    internal static double[] Step(double[] jacobian, double[] r, int m, int n, double damping)
    {
        int rows = m + n;
        var a = new double[rows * n];
        for (int j = 0; j < n; j++)
        {
            int column = j * rows;
            for (int i = 0; i < m; i++)
                a[column + i] = jacobian[i * n + j];
        }

        double root = Math.Sqrt(damping);
        for (int j = 0; j < n; j++)
            a[j * rows + m + j] = root;
        var b = new double[rows];
        for (int i = 0; i < m; i++)
            b[i] = -r[i];
        return new DenseQr(a, rows, n).SolveLeastSquares(b);
    }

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
        // The solved entities, in the sketch's order
        var solvedById = new Dictionary<string, SketchEntity>(StringComparer.Ordinal);
        foreach (var e in system.Entities)
        {
            int o = system.Offset(e.Id);
            int count = e is SketchCircle ? 3 : 2 * e.PointNames.Length;
            solvedById.Add(e.Id, e.With(outcome.X.AsSpan(o, count)));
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
        var issue = diagnosis.Error;
        ImmutableArray<SketchIssue> issues = issue is null ? diagnosis.Warnings : [issue, .. diagnosis.Warnings];
        var solution = new SketchSolution(solved, driven.ToImmutable(), residuals.MoveToImmutable(), outcome.Steps, issues,
                                          diagnosis.DegreesOfFreedom, diagnosis.FreeEntities);
        ImmutableArray<Diagnostic> warnings = [.. diagnosis.Warnings.Select(w => Diagnostic.Warning(w.Code, w.Message))];
        return issue is null
            ? Result<SketchSolution>.Success(solution, warnings)
            : Result<SketchSolution>.Invalid(solution, Diagnostic.Error(issue.Code, issue.Message), warnings);
    }

    private static SketchIssue? Diagnose(SketchSystem system, Outcome outcome, double[] largest, ConstrainedSketch solved)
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
            return new SketchIssue(Severity.Error, SketchCodes.NotConverged, message, [.. far.Select(k => system.Owners[k])]);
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
            return new SketchIssue(Severity.Error, SketchCodes.Degenerate, message, [.. collapsed.Select(c => c.Id)]);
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
            return new SketchIssue(Severity.Error, SketchCodes.Unsatisfied, message, [.. failed.Select(f => f.Id)]);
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
