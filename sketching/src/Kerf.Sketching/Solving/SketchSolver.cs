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

    public static Result<SketchSolution> Solve(ConstrainedSketch sketch, DiagnosticsDepth depth = DiagnosticsDepth.Full, double otherAnswerWithin = 0)
    {
        var system = new SketchSystem(sketch);
        var outcome = Run(system, system.Start);
        return Assemble(system, outcome, depth, otherAnswerWithin);
    }

    /// <summary>
    /// Where a solve ended, and, if it ended from a turned start (<see cref="Turned"/>), the owners whose turn was a choice:
    /// drawn exactly as far from holding one way as the other.
    /// </summary>
    internal readonly record struct Outcome(double[] X, double[] Residuals, int Steps, int[]? Chosen = null);

    /// <summary>
    /// The solve from <paramref name="start"/> (sketching/docs/solver.md gives the rules): the damped phase until the
    /// equations hold, then the nearest-point phase.
    /// </summary>
    internal static Outcome Run(SketchSystem system, double[] start)
    {
        var problem = Problem(system.Sketch, system.Rows, system.VariableCount, dragged: false);
        var outcome = Attempt(problem, start, Size(start));
        if (MaxAbs(outcome.Residuals) <= ConstrainedSketch.Tolerance && Shrunk(system, outcome.X) is null)
            return outcome;

        // Failed from the drawing: from the drawing with each angle drawn more than 45° from holding (or whose line the
        // failed solve collapsed) turned to hold, its first line, then its second (Turned); the first that holds, every
        // check after the equations too, is the solve's, else the drawing's failure stands. Only the rows connected to
        // those turned (by the variables they share) are solved again, the rest kept where the failed solve left them: the
        // parts apart from them would solve as they did (the review of 7236255dd: a grid of 200 with ten small conflicts
        // apart, re-solved whole in the solve and in each of the search's subsets, cost 2.3 times the bytes). The steps of
        // every attempt are counted
        int steps = outcome.Steps;
        foreach (bool first in (ReadOnlySpan<bool>)[true, false])
        {
            if (Turned(system, start, outcome.X, first) is not { } turned)
                break;
            var x = (double[])outcome.X.Clone();
            foreach (var (rows, key) in Parts(system, problem.Pattern.RowVariables, turned.Rows, first))
            {
                // A part is kept only as solved from the drawing: a solve from another start (the first certificate's
                // second point, moved off the drawing) solves its own, never one kept from the drawing (the review of
                // 41afeb0c4)
                bool fromDrawing = ReferenceEquals(start, system.Start);
                if (!fromDrawing || !system.TurnedParts.TryGetValue(key, out var part))
                {
                    // Solved over its own variables alone, so that its cost is the part's, not the sketch's
                    var (compact, blocks, read) = Compact(system, rows);
                    var solved = Attempt(new SparseProblem(compact, blocks.Length, new KktPattern(blocks.Length, SparseProblem.RowVariables(compact))),
                                         [.. blocks.Select(v => turned.X[v])], Size(system.Start));
                    part = ([.. read.Select(k => blocks[k])], [.. read.Select(k => solved.X[k])], solved.Steps);
                    if (fromDrawing)
                        system.TurnedParts.Add(key, part);
                }

                steps += part.Steps;
                for (int k = 0; k < part.Variables.Length; k++)
                    x[part.Variables[k]] = part.Values[k];
            }

            var r = new double[system.Rows.Length];
            Evaluate(system, x, r, []);
            var again = new Outcome(x, r, steps, turned.Chosen);
            if (Held(system, again))
                return again;
        }

        return outcome with { Steps = steps };
    }

    /// <summary>
    /// The parts a turned start solves again: for each set of rows connected through the variables they read that holds
    /// some of <paramref name="seeds"/> (the rows turned, indices into the system's rows), its rows in the system's order,
    /// and its key in <see cref="SketchSystem.TurnedParts"/>: which turn, the rows turned in it and all its rows, by their
    /// owners' ids. A part's solve depends on those alone: its rows read no variable of any other.
    /// </summary>
    private static IEnumerable<(Row[] Rows, string Key)> Parts(SketchSystem system, int[][] variables, List<int> seeds, bool first)
    {
        var rows = system.Rows;

        // Each variable's rows, as one array in variable order, from the rows' variables the failed solve worked out
        var first0 = new int[system.VariableCount + 1];
        foreach (var vars in variables)
        {
            foreach (int v in vars)
                first0[v + 1]++;
        }

        for (int v = 0; v < system.VariableCount; v++)
            first0[v + 1] += first0[v];
        var byVariable = new int[first0[^1]];
        var fill = (int[])first0.Clone();
        for (int i = 0; i < variables.Length; i++)
        {
            foreach (int v in variables[i])
                byVariable[fill[v]++] = i;
        }

        var seen = new bool[rows.Length];
        var inVariables = new bool[system.VariableCount];
        var isSeed = new bool[rows.Length];
        foreach (int i in seeds)
            isSeed[i] = true;
        foreach (int seed in seeds)
        {
            if (seen[seed])
                continue;
            var part = new List<int>();
            var queue = new Queue<int>();
            seen[seed] = true;
            queue.Enqueue(seed);
            while (queue.Count > 0)
            {
                int i = queue.Dequeue();
                part.Add(i);
                foreach (int v in variables[i])
                {
                    if (inVariables[v])
                        continue;
                    inVariables[v] = true;
                    for (int k = first0[v]; k < first0[v + 1]; k++)
                    {
                        int j = byVariable[k];
                        if (!seen[j])
                        {
                            seen[j] = true;
                            queue.Enqueue(j);
                        }
                    }
                }
            }

            part.Sort();
            string key = (first ? "1|" : "2|") + string.Join(",", part.Where(i => isSeed[i]).Select(i => system.Owners[rows[i].Owner]))
                         + "|" + string.Join(",", part.Select(i => system.Owners[rows[i].Owner]));
            yield return ([.. part.Select(i => rows[i])], key);
        }
    }

    /// <summary>
    /// The start turned for a solve that failed from the drawing (sketching/docs/solver.md, "A turned start"; Swarf's
    /// request 18): each angle's row of a parallel, perpendicular, collinear, angle or sweep drawn more than 45° from
    /// holding, or whose line the failed solve (<paramref name="failed"/>) collapsed (<see cref="Shrunk"/>), has its first
    /// direction turned about its middle to an angle that holds it (<paramref name="first"/>), or its second (otherwise),
    /// keeping its length. An angle or a sweep is turned to the angle asked, never its opposite, which its check would
    /// refuse; a parallel, perpendicular or collinear to the nearer of its two, and where they are as near (drawn exactly
    /// between them) that is a choice, said (<see cref="Outcome.Chosen"/>). Tangencies keep the side drawn and aren't
    /// turned. Null if no row is to be turned. Only + − × ÷ and √ (decision 2482).
    /// </summary>
    private static (double[] X, int[] Chosen, List<int> Rows)? Turned(SketchSystem system, double[] start, double[] failed, bool first)
    {
        double[]? x = null;
        var chosen = new List<int>();
        var turnedRows = new List<int>();
        for (int index = 0; index < system.Rows.Length; index++)
        {
            var row = system.Rows[index];
            var t = row.T1;
            if (t.Kind != TermKind.Angle || row.T2.Kind != TermKind.None || row.Constant != 0)
                continue;
            var kind = system.Sketch.Constraint(system.Owners[row.Owner]).Kind;
            bool sensed = kind is SketchConstraintKind.Angle or SketchConstraintKind.SweepAngle;
            if (!sensed && kind is not (SketchConstraintKind.Parallel or SketchConstraintKind.Perpendicular or SketchConstraintKind.Collinear))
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
            if (!(Math.Abs(off) > Math.Abs(along)) && !Collapsed(failed, t.I0, t.I1, lu) && !Collapsed(failed, t.I2, t.I3, lv))
                continue;
            x ??= (double[])start.Clone();
            turnedRows.Add(index);
            // Drawn as far from one angle that holds as from the other (a parallel or perpendicular a quarter turn off
            // exactly, to the rounding of the drawn numbers): the turn's sense is the solve's choice
            if (!sensed && !(Math.Abs(along) > 1e-12 * lu * lv))
                chosen.Add(row.Owner);
            if (first)
            {
                // u along v turned back by θ (φ = θ), or for a relation without a sense the opposite way (φ = θ + 180°)
                // where that is nearer u's own way
                double wx = (c * vx + s * vy) / lv, wy = (c * vy - s * vx) / lv;
                double sign = sensed || wx * ux + wy * uy >= 0 ? 1 : -1;
                Place(x, t.I0, t.I1, sign * wx, sign * wy, lu);
            }
            else
            {
                // v along u turned on by θ, or the opposite way, as above
                double wx = (c * ux - s * uy) / lu, wy = (s * ux + c * uy) / lu;
                double sign = sensed || wx * vx + wy * vy >= 0 ? 1 : -1;
                Place(x, t.I2, t.I3, sign * wx, sign * wy, lv);
            }
        }

        return x is null ? null : (x, [.. chosen], turnedRows);

        // Whether the failed solve left the segment from a to b, drawn this long, collapsed as Shrunk judges a line
        static bool Collapsed(double[] at, int a, int b, double drawn)
        {
            double dx = at[b] - at[a], dy = at[b + 1] - at[a + 1];
            double length = Math.Sqrt(dx * dx + dy * dy);
            return length < CollapsedBelow && length < drawn * CollapsedFraction;
        }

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

    /// <summary>
    /// Below this length, 10⁻³ mm, a line an angle's row reads holds its angle only to within about 10⁻⁴ radian (the
    /// tolerance over its length), and is taken as collapsed, if also under <see cref="CollapsedFraction"/> of its drawn
    /// length and not sized by a <c>Length</c> of its own (unit K4: a line left at 10⁻⁷ mm meets any angle).
    /// </summary>
    internal const double CollapsedBelow = 10000 * ConstrainedSketch.Tolerance;

    /// <summary>The fraction of its drawn length a line must be under, besides <see cref="CollapsedBelow"/>, to be taken as collapsed.</summary>
    internal const double CollapsedFraction = 0.01;

    /// <summary>
    /// The first line, in the order of ids, that an angle's row, a horizontal or a vertical reads and that <paramref name="x"/>
    /// has collapsed: shorter than <see cref="CollapsedBelow"/> and than <see cref="CollapsedFraction"/> of its drawn length,
    /// and not sized by a <c>Length</c> of its own; and its length there. Null if none.
    /// </summary>
    internal static (AngleLine Line, double Length)? Shrunk(SketchSystem system, double[] x)
    {
        foreach (var line in system.AngleLines)
        {
            if (line.Sized)
                continue;
            int a = line.Start;
            double dx = x[a + 2] - x[a], dy = x[a + 3] - x[a + 1];
            double length = Math.Sqrt(dx * dx + dy * dy);
            if (length < CollapsedBelow && length < line.Drawn * CollapsedFraction)
                return (line, length);
        }

        return null;
    }

    // Whether an attempt from a turned start holds: every residual within the tolerance, no line an angle reads collapsed,
    // and every check after the equations met (a turn must never trade a failure for a constraint met the wrong way round)
    private static bool Held(SketchSystem system, Outcome outcome)
    {
        if (!(MaxAbs(outcome.Residuals) <= ConstrainedSketch.Tolerance) || Shrunk(system, outcome.X) is not null)
            return false;
        foreach (var check in system.Checks)
        {
            if (!Holds(check, outcome.X, out _))
                return false;
        }

        return true;
    }

    private static Outcome Attempt(SketchSystem system, double[] start) =>
        Attempt(Problem(system.Sketch, system.Rows, system.VariableCount, dragged: false), start, Size(start));

    /// <summary>
    /// A part's rows over its own variables: the whole coordinate blocks of the entities its rows read, and the parameters
    /// on splines they read, renumbered in order, so that what a term keeps relative to an entity's first coordinate (an
    /// ellipse's minor radius, a spline's control points) stays true. With the old index of each new variable, and which
    /// new variables the rows read (those alone are the part's to give back).
    /// </summary>
    private static (Row[] Rows, int[] Blocks, int[] Read) Compact(SketchSystem system, Row[] rows)
    {
        int n = system.VariableCount;
        var used = new bool[n];
        foreach (var vars in SparseProblem.RowVariables(rows))
        {
            foreach (int v in vars)
                used[v] = true;
        }

        var keep = new bool[n];
        foreach (var e in system.Entities)
        {
            int o = system.Offset(e.Id), count = e.CoordinateCount;
            bool any = false;
            for (int j = o; j < o + count && !any; j++)
                any = used[j];
            for (int j = o; any && j < o + count; j++)
                keep[j] = true;
        }

        for (int j = system.FirstParameter; j < n; j++)
            keep[j] |= used[j];
        var map = new int[n];
        var blocks = new List<int>();
        for (int j = 0; j < n; j++)
        {
            map[j] = keep[j] ? blocks.Count : -1;
            if (keep[j])
                blocks.Add(j);
        }

        var compact = new Row[rows.Length];
        for (int i = 0; i < rows.Length; i++)
            compact[i] = rows[i] with { T1 = Map(rows[i].T1), T2 = Map(rows[i].T2), T3 = Map(rows[i].T3) };
        return (compact, [.. blocks], [.. Enumerable.Range(0, blocks.Count).Where(k => used[blocks[k]])]);

        // A term's variables renumbered: a spline point's first control point and its parameter (its count and degree are
        // numbers, not indices); every other kind's indices, those it uses
        Term Map(Term t) => t.Kind switch
        {
            TermKind.None => t,
            TermKind.SplinePoint => t with { I0 = map[t.I0], I3 = map[t.I3] },
            _ => t with { I0 = M(t.I0), I1 = M(t.I1), I2 = M(t.I2), I3 = M(t.I3) },
        };

        int M(int i) => i < 0 ? i : map[i];
    }

    private static Outcome Attempt(SparseProblem problem, double[] start, double size)
    {
        int m = problem.RowCount;
        var x = (double[])start.Clone();
        var r = new double[m];
        var jacobian = new double[problem.JacobianCount];
        problem.Evaluate(x, r, jacobian);
        if (m == 0 || MaxAbs(r) == 0)
            return new(x, r, 0);
        int steps = MaxAbs(r) <= ConstrainedSketch.Tolerance ? 0 : Damped(problem, ref x, ref r, ref jacobian);
        if (MaxAbs(r) <= ConstrainedSketch.Tolerance)
            steps += Newton(problem, start, null, 0, size, ref x, ref r, ref jacobian);
        return new(x, r, steps);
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

    private static Result<SketchSolution> Assemble(SketchSystem system, Outcome outcome, DiagnosticsDepth depth, double otherAnswerWithin = 0)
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
                driven.Add(SketchMeasure.Of(constraint, Measures.Of(constraint, solved)));
        }

        // 17B's diagnostics (sketching/docs/diagnostics.md): freedom, redundancy and flips; a conflict named on failure
        var diagnosis = SketchDiagnostics.Analyse(system, outcome, solved, Diagnose(system, outcome, largest, solved), depth, otherAnswerWithin);
        var error = diagnosis.Error;
        // A side the solve chose, and a line it shrank to meet an angle, are said only where the solve diagnoses, as every
        // warning but a projection's is (SketchSolveOptions.Diagnose)
        ImmutableArray<Diagnostic> warnings = depth == Diagnostics.DiagnosticsDepth.None
            ? diagnosis.Warnings
            : [.. diagnosis.Warnings, .. SidesChosen(system, outcome), .. (error is null ? LinesShrunk(system, outcome.X) : [])];
        if (Degenerated(system.Sketch) is { } degenerated)
            warnings = warnings.Add(degenerated);
        // Points found after solving (decision 84007): only where the sketch has any
        var (derivedValues, derivedWarnings) = SketchSolution.FindDerived(solved);
        warnings = warnings.AddRange(derivedWarnings);
        // The solution holds the result's diagnostics, the same list in the same order: one set, read from either
        ImmutableArray<Diagnostic> issues = error is null ? warnings : [.. warnings, error];
        var solution = new SketchSolution(solved, driven.ToImmutable(), residuals.MoveToImmutable(), outcome.Steps, issues,
                                          diagnosis.DegreesOfFreedom, diagnosis.FreeEntities) { Derived = derivedValues };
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
        return Issue.Warning(SketchingDiagnostics.ProjectionDegenerate, message, degenerated.Select(e => e.Id));
    }

    // A warning for each constraint drawn on neither side whose side the solve chose (Swarf's request 25), in the rows'
    // order, then each whose turn from a turned start was a choice
    private static IEnumerable<Diagnostic> SidesChosen(SketchSystem system, Outcome outcome)
    {
        foreach (var c in system.ChosenSides)
        {
            string id = system.Owners[c.Owner];
            string message = $"'{id}' is met on a side the solve chose, as none was drawn: {c.Drawn}. If it is meant to be on the other side, "
                             + "draw it a little way off on that side.";
            yield return Issue.Warning(SketchingDiagnostics.SideChosen, message, [id, .. c.Entities]);
        }

        foreach (int owner in outcome.Chosen ?? [])
        {
            string id = system.Owners[owner];
            var references = system.Sketch.Constraint(id).References;
            string message = $"'{id}' is met by a turn whose way the solve chose: its lines were drawn exactly as far from holding it one way "
                             + "as the other, so one was turned, and either way would do. If it is meant to turn the other way, draw it a little "
                             + "way turned that way.";
            yield return Issue.Warning(SketchingDiagnostics.SideChosen, message, [id, .. references]);
        }
    }

    /// <summary>The fraction of its drawn length below which a line shrunk to meet an angle drawn far from holding is said.</summary>
    internal const double ShrunkFraction = 0.25;

    // A warning for each line, in the order of ids, that a parallel, perpendicular, collinear, angle, horizontal or vertical
    // drawn more than 45° from holding reads, and that the solve left under a quarter of its drawn length, with no Length of
    // its own: the nearest way to meet the angle was to shrink the line rather than turn it, which nothing asked for. Judged
    // after the solve, so it changes no number
    private static IEnumerable<Diagnostic> LinesShrunk(SketchSystem system, double[] x)
    {
        foreach (var line in system.AngleLines)
        {
            if (line.Sized || line.FarRows.Length == 0)
                continue;
            int a = line.Start;
            double dx = x[a + 2] - x[a], dy = x[a + 3] - x[a + 1];
            double length = Math.Sqrt(dx * dx + dy * dy);
            if (!(length < ShrunkFraction * line.Drawn))
                continue;
            string[] constraints = [.. line.FarRows.Select(k => system.Owners[k]).Order(StringComparer.Ordinal)];
            string message = $"'{line.Id}' has shrunk from {Mm(line.Drawn)} as drawn to {Mm(length)} to meet {Diagnostics.SketchDiagnostics.Names(constraints)}, "
                             + "drawn more than 45° from holding: the nearest way was to shrink the line rather than turn it. If it is meant to keep "
                             + "its length, give it a Length, or draw it nearer the angle.";
            var warning = Issue.Warning(SketchingDiagnostics.LineShrunk, message, [line.Id, .. constraints]);
            yield return Issue.With(Issue.With(warning, SketchValues.DrawnLength, line.Drawn), SketchValues.Length, length);
        }
    }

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
            return Issue.Error(SketchingDiagnostics.NotConverged, message, far.Select(k => system.Owners[k]));
        }

        // An offset of an arc or circle by its radius or more: the rows hold there too, its copy's points through the centre
        // and out the other side, so it is said here, naming the offset and its copy, before the copy is found collapsed
        // (Swarf's request 36)
        var inside = new List<OffsetRadius>();
        foreach (var offset in system.OffsetRadii)
        {
            if (!(offset.Left(outcome.X) > ConstrainedSketch.Tolerance))
                inside.Add(offset);
        }

        if (inside.Count > 0)
        {
            string message = "An offset reaches its original's centre: " + string.Join("; ", inside.Select(f =>
            {
                double radius = f.Left(outcome.X) + f.Distance;
                return $"'{system.Owners[f.Owner]}' offsets '{f.Original}' by {Mm(f.Distance)} towards its centre, but its radius is {Mm(radius)}, "
                       + $"so its copy '{f.Copy}' would pass through the centre";
            })) + ". Make the offset less than the radius, or offset the other way.";
            return Issue.Error(SketchingDiagnostics.Degenerate, message, inside.SelectMany(f => new[] { system.Owners[f.Owner], f.Copy, f.Original }).Distinct());
        }

        // Collapsed geometry, in the sketch's order: of no length, or a line an angle reads shrunk too short to hold it
        // (unit K4: at 10⁻⁷ mm a line meets any angle, so a contradiction of angles solved)
        var shrunk = new Dictionary<string, (AngleLine Line, double Length)>(StringComparer.Ordinal);   // lookup only
        foreach (var line in system.AngleLines)
        {
            int a = line.Start;
            double dx = outcome.X[a + 2] - outcome.X[a], dy = outcome.X[a + 3] - outcome.X[a + 1];
            double length = Math.Sqrt(dx * dx + dy * dy);
            if (!line.Sized && length < CollapsedBelow && length < line.Drawn * CollapsedFraction)
                shrunk.Add(line.Id, (line, length));
        }

        var collapsed = new List<(string Id, string Why)>();
        foreach (var e in solved.Entities)
        {
            if (IsDegenerate(e, out string why))
                collapsed.Add((e.Id, why));
            else if (shrunk.TryGetValue(e.Id, out var s))
                collapsed.Add((e.Id, $"is a line the solve could leave only {Mm(s.Length)} long (drawn {Mm(s.Line.Drawn)}), too short to hold its angle"));
        }

        if (collapsed.Count > 0)
        {
            string message = "The solved sketch has collapsed: " + string.Join("; ", collapsed.Select(c => $"'{c.Id}' {c.Why}")) + ".";
            // A line left too short to hold its angle is most often one the dimensions leave almost nothing of: what to do
            if (collapsed.Exists(c => shrunk.ContainsKey(c.Id) && !IsDegenerate(solved.Entity(c.Id), out _)))
                message += " Check the dimensions that size it: where they leave a side almost nothing, make it nothing or give it room "
                           + "(a rounded rectangle whose corner radius is a hair under half its height has sides of almost no length: make the "
                           + "radius plainly less than half the height or, for ends that are half circles, draw a slot).";
            return Issue.Error(SketchingDiagnostics.Degenerate, message, collapsed.Select(c => c.Id));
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
            return Issue.Error(SketchingDiagnostics.Unsatisfied, message, failed.Select(f => f.Id));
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
            case IEllipse ellipse when !(SketchEntity.Distance(ellipse.Center, ellipse.MajorAxisEnd) > tolerance):
                why = $"is {ConstrainedSketch.KindName(entity)} of major radius {Mm(SketchEntity.Distance(ellipse.Center, ellipse.MajorAxisEnd))}";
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
