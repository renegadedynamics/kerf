using Kerf.Sketching.Numerics;

namespace Kerf.Sketching.Solving;

/// <summary>
/// The nearest-point phase and dragging (unit 17C; sketching/docs/solver.md and dragging.md): Newton's method on the
/// Lagrangian of "least squared distance from an anchor, subject to the equations", with its second derivatives, by the
/// same sparse LDLᵀ as the damped phase. Deterministic as the rest (decision 2482).
/// </summary>
internal static partial class SketchSolver
{
    /// <summary>The most steps of a Newton phase, accepted or not.</summary>
    internal const int MaxNewtonSteps = 30;

    /// <summary>
    /// ε in K = [H + δI, Jᵀ; J, −εI]: keeps K quasi-definite when rows depend on one another (redundant constraints, a fixed
    /// point dragged). It regularises the multipliers' step, not the multipliers, so it doesn't move the solution.
    /// </summary>
    internal const double MultiplierRegularisation = 1e-12;

    /// <summary>
    /// ε while a drag pulls points towards their targets: there H is only <see cref="DragDamping"/> on the coordinates not
    /// dragged, and so small an H with 10⁻¹² would leave the factorisation without pivots it can trust.
    /// </summary>
    internal const double DragRegularisation = 1e-10;

    /// <summary>
    /// δ's floor while a drag pulls points towards their targets: the coordinates not dragged have no other cost there, and
    /// this proximal term keeps their step the least that serves the dragged ones. It damps the step, not the objective,
    /// so it doesn't move where the dragged points end.
    /// </summary>
    internal const double DragDamping = 1e-6;

    /// <summary>The least ε falls to, when a step leaves the equations: below it, rounding in the factorisation would rule.</summary>
    internal const double MinRegularisation = 1e-14;

    /// <summary>The most steps rejected in a row before a Newton phase stops where it held.</summary>
    internal const int MaxNewtonFailures = 8;

    /// <summary>The most corrections back onto the equations after a step with the step's factorisation, and then with K refactored.</summary>
    internal const int MaxCorrections = 4;

    private const double FirstDamping = 1e-4;     // δ after the first rejected step from δ = 0
    private const double MaxNewtonDamping = 1e12; // past this, no step lowers the distance: stop where it is

    /// <summary>
    /// Newton's method for the point nearest <paramref name="anchor"/> on the equations: minimise ½·Σⱼ (xⱼ − aⱼ)² over the
    /// coordinates <paramref name="weighted"/> marks (all, if null), subject to r(x) = 0, from <paramref name="x"/>, which
    /// must hold (within the tolerance), every iterate holding. Each step solves
    /// [H + δI, Jᵀ; J, −εI]·[Δx; Δλ] = −[W(x − a) + Jᵀλ; r], H = W + Σ λᵢ∇²rᵢ, then brings the point back onto the equations
    /// with the same factorisation, K·[c; ·] = [0; −r] (up to <see cref="MaxCorrections"/> times, while the residuals
    /// halve), then, if that wasn't enough, with K refactored where it is (as many times again). It is taken if it holds
    /// and the merit, the distance plus μ‖r‖₁ with μ above the multipliers, doesn't rise (within 10⁻¹² of it); else δ grows
    /// (as Levenberg–Marquardt's λ) and the step is tried again. If K hasn't n positive pivots (the curvature isn't positive
    /// along the equations), the multipliers are dropped, then δ grows, until it has, so the step is a descent. It stops
    /// when a step moves what the distance is measured over by no more than 10⁻¹² of the sketch's size (that step is taken
    /// if it holds), or after <see cref="MaxNewtonSteps"/>, or <see cref="MaxNewtonFailures"/> rejections in a row, where
    /// it is: every iterate holds. Its count of steps.
    /// </summary>
    internal static int Newton(SparseProblem problem, double[] anchor, bool[]? weighted, double floor, double size,
                               ref double[] x, ref double[] r, ref double[] jacobian)
    {
        int m = problem.RowCount, n = problem.VariableCount;
        var lambda = new double[m];
        var ldl = new SparseLdl(problem.Pattern);
        var hDiagonal = new double[n];
        var step = new double[n + m];
        var correction = new double[n + m];
        var gradient = new double[n];
        var rNew = new double[m];
        var jTrial = new double[jacobian.Length];
        double objective = Objective(x, anchor, weighted);
        double damping = floor, regularisation = floor > 0 ? DragRegularisation : MultiplierRegularisation;
        int steps = 0, failures = 0;
        var cancellation = Cancellation.Current;
        while (steps < MaxNewtonSteps && failures < MaxNewtonFailures)
        {
            cancellation.ThrowIfCancellationRequested();
            steps++;
            for (int j = 0; j < n; j++)
                hDiagonal[j] = (weighted is null || weighted[j] ? 1.0 : 0.0) + damping;
            problem.Assemble(ldl, jacobian, hDiagonal, regularisation, lambda, x);
            if (!ldl.Factor() || ldl.PositivePivots != n)
            {
                failures++;
                if (Array.Exists(lambda, l => l != 0))
                {
                    // The multipliers may be wild far from the solution: on without the curvature they bring
                    Array.Clear(lambda);
                }
                else if (!Grow(ref damping))
                {
                    break;
                }

                continue;
            }

            // The step: −[W(x − a) + Jᵀλ; r]
            problem.TransposeTimes(jacobian, lambda, gradient);
            for (int j = 0; j < n; j++)
                step[j] = -((weighted is null || weighted[j] ? x[j] - anchor[j] : 0.0) + gradient[j]);
            for (int i = 0; i < m; i++)
                step[n + i] = -r[i];
            ldl.Solve(step);
            // How far the step moves what the distance is measured over (all coordinates, or the dragged ones: the others
            // needn't settle, the next phase places them)
            double moved = 0;
            for (int j = 0; j < n; j++)
            {
                double d = weighted is null || weighted[j] ? Math.Abs(step[j]) : 0.0;
                if (d > moved)
                    moved = d;
            }

            if (moved <= 1e-15 * size)
                break;   // nothing left to move but rounding

            // The trial point, brought back onto the equations
            var xNew = new double[n];
            for (int j = 0; j < n; j++)
                xNew[j] = x[j] + step[j];
            problem.Evaluate(xNew, rNew, null);
            double off = MaxAbs(rNew);
            for (int c = 0; c < MaxCorrections && off > 0; c++)
            {
                Array.Clear(correction, 0, n);
                for (int i = 0; i < m; i++)
                    correction[n + i] = -rNew[i];
                ldl.Solve(correction);
                var xCorrected = new double[n];
                for (int j = 0; j < n; j++)
                    xCorrected[j] = xNew[j] + correction[j];
                problem.Evaluate(xCorrected, rNew, null);
                double offCorrected = MaxAbs(rNew);
                xNew = xCorrected;
                if (!(offCorrected <= 0.5 * off))
                {
                    off = offCorrected;
                    break;
                }

                off = offCorrected;
            }

            // If that didn't bring it back (a long step round a tight curve), projections with the Jacobian where it is,
            // K' = [W + δI, J'ᵀ; J', −εI], the multipliers left out
            for (int c = 0; c < MaxCorrections && off > ConstrainedSketch.Tolerance; c++)
            {
                problem.Evaluate(xNew, rNew, jTrial);
                problem.Assemble(ldl, jTrial, hDiagonal, regularisation, null, xNew);
                if (!ldl.Factor())
                    break;
                Array.Clear(correction, 0, n);
                for (int i = 0; i < m; i++)
                    correction[n + i] = -rNew[i];
                ldl.Solve(correction);
                var xCorrected = new double[n];
                for (int j = 0; j < n; j++)
                    xCorrected[j] = xNew[j] + correction[j];
                problem.Evaluate(xCorrected, rNew, null);
                double offCorrected = MaxAbs(rNew);
                xNew = xCorrected;
                bool halved = offCorrected <= 0.5 * off;
                off = offCorrected;
                if (!halved)
                    break;
            }

            // Taken if it holds and the merit, the distance plus μ‖r‖₁ with μ above the multipliers, doesn't rise: within the
            // tolerance a point that holds better may be a little further away
            double mu = 1;
            for (int i = 0; i < m; i++)
            {
                double a = 2 * Math.Abs(lambda[i] + step[n + i]);
                if (a > mu)
                    mu = a;
            }

            double objectiveNew = Objective(xNew, anchor, weighted);
            double merit = objective + mu * SumOfMagnitudes(r), meritNew = objectiveNew + mu * SumOfMagnitudes(rNew);
            bool polish = moved <= 1e-12 * size;   // the last step: within rounding of the merit, taken as it holds
            if (off <= ConstrainedSketch.Tolerance && (polish || meritNew <= merit + 1e-12 * (merit + size * size)))
            {
                x = xNew;
                problem.Evaluate(x, r, jacobian);
                objective = objectiveNew;
                for (int i = 0; i < m; i++)
                    lambda[i] += step[n + i];
                damping *= 0.25;
                if (damping < floor || damping < 1e-9)
                    damping = floor;
                failures = 0;
                if (polish)
                    break;   // converged
            }
            else
            {
                // Too long a step for the curvature, or, if it left the equations, too loose a hold on them
                failures++;
                if (off > ConstrainedSketch.Tolerance && regularisation > MinRegularisation)
                    regularisation *= 1e-2;
                if (!Grow(ref damping))
                    break;
            }
        }

        return steps;
    }

    private static bool Grow(ref double damping)
    {
        damping = damping < FirstDamping ? FirstDamping : 8 * damping;
        return damping <= MaxNewtonDamping;
    }

    // ½·Σ (xⱼ − aⱼ)² over the weighted coordinates, in order
    private static double Objective(double[] x, double[] anchor, bool[]? weighted)
    {
        double s = 0;
        for (int j = 0; j < x.Length; j++)
        {
            if (weighted is null || weighted[j])
            {
                double d = x[j] - anchor[j];
                s += d * d;
            }
        }

        return 0.5 * s;
    }

    private static double SumOfMagnitudes(double[] r)
    {
        double s = 0;
        for (int i = 0; i < r.Length; i++)
            s += Math.Abs(r[i]);
        return s;
    }

    // ---- Dragging ----

    public static Result<SketchSolution> Solve(ConstrainedSketch sketch, SketchSolveOptions options)
    {
        var drags = options.Drags.IsDefault ? [] : options.Drags;
        double within = options.AlternativeSolutionDistance;
        if (!double.IsFinite(within) || within < 0)
            throw new LayerArgumentOutOfRangeException(nameof(options), within, "OtherAnswerWithin must be finite and not negative.");
        if (drags.Length == 0)
            return Solve(sketch, options.Diagnose ? Diagnostics.DiagnosticsDepth.Full : Diagnostics.DiagnosticsDepth.None, within);
        var system = new SketchSystem(sketch);

        // The coordinates dragged and their targets, coordinate by coordinate, in the order given
        var dragged = new (int Index, double Target)[2 * drags.Length];
        for (int k = 0; k < drags.Length; k++)
        {
            var drag = drags[k] ?? throw new LayerArgumentException($"Drag {k} is null.", nameof(options));
            var (entity, point) = sketch.ResolvePoint(drag.Point, nameof(options));
            if (!double.IsFinite(drag.Target.X) || !double.IsFinite(drag.Target.Y))
                throw new LayerArgumentException($"The target of the drag of '{drag.Point}' isn't finite.", nameof(options));
            int index = system.Offset(entity.Id) + 2 * point;
            for (int e = 0; e < k; e++)
            {
                if (dragged[2 * e].Index == index)
                    throw new LayerArgumentException($"'{drag.Point}' is dragged twice.", nameof(options));
            }

            dragged[2 * k] = (index, drag.Target.X);
            dragged[2 * k + 1] = (index + 1, drag.Target.Y);
        }

        // A drag frame is diagnosed as a solve is but for the search for a conflict, which is costly and which a failed
        // frame gives no reason to run: Swarf solves plainly when the drag ends (unit 17E)
        var depth = options.Diagnose ? Diagnostics.DiagnosticsDepth.Light : Diagnostics.DiagnosticsDepth.None;
        return Assemble(system, RunDrag(system, system.Start, dragged), depth, within);
    }

    /// <summary>
    /// A solve with coordinates pulled towards targets (sketching/docs/dragging.md): the damped phase if the start doesn't
    /// hold; then Newton's method on the dragged coordinates' squared distance from their targets, the others damped
    /// (<see cref="DragDamping"/>), which puts them as near as the equations allow; then, with them held there by rows of
    /// their own, the nearest-point phase from the start, which moves the rest as little as it can.
    /// </summary>
    internal static Outcome RunDrag(SketchSystem system, double[] start, (int Index, double Target)[] dragged)
    {
        var problem = Problem(system.Sketch, system.Rows, system.VariableCount, dragged: false);
        int m = problem.RowCount, n = problem.VariableCount;
        var x = (double[])start.Clone();
        var r = new double[m];
        var jacobian = new double[problem.JacobianCount];
        problem.Evaluate(x, r, jacobian);
        int steps = MaxAbs(r) <= ConstrainedSketch.Tolerance ? 0 : Damped(problem, ref x, ref r, ref jacobian);
        if (!(MaxAbs(r) <= ConstrainedSketch.Tolerance))
            return new(x, r, steps);

        double size = Size(start);
        var targets = new double[n];
        var weighted = new bool[n];
        foreach (var (index, target) in dragged)
        {
            targets[index] = target;
            weighted[index] = true;
            double a = Math.Abs(target);
            if (a > size)
                size = a;
        }

        // 1. The dragged points as near their targets as the equations allow
        steps += Newton(problem, targets, weighted, DragDamping, size, ref x, ref r, ref jacobian);

        // 2. Held there, the rest as near the start as it can be
        var rows = new Row[m + dragged.Length];
        Array.Copy(system.Rows, rows, m);
        for (int k = 0; k < dragged.Length; k++)
            rows[m + k] = new Row(-1, Term.Linear(dragged[k].Index, 1), -x[dragged[k].Index]);
        var held = Problem(system.Sketch, rows, n, dragged: true);
        var heldR = new double[rows.Length];
        var heldJ = new double[held.JacobianCount];
        held.Evaluate(x, heldR, heldJ);
        steps += Newton(held, start, null, 0, size, ref x, ref heldR, ref heldJ);
        Array.Copy(heldR, r, m);
        return new(x, r, steps);
    }
}
