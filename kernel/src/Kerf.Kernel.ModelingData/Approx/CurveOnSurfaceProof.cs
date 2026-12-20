// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Approximation;

/// <summary>What a proof of a curve on a surface's distance from its 3D curve came to (decision 98301).</summary>
internal enum CurveOnSurfaceVerdict
{
    /// <summary>The distance is proved at most <see cref="CurveOnSurfaceBound.Bound"/>, itself at most the target.</summary>
    Proved = 1,

    /// <summary>Neither proved within the target nor refuted: the pieces' budget ran out, or a piece came down to rounding.</summary>
    Unproved = 2,

    /// <summary>A point is proved farther than the target: <see cref="CurveOnSurfaceBound.Witness"/> is a lower bound there.</summary>
    Refuted = 3,

    /// <summary>A curve or surface of a kind the proof doesn't model (an offset, a periodic B-spline, a swept surface).</summary>
    Unsupported = 4,
}

/// <summary>
/// The result of <see cref="CurveOnSurfaceProof.Of"/> (decision 98301).
/// </summary>
/// <param name="Verdict">What the proof came to.</param>
/// <param name="Bound">Where <see cref="CurveOnSurfaceVerdict.Proved"/>, the proved bound on |C(t) − S(c(t))| over the
/// range, at most the target; +∞ otherwise.</param>
/// <param name="Witness">The largest distance proved reached at a point (a lower bound on the largest), 0 where none was
/// evaluated.</param>
/// <param name="At">The parameter of <see cref="Witness"/>.</param>
/// <param name="Pieces">The pieces the range was cut into and modelled.</param>
/// <param name="Reason">Why not proved, or null.</param>
internal readonly record struct CurveOnSurfaceBound(CurveOnSurfaceVerdict Verdict, double Bound, double Witness, double At,
                                                    int Pieces, string? Reason);

/// <summary>
/// Kerf (decision 98301): a proved bound on the distance an edge's tolerance states, |C(t) − S(c(t))| for t over the
/// edge's range, between a 3D curve C and a curve c on a surface S at the same parameter. The range is cut at the knots
/// of both curves into polynomial (or rational) pieces; on each piece the three are modelled as Taylor models in
/// t − t₀ with interval coefficients and remainders (<see cref="TaylorSpace"/>, every operation rounded outward), C and
/// S(c) are subtracted as models, so their cancellation is exact in the polynomial part, and the range of |D|² is bounded.
/// A piece whose bound passes the target is halved (branch and bound) until each is within it, or one is proved beyond it
/// at its middle (a refutation), or the budget of pieces runs out. A B-spline surface's patch is the polynomial of the
/// knot span the piece's (u, v) range lies in; where the range meets a knot line, the bound is the larger over the patches
/// either side, as the surface at each point is one of them.
/// </summary>
/// <remarks>
/// The curves and surfaces are the mathematical objects their stored doubles define (poles, weights, knots, frames,
/// radii), evaluated exactly: the bound covers the evaluators' rounding as well. Modelled: lines, circles, ellipses,
/// hyperbolas, parabolas, B-spline and Bézier curves (rational or not, periodic or not), offset curves, trimmed curves,
/// in 3D and 2D; planes, cylinders, cones, spheres, tori, B-spline and Bézier surfaces (periodic or not), surfaces of
/// extrusion and revolution, offset surfaces, rectangular trimmed surfaces; a curve or surface that evaluates through
/// an equivalent representation, as that; any placement. Math.Cos and Math.Sin are taken within 8 ulps
/// (<see cref="TaylorSpace"/>).
/// </remarks>
internal static partial class CurveOnSurfaceProof
{
    /// <summary>The Taylor models' order.</summary>
    public const int Order = 10;

    /// <summary>The most pieces one curve on a surface is cut into before the proof gives up as unproved.</summary>
    public const int DefaultBudget = 1500;

    /// <summary>
    /// Proves |C(t) − S(c(t))| ≤ <paramref name="target"/> for t over [<paramref name="first"/>, <paramref name="last"/>],
    /// C placed by <paramref name="curvePlacement"/> and S by <paramref name="surfacePlacement"/>; or refutes it, or says
    /// why neither.
    /// </summary>
    public static CurveOnSurfaceBound Of(Curve3D curve, in Placement curvePlacement, Curve2D onSurface, Surface surface,
                                         in Placement surfacePlacement, double first, double last, double target,
                                         int budget = DefaultBudget)
    {
        // The models are made about a point near the curve (decision 98301): every coordinate less it, so far from the
        // origin their rounding is that of the geometry's size, not of its distance from the origin
        double[] origin = Origin(curve, curvePlacement, first, last);
        double[] none = [0, 0, 0];
        CurveModel? c3 = CurveModel.Of(curve, curvePlacement.IsIdentity ? origin : none);
        CurveModel? c2 = CurveModel.Of(onSurface);
        SurfaceModel? s = SurfaceModel.Of(surface, surfacePlacement.IsIdentity ? origin : none);
        if (c3 is null || c2 is null || s is null)
        {
            string what = c3 is null ? curve.GetType().Name : c2 is null ? onSurface.GetType().Name : surface.GetType().Name;
            return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Unsupported, double.PositiveInfinity, 0, first, 0, $"not modelled: {what}");
        }

        if (!(last >= first) || !double.IsFinite(first) || !double.IsFinite(last) || !(target >= 0))
        {
            return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Unproved, double.PositiveInfinity, 0, first, 0, "no range");
        }

        var job = new Job(c3, c2, s, AffineMap.Of(curvePlacement, origin), AffineMap.Of(surfacePlacement, origin));
        return job.Run(first, last, target, budget);
    }

    // The curve's placed point at the middle of the range, in doubles (any point near it serves); the origin if it can't
    // be evaluated
    private static double[] Origin(Curve3D curve, in Placement placement, double first, double last)
    {
        try
        {
            Point3D p = curve.Value(first + (0.5 * (last - first)));
            if (!placement.IsIdentity)
            {
                p = p.Transformed(placement.Transform);
            }

            return double.IsFinite(p.X) && double.IsFinite(p.Y) && double.IsFinite(p.Z) ? [p.X, p.Y, p.Z] : [0, 0, 0];
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return [0, 0, 0];
        }
    }

    // A stored coordinate less the origin's, as an interval holding the exact difference
    private static Enclosure Less(double value, double origin) => Enclosure.Of(value) - Enclosure.Of(origin);

    private sealed class Job(CurveModel curve, CurveModel onSurface, SurfaceModel surface, AffineMap? curveMap, AffineMap? surfaceMap)
    {
        // A curve's models over a piece: one, or two where the piece meets two of its polynomial spans (a periodic
        // B-spline's knot or seam a whole number of periods away); a surface's over the curve on it: one per patch met
        private readonly List<Taylor[]> _c = new(2);
        private readonly List<Taylor[]> _uv = new(2);
        private readonly List<Taylor[]> _alternatives = new(4);

        public CurveOnSurfaceBound Run(double first, double last, double target, int budget)
        {
            var breaks = new List<double> { first, last };
            curve.AddBreaks(breaks, first, last);
            onSurface.AddBreaks(breaks, first, last);
            breaks.Sort();
            var stack = new Stack<(double A, double B)>();
            for (int i = breaks.Count - 1; i > 0; i--)
            {
                if (breaks[i] > breaks[i - 1])
                {
                    stack.Push((breaks[i - 1], breaks[i]));
                }
            }

            if (stack.Count == 0)
            {
                stack.Push((first, last));
            }

            double squaredTarget = ProofRounding.Down(target * target);
            double bound = 0, witness = 0, at = first;
            int pieces = 0;
            string? stuck = null;
            while (stack.Count > 0)
            {
                (double a, double b) = stack.Pop();
                if (++pieces > budget)
                {
                    // the first piece stuck at rounding, if any, says more than the budget
                    return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Unproved, double.PositiveInfinity, witness, at, pieces,
                                                   stuck is null ? $"budget of {budget} pieces spent" : $"{stuck}; budget of {budget} pieces spent");
                }

                Cancellation.ThrowIfRequested();

                double middle = a + (0.5 * (b - a));
                middle = Math.Clamp(middle, a, b);
                double radius = ProofRounding.Up(Math.Max(middle - a, b - middle));
                Outcome outcome = SquaredRange(middle, radius, a, b, out double upper, out _);
                // A piece that can't be modelled (a range not finite, a series not converging) is halved like one whose
                // bound passes the target, down to rounding at worst: it never ends the whole curve
                upper = outcome == Outcome.Ok ? upper : double.PositiveInfinity;

                if (outcome == Outcome.Ok && upper <= squaredTarget)
                {
                    bound = Math.Max(bound, upper);
                    continue;
                }

                // Not within: is the middle proved beyond the target?
                if (SquaredRange(middle, 0, middle, middle, out _, out double lower) == Outcome.Ok && lower > 0)
                {
                    double distance = ProofRounding.Down(Math.Sqrt(lower));
                    if (distance > witness)
                    {
                        witness = distance;
                        at = middle;
                    }

                    if (distance > target)
                    {
                        return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Refuted, double.PositiveInfinity, witness, at, pieces,
                                                       "a point lies farther than the target");
                    }
                }

                if (!(middle > a && middle < b))
                {
                    // Neither proved nor refuted here, at rounding: the rest of the range is still searched (decision
                    // 98906), so a point beyond the target elsewhere is still found and the verdict is Refuted, not
                    // Unproved
                    if (stuck is null)
                    {
                        stuck = string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                              $"a piece came down to rounding without a proof at t = {middle:R}: bound {Math.Sqrt(upper):G6} against {target:G6}");
                        // The verdict can no longer be Proved: the rest is searched for a point beyond the target
                        // within a quarter of the budget more, not the whole budget (a margin at rounding tends to
                        // recur all along the edge, and each place costs dozens of halvings)
                        budget = Math.Min(budget, pieces + Math.Max(budget / 4, 1));
                    }

                    continue;
                }

                stack.Push((middle, b));
                stack.Push((a, middle));
            }

            if (stuck is not null)
            {
                return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Unproved, double.PositiveInfinity, witness, at, pieces, stuck);
            }

            double proved = ProofRounding.Up(Math.Sqrt(bound));
            return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Proved, Math.Min(proved, target), witness, at, pieces, null);
        }

        // The range of |C − S(c)|² over [a, b] (models about the middle, radius r): its upper end over every
        // combination of the curves' spans and the surface's patches the piece meets, and its lower end over them (the
        // least, as at each point the curves and the surface are each one of theirs)
        private Outcome SquaredRange(double middle, double radius, double a, double b, out double upper, out double lower)
        {
            upper = double.PositiveInfinity;
            lower = 0;
            var space = new TaylorSpace(Order, radius);
            // A model that can't be made over the piece (a weight's series not converging, a range too wide) asks for
            // smaller pieces
            _c.Clear();
            _uv.Clear();
            if (!curve.Model(space, middle, a, b, _c) || !onSurface.Model(space, middle, a, b, _uv) || _c.Count == 0 || _uv.Count == 0)
            {
                return Outcome.Split;
            }

            if (curveMap is not null)
            {
                foreach (Taylor[] c in _c)
                {
                    curveMap.Apply(space, c);
                }
            }

            double high = 0, low = double.PositiveInfinity;
            foreach (Taylor[] uv in _uv)
            {
                _alternatives.Clear();
                Outcome outcome = surface.Model(space, uv[0], uv[1], _alternatives);
                if (outcome != Outcome.Ok)
                {
                    return outcome;
                }

                if (_alternatives.Count == 0)
                {
                    return Outcome.Split;
                }

                foreach (Taylor[] point in _alternatives)
                {
                    surfaceMap?.Apply(space, point);
                    foreach (Taylor[] c in _c)
                    {
                        Taylor squared = space.Constant(0);
                        for (int k = 0; k < 3; k++)
                        {
                            Taylor d = space.Subtract(c[k], point[k]);
                            squared = space.Add(squared, space.Multiply(d, d));
                        }

                        Enclosure range = space.Range(squared);
                        if (!(range.High >= 0) || double.IsNaN(range.Low))
                        {
                            return Outcome.Fail;
                        }

                        high = Math.Max(high, range.High);
                        low = Math.Min(low, Math.Max(range.Low, 0));
                    }
                }
            }

            upper = high;
            lower = low;
            return Outcome.Ok;
        }
    }

    internal enum Outcome
    {
        Ok,
        Split,
        Fail,
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Placements

    /// <summary>x ↦ s·M·x + t with the stored doubles, applied to models exactly (outward).</summary>
    internal sealed class AffineMap
    {
        private readonly Enclosure[,] _m = new Enclosure[3, 3];
        private readonly Enclosure[] _t = new Enclosure[3];

        // x ↦ s·M·x + t − origin: the placed point less the origin the models are made about
        public static AffineMap? Of(in Placement placement, double[] origin)
        {
            if (placement.IsIdentity)
            {
                return null;
            }

            Transform3D transform = placement.Transform;
            var map = new AffineMap();
            Enclosure scale = Enclosure.Of(transform.ScaleFactor);
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    map._m[i, j] = Enclosure.Of(transform._matrix.Value(i + 1, j + 1)) * scale;
                }
            }

            map._t[0] = Less(transform._loc.X(), origin[0]);
            map._t[1] = Less(transform._loc.Y(), origin[1]);
            map._t[2] = Less(transform._loc.Z(), origin[2]);
            return map;
        }

        public void Apply(TaylorSpace space, Taylor[] xyz)
        {
            Taylor x = xyz[0], y = xyz[1], z = xyz[2];
            for (int i = 0; i < 3; i++)
            {
                Taylor sum = space.Add(space.Add(space.Scale(x, _m[i, 0]), space.Scale(y, _m[i, 1])), space.Scale(z, _m[i, 2]));
                xyz[i] = space.Add(sum, _t[i]);
            }
        }
    }

}
