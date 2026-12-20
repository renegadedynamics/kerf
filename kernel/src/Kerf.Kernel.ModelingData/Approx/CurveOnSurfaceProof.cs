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
/// hyperbolas, non-periodic B-spline and Bézier curves (rational or not), trimmed curves, in 3D and 2D; planes, cylinders, cones,
/// spheres, tori, non-periodic B-spline and Bézier surfaces, rectangular trimmed surfaces; any placement. Math.Cos and
/// Math.Sin are taken within 8 ulps (<see cref="TaylorSpace"/>).
/// </remarks>
internal static class CurveOnSurfaceProof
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
        private readonly Taylor[] _c = new Taylor[3];
        private readonly Taylor[] _uv = new Taylor[2];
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
            while (stack.Count > 0)
            {
                (double a, double b) = stack.Pop();
                if (++pieces > budget)
                {
                    return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Unproved, double.PositiveInfinity, witness, at, pieces,
                                                   $"budget of {budget} pieces spent");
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
                    return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Unproved, double.PositiveInfinity, witness, at, pieces,
                                                   string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                                       $"a piece came down to rounding without a proof at t = {middle:R}: bound {Math.Sqrt(upper):G6} against {target:G6}"));
                }

                stack.Push((middle, b));
                stack.Push((a, middle));
            }

            double proved = ProofRounding.Up(Math.Sqrt(bound));
            return new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Proved, Math.Min(proved, target), witness, at, pieces, null);
        }

        // The range of |C − S(c)|² over [a, b] (models about the middle, radius r): its upper end over all the surface's
        // patches the piece meets, and its lower end over them (the least, as the surface is one of them at each point)
        private Outcome SquaredRange(double middle, double radius, double a, double b, out double upper, out double lower)
        {
            upper = double.PositiveInfinity;
            lower = 0;
            var space = new TaylorSpace(Order, radius);
            // A model that can't be made over the piece (a weight's series not converging, a range too wide) asks for
            // smaller pieces
            if (!curve.Model(space, middle, a, b, _c) || !onSurface.Model(space, middle, a, b, _uv))
            {
                return Outcome.Split;
            }

            curveMap?.Apply(space, _c);
            _alternatives.Clear();
            Outcome outcome = surface.Model(space, _uv[0], _uv[1], _alternatives);
            if (outcome != Outcome.Ok)
            {
                return outcome;
            }

            double high = 0, low = double.PositiveInfinity;
            foreach (Taylor[] point in _alternatives)
            {
                surfaceMap?.Apply(space, point);
                Taylor squared = space.Constant(0);
                for (int k = 0; k < 3; k++)
                {
                    Taylor d = space.Subtract(_c[k], point[k]);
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

    // ---------------------------------------------------------------------------------------------------------------
    // Curves

    /// <summary>A curve (3D or 2D) modelled about a parameter, over a piece within one of its polynomial spans.</summary>
    internal abstract class CurveModel
    {
        public static CurveModel? Of(Curve3D curve, double[] origin)
        {
            while (curve is TrimmedCurve3D trimmed)
            {
                curve = trimmed.BasisCurve;
            }

            switch (curve)
            {
                case LineCurve3D line:
                    {
                        Axis3D axis = line.Axis;
                        return new LineModel([Less(axis.Origin.X, origin[0]), Less(axis.Origin.Y, origin[1]), Less(axis.Origin.Z, origin[2])],
                                             [axis.Direction.X, axis.Direction.Y, axis.Direction.Z]);
                    }

                case CircleCurve3D circle:
                    return Conic3(circle.Frame, circle.Radius, circle.Radius, origin);
                case EllipseCurve3D ellipse:
                    return Conic3(ellipse.Frame, ellipse.MajorRadius, ellipse.MinorRadius, origin);
                case HyperbolaCurve3D hyperbola:
                    return Conic3(hyperbola.Frame, hyperbola.MajorRadius, hyperbola.MinorRadius, origin, hyperbolic: true);
                case BSplineCurve3D spline when !spline.IsPeriodic:
                    {
                        NCollection_Array1<Point3D> stored = spline.InternalPoles();
                        var poles = new Enclosure[stored.Length()][];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            Point3D p = stored.Value(stored.Lower() + i);
                            poles[i] = [Less(p.X, origin[0]), Less(p.Y, origin[1]), Less(p.Z, origin[2])];
                        }

                        return new SplineModel(3, spline.Degree, [.. spline.KnotSequence], poles,
                                               spline.IsRational ? [.. spline.Weights] : null);
                    }

                case BezierCurve3D bezier:
                    {
                        NCollection_Array1<Point3D> stored = bezier.InternalPoles();
                        var poles = new Enclosure[stored.Length()][];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            Point3D p = stored.Value(stored.Lower() + i);
                            poles[i] = [Less(p.X, origin[0]), Less(p.Y, origin[1]), Less(p.Z, origin[2])];
                        }

                        return new SplineModel(3, bezier.Degree, BezierKnots(bezier.Degree), poles,
                                               bezier.IsRational ? Weights(bezier.InternalWeightsArray()) : null);
                    }

                default:
                    return null;
            }
        }

        public static CurveModel? Of(Curve2D curve)
        {
            while (curve is TrimmedCurve2D trimmed)
            {
                curve = trimmed.BasisCurve;
            }

            switch (curve)
            {
                case LineCurve2D line:
                    {
                        Axis2D axis = line.Axis;
                        return new LineModel([Enclosure.Of(axis.Origin.X), Enclosure.Of(axis.Origin.Y)], [axis.Direction.X, axis.Direction.Y]);
                    }

                case CircleCurve2D circle:
                    return Conic2(circle.Frame, circle.Radius, circle.Radius);
                case EllipseCurve2D ellipse:
                    return Conic2(ellipse.Frame, ellipse.MajorRadius, ellipse.MinorRadius);
                case HyperbolaCurve2D hyperbola:
                    return Conic2(hyperbola.Frame, hyperbola.MajorRadius, hyperbola.MinorRadius, hyperbolic: true);
                case BSplineCurve2D spline when !spline.IsPeriodic:
                    {
                        NCollection_Array1<Point2D> stored = spline.InternalPoles();
                        var poles = new Enclosure[stored.Length()][];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            Point2D p = stored.Value(stored.Lower() + i);
                            poles[i] = [Enclosure.Of(p.X), Enclosure.Of(p.Y)];
                        }

                        return new SplineModel(2, spline.Degree, [.. spline.KnotSequence], poles,
                                               spline.IsRational ? [.. spline.Weights] : null);
                    }

                case BezierCurve2D bezier:
                    {
                        NCollection_Array1<Point2D> stored = bezier.InternalPoles();
                        var poles = new Enclosure[stored.Length()][];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            Point2D p = stored.Value(stored.Lower() + i);
                            poles[i] = [Enclosure.Of(p.X), Enclosure.Of(p.Y)];
                        }

                        return new SplineModel(2, bezier.Degree, BezierKnots(bezier.Degree), poles,
                                               bezier.IsRational ? Weights(bezier.InternalWeightsArray()) : null);
                    }

                default:
                    return null;
            }
        }

        private static ConicModel Conic3(in Frame3D frame, double a, double b, double[] origin, bool hyperbolic = false) =>
            new([Less(frame.Origin.X, origin[0]), Less(frame.Origin.Y, origin[1]), Less(frame.Origin.Z, origin[2])],
                [frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z],
                [frame.YDirection.X, frame.YDirection.Y, frame.YDirection.Z], a, b, hyperbolic);

        private static ConicModel Conic2(in Frame2D frame, double a, double b, bool hyperbolic = false) =>
            new([Enclosure.Of(frame.Origin.X), Enclosure.Of(frame.Origin.Y)], [frame.XDirection.X, frame.XDirection.Y],
                [frame.YDirection.X, frame.YDirection.Y], a, b, hyperbolic);

        internal static double[] BezierKnots(int degree)
        {
            var knots = new double[2 * (degree + 1)];
            for (int i = degree + 1; i < knots.Length; i++)
            {
                knots[i] = 1;
            }

            return knots;
        }

        internal static double[] Weights(NCollection_Array1<double> stored)
        {
            var weights = new double[stored.Length()];
            for (int i = 0; i < weights.Length; i++)
            {
                weights[i] = stored.Value(stored.Lower() + i);
            }

            return weights;
        }

        /// <summary>Adds the parameters strictly inside the range where the curve's polynomial changes.</summary>
        public virtual void AddBreaks(List<double> breaks, double first, double last)
        {
        }

        /// <summary>The curve's coordinates as models about <paramref name="middle"/> for the piece [a, b].</summary>
        public abstract bool Model(TaylorSpace space, double middle, double a, double b, Taylor[] result);
    }

    private sealed class LineModel(Enclosure[] origin, double[] direction) : CurveModel
    {
        public override bool Model(TaylorSpace space, double middle, double a, double b, Taylor[] result)
        {
            for (int k = 0; k < origin.Length; k++)
            {
                Enclosure d = Enclosure.Of(direction[k]);
                result[k] = space.Affine(origin[k] + (Enclosure.Of(middle) * d), d);
            }

            return true;
        }
    }

    // O + a·cos t·X + b·sin t·Y, or with cosh and sinh for a hyperbola (ElCLib's formulas)
    private sealed class ConicModel(Enclosure[] origin, double[] x, double[] y, double a, double b, bool hyperbolic) : CurveModel
    {
        public override bool Model(TaylorSpace space, double middle, double first, double last, Taylor[] result)
        {
            Taylor t = space.Affine(Enclosure.Of(middle), Enclosure.Of(1));
            Taylor cos, sin;
            if (hyperbolic ? !space.TryCoshSinh(t, out cos, out sin) : !space.TryCosSin(t, out cos, out sin))
            {
                return false;
            }

            for (int k = 0; k < origin.Length; k++)
            {
                Taylor sum = space.Add(space.Scale(cos, Enclosure.Of(a) * Enclosure.Of(x[k])), space.Scale(sin, Enclosure.Of(b) * Enclosure.Of(y[k])));
                result[k] = space.Add(sum, origin[k]);
            }

            return true;
        }
    }

    /// <summary>A non-periodic B-spline (a Bézier with its knots), rational or not, by de Boor's scheme on models.</summary>
    internal sealed class SplineModel : CurveModel
    {
        private readonly int _dimension, _degree;
        private readonly double[] _knots;
        private readonly Enclosure[][] _poles;   // the stored poles (less the origin, in 3D)
        private readonly double[]? _weights;

        public SplineModel(int dimension, int degree, double[] knots, Enclosure[][] poles, double[]? weights)
        {
            _dimension = dimension;
            _degree = degree;
            _knots = knots;
            _poles = poles;
            _weights = weights;
        }

        public override void AddBreaks(List<double> breaks, double first, double last)
        {
            for (int i = _degree + 1; i < _poles.Length; i++)
            {
                double knot = _knots[i];
                if (knot > first && knot < last)
                {
                    breaks.Add(knot);
                }
            }
        }

        // The span j (knots[j] ≤ t < knots[j + 1]) whose polynomial holds the piece, the ends' extended
        private int Span(double a)
        {
            int low = _degree, high = _poles.Length - 1;
            while (low < high)
            {
                int mid = (low + high + 1) / 2;
                if (_knots[mid] <= a)
                {
                    low = mid;
                }
                else
                {
                    high = mid - 1;
                }
            }

            return low;
        }

        public override bool Model(TaylorSpace space, double middle, double a, double b, Taylor[] result)
        {
            int j = Span(a);
            if (j + 1 < _poles.Length && b > _knots[j + 1])
            {
                return false;
            }

            int components = _dimension + (_weights is null ? 0 : 1);
            var d = new Taylor[_degree + 1][];
            for (int i = 0; i <= _degree; i++)
            {
                int pole = j - _degree + i;
                d[i] = new Taylor[components];
                Enclosure w = _weights is null ? Enclosure.Of(1) : Enclosure.Of(_weights[pole]);
                for (int c = 0; c < _dimension; c++)
                {
                    d[i][c] = space.Constant(_weights is null ? _poles[pole][c] : _poles[pole][c] * w);
                }

                if (_weights is not null)
                {
                    d[i][_dimension] = space.Constant(w);
                }
            }

            Enclosure t0 = Enclosure.Of(middle);
            for (int r = 1; r <= _degree; r++)
            {
                for (int i = _degree; i >= r; i--)
                {
                    Enclosure left = Enclosure.Of(_knots[j - _degree + i]);
                    Enclosure denominator = Enclosure.Of(_knots[j + 1 + i - r]) - left;
                    if (!denominator.ExcludesZero)
                    {
                        return false;
                    }

                    // (1 − α)·d[i − 1] + α·d[i], not d[i − 1] + α·(d[i] − d[i − 1]): in intervals the latter counts
                    // d[i − 1]'s width twice a step, which over a degree 7 point's 28 steps grew it a thousandfold
                    Enclosure a0 = (t0 - left) / denominator, a1 = Enclosure.Of(1) / denominator;
                    Enclosure b0 = (Enclosure.Of(_knots[j + 1 + i - r]) - t0) / denominator, b1 = TaylorSpace.Negate(a1);
                    for (int c = 0; c < components; c++)
                    {
                        d[i][c] = space.Add(space.MultiplyAffine(d[i - 1][c], b0, b1), space.MultiplyAffine(d[i][c], a0, a1));
                    }
                }
            }

            Taylor[] point = d[_degree];
            if (_weights is null)
            {
                for (int c = 0; c < _dimension; c++)
                {
                    result[c] = point[c];
                }

                return true;
            }

            if (!space.TryReciprocal(point[_dimension], out Taylor inverse))
            {
                return false;
            }

            for (int c = 0; c < _dimension; c++)
            {
                result[c] = space.Multiply(point[c], inverse);
            }

            return true;
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Surfaces

    /// <summary>A surface's point S(u, v) as models, u and v models; possibly several (the patches the range meets).</summary>
    internal abstract class SurfaceModel
    {
        public static SurfaceModel? Of(Surface surface, double[] origin)
        {
            while (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }

            switch (surface)
            {
                case PlaneSurface plane:
                    return new ElementaryModel(ElementaryKind.Plane, plane.CoordinateSystem, 0, 0, 0, origin);
                case CylindricalSurface cylinder:
                    return new ElementaryModel(ElementaryKind.Cylinder, cylinder.CoordinateSystem, cylinder.Radius, 0, 0, origin);
                case ConicalSurface cone:
                    return new ElementaryModel(ElementaryKind.Cone, cone.CoordinateSystem, cone.ReferenceRadius, 0, cone.SemiAngle.Radians, origin);
                case SphericalSurface sphere:
                    return new ElementaryModel(ElementaryKind.Sphere, sphere.CoordinateSystem, sphere.Radius, 0, 0, origin);
                case ToroidalSurface torus:
                    return new ElementaryModel(ElementaryKind.Torus, torus.CoordinateSystem, torus.MajorRadius, torus.MinorRadius, 0, origin);
                case BSplineSurface spline when !spline.IsUPeriodic && !spline.IsVPeriodic:
                    return new SplineSurfaceModel(spline.UDegree, spline.VDegree, [.. spline.UKnotSequence], [.. spline.VKnotSequence],
                                                  spline.InternalPoles(), spline.IsURational || spline.IsVRational ? spline.InternalWeightsArray() : null, origin);
                case BezierSurface bezier:
                    return new SplineSurfaceModel(bezier.UDegree, bezier.VDegree, CurveModel.BezierKnots(bezier.UDegree),
                                                  CurveModel.BezierKnots(bezier.VDegree), bezier.InternalPoles(),
                                                  bezier.IsURational || bezier.IsVRational ? bezier.InternalWeightsArray() : null, origin);
                default:
                    return null;
            }
        }

        public abstract Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points);
    }

    private enum ElementaryKind
    {
        Plane,
        Cylinder,
        Cone,
        Sphere,
        Torus,
    }

    // ElSLib's formulas, on the stored frame and radii
    private sealed class ElementaryModel : SurfaceModel
    {
        private readonly ElementaryKind _kind;
        private readonly Enclosure[] _o, _x, _y, _z;
        private readonly Enclosure _r1, _r2, _sin, _cos;

        public ElementaryModel(ElementaryKind kind, in CoordinateSystem frame, double r1, double r2, double angle, double[] origin)
        {
            _kind = kind;
            _o = [Less(frame.Origin.X, origin[0]), Less(frame.Origin.Y, origin[1]), Less(frame.Origin.Z, origin[2])];
            _x = [Enclosure.Of(frame.XDirection.X), Enclosure.Of(frame.XDirection.Y), Enclosure.Of(frame.XDirection.Z)];
            _y = [Enclosure.Of(frame.YDirection.X), Enclosure.Of(frame.YDirection.Y), Enclosure.Of(frame.YDirection.Z)];
            _z = [Enclosure.Of(frame.ZDirection.X), Enclosure.Of(frame.ZDirection.Y), Enclosure.Of(frame.ZDirection.Z)];
            _r1 = Enclosure.Of(r1);
            _r2 = Enclosure.Of(r2);
            _sin = TaylorSpace.Library(Math.Sin(angle));
            _cos = TaylorSpace.Library(Math.Cos(angle));
        }

        public override Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points)
        {
            // S = O + a1·X + a2·Y + a3·Z
            Taylor a1, a2, a3;
            switch (_kind)
            {
                case ElementaryKind.Plane:
                    a1 = u;
                    a2 = v;
                    a3 = space.Constant(0);
                    break;
                default:
                    {
                        if (!space.TryCosSin(u, out Taylor cosU, out Taylor sinU))
                        {
                            return Outcome.Fail;
                        }

                        Taylor radius;
                        switch (_kind)
                        {
                            case ElementaryKind.Cylinder:
                                radius = space.Constant(_r1);
                                a3 = v;
                                break;
                            case ElementaryKind.Cone:
                                radius = space.Add(space.Scale(v, _sin), _r1);
                                a3 = space.Scale(v, _cos);
                                break;
                            default:
                                {
                                    if (!space.TryCosSin(v, out Taylor cosV, out Taylor sinV))
                                    {
                                        return Outcome.Fail;
                                    }

                                    if (_kind == ElementaryKind.Sphere)
                                    {
                                        radius = space.Scale(cosV, _r1);
                                        a3 = space.Scale(sinV, _r1);
                                    }
                                    else
                                    {
                                        radius = space.Add(space.Scale(cosV, _r2), _r1);
                                        a3 = space.Scale(sinV, _r2);
                                    }

                                    break;
                                }
                        }

                        a1 = space.Multiply(radius, cosU);
                        a2 = space.Multiply(radius, sinU);
                        break;
                    }
            }

            var point = new Taylor[3];
            for (int k = 0; k < 3; k++)
            {
                Taylor sum = space.Add(space.Scale(a1, _x[k]), space.Scale(a2, _y[k]));
                if (_kind != ElementaryKind.Plane)
                {
                    sum = space.Add(sum, space.Scale(a3, _z[k]));
                }

                point[k] = space.Add(sum, _o[k]);
            }

            points.Add(point);
            return Outcome.Ok;
        }
    }

    /// <summary>A non-periodic B-spline or Bézier surface: the patch (or patches, at a knot line) the (u, v) range meets.</summary>
    private sealed class SplineSurfaceModel : SurfaceModel
    {
        private readonly int _uDegree, _vDegree;
        private readonly double[] _uKnots, _vKnots;
        private readonly Enclosure[,,] _poles;   // [i, j, c]: the poles less the origin, and the weight (c = 3) where rational
        private readonly bool _rational;

        public SplineSurfaceModel(int uDegree, int vDegree, double[] uKnots, double[] vKnots, NCollection_Array2<Point3D> poles,
                                  NCollection_Array2<double>? weights, double[] origin)
        {
            _uDegree = uDegree;
            _vDegree = vDegree;
            _uKnots = uKnots;
            _vKnots = vKnots;
            _rational = weights is not null;
            int nu = poles.ColLength(), nv = poles.RowLength();
            _poles = new Enclosure[nu, nv, _rational ? 4 : 3];
            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < nv; j++)
                {
                    Point3D p = poles.Value(poles.LowerRow() + i, poles.LowerCol() + j);
                    _poles[i, j, 0] = Less(p.X, origin[0]);
                    _poles[i, j, 1] = Less(p.Y, origin[1]);
                    _poles[i, j, 2] = Less(p.Z, origin[2]);
                    if (weights is not null)
                    {
                        _poles[i, j, 3] = Enclosure.Of(weights.Value(weights.LowerRow() + i, weights.LowerCol() + j));
                    }
                }
            }
        }

        private static int Span(double[] knots, int degree, int count, double x)
        {
            int low = degree, high = count - 1;
            while (low < high)
            {
                int mid = (low + high + 1) / 2;
                if (knots[mid] <= x)
                {
                    low = mid;
                }
                else
                {
                    high = mid - 1;
                }
            }

            return low;
        }

        public override Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points)
        {
            Enclosure uRange = space.Range(u), vRange = space.Range(v);
            if (!double.IsFinite(uRange.Low) || !double.IsFinite(uRange.High) || !double.IsFinite(vRange.Low) || !double.IsFinite(vRange.High))
            {
                return Outcome.Fail;
            }

            int nu = _poles.GetLength(0), nv = _poles.GetLength(1);
            int uLow = Span(_uKnots, _uDegree, nu, uRange.Low), uHigh = Span(_uKnots, _uDegree, nu, uRange.High);
            int vLow = Span(_vKnots, _vDegree, nv, vRange.Low), vHigh = Span(_vKnots, _vDegree, nv, vRange.High);
            if (DistinctSpans(_uKnots, uLow, uHigh) > 2 || DistinctSpans(_vKnots, vLow, vHigh) > 2)
            {
                return Outcome.Split;
            }

            foreach (int iu in SpansBetween(_uKnots, uLow, uHigh))
            {
                foreach (int iv in SpansBetween(_vKnots, vLow, vHigh))
                {
                    Taylor[]? point = Patch(space, u, v, iu, iv);
                    if (point is null)
                    {
                        return Outcome.Split;
                    }

                    points.Add(point);
                }
            }

            return Outcome.Ok;
        }

        private static int DistinctSpans(double[] knots, int low, int high) => SpansBetween(knots, low, high).Count();

        // The spans from low (the span of the range's low end, the last index of its knot's block) to high: each later
        // span by the last index of its knot's block (knots[i] < knots[i + 1]), never a block's first index, whose span
        // has no length (review of BPE: a surface with an interior knot of multiplicity 2 or more was never proved where
        // the curve crossed that knot line)
        private static IEnumerable<int> SpansBetween(double[] knots, int low, int high)
        {
            yield return low;
            for (int i = low + 1; i <= high; i++)
            {
                if (knots[i] < knots[i + 1])
                {
                    yield return i;
                }
            }
        }

        // The weights of one de Boor level: α = (x − k_left)/(k_right − k_left) and 1 − α = (k_right − x)/(k_right − k_left),
        // as models of x, the second at index degree + 1 + i
        private static Taylor[]? Alphas(TaylorSpace space, in Taylor x, double[] knots, int degree, int span, int r)
        {
            var alphas = new Taylor[2 * (degree + 1)];
            Taylor minusX = space.Scale(x, Enclosure.Of(-1));
            for (int i = degree; i >= r; i--)
            {
                Enclosure left = Enclosure.Of(knots[span - degree + i]), right = Enclosure.Of(knots[span + 1 + i - r]);
                Enclosure denominator = right - left;
                if (!denominator.ExcludesZero)
                {
                    return null;
                }

                Enclosure inverse = Enclosure.Of(1) / denominator;
                alphas[i] = space.Scale(space.Add(x, TaylorSpace.Negate(left)), inverse);
                alphas[degree + 1 + i] = space.Scale(space.Add(minusX, right), inverse);
            }

            return alphas;
        }

        private Taylor[]? Patch(TaylorSpace space, in Taylor u, in Taylor v, int iu, int iv)
        {
            int components = _rational ? 4 : 3;
            var vAlphas = new Taylor[_vDegree + 1][];
            for (int r = 1; r <= _vDegree; r++)
            {
                Taylor[]? level = Alphas(space, v, _vKnots, _vDegree, iv, r);
                if (level is null)
                {
                    return null;
                }

                vAlphas[r] = level;
            }

            // Each row of poles (fixed u index) by de Boor in v
            var rows = new Taylor[_uDegree + 1][];
            for (int a = 0; a <= _uDegree; a++)
            {
                int i = iu - _uDegree + a;
                var d = new Taylor[_vDegree + 1][];
                for (int b = 0; b <= _vDegree; b++)
                {
                    int j = iv - _vDegree + b;
                    d[b] = new Taylor[components];
                    Enclosure w = _rational ? _poles[i, j, 3] : Enclosure.Of(1);
                    for (int c = 0; c < 3; c++)
                    {
                        d[b][c] = space.Constant(_rational ? _poles[i, j, c] * w : _poles[i, j, c]);
                    }

                    if (_rational)
                    {
                        d[b][3] = space.Constant(w);
                    }
                }

                DeBoor(space, d, vAlphas, _vDegree, components);
                rows[a] = d[_vDegree];
            }

            var uAlphas = new Taylor[_uDegree + 1][];
            for (int r = 1; r <= _uDegree; r++)
            {
                Taylor[]? level = Alphas(space, u, _uKnots, _uDegree, iu, r);
                if (level is null)
                {
                    return null;
                }

                uAlphas[r] = level;
            }

            DeBoor(space, rows, uAlphas, _uDegree, components);
            Taylor[] point = rows[_uDegree];
            if (!_rational)
            {
                return point;
            }

            if (!space.TryReciprocal(point[3], out Taylor inverse))
            {
                return null;
            }

            return [space.Multiply(point[0], inverse), space.Multiply(point[1], inverse), space.Multiply(point[2], inverse)];
        }

        // A model with no remainder and no term past τ¹
        private static bool IsAffine(in Taylor f)
        {
            if (f.Rest.Low != 0 || f.Rest.High != 0)
            {
                return false;
            }

            for (int k = 2; k < f.Terms.Length; k++)
            {
                if (f.Terms[k].Low != 0 || f.Terms[k].High != 0)
                {
                    return false;
                }
            }

            return true;
        }

        private static void DeBoor(TaylorSpace space, Taylor[][] d, Taylor[][] alphas, int degree, int components)
        {
            for (int r = 1; r <= degree; r++)
            {
                for (int i = degree; i >= r; i--)
                {
                    // (1 − α)·d[i − 1] + α·d[i]: see SplineModel. Where the parameter is affine in τ (a line on the
                    // surface), so are α and 1 − α, and the cheaper product serves
                    Taylor alpha = alphas[r][i], beta = alphas[r][degree + 1 + i];
                    bool affine = IsAffine(alpha) && IsAffine(beta);
                    for (int c = 0; c < components; c++)
                    {
                        d[i][c] = affine
                            ? space.Add(space.MultiplyAffine(d[i - 1][c], beta.Terms[0], beta.Terms[1]), space.MultiplyAffine(d[i][c], alpha.Terms[0], alpha.Terms[1]))
                            : space.Add(space.Multiply(beta, d[i - 1][c]), space.Multiply(alpha, d[i][c]));
                    }
                }
            }
        }
    }
}
