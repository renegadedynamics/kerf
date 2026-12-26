using System.Numerics;

namespace Kerf.Modeling;

/// <summary>
/// The bilinearly blended Coons patch of four sides of which one or more are rational (arcs), exactly:
/// S(u, v) = (1 - v) C1(u) + v C3(u) + (1 - u) C4(v) + u C2(v) less the bilinear patch of the corners (decision 84301).
/// </summary>
/// <remarks>
/// The kernel's Coons patch (<see cref="Kerf.Construction.Surfaces.Coons"/>, OCCT's Stretch filling) blends the sides' control
/// points and, apart from them, their weights. For sides of equal weights that is a Coons patch; for arcs it isn't: the
/// surface follows the arcs' control points, which stand far outside a wide arc, and so jumps where the arc's conversion takes
/// another span (at 150° and at 300°).
/// </remarks>
internal static class RationalCoons
{
    private const double KnotTolerance = 1e-9;
    private const double CornerGap = 1e-7;

    /// <summary>The surface, or null where the kernel's Coons patch is the one to use: no side is rational, or two sides opposite
    /// each other are lines, so that the patch is the ruled surface of the other two, which the kernel makes exactly.</summary>
    /// <param name="sides">The sides in order round the loop, each running either way.</param>
    public static BSplineSurface? Make(IReadOnlyList<Edge> sides)
    {
        if (sides.Count != 4)
            return null;
        var trims = new TrimmedCurve3D[4];
        var splines = new BSplineCurve3D[4];
        for (int i = 0; i < 4; i++)
        {
            if (!sides[i].TryGetCurve(out var curve, out var range) || curve is null)
                return null;
            trims[i] = new TrimmedCurve3D(curve, range.Minimum, range.Maximum);
            if (!trims[i].ToBSpline().TryGetValue(out var spline))
                return null;
            splines[i] = spline;
        }
        bool Straight(int i) => splines[i].ControlPointCount == 2;
        if (!splines.Any(s => s.IsRational) || (Straight(0) && Straight(2)) || (Straight(1) && Straight(3)))
            return null;

        // Round the loop from the first side, the way its curve runs; the second and fourth sides then run from the first to
        // the third, and the third beside the first
        bool Meets(Point3D end, int side) => end.DistanceTo(trims[side].StartPoint) < CornerGap || end.DistanceTo(trims[side].EndPoint) < CornerGap;
        int[] round = Meets(trims[0].EndPoint, 1) ? [0, 1, 2, 3] : [0, 3, 2, 1];
        var curves = new HCurve[4];
        var at = trims[0].StartPoint;
        for (int k = 0; k < 4; k++)
        {
            int side = round[k];
            bool backwards = !(at.DistanceTo(trims[side].StartPoint) < CornerGap);
            if (backwards && !(at.DistanceTo(trims[side].EndPoint) < CornerGap))
                return null;
            at = backwards ? trims[side].StartPoint : trims[side].EndPoint;
            // An arc in one span whatever its angle, its parameter close to the angle: its form never changes suddenly
            curves[k] = Arc(trims[side], backwards ^ k > 1) ?? HCurve.Of(splines[side], backwards ^ k > 1);
        }
        var (c1, c2, c3, c4) = (curves[0], curves[1], curves[2], curves[3]);

        var origin = c1.PointAt(0);
        var alongU = new Direction(c1, c3, origin);
        var alongV = new Direction(c4, c2, origin);
        if (alongU.Basis.Degree > BSplineSurface.MaxDegree || alongV.Basis.Degree > BSplineSurface.MaxDegree)
            return null;

        // With W the product of the two directions' weights, S W = [(1 - v) N1 + v N3](u) Wv(v) + Wu(u) [(1 - u) N4 + u N2](v)
        // - Wu Wv times the corners' bilinear patch, each N a side's numerator over its direction's weight: sums of products
        // of a function of u and one of v, so of their control points
        if (alongU.Poles() is not var (n1, n3) || alongV.Poles() is not var (n4, n2))
            return null;
        int nu = n1.Length, nv = n4.Length;
        Vector3D b = c1.PointAt(1) - origin, c = c3.PointAt(1) - origin, d = c3.PointAt(0) - origin;
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
            {
                double wu = n1[i].W, uwu = n3[i].W, wv = n4[j].W, vwv = n2[j].W, w = wu * wv;
                if (!(w > 0))
                    return null;
                var sum = n1[i].Spatial * (wv - vwv) + n3[i].Spatial * vwv + n4[j].Spatial * (wu - uwu) + n2[j].Spatial * uwu
                    - b * (uwu * (wv - vwv)) - c * (uwu * vwv) - d * ((wu - uwu) * vwv);
                weights[i * nv + j] = w;
                poles[i * nv + j] = origin + sum / w;
            }
        var (uKnots, uMultiplicities) = alongU.Basis.Distinct();
        var (vKnots, vMultiplicities) = alongV.Basis.Distinct();
        return new BSplineSurface(new Grid<Point3D>(poles, nu, nv), uKnots, vKnots, uMultiplicities, vMultiplicities,
                                  alongU.Basis.Degree, alongV.Basis.Degree, weights: new Grid<double>(weights, nu, nv));
    }

    /// <summary>
    /// An arc of a circle or an ellipse as one rational Bézier span of degree 4, whatever its angle up to a whole turn; null
    /// for any other curve. Its parameter is the tangent of a quarter of the angle from the arc's middle, so close to the
    /// angle (the speed at the ends 1.12 times the middle's at 150°, twice at 360°).
    /// </summary>
    private static HCurve? Arc(TrimmedCurve3D given, bool backwards)
    {
        double first = given.FirstParameter, last = given.LastParameter;
        Curve3D curve = given;
        while (curve is TrimmedCurve3D trimmed)
            curve = trimmed.BasisCurve;
        (Frame3D frame, double major, double minor) = curve switch
        {
            CircleCurve3D circle => (circle.Frame, circle.Radius, circle.Radius),
            EllipseCurve3D ellipse => (ellipse.Frame, ellipse.MajorRadius, ellipse.MinorRadius),
            _ => default,
        };
        double end = Math.Tan((last - first) / 8);
        if (!(major > 0) || !(end > 0) || !(end <= 1))
            return null;
        // With z running from 1 - i end to 1 + i end, z^4 / |z|^4 runs round the unit circle by the arc's angle about its
        // middle: the Bézier coefficients of z^4, each a product of the two ends, turned to the arc's middle, over those of
        // the square of |z|²
        var z0 = new Complex(1, -end);
        var z1 = new Complex(1, end);
        double q0 = 1 + end * end, q1 = 1 - end * end;
        double[] weights = [q0 * q0, q0 * q1, (q0 * q0 + 2 * q1 * q1) / 3, q0 * q1, q0 * q0];
        var middle = Complex.FromPolarCoordinates(1, 0.5 * (first + last));
        var poles = new H4[5];
        for (int k = 0; k < 5; k++)
        {
            var at = middle;
            for (int j = 0; j < 4; j++)
                at *= j < k ? z1 : z0;
            if (!(weights[k] > 0))
                return null;
            // The ends exactly where the curve has them, as the sides must meet
            var p = k == 0 ? given.StartPoint : k == 4 ? given.EndPoint
                : frame.Origin + new Vector3D(frame.XDirection) * (major * at.Real / weights[k]) + new Vector3D(frame.YDirection) * (minor * at.Imaginary / weights[k]);
            poles[k] = H4.Of(p, weights[k]);
        }
        if (backwards)
            Array.Reverse(poles);
        return new HCurve(4, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], poles);
    }

    // The functions of one parameter, over [0, 1], and the B-spline basis that holds them all exactly
    private sealed class Direction
    {
        private readonly HCurve _first, _second;
        private readonly Point3D _origin;
        private readonly bool _alike;             // the two sides' weights are in one ratio: the first's serves both

        public LoftBasis Basis { get; }

        public Direction(HCurve first, HCurve second, Point3D origin)
        {
            (_first, _second, _origin) = (first, second, origin);
            // Every inner knot of either, with the least smoothness a side has there
            var inner = new List<(double At, int Smooth)>();
            foreach (var curve in new[] { first, second })
            {
                var (values, multiplicities) = curve.Basis.Distinct();
                for (int k = 1; k < values.Length - 1; k++)
                {
                    double at = values[k];
                    int smooth = curve.Degree - multiplicities[k], same = inner.FindIndex(x => Math.Abs(x.At - at) <= KnotTolerance);
                    if (same < 0)
                        inner.Add((at, smooth));
                    else
                        inner[same] = (inner[same].At, Math.Min(inner[same].Smooth, smooth));
                }
            }
            inner.Sort((x, y) => x.At.CompareTo(y.At));
            // Alike, measured at more points than the two weights' product has coefficients to a span
            bool rational1 = Rational(first), rational2 = Rational(second);
            int degreeOfBoth = first.Degree + second.Degree;
            double[] breaks = [0, .. inner.Select(x => x.At), 1];
            double ratio = second.Poles[0].W / first.Poles[0].W;
            _alike = true;
            for (int s = 0; s + 1 < breaks.Length && _alike; s++)
                for (int k = 0; k <= degreeOfBoth + 1 && _alike; k++)
                {
                    double t = breaks[s] + (breaks[s + 1] - breaks[s]) * k / (degreeOfBoth + 1);
                    _alike = Math.Abs(second.Evaluate(t).W / first.Evaluate(t).W / ratio - 1) <= 1e-13;
                }
            int highest = Math.Max(first.Degree, second.Degree);
            int weight = !_alike ? (rational1 ? first.Degree : 0) + (rational2 ? second.Degree : 0) : rational1 ? highest : 0;
            int numerator = _alike ? highest : Math.Max(first.Degree + (rational2 ? second.Degree : 0), second.Degree + (rational1 ? first.Degree : 0));
            int degree = Math.Max(weight + 1, numerator);
            Basis = new LoftBasis(degree,
            [
                .. Enumerable.Repeat(0.0, degree + 1),
                .. inner.SelectMany(x => Enumerable.Repeat(x.At, degree - x.Smooth)),
                .. Enumerable.Repeat(1.0, degree + 1),
            ]);

            static bool Rational(HCurve curve) => curve.Poles.Any(p => Math.Abs(p.W - curve.Poles[0].W) > 1e-15 * Math.Abs(curve.Poles[0].W));
        }

        // The control points, from the functions' values at Greville's abscissae, of the two sides' numerators over the
        // direction's weight; beside the first's, that weight, and beside the second's, it times the parameter
        public (H4[] First, H4[] Second)? Poles()
        {
            double[] sites = Basis.Greville();
            if (LoftLu.Of([.. sites.Select(t => Basis.Row(t, 0))]) is not { } lu)
                return null;
            var first = new H4[sites.Length];
            var second = new H4[sites.Length];
            for (int i = 0; i < sites.Length; i++)
            {
                double t = sites[i];
                H4 a = _first.Evaluate(t), b = _second.Evaluate(t);
                double w = _alike ? a.W : a.W * b.W;
                Vector3D p = (a.Point - _origin) * w, q = (b.Point - _origin) * w;
                (first[i], second[i]) = (new H4(p.X, p.Y, p.Z, w), new H4(q.X, q.Y, q.Z, w * t));
            }
            return (lu.Solve(first), lu.Solve(second));
        }
    }
}
