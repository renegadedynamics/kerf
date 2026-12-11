namespace Kerf.Modeling;

// Upper bounds on a curve's first and second derivatives, |C'(t)| and |C''(t)|, or on their parts along a unit direction,
// |C'(t) . n| and |C''(t) . n|, over an interval of its parameter: the ground of ReferencePoints.Intersection's proof that no
// part of an edge it hasn't accounted for comes within the tolerance of a face (decision 84001). Exact for lines and conics;
// for B-spline and Bezier curves the bounds of the derivatives' control polygons (the convex hull), with the rational
// quotient's terms for weighted ones; any other curve (an offset curve) by an approximation that keeps the parameter, whose
// tolerance is the Slack the proof adds, with no second derivative's bound. A bound that can't be had is infinite
internal sealed class CurveSpeed
{
    private readonly Func<int, double, double, Vector3D?, double> _bound;

    private CurveSpeed(Func<int, double, double, Vector3D?, double> bound, double slack)
    {
        _bound = bound;
        Slack = slack;
    }

    /// <summary>How far the curve the bounds are of may be from the curve itself at the same parameter (0 where exact).</summary>
    public double Slack { get; }

    /// <summary>An upper bound on |C'(t)| over [a, b], or on |C'(t) . along| where a unit direction is given.</summary>
    public double First(double a, double b, Vector3D? along = null) => _bound(1, Math.Min(a, b), Math.Max(a, b), along);

    /// <summary>An upper bound on |C''(t)| over [a, b], or on |C''(t) . along|; infinite where there is none.</summary>
    public double Second(double a, double b, Vector3D? along = null) => _bound(2, Math.Min(a, b), Math.Max(a, b), along);

    /// <summary>The bounds for a curve; null where they can't be had (a weight not above nought, an approximation that fails).</summary>
    public static CurveSpeed? Of(Curve3D curve)
    {
        while (curve is TrimmedCurve3D trimmed)
            curve = trimmed.BasisCurve;
        switch (curve)
        {
            case LineCurve3D line:
            {
                Vector3D d = line.Line.Direction;
                return new CurveSpeed((order, _, _, n) => order == 2 ? 0 : n is { } v ? Math.Abs(d.Dot(v)) : 1, 0);
            }
            case CircleCurve3D circle:
                return Conic(circle.Circle.Frame, circle.Radius, circle.Radius);
            case EllipseCurve3D ellipse:
                return Conic(ellipse.Ellipse.Frame, ellipse.MajorRadius, ellipse.MinorRadius);
            case ParabolaCurve3D parabola:
            {
                // C(u) = O + u^2/(4F) X + u Y, C'(u) = u/(2F) X + Y (linear in u, so largest at an end), C'' = X/(2F)
                Vector3D x = parabola.Parabola.Frame.XDirection, y = parabola.Parabola.Frame.YDirection;
                double f = parabola.FocalLength;
                double Speed(double u, Vector3D? n) => n is { } v ? Math.Abs(u / (2 * f) * x.Dot(v) + y.Dot(v)) : Math.Sqrt(u * u / (4 * f * f) + 1);
                return new CurveSpeed((order, a, b, n) => order == 2
                    ? (n is { } v ? Math.Abs(x.Dot(v)) : 1) / (2 * f)
                    : Math.Max(Speed(a, n), Speed(b, n)), 0);
            }
            case HyperbolaCurve3D hyperbola:
            {
                // C(u) = O + R cosh u X + r sinh u Y, C'(u) = R sinh u X + r cosh u Y, C''(u) = R cosh u X + r sinh u Y
                Vector3D x = hyperbola.Hyperbola.Frame.XDirection, y = hyperbola.Hyperbola.Frame.YDirection;
                double major = hyperbola.MajorRadius, minor = hyperbola.MinorRadius;
                return new CurveSpeed((order, a, b, n) =>
                {
                    double u = Math.Max(Math.Abs(a), Math.Abs(b));
                    var (cx, cy) = order == 2 ? (Math.Cosh(u), Math.Sinh(u)) : (Math.Sinh(u), Math.Cosh(u));
                    return n is { } v
                        ? major * Math.Abs(x.Dot(v)) * cx + minor * Math.Abs(y.Dot(v)) * cy
                        : Math.Sqrt(major * major * cx * cx + minor * minor * cy * cy);
                }, 0);
            }
            case BSplineCurve3D spline:
            {
                var open = spline.IsPeriodic ? spline.WithNonPeriodic() : spline;
                return Spline(open.ControlPoints, open.IsRational ? open.Weights : null, open.KnotSequence, open.Degree,
                    spline.IsPeriodic ? spline.Period : 0);
            }
            case BezierCurve3D bezier:
            {
                int p = bezier.Degree;
                double[] knots = [.. Enumerable.Repeat(0.0, p + 1), .. Enumerable.Repeat(1.0, p + 1)];
                return Spline(bezier.ControlPoints, bezier.IsRational ? bezier.Weights : null, knots, p, 0);
            }
            default:
            {
                // An offset curve or any other: an approximation keeping the parameter, within its tolerance; no second
                // derivative's bound, as the approximation's derivatives aren't the curve's
                const double slack = 1e-8;
                var approximation = curve.ToBSpline(new ConversionOptions { ForceApproximation = true, Tolerance = slack });
                if (!approximation.TryGetValue(out var b))
                    return null;
                var open = b.IsPeriodic ? b.WithNonPeriodic() : b;
                var bound = Spline(open.ControlPoints, open.IsRational ? open.Weights : null, open.KnotSequence, open.Degree, b.IsPeriodic ? b.Period : 0);
                return bound is null ? null : new CurveSpeed((order, a, c, n) => order == 2 ? double.PositiveInfinity : bound._bound(order, a, c, n), slack);
            }
        }
    }

    // C(t) = O + R cos t X + r sin t Y: C'(t) = -R sin t X + r cos t Y and C''(t) = -R cos t X - r sin t Y, each at most R
    // (the larger radius) long and at most the root of (R X.n)^2 + (r Y.n)^2 along n
    private static CurveSpeed Conic(Frame3D frame, double major, double minor)
    {
        Vector3D x = frame.XDirection, y = frame.YDirection;
        return new CurveSpeed((_, _, _, n) => n is { } v
            ? Math.Sqrt(Math.Pow(major * x.Dot(v), 2) + Math.Pow(minor * y.Dot(v), 2))
            : Math.Max(Math.Abs(major), Math.Abs(minor)), 0);
    }

    // A B-spline C = c + A / W, with A = sum N_i w_i (P_i - c), W = sum N_i w_i and c the poles' middle. Then
    // C' = (A' - (C - c) W') / W and C'' = (A'' - 2 C' W' - (C - c) W'') / W, each term bounded over the poles and the
    // derivatives' poles whose spans meet [a, b] (the convex hull: positive weights, and basis functions that are positive and
    // sum to one), the derivatives' poles by the usual differences; no second derivative's bound across a knot where the first
    // may jump. A periodic curve's interval is brought into its knots'
    // span, and one that runs round its seam takes every pole; an interval outside an open curve's knots has no bound
    private static CurveSpeed? Spline(IReadOnlyList<Point3D> poles, IReadOnlyList<double>? weights, IReadOnlyList<double> knots, int degree, double period)
    {
        int count = poles.Count;
        if (degree < 1 || count < 2 || knots.Count != count + degree + 1)
            return null;
        double[] w = [.. Enumerable.Range(0, count).Select(i => weights is null ? 1.0 : weights[i])];
        if (w.Any(x => !(x > 0)))
            return null;
        var c = new Point3D(poles.Average(q => q.X), poles.Average(q => q.Y), poles.Average(q => q.Z));
        var r = new Vector3D[count];
        var q = new Vector3D[count];
        for (int i = 0; i < count; i++)
        {
            r[i] = poles[i] - c;
            q[i] = r[i] * w[i];
        }
        // First derivatives' poles, D_i over [U_{i+1}, U_{i+p+1}]; second, E_i over [U_{i+2}, U_{i+p+1}]
        var dq = new Vector3D[count - 1];
        var dw = new double[count - 1];
        for (int i = 0; i < count - 1; i++)
        {
            double span = knots[i + degree + 1] - knots[i + 1];
            double k = span > 0 ? degree / span : 0;
            dq[i] = (q[i + 1] - q[i]) * k;
            dw[i] = k * (w[i + 1] - w[i]);
        }
        var eq = new Vector3D[Math.Max(count - 2, 0)];
        var ew = new double[Math.Max(count - 2, 0)];
        for (int i = 0; i < count - 2; i++)
        {
            double span = knots[i + degree + 1] - knots[i + 2];
            double k = span > 0 ? (degree - 1) / span : 0;
            eq[i] = (dq[i + 1] - dq[i]) * k;
            ew[i] = k * (dw[i + 1] - dw[i]);
        }
        double lo = knots[degree], hi = knots[count];
        double slack = 1e-9 * Math.Max(1, hi - lo);
        // Knots inside the span where the first derivative may jump (as many as the degree): no second derivative's bound
        // holds across one
        double[] kinks = [.. knots.Where(k => k > lo && k < hi).GroupBy(k => k).Where(g => g.Count() >= degree).Select(g => g.Key)];
        return new CurveSpeed((order, a, b, n) =>
        {
            if (period > 0)
            {
                double shifted = lo + Numerics.FloorMod(a - lo, period);
                (a, b) = shifted + (b - a) > hi + slack ? (lo, hi) : (shifted, shifted + (b - a));
            }
            if (a < lo - slack || b > hi + slack || order == 2 && kinks.Any(k => k > a && k < b))
                return double.PositiveInfinity;
            bool Meets(int start, int end) => knots[start] < b && knots[end] > a || knots[start] <= a && knots[end] >= b;
            double Along(Vector3D v) => n is { } u ? Math.Abs(v.Dot(u)) : v.Magnitude;
            double first = 0, firstRate = 0, reach = 0, least = double.PositiveInfinity, second = 0, secondRate = 0;
            for (int i = 0; i < count; i++)
                if (Meets(i, i + degree + 1))
                {
                    reach = Math.Max(reach, Along(r[i]));
                    least = Math.Min(least, w[i]);
                }
            for (int i = 0; i < count - 1; i++)
                if (Meets(i + 1, i + degree + 1))
                {
                    first = Math.Max(first, Along(dq[i]));
                    firstRate = Math.Max(firstRate, Math.Abs(dw[i]));
                }
            for (int i = 0; i < count - 2; i++)
                if (Meets(i + 2, i + degree + 1))
                {
                    second = Math.Max(second, Along(eq[i]));
                    secondRate = Math.Max(secondRate, Math.Abs(ew[i]));
                }
            if (double.IsInfinity(least))
                return double.PositiveInfinity;
            double speed = (first + reach * firstRate) / least;
            return order == 1 ? speed : (second + 2 * speed * firstRate + reach * secondRate) / least;
        }, 0);
    }
}
