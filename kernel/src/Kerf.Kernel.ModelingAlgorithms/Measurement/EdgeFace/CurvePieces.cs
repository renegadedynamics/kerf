// Kerf: an edge's curve as exact rational Bézier pieces, for the edge–face intersection (decision 89602).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>A plain 3D vector of doubles, for the arithmetic here.</summary>
internal readonly record struct Vec(double X, double Y, double Z)
{
    public static Vec operator +(Vec a, Vec b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

    public static Vec operator -(Vec a, Vec b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    public static Vec operator *(Vec a, double s) => new(a.X * s, a.Y * s, a.Z * s);

    public double Dot(Vec b) => (X * b.X) + (Y * b.Y) + (Z * b.Z);

    public Vec Cross(Vec b) => new((Y * b.Z) - (Z * b.Y), (Z * b.X) - (X * b.Z), (X * b.Y) - (Y * b.X));

    public double Length => Math.Sqrt(Dot(this));

    /// <summary>The sum of the coordinates' magnitudes, which bounds the rounding of anything made of them.</summary>
    public double Size => Math.Abs(X) + Math.Abs(Y) + Math.Abs(Z);

    public Point3D Point => new(X, Y, Z);

    public static Vec Of(Point3D p) => new(p.X, p.Y, p.Z);

    public static Vec Of(Direction3D d) => new(d.X, d.Y, d.Z);

    public static Vec Of(Vector3D v) => new(v.X, v.Y, v.Z);
}

/// <summary>How a piece's own parameter s in [0, 1] maps back to the curve's parameter.</summary>
internal enum PieceMap
{
    /// <summary>t = t0 + s(t1 − t0): lines, parabolas, Bézier and B-spline spans.</summary>
    Affine,

    /// <summary>A circle or ellipse: the angle of the point in the conic's frame.</summary>
    Angle,

    /// <summary>A hyperbola: asinh of the point's y over the minor radius.</summary>
    Hyperbolic,
}

/// <summary>
/// One rational Bézier piece of a curve, exactly: Cartesian poles and positive weights, covering the curve's parameters
/// [T0, T1].
/// </summary>
internal sealed class Piece
{
    internal Piece(Vec[] poles, double[] weights, double t0, double t1, PieceMap map, Vec origin = default, Vec x = default, Vec y = default, double a = 1, double b = 1)
    {
        Poles = poles;
        Weights = weights;
        T0 = t0;
        T1 = t1;
        Map = map;
        _origin = origin;
        _x = x;
        _y = y;
        _a = a;
        _b = b;
    }

    private readonly Vec _origin, _x, _y;
    private readonly double _a, _b;

    internal Vec[] Poles { get; }

    internal double[] Weights { get; }

    internal double T0 { get; }

    internal double T1 { get; }

    internal PieceMap Map { get; }

    internal int Degree => Poles.Length - 1;

    /// <summary>The homogeneous coordinate polynomials w·x, w·y, w·z and w of the poles taken from <paramref name="origin"/>
    /// in the frame (<paramref name="ex"/>, <paramref name="ey"/>, <paramref name="ez"/>), with their rounding magnitudes.</summary>
    internal (Bernstein X, Bernstein Y, Bernstein Z, Bernstein W) Local(Vec origin, Vec ex, Vec ey, Vec ez)
    {
        int n = Poles.Length;
        var x = new double[n];
        var y = new double[n];
        var z = new double[n];
        var mx = new double[n];
        var w = (double[])Weights.Clone();
        for (int k = 0; k < n; k++)
        {
            Vec d = Poles[k] - origin;
            double wk = Weights[k];
            x[k] = wk * d.Dot(ex);
            y[k] = wk * d.Dot(ey);
            z[k] = wk * d.Dot(ez);
            // The difference and its rotation lose a few units of the larger of the two points' coordinates
            mx[k] = wk * (d.Size + Poles[k].Size + origin.Size);
        }

        return (new Bernstein(x, mx), new Bernstein(y, (double[])mx.Clone()), new Bernstein(z, (double[])mx.Clone()), new Bernstein(w, (double[])w.Clone()));
    }

    /// <summary>The point at s in [0, 1].</summary>
    internal Vec At(double s)
    {
        int n = Poles.Length;
        Span<double> hx = stackalloc double[n], hy = stackalloc double[n], hz = stackalloc double[n], hw = stackalloc double[n];
        for (int k = 0; k < n; k++)
        {
            hx[k] = Poles[k].X * Weights[k];
            hy[k] = Poles[k].Y * Weights[k];
            hz[k] = Poles[k].Z * Weights[k];
            hw[k] = Weights[k];
        }

        for (int r = 1; r < n; r++)
        {
            for (int k = 0; k < n - r; k++)
            {
                hx[k] = ((1 - s) * hx[k]) + (s * hx[k + 1]);
                hy[k] = ((1 - s) * hy[k]) + (s * hy[k + 1]);
                hz[k] = ((1 - s) * hz[k]) + (s * hz[k + 1]);
                hw[k] = ((1 - s) * hw[k]) + (s * hw[k + 1]);
            }
        }

        return new Vec(hx[0] / hw[0], hy[0] / hw[0], hz[0] / hw[0]);
    }

    /// <summary>The curve's parameter at s.</summary>
    internal double ParameterAt(double s)
    {
        if (s <= 0)
        {
            return T0;
        }

        if (s >= 1)
        {
            return T1;
        }

        switch (Map)
        {
            case PieceMap.Affine:
                return T0 + (s * (T1 - T0));
            case PieceMap.Angle:
            {
                Vec d = At(s) - _origin;
                double angle = Math.Atan2(d.Dot(_y) / _b, d.Dot(_x) / _a);
                double middle = (T0 + T1) / 2;
                angle += 2 * Math.PI * Math.Round((middle - angle) / (2 * Math.PI));
                return Math.Clamp(angle, Math.Min(T0, T1), Math.Max(T0, T1));
            }
            default:
            {
                Vec d = At(s) - _origin;
                return Math.Clamp(Math.Asinh(d.Dot(_y) / _b), Math.Min(T0, T1), Math.Max(T0, T1));
            }
        }
    }

    /// <summary>The piece on [a, b] of its own parameter, again a piece (de Casteljau on the homogeneous poles).</summary>
    internal Piece Restricted(double a, double b)
    {
        int n = Poles.Length;
        var hx = new double[n];
        var hy = new double[n];
        var hz = new double[n];
        for (int k = 0; k < n; k++)
        {
            hx[k] = Poles[k].X * Weights[k];
            hy[k] = Poles[k].Y * Weights[k];
            hz[k] = Poles[k].Z * Weights[k];
        }

        var mag = new double[n];
        Bernstein rx = new Bernstein(hx, mag).Restricted(a, b), ry = new Bernstein(hy, mag).Restricted(a, b);
        Bernstein rz = new Bernstein(hz, mag).Restricted(a, b), rw = new Bernstein((double[])Weights.Clone(), mag).Restricted(a, b);
        var poles = new Vec[n];
        for (int k = 0; k < n; k++)
        {
            double w = rw.Coefficients[k];
            poles[k] = new Vec(rx.Coefficients[k] / w, ry.Coefficients[k] / w, rz.Coefficients[k] / w);
        }

        return new Piece(poles, rw.Coefficients, ParameterAt(a), ParameterAt(b), Map, _origin, _x, _y, _a, _b);
    }
}

/// <summary>Cuts a curve's range into exact rational Bézier pieces.</summary>
internal static class CurvePieces
{
    /// <summary>The pieces of <paramref name="curve"/> over [first, last] in order, or null for a curve with no exact
    /// rational form (an offset curve, a curve of another kind).</summary>
    internal static List<Piece>? Of(Curve3D curve, double first, double last)
    {
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }

        switch (curve)
        {
            case LineCurve3D line:
            {
                Vec o = Vec.Of(line.Line.Origin), d = Vec.Of(line.Line.Direction);
                return [new Piece([o + (d * first), o + (d * last)], [1, 1], first, last, PieceMap.Affine)];
            }
            case CircleCurve3D circle:
                return Elliptic(circle.Frame, circle.Radius, circle.Radius, first, last);
            case EllipseCurve3D ellipse:
                return Elliptic(ellipse.Frame, ellipse.MajorRadius, ellipse.MinorRadius, first, last);
            case ParabolaCurve3D parabola:
                return Parabolic(parabola.Frame, parabola.FocalLength, first, last);
            case HyperbolaCurve3D hyperbola:
                return Hyperbolic(hyperbola.Frame, hyperbola.MajorRadius, hyperbola.MinorRadius, first, last);
            case BezierCurve3D bezier:
            {
                var poles = bezier.ControlPoints.Select(Vec.Of).ToArray();
                double[] weights = bezier.IsRational ? [.. bezier.Weights] : Ones(poles.Length);
                var whole = new Piece(poles, weights, 0, 1, PieceMap.Affine);
                return [first <= 0 && last >= 1 ? whole : whole.Restricted(Math.Max(first, 0), Math.Min(last, 1))];
            }
            case BSplineCurve3D spline:
                return Spans(spline, first, last);
            default:
                return null;
        }
    }

    private static double[] Ones(int n)
    {
        var w = new double[n];
        Array.Fill(w, 1.0);
        return w;
    }

    // Circles and ellipses: rational quadratics of at most a quarter turn each, the middle pole where the end tangents meet,
    // weighted by the cosine of half the turn (exact)
    private static List<Piece> Elliptic(Frame3D frame, double a, double b, double first, double last)
    {
        Vec o = Vec.Of(frame.Origin), x = Vec.Of(frame.XDirection), y = Vec.Of(frame.YDirection);
        Vec At(double t) => o + (x * (a * Math.Cos(t))) + (y * (b * Math.Sin(t)));
        int count = Math.Max(1, (int)Math.Ceiling((last - first) / (Math.PI / 2) - 1e-9));
        var pieces = new List<Piece>(count);
        for (int i = 0; i < count; i++)
        {
            double t0 = first + ((last - first) * i / count), t1 = i == count - 1 ? last : first + ((last - first) * (i + 1) / count);
            double half = (t1 - t0) / 2, middle = (t0 + t1) / 2, c = Math.Cos(half);
            Vec m = o + (x * (a * Math.Cos(middle) / c)) + (y * (b * Math.Sin(middle) / c));
            pieces.Add(new Piece([At(t0), m, At(t1)], [1, c, 1], t0, t1, PieceMap.Angle, o, x, y, a, b));
        }

        return pieces;
    }

    // Parabolas: P(u) = O + u²/(4f)·X + u·Y is a polynomial quadratic, exactly, with an affine parameter
    private static List<Piece> Parabolic(Frame3D frame, double focal, double first, double last)
    {
        Vec o = Vec.Of(frame.Origin), x = Vec.Of(frame.XDirection), y = Vec.Of(frame.YDirection);
        Vec At(double u) => o + (x * (u * u / (4 * focal))) + (y * u);
        // The middle pole: where the end tangents meet, P(u0) + (u1 − u0)/2 · P′(u0)
        Vec m = At(first) + ((x * (first / (2 * focal))) + y) * ((last - first) / 2);
        return [new Piece([At(first), m, At(last)], [1, 1, 1], first, last, PieceMap.Affine)];
    }

    // Hyperbolas: rational quadratics, the middle weight cosh of half the span; spans of at most 1 keep them well conditioned
    private static List<Piece> Hyperbolic(Frame3D frame, double a, double b, double first, double last)
    {
        Vec o = Vec.Of(frame.Origin), x = Vec.Of(frame.XDirection), y = Vec.Of(frame.YDirection);
        Vec At(double u) => o + (x * (a * Math.Cosh(u))) + (y * (b * Math.Sinh(u)));
        int count = Math.Max(1, (int)Math.Ceiling(last - first - 1e-9));
        var pieces = new List<Piece>(count);
        for (int i = 0; i < count; i++)
        {
            double u0 = first + ((last - first) * i / count), u1 = i == count - 1 ? last : first + ((last - first) * (i + 1) / count);
            double half = (u1 - u0) / 2, middle = (u0 + u1) / 2, c = Math.Cosh(half);
            Vec m = o + (x * (a * Math.Cosh(middle) / c)) + (y * (b * Math.Sinh(middle) / c));
            pieces.Add(new Piece([At(u0), m, At(u1)], [1, c, 1], u0, u1, PieceMap.Hyperbolic, o, x, y, a, b));
        }

        return pieces;
    }

    // B-splines: every knot of the range raised to the degree's multiplicity (The NURBS Book, A5.6), on homogeneous poles
    private static List<Piece> Spans(BSplineCurve3D spline, double first, double last)
    {
        BSplineCurve3D s = spline.IsPeriodic ? spline.WithNonPeriodic() : spline;
        int p = s.Degree;
        double[] knots = [.. s.KnotSequence];
        var poles = s.ControlPoints;
        double[] weights = s.IsRational ? [.. s.Weights] : Ones(poles.Count);
        int count = poles.Count;
        var pw = new double[count, 4];
        for (int i = 0; i < count; i++)
        {
            pw[i, 0] = poles[i].X * weights[i];
            pw[i, 1] = poles[i].Y * weights[i];
            pw[i, 2] = poles[i].Z * weights[i];
            pw[i, 3] = weights[i];
        }

        var pieces = new List<Piece>();
        // Each span [knots[i], knots[i + 1]] with i from p to count − 1; its Bézier poles by repeated knot insertion on a
        // local copy of the p + 1 poles it depends on (de Boor's blossoms)
        for (int span = p; span < count; span++)
        {
            double u0 = knots[span], u1 = knots[span + 1];
            if (!(u1 > u0) || u1 <= first || u0 >= last)
            {
                continue;
            }

            var local = new double[p + 1, 4];
            for (int j = 0; j <= p; j++)
            {
                for (int c = 0; c < 4; c++)
                {
                    local[j, c] = pw[span - p + j, c];
                }
            }

            var bezier = Blossom(local, knots, span, p);
            var vp = new Vec[p + 1];
            var vw = new double[p + 1];
            for (int j = 0; j <= p; j++)
            {
                vw[j] = bezier[j, 3];
                vp[j] = new Vec(bezier[j, 0] / vw[j], bezier[j, 1] / vw[j], bezier[j, 2] / vw[j]);
            }

            var piece = new Piece(vp, vw, u0, u1, PieceMap.Affine);
            double a = Math.Max(0, (first - u0) / (u1 - u0)), b = Math.Min(1, (last - u0) / (u1 - u0));
            pieces.Add(a > 0 || b < 1 ? Exact(piece.Restricted(a, b), Math.Max(first, u0), Math.Min(last, u1)) : piece);
        }

        return pieces;
    }

    private static Piece Exact(Piece p, double t0, double t1) => new(p.Poles, p.Weights, t0, t1, PieceMap.Affine);

    // The Bézier poles of span [U[span], U[span+1]] from its p + 1 de Boor poles: the blossom at (u0..u0, u1..u1) by the
    // de Boor recurrence, pole j = b(u0 ×(p − j), u1 ×j)
    private static double[,] Blossom(double[,] d, double[] u, int span, int p)
    {
        double u0 = u[span], u1 = u[span + 1];
        var result = new double[p + 1, 4];
        var work = new double[p + 1, 4];
        for (int j = 0; j <= p; j++)
        {
            // Arguments: p − j copies of u0, then j of u1
            Array.Copy(d, work, d.Length);
            for (int r = 1; r <= p; r++)
            {
                double x = r <= p - j ? u0 : u1;
                for (int i = p; i >= r; i--)
                {
                    // Pole i of level r combines poles i − 1 and i of level r − 1 over the knots of pole span − p + i
                    int k = span - p + i;
                    double left = u[k], right = u[k + p - r + 1];
                    double alpha = right > left ? (x - left) / (right - left) : 0;
                    for (int c = 0; c < 4; c++)
                    {
                        work[i, c] = ((1 - alpha) * work[i - 1, c]) + (alpha * work[i, c]);
                    }
                }
            }

            for (int c = 0; c < 4; c++)
            {
                result[j, c] = work[p, c];
            }
        }

        return result;
    }
}
