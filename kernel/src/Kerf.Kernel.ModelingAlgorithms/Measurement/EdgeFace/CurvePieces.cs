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

    public static Vec Min(Vec a, Vec b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));

    public static Vec Max(Vec a, Vec b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));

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
/// One rational Bézier piece of a curve, exactly: poles taken from an <see cref="Anchor"/> near them, and positive weights,
/// covering the curve's parameters [T0, T1]. Its halves keep the anchor, so halving rounds in the small local coordinates,
/// never in coordinates far from the origin (review 1's S2).
/// </summary>
internal sealed class Piece
{
    internal Piece(Vec anchor, Vec[] poles, double[] weights, double t0, double t1, PieceMap map, double blur, Conic conic = default)
        : this(anchor, poles, weights, t0, t1, map, blur, conic, poles.Max(p => p.Size))
    {
    }

    private Piece(Vec anchor, Vec[] poles, double[] weights, double t0, double t1, PieceMap map, double blur, Conic conic, double scale, Piece? root = null, double lo = 0, double hi = 1)
    {
        _root = root;
        _lo = lo;
        _hi = hi;
        Anchor = anchor;
        Poles = poles;
        Weights = weights;
        T0 = t0;
        T1 = t1;
        Map = map;
        Blur = blur;
        _conic = conic;
        Scale = scale;
    }

    /// <summary>
    /// An approximation of a curve with no exact rational form (an offset curve, decision 89609): made on [lo, hi] of a
    /// basis piece, with the bound <see cref="Approx"/> on its distance from the curve, and made again, closer, for each
    /// part (so the bound shrinks with the parts, where an exact piece's cuts keep its rounding).
    /// </summary>
    internal interface ISource
    {
        Piece Make(double lo, double hi);

        /// <summary>The curve's own point at t of the whole basis piece the parts are made from (evaluated there, not from
        /// a part's poles: a short part's derivative loses the digits its poles share).</summary>
        Vec ExactAt(double t);
    }

    private readonly ISource? _source;
    private readonly Piece? _basis;

    /// <summary>An approximation's piece (see <see cref="ISource"/>): <paramref name="basis"/> the exact basis piece on
    /// [lo, hi], its map giving the curve's parameter.</summary>
    internal Piece(Vec anchor, Vec[] poles, double[] weights, Piece basis, ISource source, double lo, double hi, double approx, double blur)
        : this(anchor, poles, weights, basis.T0, basis.T1, PieceMap.Affine, blur + approx, default, poles.Max(p => p.Size), null, lo, hi)
    {
        _source = source;
        _basis = basis;
        Approx = approx;
    }

    /// <summary>
    /// How far, at most, the piece may lie from the curve it stands for by approximation (nought for an exact piece; an
    /// offset curve's, decision 89609): counted in <see cref="Blur"/> too, and in the box.
    /// </summary>
    internal double Approx { get; }

    /// <summary>The curve's own point at s: the piece's, where it is exact.</summary>
    internal Vec ExactAt(double s) => _source is { } source ? source.ExactAt(_lo + (s * (_hi - _lo))) : At(s);

    /// <summary>A conic's frame and radii, for the angle of a point.</summary>
    internal readonly record struct Conic(Vec Origin, Vec X, Vec Y, double A, double B);

    private readonly Conic _conic;

    // The whole piece this one was cut from, and its range there: every cut is made from the whole piece's poles, so the
    // rounding of a piece's poles is that of one cut, however deep (review 1's N1 and S2)
    private readonly Piece? _root;
    private readonly double _lo, _hi;

    /// <summary>The point the poles are taken from.</summary>
    internal Vec Anchor { get; }

    /// <summary>The poles, from <see cref="Anchor"/>.</summary>
    internal Vec[] Poles { get; }

    internal double[] Weights { get; }

    internal double T0 { get; }

    internal double T1 { get; }

    internal PieceMap Map { get; }

    /// <summary>How far, at most, the piece lies from the curve it stands for, by the rounding of its making (a conic's
    /// poles worked out in global coordinates): the bands widen their margins by it.</summary>
    internal double Blur { get; }

    /// <summary>The largest pole's size, from the anchor, of the whole piece this was halved from: the halvings' rounding is
    /// in proportion to it.</summary>
    internal double Scale { get; }

    internal int Degree => Poles.Length - 1;

    /// <summary>
    /// The box of the poles, in global coordinates: it holds the exact piece (positive weights), but not its blur nor the
    /// rounding of <c>Anchor + min</c>. It needn't: inside the precision envelope (coordinates to 1.5e13 T) both are below
    /// about 0.005 T, and every use pads it by a tube's upper reach, at least 0.06 T past T (review 3's N2).
    /// </summary>
    internal (Vec Min, Vec Max) Box()
    {
        Vec min = Poles[0], max = Poles[0];
        for (int k = 1; k < Poles.Length; k++)
        {
            min = Vec.Min(min, Poles[k]);
            max = Vec.Max(max, Poles[k]);
        }

        if (Approx > 0)
        {
            var pad = new Vec(Approx, Approx, Approx);
            return (Anchor + min - pad, Anchor + max + pad);
        }

        return (Anchor + min, Anchor + max);
    }

    /// <summary>
    /// The homogeneous coordinate polynomials w·x, w·y, w·z and w of the poles taken from the frame's origin in its axes,
    /// with their rounding magnitudes: the size of each pole's local coordinates and of the whole piece's (decision 89602;
    /// a coordinate's distance from the global origin plays no part, review 1's S2).
    /// </summary>
    internal (Bernstein X, Bernstein Y, Bernstein Z, Bernstein W) Local(in LocalFrame frame)
    {
        int n = Poles.Length;
        var x = new double[n];
        var y = new double[n];
        var z = new double[n];
        var mx = new double[n];
        var w = (double[])Weights.Clone();
        // The anchor's offset from the origin rounds once; it is no larger than a pole's coordinates plus the piece's size,
        // so the magnitudes below hold its rounding too
        Vec ao = Anchor - frame.Origin;
        for (int k = 0; k < n; k++)
        {
            Vec d = ao + Poles[k];
            double wk = Weights[k];
            x[k] = wk * d.Dot(frame.X);
            y[k] = wk * d.Dot(frame.Y);
            z[k] = wk * d.Dot(frame.Z);
            mx[k] = wk * (d.Size + Scale);
        }

        return (new Bernstein(x, mx), new Bernstein(y, (double[])mx.Clone()), new Bernstein(z, (double[])mx.Clone()), new Bernstein(w, (double[])w.Clone()));
    }

    /// <summary>The point at s in [0, 1].</summary>
    internal Vec At(double s) => Anchor + LocalAt(s);

    /// <summary>The point at s in [0, 1], from the anchor.</summary>
    internal Vec LocalAt(double s)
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

    /// <summary>The derivative in the piece's own parameter at s: (H′w − Hw′)/w², H and w the homogeneous polynomials.</summary>
    internal Vec DerivativeAt(double s)
    {
        int n = Poles.Length;
        if (n < 2)
        {
            return new Vec(0, 0, 0);
        }

        Span<double> hx = stackalloc double[n], hy = stackalloc double[n], hz = stackalloc double[n], hw = stackalloc double[n];
        for (int k = 0; k < n; k++)
        {
            hx[k] = Poles[k].X * Weights[k];
            hy[k] = Poles[k].Y * Weights[k];
            hz[k] = Poles[k].Z * Weights[k];
            hw[k] = Weights[k];
        }

        // Down to two points: their difference times the degree is the derivative, their blend the value
        for (int r = 1; r < n - 1; r++)
        {
            for (int k = 0; k < n - r; k++)
            {
                hx[k] = ((1 - s) * hx[k]) + (s * hx[k + 1]);
                hy[k] = ((1 - s) * hy[k]) + (s * hy[k + 1]);
                hz[k] = ((1 - s) * hz[k]) + (s * hz[k + 1]);
                hw[k] = ((1 - s) * hw[k]) + (s * hw[k + 1]);
            }
        }

        int d = n - 1;
        double w = ((1 - s) * hw[0]) + (s * hw[1]), dw = d * (hw[1] - hw[0]);
        double x = ((1 - s) * hx[0]) + (s * hx[1]), y = ((1 - s) * hy[0]) + (s * hy[1]), z = ((1 - s) * hz[0]) + (s * hz[1]);
        double dx = d * (hx[1] - hx[0]), dy = d * (hy[1] - hy[0]), dz = d * (hz[1] - hz[0]);
        double w2 = w * w;
        return new Vec(((dx * w) - (x * dw)) / w2, ((dy * w) - (y * dw)) / w2, ((dz * w) - (z * dw)) / w2);
    }

    private static readonly double[] GaussNodes = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    private static readonly double[] GaussWeights = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

    /// <summary>The arc length over [a, b] of the piece's own parameter: Gauss–Legendre, eight points on each of four
    /// quarters (the pieces are smooth and at most a quarter turn, so far more exact than a stretch's threshold needs).</summary>
    internal double Length(double a, double b)
    {
        double total = 0, step = (b - a) / 4;
        for (int q = 0; q < 4; q++)
        {
            double mid = a + (step * (q + 0.5)), half = step / 2;
            for (int k = 0; k < 8; k++)
            {
                total += GaussWeights[k] * half * DerivativeAt(mid + (half * GaussNodes[k])).Length;
            }
        }

        return total;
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

        if (_basis is { } basis)
        {
            return basis.ParameterAt(s);
        }

        switch (Map)
        {
            case PieceMap.Affine:
                return T0 + (s * (T1 - T0));
            case PieceMap.Angle:
            {
                Vec d = At(s) - _conic.Origin;
                double angle = Math.Atan2(d.Dot(_conic.Y) / _conic.B, d.Dot(_conic.X) / _conic.A);
                double middle = (T0 + T1) / 2;
                angle += 2 * Math.PI * Math.Round((middle - angle) / (2 * Math.PI));
                return Math.Clamp(angle, Math.Min(T0, T1), Math.Max(T0, T1));
            }
            default:
            {
                Vec d = At(s) - _conic.Origin;
                return Math.Clamp(Math.Asinh(d.Dot(_conic.Y) / _conic.B), Math.Min(T0, T1), Math.Max(T0, T1));
            }
        }
    }

    /// <summary>The piece on [a, b] of its own parameter, again a piece: cut by de Casteljau from the whole piece's
    /// homogeneous poles (never from this piece's, so the rounding doesn't grow with the cuts), from the same anchor. A
    /// piece's two halves meet at the same parameter of the whole, so pieces cut side by side cover it exactly.</summary>
    internal Piece Restricted(double a, double b)
    {
        Piece root = _root ?? this;
        double span = _hi - _lo;
        double lo = a <= 0 ? _lo : _lo + (a * span), hi = b >= 1 ? _hi : _lo + (b * span);
        if (_source is { } source)
        {
            return source.Make(lo, hi);
        }

        int n = root.Poles.Length;
        var hx = new double[n];
        var hy = new double[n];
        var hz = new double[n];
        for (int k = 0; k < n; k++)
        {
            hx[k] = root.Poles[k].X * root.Weights[k];
            hy[k] = root.Poles[k].Y * root.Weights[k];
            hz[k] = root.Poles[k].Z * root.Weights[k];
        }

        var mag = new double[n];
        Bernstein rx = new Bernstein(hx, mag).Restricted(lo, hi), ry = new Bernstein(hy, mag).Restricted(lo, hi);
        Bernstein rz = new Bernstein(hz, mag).Restricted(lo, hi), rw = new Bernstein((double[])root.Weights.Clone(), mag).Restricted(lo, hi);
        var poles = new Vec[n];
        for (int k = 0; k < n; k++)
        {
            double w = rw.Coefficients[k];
            poles[k] = new Vec(rx.Coefficients[k] / w, ry.Coefficients[k] / w, rz.Coefficients[k] / w);
        }

        return new Piece(Anchor, poles, rw.Coefficients, root.ParameterAt(lo), root.ParameterAt(hi), Map, Blur, _conic, Scale, root, lo, hi);
    }

    /// <summary>The same piece over curve parameters moved by <paramref name="shift"/> (a periodic curve's later turn).</summary>
    internal Piece Shifted(double shift) => new(Anchor, Poles, Weights, T0 + shift, T1 + shift, Map, Blur, _conic, Scale);

    /// <summary>
    /// A bound on the second derivative's length over the piece (in its own parameter), for the witness track of
    /// <see cref="CurveTubeBand"/>: with H = w·(P − P0) and w the homogeneous polynomials, C″ = (H″ − 2w′C′ − w″(C − P0)) / w
    /// and C′ = (H′ − w′(C − P0)) / w, each bounded from the differences of the poles (the hull holds a Bézier's derivatives).
    /// </summary>
    internal double SecondDerivativeBound()
    {
        int n = Poles.Length - 1;
        if (n < 1)
        {
            return 0;
        }

        Vec p0 = Poles[0];
        double reach = 0, wMin = double.MaxValue;
        var h = new Vec[n + 1];
        for (int k = 0; k <= n; k++)
        {
            Vec d = Poles[k] - p0;
            reach = Math.Max(reach, d.Length);
            wMin = Math.Min(wMin, Weights[k]);
            h[k] = d * Weights[k];
        }

        double h1 = 0, w1 = 0, h2 = 0, w2 = 0;
        for (int k = 0; k < n; k++)
        {
            h1 = Math.Max(h1, (h[k + 1] - h[k]).Length);
            w1 = Math.Max(w1, Math.Abs(Weights[k + 1] - Weights[k]));
        }

        for (int k = 0; k + 1 < n; k++)
        {
            h2 = Math.Max(h2, (h[k + 2] - (h[k + 1] * 2) + h[k]).Length);
            w2 = Math.Max(w2, Math.Abs(Weights[k + 2] - (2 * Weights[k + 1]) + Weights[k]));
        }

        h1 *= n;
        w1 *= n;
        h2 *= n * (n - 1);
        w2 *= n * (n - 1);
        double d1 = (h1 + (w1 * reach)) / wMin;
        return (h2 + (2 * w1 * d1) + (w2 * reach)) / wMin;
    }
}

/// <summary>Cuts a curve's range into exact rational Bézier pieces.</summary>
internal static class CurvePieces
{
    private const double U = Bernstein.Unit;

    /// <summary>The pieces of <paramref name="curve"/> over [first, last] in order (an offset curve's approximated, each
    /// with its bound, decision 89609), or null for a curve of another kind.</summary>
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
                Vec start = o + (d * first);
                double blur = 3 * U * (o.Size + (2 * (d * first).Size));
                return [new Piece(start, [new Vec(0, 0, 0), d * (last - first)], [1, 1], first, last, PieceMap.Affine, blur)];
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
                var global = bezier.ControlPoints.Select(Vec.Of).ToArray();
                Vec anchor = global[0];
                var poles = global.Select(p => p - anchor).ToArray();
                double[] weights = bezier.IsRational ? [.. bezier.Weights] : Ones(poles.Length);
                var whole = new Piece(anchor, poles, weights, 0, 1, PieceMap.Affine, 0);
                if (first <= 0 && last >= 1)
                {
                    return [whole];
                }

                Piece part = whole.Restricted(Math.Max(first, 0), Math.Min(last, 1));
                return [new Piece(part.Anchor, part.Poles, part.Weights, Math.Max(first, 0), Math.Min(last, 1), PieceMap.Affine, 0)];
            }
            case BSplineCurve3D spline:
                return Spans(spline, first, last);
            case OffsetCurve3D offset when !offset.HasEvalRepresentation:
                return OffsetPieces.Of(offset, first, last);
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
    // weighted by the cosine of half the turn (exact). The poles are worked out from the piece's start, so only that point
    // carries the frame's distance from the origin (its rounding is the piece's blur)
    private static List<Piece> Elliptic(Frame3D frame, double a, double b, double first, double last)
    {
        Vec o = Vec.Of(frame.Origin), x = Vec.Of(frame.XDirection), y = Vec.Of(frame.YDirection);
        int count = Math.Max(1, (int)Math.Ceiling(((last - first) / (Math.PI / 2)) - 1e-9));
        var pieces = new List<Piece>(count);
        for (int i = 0; i < count; i++)
        {
            double t0 = first + ((last - first) * i / count), t1 = i == count - 1 ? last : first + ((last - first) * (i + 1) / count);
            double half = (t1 - t0) / 2, middle = (t0 + t1) / 2, c = Math.Cos(half);
            double c0 = Math.Cos(t0), s0 = Math.Sin(t0);
            Vec From(double cos, double sin) => (x * (a * (cos - c0))) + (y * (b * (sin - s0)));
            Vec anchor = o + (x * (a * c0)) + (y * (b * s0));
            Vec[] poles = [new Vec(0, 0, 0), From(Math.Cos(middle) / c, Math.Sin(middle) / c), From(Math.Cos(t1), Math.Sin(t1))];
            // Each coordinate of the start is three products and two sums of numbers no larger than these
            double blur = 3 * U * (o.Size + (2 * (a + b)));
            pieces.Add(new Piece(anchor, poles, [1, c, 1], t0, t1, PieceMap.Angle, blur, new Piece.Conic(o, x, y, a, b)));
        }

        return pieces;
    }

    // Parabolas: P(u) = O + u²/(4f)·X + u·Y is a polynomial quadratic, exactly, with an affine parameter
    private static List<Piece> Parabolic(Frame3D frame, double focal, double first, double last)
    {
        Vec o = Vec.Of(frame.Origin), x = Vec.Of(frame.XDirection), y = Vec.Of(frame.YDirection);
        Vec From(double u) => (x * (((u * u) - (first * first)) / (4 * focal))) + (y * (u - first));
        Vec anchor = o + (x * (first * first / (4 * focal))) + (y * first);
        // The middle pole: where the end tangents meet, P(u0) + (u1 − u0)/2 · P′(u0)
        Vec m = ((x * (first / (2 * focal))) + y) * ((last - first) / 2);
        double blur = 3 * U * (o.Size + (2 * (anchor - o).Size));
        return [new Piece(anchor, [new Vec(0, 0, 0), m, From(last)], [1, 1, 1], first, last, PieceMap.Affine, blur)];
    }

    // Hyperbolas: rational quadratics, the middle weight cosh of half the span; spans of at most 1 keep them well conditioned
    private static List<Piece> Hyperbolic(Frame3D frame, double a, double b, double first, double last)
    {
        Vec o = Vec.Of(frame.Origin), x = Vec.Of(frame.XDirection), y = Vec.Of(frame.YDirection);
        int count = Math.Max(1, (int)Math.Ceiling(last - first - 1e-9));
        var pieces = new List<Piece>(count);
        for (int i = 0; i < count; i++)
        {
            double u0 = first + ((last - first) * i / count), u1 = i == count - 1 ? last : first + ((last - first) * (i + 1) / count);
            double half = (u1 - u0) / 2, middle = (u0 + u1) / 2, c = Math.Cosh(half);
            double ch0 = Math.Cosh(u0), sh0 = Math.Sinh(u0);
            Vec From(double ch, double sh) => (x * (a * (ch - ch0))) + (y * (b * (sh - sh0)));
            Vec anchor = o + (x * (a * ch0)) + (y * (b * sh0));
            Vec[] poles = [new Vec(0, 0, 0), From(Math.Cosh(middle) / c, Math.Sinh(middle) / c), From(Math.Cosh(u1), Math.Sinh(u1))];
            double blur = 3 * U * (o.Size + (2 * (anchor - o).Size));
            pieces.Add(new Piece(anchor, poles, [1, c, 1], u0, u1, PieceMap.Hyperbolic, blur, new Piece.Conic(o, x, y, a, b)));
        }

        return pieces;
    }

    // B-splines: each span by its blossoms, over the range asked. A periodic curve's range may run past its period's end
    // (review 1's M1): it is cut at whole periods and each part taken from the curve's own period, moved back
    private static List<Piece> Spans(BSplineCurve3D spline, double first, double last)
    {
        if (!spline.IsPeriodic)
        {
            return SpansWithin(spline, first, last);
        }

        BSplineCurve3D open = spline.WithNonPeriodic();
        double f = spline.FirstParameter, period = spline.LastParameter - spline.FirstParameter;
        var pieces = new List<Piece>();
        long turn = (long)Math.Floor((first - f) / period);
        for (; f + (turn * period) < last; turn++)
        {
            double shift = turn * period;
            double a = Math.Max(first, f + shift) - shift, b = Math.Min(last, f + shift + period) - shift;
            a = Math.Clamp(a, f, f + period);
            b = Math.Clamp(b, f, f + period);
            if (b > a)
            {
                pieces.AddRange(SpansWithin(open, a, b).Select(p => shift == 0 ? p : p.Shifted(shift)));
            }
        }

        return pieces;
    }

    // Every knot of the range raised to the degree's multiplicity (The NURBS Book, A5.6), on homogeneous poles taken from
    // the span's first pole, so the blossoms round in local coordinates
    private static List<Piece> SpansWithin(BSplineCurve3D s, double first, double last)
    {
        int p = s.Degree;
        double[] knots = [.. s.KnotSequence];
        var poles = s.ControlPoints;
        double[] weights = s.IsRational ? [.. s.Weights] : Ones(poles.Count);
        int count = poles.Count;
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

            Vec anchor = Vec.Of(poles[span - p]);
            var local = new double[p + 1, 4];
            for (int j = 0; j <= p; j++)
            {
                Vec d = Vec.Of(poles[span - p + j]) - anchor;
                double w = weights[span - p + j];
                local[j, 0] = d.X * w;
                local[j, 1] = d.Y * w;
                local[j, 2] = d.Z * w;
                local[j, 3] = w;
            }

            var bezier = Blossom(local, knots, span, p);
            var vp = new Vec[p + 1];
            var vw = new double[p + 1];
            for (int j = 0; j <= p; j++)
            {
                vw[j] = bezier[j, 3];
                vp[j] = new Vec(bezier[j, 0] / vw[j], bezier[j, 1] / vw[j], bezier[j, 2] / vw[j]);
            }

            var piece = new Piece(anchor, vp, vw, u0, u1, PieceMap.Affine, 0);
            double a = Math.Max(0, (first - u0) / (u1 - u0)), b = Math.Min(1, (last - u0) / (u1 - u0));
            if (a > 0 || b < 1)
            {
                Piece part = piece.Restricted(a, b);
                piece = new Piece(anchor, part.Poles, part.Weights, Math.Max(first, u0), Math.Min(last, u1), PieceMap.Affine, 0);
            }

            pieces.Add(piece);
        }

        return pieces;
    }

    // The Bézier poles of span [U[span], U[span+1]] from its p + 1 de Boor poles: the blossom at (u0..u0, u1..u1) by the
    // de Boor recurrence, pole j = b(u0 ×(p − j), u1 ×j)
    internal static double[,] Blossom(double[,] d, double[] u, int span, int p)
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
