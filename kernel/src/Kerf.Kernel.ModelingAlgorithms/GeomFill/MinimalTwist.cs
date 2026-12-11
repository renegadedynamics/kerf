// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.Continuity;

namespace Kerf.Engine.Construction.Surfaces;

/// <summary>
/// Kerf (decision 86001): the rotation-minimizing trihedron, the frame that doesn't turn about the curve's tangent, which
/// OCCT's corrected Frenet law only approximates. That law steps its angle at no finer than a tenth of the curve's range,
/// so on a 4-turn helix it turns 14.46° past the true frame (157.0° against the analytic ∫τ ds of 142.5°).
/// <list type="bullet">
/// <item>On a line, a conic, or a curve in a plane, the corrected Frenet law is exact (it keeps the plane's normal), and it
/// is used as it is, so sweeps along planar paths are unchanged bit for bit.</item>
/// <item>Elsewhere, the frame is carried by double reflection (Wang, Jüttler, Zheng and Liu 2008) between samples whose
/// number doubles until the frame at the curve's end moves by less than 1e-10 rad. Between samples one more
/// double-reflection step from the sample before gives the frame, so it is continuous and exact at the samples; the
/// derivatives come from the frame's own equation, u′ = −(u·T′)T.</item>
/// <item>With a twist rate (radians per unit of length, for a closed path whose frame must come back to itself,
/// decision 86002), the frame is turned about the tangent by the rate times the length from the curve's start.</item>
/// </list>
/// The first normal is the Frenet law's at the start, as the corrected Frenet law's is.
/// </summary>
internal sealed class MinimalTwist : TrihedronLaw
{
    // The finest sampling tried before the frame is taken as it is: never reached by a curve of sensible degree
    private const int Budget = 1 << 16;

    // The frame at the end must settle to this between two samplings
    private const double Settled = 1e-10;

    private readonly double _rate;
    private CorrectedFrenet? _inner;
    private double[] _t = [];
    private Point3D[] _x = [];
    private Vector3D[] _tangents = [];
    private Vector3D[] _normals = [];
    private double[] _s = [];

    // Kerf (review 2): the curve and the start's normal the frame is carried from, until a frame other than the start's is
    // asked; a section placed at the start (PlacementAt(0)) needs no carrying
    private CurveAdaptorBase? _pending;
    private Vector3D _n0;

    /// <summary>A rotation-minimizing law, turned about the tangent by <paramref name="rate"/> radians per unit of length.</summary>
    public MinimalTwist(double rate = 0) => _rate = rate;

    /// <summary>The twist rate, radians per unit of length.</summary>
    public double Rate => _rate;

    /// <summary>Whether the frame came from the corrected Frenet law (a line, a conic or a planar curve).</summary>
    internal bool IsPlanar => _inner is not null;

    /// <summary>How many samples carry the frame (0 where it is planar).</summary>
    internal int SampleCount
    {
        get
        {
            Carried();
            return _t.Length;
        }
    }

    public override TrihedronLaw Copy()
    {
        var copy = new MinimalTwist(_rate);
        if (_curve is not null)
        {
            copy.SetCurve(_curve);
        }

        return copy;
    }

    public override bool SetCurve(CurveAdaptorBase c)
    {
        base.SetCurve(c);
        _inner = null;
        _pending = null;
        if (c is null)
        {
            // A law copied before it was given a curve (CurveAndTrihedron.Copy does so, as OCCT's does)
            return true;
        }

        PlaneSurface? plane = null;
        bool conic = c.GetType() is Line or Circle or Ellipse or Hyperbola or Parabola;
        if (conic || CorrectedFrenet.FindPlane(c, ref plane))
        {
            _inner = new CorrectedFrenet { SnapsTangent = true };
            _inner.SetCurve(c);
            if (!conic && Turns(_inner, c))
            {
                // On some planar curves the corrected Frenet law turns its frame half over (OCCT #1630: the Bézier (0,0,0),
                // (0,0,15), (15,15,15), (15,15,0), whose sweep it can't build): the frame is carried here instead, which
                // in a plane keeps the plane's normal
                _inner = null;
            }
        }

        if (_inner is not null)
        {
            if (_rate != 0)
            {
                Lengths(c, 256);
            }

            return true;
        }

        var frenet = new Frenet { SnapsTangent = true };
        frenet.SetCurve(c);
        Vector3D t0 = default, n0 = default, b0 = default;
        frenet.D0(c.FirstParameter(), ref t0, ref n0, ref b0);
        (_pending, _n0) = (c, n0);
        return true;
    }

    // The frame carried along the curve, if it isn't yet: from the start's Frenet normal, sampled ever more finely until the
    // end's settles
    private void Carried()
    {
        if (_pending is not { } c)
        {
            return;
        }

        _pending = null;
        Vector3D n0 = _n0;
        int per = 64;
        Carry(c, per, n0);
        while (_t.Length * 2 <= Budget)
        {
            Vector3D last = _normals[^1];
            per *= 2;
            Carry(c, per, n0);
            if (Math.Abs(Angle(_tangents[^1], last, _normals[^1])) < Settled)
            {
                break;
            }
        }

        if (_rate != 0)
        {
            Lengths(c, 0);
        }
    }

    // Whether the law's binormal leaves the start's anywhere along the curve, as it mustn't on a planar curve: 256 samples,
    // and a quarter turn. A check, not a proof (review 1): a binormal turning over and back between samples, or by less than
    // a quarter turn, isn't seen; the plane's normal, which a planar curve's binormal must be, would make it one
    private static bool Turns(TrihedronLaw law, CurveAdaptorBase c)
    {
        Vector3D t = default, n = default, b0 = default, b = default;
        double first = c.FirstParameter(), last = c.LastParameter();
        law.D0(first, ref t, ref n, ref b0);
        for (int i = 1; i <= 256; i++)
        {
            if (!law.D0(first + (last - first) * i / 256, ref t, ref n, ref b) || b.Dot(b0) < Math.Sqrt(0.5) * b.Magnitude * b0.Magnitude)
            {
                return true;
            }
        }

        return false;
    }

    // The samples, `per` to each span of the curve's C2 intervals, and the frame carried along them from n0
    private void Carry(CurveAdaptorBase c, int per, Vector3D n0)
    {
        int spans = c.NbIntervals(C2);
        var bounds = new NCollection_Array1<double>(1, spans + 1);
        c.Intervals(bounds, C2);
        int n = spans * per + 1;
        _t = new double[n];
        _x = new Point3D[n];
        _tangents = new Vector3D[n];
        _normals = new Vector3D[n];
        int k = 0;
        for (int i = 1; i <= spans; i++)
        {
            double a = bounds[i], b = bounds[i + 1];
            for (int j = i == 1 ? 0 : 1; j <= per; j++)
            {
                _t[k++] = j == per ? b : a + (b - a) * j / per;
            }
        }

        Vector3D previous = default;
        for (int i = 0; i < n; i++)
        {
            Curve3D.ResD1 d = c.EvalD1(_t[i]);
            _x[i] = d.Point;
            double speed = d.D1.Magnitude;
            _tangents[i] = speed > 1e-300 ? d.D1 / speed : previous;
            previous = _tangents[i];
        }

        _normals[0] = Square(n0, _tangents[0]);
        for (int i = 0; i + 1 < n; i++)
        {
            _normals[i + 1] = Reflected(_x[i], _tangents[i], _normals[i], _x[i + 1], _tangents[i + 1]);
        }
    }

    // The lengths from the curve's start at the samples (made here when the frame was planar)
    private void Lengths(CurveAdaptorBase c, int per)
    {
        if (per > 0)
        {
            int spans = c.NbIntervals(C2);
            var bounds = new NCollection_Array1<double>(1, spans + 1);
            c.Intervals(bounds, C2);
            var t = new List<double>();
            for (int i = 1; i <= spans; i++)
            {
                double a = bounds[i], b = bounds[i + 1];
                for (int j = i == 1 ? 0 : 1; j <= per; j++)
                {
                    t.Add(j == per ? b : a + (b - a) * j / per);
                }
            }

            _t = [.. t];
        }

        _s = new double[_t.Length];
        for (int i = 1; i < _t.Length; i++)
        {
            _s[i] = _s[i - 1] + Length(c, _t[i - 1], _t[i]);
        }
    }

    // Gauss–Legendre, 8 points, of the speed over [a, b]: the samples are fine enough for it to be exact to rounding
    internal static readonly double[] Nodes = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
                                              0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];

    internal static readonly double[] Weights = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
                                                0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

    private static double Length(CurveAdaptorBase c, double a, double b)
    {
        double half = 0.5 * (b - a), mid = 0.5 * (a + b), sum = 0;
        for (int i = 0; i < Nodes.Length; i++)
        {
            sum += Weights[i] * c.EvalD1(mid + half * Nodes[i]).D1.Magnitude;
        }

        return sum * half;
    }

    /// <summary>One double-reflection step: the normal <paramref name="r"/> at (x0, t0) carried to (x1, t1).</summary>
    internal static Vector3D Reflected(in Point3D x0, in Vector3D t0, in Vector3D r, in Point3D x1, in Vector3D t1)
    {
        var v1 = new Vector3D(x0, x1);
        double c1 = v1.Dot(v1);
        if (c1 <= 1e-28 * Math.Max(1, x0.XYZ().Modulus() * x0.XYZ().Modulus()))
        {
            // No step along the curve: only the tangent turns (a corner), by the least rotation
            return Transported(r, t0, t1);
        }

        Vector3D rl = r - v1 * (2 / c1 * v1.Dot(r));
        Vector3D tl = t0 - v1 * (2 / c1 * v1.Dot(t0));
        Vector3D v2 = t1 - tl;
        double c2 = v2.Dot(v2);
        Vector3D next = c2 <= 1e-30 ? rl : rl - v2 * (2 / c2 * v2.Dot(rl));
        return Square(next, t1);
    }

    /// <summary><paramref name="r"/> turned by the least rotation that takes <paramref name="t0"/> to <paramref name="t1"/>.</summary>
    internal static Vector3D Transported(in Vector3D r, in Vector3D t0, in Vector3D t1)
    {
        Vector3D axis = t0.Cross(t1);
        double sin = axis.Magnitude, cos = t0.Dot(t1);
        if (sin <= 1e-300)
        {
            return Square(r, t1);
        }

        axis /= sin;
        double angle = Math.Atan2(sin, cos);
        return Square(Rotated(r, axis, angle), t1);
    }

    /// <summary>The signed angle about <paramref name="t"/> from <paramref name="a"/> to <paramref name="b"/>.</summary>
    internal static double Angle(in Vector3D t, in Vector3D a, in Vector3D b) => Math.Atan2(t.Dot(a.Cross(b)), a.Dot(b));

    internal static Vector3D Rotated(in Vector3D v, in Vector3D axis, double angle)
    {
        double c = Math.Cos(angle), s = Math.Sin(angle);
        return v * c + axis.Cross(v) * s + axis * (axis.Dot(v) * (1 - c));
    }

    // v made square to the unit t and of unit length
    private static Vector3D Square(in Vector3D v, in Vector3D t)
    {
        Vector3D w = v - t * v.Dot(t);
        double m = w.Magnitude;
        return m > 1e-300 ? w / m : v;
    }

    // The sample at or before u
    private int Before(double u)
    {
        int i = Array.BinarySearch(_t, u);
        if (i < 0)
        {
            i = ~i - 1;
        }

        return Math.Clamp(i, 0, _t.Length - 1);
    }

    // The length from the curve's start at u
    private double LengthAt(double u)
    {
        int i = Before(u);
        return _s[i] + (u == _t[i] ? 0 : Length(_curve!, _t[i], u));
    }

    public override bool D0(double param, ref Vector3D tangent, ref Vector3D normal, ref Vector3D biNormal)
    {
        if (_inner is not null)
        {
            _inner.D0(param, ref tangent, ref normal, ref biNormal);
        }
        else
        {
            Curve3D.ResD1 d = _curve!.EvalD1(param);
            tangent = d.D1.Normalized();
            if (_pending is { } c && param == c.FirstParameter())
            {
                // The start's frame, as the carried one begins (no twist yet there)
                normal = Square(_n0, tangent);
                biNormal = tangent.Cross(normal);
                return true;
            }

            Carried();
            int i = Before(param);
            normal = param == _t[i] ? _normals[i] : Reflected(_x[i], _tangents[i], _normals[i], d.Point, tangent);
            biNormal = tangent.Cross(normal);
        }

        if (_rate != 0)
        {
            double theta = _rate * LengthAt(param);
            normal = Rotated(normal, tangent, theta);
            biNormal = tangent.Cross(normal);
        }

        return true;
    }

    public override bool D1(double param, ref Vector3D tangent, ref Vector3D dTangent, ref Vector3D normal, ref Vector3D dNormal,
                            ref Vector3D biNormal, ref Vector3D dBiNormal)
    {
        Vector3D d2Tangent = default, d2Normal = default, d2BiNormal = default;
        return D2(param, ref tangent, ref dTangent, ref d2Tangent, ref normal, ref dNormal, ref d2Normal, ref biNormal, ref dBiNormal, ref d2BiNormal);
    }

    public override bool D2(double param, ref Vector3D tangent, ref Vector3D dTangent, ref Vector3D d2Tangent, ref Vector3D normal,
                            ref Vector3D dNormal, ref Vector3D d2Normal, ref Vector3D biNormal, ref Vector3D dBiNormal,
                            ref Vector3D d2BiNormal)
    {
        Curve3D.ResD3 d = _curve!.EvalD3(param);
        if (_inner is not null)
        {
            _inner.D2(param, ref tangent, ref dTangent, ref d2Tangent, ref normal, ref dNormal, ref d2Normal, ref biNormal, ref dBiNormal, ref d2BiNormal);
        }
        else
        {
            tangent = d.D1.Normalized();
            dTangent = FDeriv(d.D1, d.D2);
            d2Tangent = DDeriv(d.D1, d.D2, d.D3);
            Carried();
            int i = Before(param);
            Vector3D u = param == _t[i] ? _normals[i] : Reflected(_x[i], _tangents[i], _normals[i], d.Point, tangent);
            // The frame's own equation: u′ = −(u·T′)T, and its derivative
            double ut = u.Dot(dTangent);
            Vector3D du = -ut * tangent;
            Vector3D d2u = -(du.Dot(dTangent) + u.Dot(d2Tangent)) * tangent - ut * dTangent;
            normal = u;
            dNormal = du;
            d2Normal = d2u;
            biNormal = tangent.Cross(normal);
            dBiNormal = dTangent.Cross(normal) + tangent.Cross(dNormal);
            d2BiNormal = d2Tangent.Cross(normal) + 2 * dTangent.Cross(dNormal) + tangent.Cross(d2Normal);
        }

        if (_rate != 0)
        {
            // n = cos θ u + sin θ w, with u, w the untwisted normal and binormal; θ′ = rate·|C′|, θ″ = rate·(C′·C″)/|C′|
            double speed = d.D1.Magnitude;
            double theta = _rate * LengthAt(param), d1 = _rate * speed, d2 = _rate * d.D1.Dot(d.D2) / speed;
            double c = Math.Cos(theta), s = Math.Sin(theta);
            Vector3D u = normal, du = dNormal, d2u = d2Normal, w = biNormal, dw = dBiNormal, d2w = d2BiNormal;
            normal = c * u + s * w;
            dNormal = -s * d1 * u + c * du + c * d1 * w + s * dw;
            d2Normal = (-c * d1 * d1 - s * d2) * u - 2 * s * d1 * du + c * d2u
                       + (-s * d1 * d1 + c * d2) * w + 2 * c * d1 * dw + s * d2w;
            biNormal = tangent.Cross(normal);
            dBiNormal = dTangent.Cross(normal) + tangent.Cross(dNormal);
            d2BiNormal = d2Tangent.Cross(normal) + 2 * dTangent.Cross(dNormal) + tangent.Cross(d2Normal);
        }

        return true;
    }

    // (F/|F|)′ and (F/|F|)″, as the constant binormal law's
    private static Vector3D FDeriv(in Vector3D f, in Vector3D df)
    {
        double norma = f.Magnitude;
        return (df - f * (f.Dot(df)) / (norma * norma)) / norma;
    }

    private static Vector3D DDeriv(in Vector3D f, in Vector3D df, in Vector3D d2F)
    {
        double norma = f.Magnitude;
        return (d2F - 2 * df * (f.Dot(df)) / (norma * norma)) / norma
               - f * ((df.MagnitudeSquared + f.Dot(d2F) - 3 * (f.Dot(df)) * (f.Dot(df)) / (norma * norma)) / (norma * norma * norma));
    }

    // The frame is as smooth as the curve's tangent's second derivative: the curve's intervals two orders up, as Frenet's
    public override int NbIntervals(Continuity s) => _inner?.NbIntervals(s) ?? _curve!.NbIntervals(Up(s));

    public override void Intervals(NCollection_Array1<double> t, Continuity s)
    {
        if (_inner is not null)
        {
            _inner.Intervals(t, s);
        }
        else
        {
            _curve!.Intervals(t, Up(s));
        }
    }

    private static Continuity Up(Continuity s) => s switch
    {
        C0 => C2,
        C1 => C3,
        _ => CN,
    };

    public override void SetInterval(double first, double last)
    {
        base.SetInterval(first, last);
        _inner?.SetInterval(first, last);
    }

    public override void GetAverageLaw(ref Vector3D aTangent, ref Vector3D aNormal, ref Vector3D aBiNormal)
    {
        if (_inner is not null && _rate == 0)
        {
            _inner.GetAverageLaw(ref aTangent, ref aNormal, ref aBiNormal);
            return;
        }

        double mid = 0.5 * (_curve!.FirstParameter() + _curve.LastParameter());
        D0(mid, ref aTangent, ref aNormal, ref aBiNormal);
    }

    public override bool IsConstant => _rate == 0 && (_inner?.IsConstant ?? false);

    public override bool IsOnlyBy3dCurve => _rate == 0;
}
