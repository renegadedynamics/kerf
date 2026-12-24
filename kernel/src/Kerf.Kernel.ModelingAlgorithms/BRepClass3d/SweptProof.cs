// Kerf: the crossings of a classifier's line with a face on a surface of revolution or extrusion, found along the swept
// curve alone, so that none is missed (not a port of an OCCT file; decision 78002).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// A face on a surface of revolution or extrusion, as its swept curve's Bézier arcs: where a line crosses the surface.
/// </summary>
/// <remarks>
/// <para>
/// A line meets a surface of revolution where the swept curve meets the quadric the line makes when it is turned about the
/// same axis, and a surface of extrusion where the curve meets the plane through the line along the sweep. Along a Bézier
/// arc of the curve each is a polynomial, whose Bernstein coefficients bound it: an arc whose coefficients are all of one
/// sign has no crossing, one whose coefficients rise or fall throughout has one at most, and any other is halved. The
/// intersector looks for the crossings on a polyhedron of the surface and can miss one, or one of a pair (a pipe's bore
/// 1e-4 in radius: the far wall found and the near one not).
/// </para>
/// <para>
/// What it can't settle leaves the line unproved, and the classifier takes another: a line tangent to the surface or lying
/// in it, and one through a point of the curve on the axis.
/// </para>
/// <para>A working object, made once for a face by its classifier's explorer and kept with it; it only reads the face.</para>
/// </remarks>
internal sealed class SweptProof
{
    // A Bézier arc of the swept curve, its poles (x·w, y·w, z·w, w for each) in the sweep's frame (revolution: the axis along
    // z; extrusion: the direction along z), over [From, To] of the curve's parameter
    private readonly record struct Arc(double[] Poles, int Degree, double From, double To);

    // The arcs of a search looked at before the line is unproved
    private const int MostPieces = 600;

    // Halvings of an arc before what is left is taken as a touch
    private const int MaxDepth = 40;

    // The allowance for the coefficients' rounding, of the sums that made them: 256 units in the last place
    private const double Rounding = 256 * 2.220446049250313e-16;

    private readonly Surface _surface;
    private readonly Transform3D _toSurface;
    private readonly bool _outwardAgainst, _revolved;
    private readonly Arc[] _arcs;
    private readonly Point3D _origin;
    private readonly Vector3D _x, _y, _z;
    private readonly ConicCurve3D? _conic;
    private readonly double _radiusX, _radiusY;
    private readonly double _u0, _u1, _v0, _v1, _period, _size;

    private SweptProof(Surface surface, in Transform3D placement, bool reversed, bool revolved, in Point3D origin, in Direction3D direction,
                       (double, double, double, double) box, Curve3D curve, List<(Point3D[] Points, double[] Weights, double From, double To)> arcs)
    {
        _surface = surface;
        _toSurface = placement.Inverted();
        // a mirrored placement turns the parameters' normal to the other side
        _outwardAgainst = reversed != placement.IsNegative;
        _revolved = revolved;
        _origin = origin;
        _z = new Vector3D(direction);
        _x = _z.Cross(Math.Abs(_z.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized();
        _y = _z.Cross(_x);
        (_u0, _u1, _v0, _v1) = box;
        _period = curve.IsPeriodic ? curve.Period : 0;
        (_conic, _radiusX, _radiusY) = curve switch
        {
            CircleCurve3D circle => (circle, circle.Radius, circle.Radius),
            EllipseCurve3D ellipse => ((ConicCurve3D?)ellipse, ellipse.MajorRadius, ellipse.MinorRadius),
            _ => (null, 0.0, 0.0),
        };
        _arcs = new Arc[arcs.Count];
        for (int i = 0; i < _arcs.Length; i++)
        {
            (Point3D[] points, double[] weights, double from, double to) = arcs[i];
            double[] poles = new double[4 * points.Length];
            for (int k = 0; k < points.Length; k++)
            {
                var p = new Vector3D(_origin, points[k]);
                poles[4 * k] = p.Dot(_x) * weights[k];
                poles[(4 * k) + 1] = p.Dot(_y) * weights[k];
                poles[(4 * k) + 2] = p.Dot(_z) * weights[k];
                poles[(4 * k) + 3] = weights[k];
                _size = Math.Max(_size, p.Magnitude);
            }

            _arcs[i] = new Arc(poles, points.Length - 1, from, to);
        }

        _size += new Vector3D(origin.X, origin.Y, origin.Z).Magnitude;
    }

    /// <summary>
    /// The face's proof, or null where it isn't on a surface of revolution or extrusion of a line, a circle, an ellipse, a
    /// parabola, a Bézier or a B-spline curve, an edge of it has no pcurve, or it reaches past its curve's range.
    /// </summary>
    public static SweptProof? Of(in Face face)
    {
        Surface? surface = Tool.Surface(face, out Placement location);
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }

        if (surface is not SweptSurface swept || BrepTools.HasUnreadEdge(face))
        {
            return null;
        }

        BrepTools.ReachedUVBounds(face, out double u0, out double u1, out double v0, out double v1);
        if (!double.IsFinite(u0) || !double.IsFinite(u1) || !double.IsFinite(v0) || !double.IsFinite(v1) || !(u1 > u0) || !(v1 > v0))
        {
            return null;
        }

        bool revolved = surface is RevolutionSurface;
        (double from, double to) = revolved ? (v0, v1) : (u0, u1);
        Curve3D curve = swept.BasisCurve;
        while (curve is TrimmedCurve3D part)
        {
            curve = part.BasisCurve;
        }

        if (!(to - from < 1e10) || Arcs(curve, from, to) is not { } arcs)
        {
            return null;
        }

        (Point3D origin, Direction3D direction) = surface is RevolutionSurface revolution
            ? (revolution.Origin, revolution.Axis.Direction)
            : (arcs[0].Points[0], swept.Direction);
        return new SweptProof(surface, location.Transform, face.Orientation == Orientation.Reversed, revolved, origin, direction, (u0, u1, v0, v1), curve, arcs);
    }

    private static List<(Point3D[] Points, double[] Weights, double From, double To)>? Arcs(Curve3D curve, double from, double to)
    {
        var arcs = new List<(Point3D[] Points, double[] Weights, double From, double To)>();
        // a hair past the face's sides, where a crossing is on its boundary
        double hair = 1e-9 * (Math.Abs(from) + Math.Abs(to) + 1);
        switch (curve)
        {
            case LineCurve3D:
                arcs.Add(([curve.Value(from - hair), curve.Value(to + hair)], [1, 1], from - hair, to + hair));
                return arcs;
            case ParabolaCurve3D:
            {
                double a = from - hair, b = to + hair;
                curve.D1(a, out Point3D p, out Vector3D d);
                arcs.Add(([p, p.Translated(d * ((b - a) / 2)), curve.Value(b)], [1, 1, 1], a, b));
                return arcs;
            }

            case CircleCurve3D or EllipseCurve3D:
            {
                double a = from - hair, b = to + hair;
                if (b - a > 7)
                {
                    return null;
                }

                int count = (int)Math.Ceiling((b - a) / (Math.PI / 2));
                for (int i = 0; i < count; i++)
                {
                    double s = a + ((b - a) * i / count), e = a + ((b - a) * (i + 1) / count), half = (e - s) / 2;
                    curve.D1(s, out Point3D p, out Vector3D d);
                    // the ends' tangents meet at tan(half) along the first's
                    arcs.Add(([p, p.Translated(d * Math.Tan(half)), curve.Value(e)], [1, Math.Cos(half), 1], s, e));
                }

                return arcs;
            }

            case BezierCurve3D or BSplineCurve3D:
            {
                if (!curve.IsPeriodic && (from < curve.FirstParameter - hair || to > curve.LastParameter + hair))
                {
                    return null;
                }

                if (curve is BezierCurve3D bezier)
                {
                    arcs.Add(Read(bezier, 0, 1));
                    return arcs;
                }

                var spline = (BSplineCurve3D)curve.Copy();
                if (spline.IsPeriodic)
                {
                    if (to - from > curve.Period + hair)
                    {
                        return null;
                    }

                    spline.SetNotPeriodic();
                }

                var converter = new BSplineCurveToBezierCurve(spline);
                var knots = new NCollection_Array1<double>(1, converter.ArcCount + 1);
                converter.Knots(knots);
                for (int i = 1; i <= converter.ArcCount; i++)
                {
                    // outside the face's range only where the parameter doesn't come round again
                    if (curve.IsPeriodic || (knots[i + 1] >= from - hair && knots[i] <= to + hair))
                    {
                        arcs.Add(Read(converter.Arc(i), knots[i], knots[i + 1]));
                    }
                }

                return arcs.Count > 0 ? arcs : null;
            }

            default:
                return null;
        }

        static (Point3D[], double[], double, double) Read(BezierCurve3D bezier, double from, double to)
        {
            var points = new Point3D[bezier.InternalPoles().Length()];
            double[] weights = new double[points.Length];
            for (int k = 0; k < points.Length; k++)
            {
                points[k] = bezier.Pole(k + 1);
                weights[k] = bezier.Weight(k + 1);
            }

            return (points, weights, from, to);
        }
    }

    /// <summary>
    /// Into <paramref name="found"/>, the line's crossings with the surface over [<paramref name="from"/>,
    /// <paramref name="to"/>] of it, those off the face among them; unproved where they couldn't be settled there.
    /// </summary>
    public RayProof.Outcome Crossings(in Line3D line, double from, double to, List<RayProof.Crossing> found)
    {
        if (RayProof.s_proveNothing)
        {
            RayProof.s_unproved++;
            return RayProof.Outcome.Unproved;
        }

        // The line in the sweep's frame. Its direction isn't made of length 1 again, so that its parameter stays the line's
        Point3D start = _toSurface * line.Origin;
        Vector3D along = _toSurface * new Vector3D(line.Direction);
        var o = new Vector3D(_origin, start);
        double ox = o.Dot(_x), oy = o.Dot(_y), oz = o.Dot(_z), dx = along.Dot(_x), dy = along.Dot(_y), dz = along.Dot(_z);
        double length = along.Magnitude;
        // square to the axis (or along the extrusion) to rounding: the other equation
        bool special = _revolved ? Math.Abs(dz) <= 1e-13 * length : Math.Sqrt((dx * dx) + (dy * dy)) <= 1e-13 * length;
        int first = found.Count;
        foreach (Arc arc in _arcs)
        {
            double[] c = Polynomial(arc, ox, oy, oz, dx, dy, dz, special, out double allowance);
            int visited = 0;
            if (!Search(c, allowance, 0, 1, 0, ref visited, arc, start, along, (ox, oy, oz, dx, dy, dz), special, from, to, found, first))
            {
                RayProof.s_unproved++;
                return RayProof.Outcome.Unproved;
            }
        }

        return RayProof.Outcome.Proved;
    }

    // The polynomial along the arc whose roots are its crossings, by its Bernstein coefficients, and the allowance for their
    // rounding
    private double[] Polynomial(in Arc arc, double ox, double oy, double oz, double dx, double dy, double dz, bool special, out double allowance)
    {
        int n = arc.Degree;
        double[] h = arc.Poles;
        double most = 0;
        double[] c;
        if (_revolved == special)
        {
            // Of the curve's own degree. Revolution, the line square to the axis: the curve at the line's height. Extrusion:
            // the curve on the plane through the line along the sweep
            c = new double[n + 1];
            for (int i = 0; i <= n; i++)
            {
                double x = h[4 * i], y = h[(4 * i) + 1], z = h[(4 * i) + 2], w = h[(4 * i) + 3];
                if (_revolved)
                {
                    c[i] = z - (oz * w);
                    most = Math.Max(most, Math.Abs(z) + Math.Abs(oz * w));
                }
                else
                {
                    c[i] = ((x - (ox * w)) * dy) - ((y - (oy * w)) * dx);
                    most = Math.Max(most, ((Math.Abs(x) + Math.Abs(ox * w)) * Math.Abs(dy)) + ((Math.Abs(y) + Math.Abs(oy * w)) * Math.Abs(dx)));
                }
            }

            allowance = Rounding * (most + (_size * (_revolved ? 1 : Math.Abs(dx) + Math.Abs(dy))));
            return c;
        }

        // Of twice its degree. Revolution: the squares of the curve's distance from the axis and of the line's at the curve's
        // height, times dz². Extrusion, the line along the sweep: the square of the curve's distance from it
        Span<double> p = stackalloc double[n + 1], q = stackalloc double[n + 1], r = stackalloc double[n + 1], s = stackalloc double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            double x = h[4 * i], y = h[(4 * i) + 1], z = h[(4 * i) + 2], w = h[(4 * i) + 3];
            if (_revolved)
            {
                p[i] = dz * x;
                q[i] = dz * y;
                r[i] = (ox * dz * w) + (dx * (z - (oz * w)));
                s[i] = (oy * dz * w) + (dy * (z - (oz * w)));
                double a = Math.Abs(p[i]) + Math.Abs(q[i]) + (Math.Abs(dz) * _size * w);
                double b = ((Math.Abs(ox) + Math.Abs(oy)) * Math.Abs(dz) * w) + ((Math.Abs(dx) + Math.Abs(dy)) * (Math.Abs(z) + (Math.Abs(oz) + _size) * w));
                most = Math.Max(most, (a * a) + (b * b));
            }
            else
            {
                p[i] = x - (ox * w);
                q[i] = y - (oy * w);
                double a = Math.Abs(x) + Math.Abs(y) + ((Math.Abs(ox) + Math.Abs(oy) + _size) * w);
                most = Math.Max(most, a * a);
            }
        }

        c = new double[(2 * n) + 1];
        for (int k = 0; k <= 2 * n; k++)
        {
            // C(n, i) C(n, k - i) / C(2n, k)
            for (int i = Math.Max(0, k - n); i <= Math.Min(n, k); i++)
            {
                double weight = Binomial(n, i) * Binomial(n, k - i) / Binomial(2 * n, k);
                c[k] += weight * ((p[i] * p[k - i]) + (q[i] * q[k - i]) - (r[i] * r[k - i]) - (s[i] * s[k - i]));
            }
        }

        allowance = Rounding * most;
        return c;
    }

    private static double Binomial(int n, int k)
    {
        double b = 1;
        for (int i = 1; i <= k; i++)
        {
            b = b * (n - k + i) / i;
        }

        return b;
    }

    // The roots of c, its coefficients over [t0, t1] of the arc: false where they can't be settled
    private bool Search(double[] c, double allowance, double t0, double t1, int depth, ref int visited, in Arc arc, in Point3D start, in Vector3D along,
                        in (double, double, double, double, double, double) line, bool special, double from, double to, List<RayProof.Crossing> found, int first)
    {
        double low = double.MaxValue, high = double.MinValue, rise = double.MaxValue, fall = double.MinValue;
        for (int i = 0; i < c.Length; i++)
        {
            low = Math.Min(low, c[i]);
            high = Math.Max(high, c[i]);
            if (i > 0)
            {
                rise = Math.Min(rise, c[i] - c[i - 1]);
                fall = Math.Max(fall, c[i] - c[i - 1]);
            }
        }

        if (low > allowance || high < -allowance)
        {
            return true;
        }

        if (++visited > MostPieces)
        {
            return false;
        }

        // Rising or falling throughout, and by more than its rounding: one root at most
        if ((rise >= 0 || fall <= 0) && Math.Abs(c[^1] - c[0]) > 4 * allowance)
        {
            double root = Root(c);
            return Accept(t0 + ((t1 - t0) * root), arc, start, along, line, special, from, to, found, first);
        }

        if (depth >= MaxDepth || (low >= -allowance && high <= allowance))
        {
            // A touch, or an arc lying on the line's own quadric or plane: it settles nothing, unless it is clear of the
            // stretch of the line asked for or of the face
            return t1 - t0 < 1e-3 && ClearOf(0.5 * (t0 + t1), arc, line, special, from, to);
        }

        double[] left = new double[c.Length], right = (double[])c.Clone();
        for (int i = 0; i < c.Length; i++)
        {
            left[i] = right[0];
            for (int k = 0; k < c.Length - 1 - i; k++)
            {
                right[k] = 0.5 * (right[k] + right[k + 1]);
            }
        }

        double middle = 0.5 * (t0 + t1);
        return Search(left, allowance, t0, middle, depth + 1, ref visited, arc, start, along, line, special, from, to, found, first)
               && Search(right, allowance, middle, t1, depth + 1, ref visited, arc, start, along, line, special, from, to, found, first);
    }

    // The root of a rising or falling polynomial on [0, 1], or the end nearer 0
    private static double Root(double[] c)
    {
        double a = 0, b = 1, fa = c[0], fb = c[^1];
        if (fa == 0 || (fa > 0) == (fb > 0))
        {
            return Math.Abs(fa) <= Math.Abs(fb) ? 0 : 1;
        }

        double t = fa / (fa - fb);
        for (int i = 0; i < 60 && b - a > 1e-15; i++)
        {
            double f = Value(c, t);
            if (f == 0)
            {
                return t;
            }

            if ((f > 0) == (fa > 0))
            {
                (a, fa) = (t, f);
            }
            else
            {
                (b, fb) = (t, f);
            }

            // the chord's root and the middle in turn
            double next = a + ((b - a) * fa / (fa - fb));
            t = i % 2 == 0 && next > a && next < b ? next : 0.5 * (a + b);
        }

        return t;
    }

    private static double Value(double[] c, double t)
    {
        Span<double> b = stackalloc double[c.Length];
        c.CopyTo(b);
        for (int k = c.Length - 1; k > 0; k--)
        {
            for (int i = 0; i < k; i++)
            {
                b[i] += t * (b[i + 1] - b[i]);
            }
        }

        return b[0];
    }

    // Where the arc is at t, in the sweep's frame
    private static (double X, double Y, double Z) At(in Arc arc, double t)
    {
        int n = arc.Degree;
        Span<double> b = stackalloc double[4 * (n + 1)];
        arc.Poles.CopyTo(b);
        for (int k = n; k > 0; k--)
        {
            for (int i = 0; i < 4 * k; i++)
            {
                b[i] += t * (b[i + 4] - b[i]);
            }
        }

        return (b[0] / b[3], b[1] / b[3], b[2] / b[3]);
    }

    // Where on the line, and at which parameters of the surface, the arc's point at t meets the line: once, or either side of
    // the axis where the line is square to it. Empty where the line misses the point's circle
    private List<(double W, double U, double V)> Meet(double t, in Arc arc, in (double X, double Y, double Z, double Dx, double Dy, double Dz) l, bool special)
    {
        (double x, double y, double z) = At(arc, t);
        double parameter = arc.From + ((arc.To - arc.From) * t);
        if (_conic is not null)
        {
            // the arc's parameter isn't the conic's: read from the point
            Vector3D p = new(_conic.XAxis.Origin, _origin.Translated((_x * x) + (_y * y) + (_z * z)));
            double angle = Math.Atan2(p.Dot(new Vector3D(_conic.YAxis.Direction)) / _radiusY, p.Dot(new Vector3D(_conic.XAxis.Direction)) / _radiusX);
            parameter = angle + (2 * Math.PI * Math.Round((parameter - angle) / (2 * Math.PI)));
        }

        var met = new List<(double, double, double)>(2);
        (double lx, double ly, double ldx, double ldy) = (l.X, l.Y, l.Dx, l.Dy);
        if (!_revolved)
        {
            double square = (l.Dx * l.Dx) + (l.Dy * l.Dy);
            double w = special ? 0 : (((x - l.X) * l.Dx) + ((y - l.Y) * l.Dy)) / square;
            met.Add((w, Into(parameter, _u0, _u1, _period), l.Z + (w * l.Dz) - z));
            return met;
        }

        if (!special)
        {
            Add((z - l.Z) / l.Dz);
            return met;
        }

        double dd = (l.Dx * l.Dx) + (l.Dy * l.Dy), middle = -((l.X * l.Dx) + (l.Y * l.Dy)) / dd;
        double nx = l.X + (middle * l.Dx), ny = l.Y + (middle * l.Dy);
        double half = (x * x) + (y * y) - (nx * nx) - (ny * ny);
        if (half > 0)
        {
            half = Math.Sqrt(half / dd);
            Add(middle - half);
            Add(middle + half);
        }
        else if (half > -1e-9 * ((x * x) + (y * y) + (nx * nx) + (ny * ny)))
        {
            // a touch, or a hair's miss
            Add(middle);
        }

        return met;

        void Add(double w)
        {
            double px = lx + (w * ldx), py = ly + (w * ldy);
            double turn = Math.Atan2((x * py) - (y * px), (x * px) + (y * py));
            met.Add((w, Into(turn, _u0, _u1, 2 * Math.PI), Into(parameter, _v0, _v1, _period)));
        }
    }

    // The parameter brought by whole periods into the face's range, or as near above its start as it comes
    private static double Into(double at, double low, double high, double period)
    {
        if (!(period > 0))
        {
            return at;
        }

        at += period * Math.Ceiling((low - at) / period);
        // just below the start, a turn round: the nearer side
        return at > high && low - (at - period) < at - high ? at - period : at;
    }

    // Whether a touch at t is clear of the line's stretch or of the face, by a thousandth of their sizes
    private bool ClearOf(double t, in Arc arc, in (double X, double Y, double Z, double Dx, double Dy, double Dz) line, bool special, double from, double to)
    {
        double slack = 1e-3 * (to - from), du = 1e-3 * (_u1 - _u0), dv = 1e-3 * (_v1 - _v0);
        List<(double W, double U, double V)> met = Meet(t, arc, line, special);
        if (!_revolved && special)
        {
            // along the extrusion the line stays at the curve's point: from one height to another
            (double _, double u, double v) = met[0];
            double a = v + (from * line.Dz), b = v + (to * line.Dz);
            return u < _u0 - du || u > _u1 + du || Math.Max(a, b) < _v0 - dv || Math.Min(a, b) > _v1 + dv;
        }

        // the line square to the axis just misses the circle, or just meets it: not settled
        return met.Count > 0 && met.TrueForAll(m => m.W < from - slack || m.W > to + slack || m.U < _u0 - du || m.U > _u1 + du || m.V < _v0 - dv || m.V > _v1 + dv);
    }

    // The crossing at the root t, settled by Newton's method on the surface itself
    private bool Accept(double t, in Arc arc, in Point3D start, in Vector3D along, in (double X, double Y, double Z, double Dx, double Dy, double Dz) line,
                        bool special, double from, double to, List<RayProof.Crossing> found, int first)
    {
        if (!_revolved && special)
        {
            return ClearOf(t, arc, line, special, from, to);
        }

        if (_revolved && special)
        {
            // square to the axis, the line may pass outside the point's circle by far, by a hair, or touch it
            (double x, double y, _) = At(arc, t);
            double dd = (line.Dx * line.Dx) + (line.Dy * line.Dy), cross = (line.X * line.Dy) - (line.Y * line.Dx);
            double radius = (x * x) + (y * y), nearest = cross * cross / dd;
            if (Math.Abs(radius - nearest) <= 1e-9 * (radius + nearest))
            {
                return ClearOf(t, arc, line, special, from, to);
            }
        }

        double length = along.Magnitude, close = 1e-12 * (1 + _size + new Vector3D(start.X, start.Y, start.Z).Magnitude);
        double hair = 1e-7 * (1 + Math.Abs(from) + Math.Abs(to));
        foreach ((double w0, double u0, double v0) in Meet(t, arc, line, special))
        {
            if (w0 < from - hair || w0 > to + hair)
            {
                continue;
            }

            (double w, double u, double v) = (w0, u0, v0);
            bool settled = false;
            for (int i = 0; i < 12; i++)
            {
                _surface.D1(u, v, out Point3D p, out Vector3D su, out Vector3D sv);
                var off = new Vector3D(p, start.Translated(along * w));
                Vector3D normal = su.Cross(sv);
                double across = normal.Dot(along);
                // along the surface, or at a point of the curve on the axis
                if (!(Math.Abs(across) > 1e-9 * normal.Magnitude * length) || !(normal.Magnitude > 1e-12 * su.Magnitude * sv.Magnitude) || !(su.Magnitude > close))
                {
                    break;
                }

                if (off.Magnitude <= close || (i > 6 && off.Magnitude <= 100 * close))
                {
                    if (w >= from && w <= to && !Add(found, first, new RayProof.Crossing(w, u, v, _outwardAgainst ? across < 0 : across > 0)))
                    {
                        return false;
                    }

                    settled = true;
                    break;
                }

                double least = Math.Abs(across) / (normal.Magnitude * length);
                // S + Su du + Sv dv = start + (w + dw) along
                w -= normal.Dot(off) / across;
                u += off.Dot(sv.Cross(along)) / across;
                v += off.Dot(along.Cross(su)) / across;
                if (Math.Abs(w - w0) > Math.Max(hair, 1e-6 * (to - from) / least))
                {
                    break;
                }
            }

            if (!settled && !(u0 < _u0 - (1e-3 * (_u1 - _u0)) || u0 > _u1 + (1e-3 * (_u1 - _u0))))
            {
                return false;
            }
        }

        return true;
    }

    // A crossing found on two arcs, at their common end, is added once; two there that go opposite ways are a crease the
    // line may only touch: not settled
    private static bool Add(List<RayProof.Crossing> found, int first, in RayProof.Crossing crossing)
    {
        for (int i = first; i < found.Count; i++)
        {
            if (Math.Abs(found[i].W - crossing.W) <= 1e-9 * (1 + Math.Abs(crossing.W)) && Math.Abs(found[i].U - crossing.U) <= 1e-6
                && Math.Abs(found[i].V - crossing.V) <= 1e-6 * (1 + Math.Abs(crossing.V)))
            {
                if (found[i].Leaving != crossing.Leaving)
                {
                    return false;
                }

                if (Math.Abs(crossing.W) < Math.Abs(found[i].W))
                {
                    found[i] = crossing;
                }

                return true;
            }
        }

        found.Add(crossing);
        return true;
    }
}
