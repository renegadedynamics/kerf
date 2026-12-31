// Kerf: the crossings of a classifier's line with a face on a surface of revolution or extrusion, found along the swept
// curve alone, so that none is missed (not a port of an OCCT file; decision 78002).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// A face on a surface of revolution or extrusion, or on the offset of one, as its swept curve's Bézier arcs: where a line
/// crosses the surface.
/// </summary>
/// <remarks>
/// <para>
/// A line meets a surface of revolution where a point of the swept curve and one of the line are at the same height and the
/// same distance from the axis, and a surface of extrusion where they are at one place seen along the sweep: two equations in
/// the curve's parameter t and the line's w. A piece of the curve lies in the hull of its poles, which bounds w; where no w of
/// the line's stretch is left, the piece holds no crossing. Where the equations' Jacobian, over the piece and its w's, can't
/// be 0, it holds one at most, which Newton's method finds. Any other piece is halved. Nothing is divided by the line's tilt
/// from square to the axis, so a line a hair off square is no harder than another. The intersector looks for the crossings on
/// a polyhedron of the surface and can miss one, or one of a pair (a pipe's bore 1e-4 in radius: the far wall found and the
/// near one not).
/// </para>
/// <para>
/// The offset of such a surface (decision 198101) is swept by its curve offset in the plane across the sweep: the curve
/// itself for an extrusion, seen along it, and for a revolution the profile in the plane through the axis, which its curve must
/// lie in. That curve isn't rational, so each piece bounds it from the curve's: its points by the curve's hull and the
/// range of its unit normal, and its slope, which is the curve's times one plus the offset times the curvature, by the
/// ranges of both. The rest is as above.
/// </para>
/// <para>
/// Rounding: the poles carry a bound on their distance from the exact ones (the conversion's, <see cref="ProofRounding"/>;
/// the frame's; every halving's), the line one on its placing back into the surface's space, measured by placing it out again,
/// and the bounds are taken with <see cref="Enclosure"/>s, rounded outward. As with <see cref="RayProof"/>, that a crossing
/// is there is Newton's word.
/// </para>
/// <para>
/// What it can't settle leaves the line unproved, and the classifier takes another: a line tangent to the surface or lying
/// in it, and one through a point of the curve on the axis.
/// </para>
/// <para>A working object, made once for a face by its classifier's explorer and kept with it; it only reads the face.</para>
/// </remarks>
internal sealed class SweptProof : ILineProof
{
    // A Bézier arc of the swept curve, its poles (x·w, y·w, z·w, w for each) in the sweep's frame (revolution: the axis along
    // z; extrusion: the direction along z), over [From, To] of the curve's parameter. Each pole's coordinates are within Error
    // of the exact arc's and its weight within WeightError, every halving's rounding included; Speed bounds how fast the arc
    // moves with t. For a revolution, the equations' polynomials: the height, and the square of the distance from the axis
    private sealed record Arc(double[] Poles, int Degree, double From, double To, double Error, double WeightError, double Speed, Pair? Turned);

    // Two rational functions of t by their Bernstein coefficients, F / Fw and G / Gw, over a piece of an arc. For an offset
    // surface they are the curve's own second and first coordinates in the plane across the sweep, and Bend holds its slope
    private readonly record struct Piece(double[] F, double[] Fw, double[] G, double[] Gw, Bend? Bend = null);

    // The slope of the curve (g, f) = (G, F) / W in the arc's own t: A = G'W - GW' and B = F'W - FW', so W² times it, and
    // their derivatives A1 and B1. Kept as polynomials of their own and halved with the piece, not read as steps between its
    // coefficients, which lose the direction as the piece shrinks
    private sealed record Bend(double[] A, double[] B, double[] A1, double[] B1);

    // What a piece's bounds are: the two functions' ranges, the errors in them, their slopes over the piece (the distance
    // squared's halved), and how far the curve runs over it
    private readonly record struct Bounds(Enclosure F, Enclosure G, double FError, double GError, Enclosure Df, Enclosure Dg, double Moved);

    // The functions over a whole arc, and the bounds, for it and every piece halved from it: on their values read from the
    // coefficients, and on the coefficients' steps once a value is taken from them
    private sealed record Pair(Piece Whole, double FError, double GError, double FStep, double GStep, double FwStep, double GwStep,
                               double BendError = 0, double BendStep = 0);

    // The line in the sweep's frame, each number an interval holding the exact one: the height or the place across it moves as
    // F0 + w F1, and along it as G0 + w G1, or for a revolution the distance squared as G0 + 2w G1 + w² G2
    private readonly record struct Track(Enclosure F0, Enclosure F1, Enclosure G0, Enclosure G1, Enclosure G2, Enclosure Foot, Enclosure Nearest, bool Sided,
                                         double Ox, double Oy, double Oz, double Dx, double Dy, double Dz);

    // The pieces of a search looked at before the line is unproved
    private const int MostPieces = 1200;

    // Halvings of an arc before what is left is taken as a touch
    private const int MaxDepth = 44;

    private const double U = ProofRounding.U;

    private readonly Surface _surface;
    private readonly Transform3D _toSurface;
    private readonly bool _outwardAgainst, _revolved;
    private readonly Arc[] _arcs;
    private readonly Point3D _origin;
    private readonly Vector3D _x, _y, _z;
    private readonly ConicCurve3D? _conic;
    private readonly double _radiusX, _radiusY;
    private readonly double _u0, _u1, _v0, _v1, _period, _size;
    private readonly double _offset;
    private readonly bool _isFlat = true;
    private readonly Transform3D _toSpace;

    private SweptProof(Surface surface, in Transform3D placement, bool reversed, bool revolved, in Point3D origin, in Direction3D direction,
                       (double, double, double, double) box, double offset, Curve3D curve, List<(Point3D[] Points, double[] Weights, double From, double To)> arcs, double pointError, double weightError)
    {
        _surface = surface;
        _toSpace = placement;
        _toSurface = placement.Inverted();
        // a mirrored placement turns the parameters' normal to the other side
        _outwardAgainst = reversed != placement.IsNegative;
        _revolved = revolved;
        _origin = origin;
        _z = new Vector3D(direction);
        _offset = offset;
        _x = _z.Cross(Math.Abs(_z.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized();
        if (revolved && offset != 0)
        {
            // the plane through the axis and the curve's furthest pole from it, which must hold every other
            Vector3D furthest = _x * 1e-300;
            foreach ((Point3D[] points, _, _, _) in arcs)
            {
                foreach (Point3D point in points)
                {
                    var p = new Vector3D(_origin, point);
                    p -= _z * p.Dot(_z);
                    furthest = p.Magnitude > furthest.Magnitude ? p : furthest;
                }
            }

            _isFlat = furthest.Magnitude > 1e-9;
            _x = _isFlat ? furthest.Normalized() : _x;
            _x = (_x - (_z * _x.Dot(_z))).Normalized();
        }

        _y = _z.Cross(_x);
        (_u0, _u1, _v0, _v1) = box;
        _period = curve.IsPeriodic ? curve.Period : 0;
        (_conic, _radiusX, _radiusY) = curve switch
        {
            CircleCurve3D circle => (circle, circle.Radius, circle.Radius),
            EllipseCurve3D ellipse => ((ConicCurve3D?)ellipse, ellipse.MajorRadius, ellipse.MinorRadius),
            _ => (null, 0.0, 0.0),
        };
        foreach ((Point3D[] points, _, _, _) in arcs)
        {
            foreach (Point3D point in points)
            {
                _size = Math.Max(_size, new Vector3D(_origin, point).Magnitude);
            }
        }

        _size += new Vector3D(origin.X, origin.Y, origin.Z).Magnitude + Math.Abs(offset);
        // the difference from the origin and the products with the axes, themselves within a few units of square and of length 1
        double error = ProofRounding.AddUp(pointError, ProofRounding.MulUp(32 * U, _size));
        if (revolved && offset != 0)
        {
            double off = 0;
            foreach ((Point3D[] points, _, _, _) in arcs)
            {
                foreach (Point3D point in points)
                {
                    var p = new Vector3D(_origin, point);
                    // out of the plane, or across the axis, where the surface's normal turns over
                    off = Math.Max(off, Math.Max(Math.Abs(p.Dot(_y)), -p.Dot(_x)));
                }
            }

            _isFlat &= off <= 1e-10 * _size;
            error = ProofRounding.AddUp(error, off);
        }

        _arcs = new Arc[arcs.Count];
        for (int i = 0; i < _arcs.Length; i++)
        {
            (Point3D[] points, double[] weights, double from, double to) = arcs[i];
            double[] poles = new double[4 * points.Length];
            double least = double.MaxValue, most = 0, step = 0;
            for (int k = 0; k < points.Length; k++)
            {
                var p = new Vector3D(_origin, points[k]);
                poles[4 * k] = p.Dot(_x) * weights[k];
                poles[(4 * k) + 1] = p.Dot(_y) * weights[k];
                poles[(4 * k) + 2] = p.Dot(_z) * weights[k];
                poles[(4 * k) + 3] = weights[k];
                (least, most) = (Math.Min(least, weights[k]), Math.Max(most, weights[k]));
                step = k == 0 ? 0 : Math.Max(step, points[k].DistanceTo(points[k - 1]));
            }

            int n = points.Length - 1;
            // a halving's n means, each a rounding of the coefficients' size
            double halvings = MaxDepth * (n + 1) * U;
            double weightWithin = (weightError + (4 * U) + halvings) * most * 1.01;
            double within = ((error + (_size * (weightError + (4 * U) + halvings))) * most * 1.01);
            double speed = 1.01 * n * step * (most / least) * (most / least);
            Pair? turned = !revolved ? null : offset == 0 ? Turned(poles, n, within, weightWithin) : Bent(poles, n, 0, 2, 1, 0, within, weightWithin);
            _arcs[i] = new Arc(poles, n, from, to, within, weightWithin, speed, turned);
        }
    }

    // The two functions with their bounds, from their coefficients and the bounds on those
    private static Pair Bounded(double[] f, double[] fw, double[] g, double[] gw, double fError, double fwError, double gError, double gwError)
    {
        (double fMost, double fStep) = Within(f, fw, fError, fwError);
        (double gMost, double gStep) = Within(g, gw, gError, gwError);
        return new Pair(new Piece(f, fw, g, gw), fMost, gMost, fStep, gStep, 2 * fwError, 2 * gwError);

        // Of a value read as a coefficient over its weight; and of a step between two coefficients once a value within the
        // function's range is taken from both
        static (double, double) Within(double[] c, double[] w, double error, double weightError)
        {
            double least = double.MaxValue, most = 0, heaviest = 0;
            for (int i = 0; i < c.Length; i++)
            {
                least = Math.Min(least, w[i]);
                heaviest = Math.Max(heaviest, w[i]);
                most = Math.Max(most, Math.Abs(c[i] / w[i]));
            }

            double under = least - weightError;
            double value = under > 0 ? 1.01 * (((error + (most * weightError)) / under) + (2 * U * most)) : double.PositiveInfinity;
            return (value, 2.02 * (error + (most * weightError) + (4 * U * most * heaviest)));
        }
    }

    private static Pair Turned(double[] h, int n, double error, double weightError)
    {
        double[] f = new double[n + 1], fw = new double[n + 1], g = new double[(2 * n) + 1], gw = new double[(2 * n) + 1];
        double most = 0, heaviest = 0;
        for (int i = 0; i <= n; i++)
        {
            (f[i], fw[i]) = (h[(4 * i) + 2], h[(4 * i) + 3]);
            most = Math.Max(most, Math.Max(Math.Abs(h[4 * i]), Math.Abs(h[(4 * i) + 1])));
            heaviest = Math.Max(heaviest, fw[i]);
        }

        for (int k = 0; k <= 2 * n; k++)
        {
            // C(n, i) C(n, k - i) / C(2n, k), which add up to 1
            for (int i = Math.Max(0, k - n); i <= Math.Min(n, k); i++)
            {
                double weight = Binomial(n, i) * Binomial(n, k - i) / Binomial(2 * n, k);
                g[k] += weight * ((h[4 * i] * h[4 * (k - i)]) + (h[(4 * i) + 1] * h[(4 * (k - i)) + 1]));
                gw[k] += weight * fw[i] * fw[k - i];
            }
        }

        // the products of poles within their bounds, the sums' rounding, the halvings', and the axes' own error in a square
        double rounding = ProofRounding.Gamma((8 * n) + 32) + (MaxDepth * ((2 * n) + 1) * U);
        double gError = 1.01 * ((2 * ((2 * most * error) + (error * error))) + (2 * most * most * rounding));
        double gwError = 1.01 * ((2 * heaviest * weightError) + (weightError * weightError) + (heaviest * heaviest * rounding));
        return Bounded(f, fw, g, gw, error, weightError, gError, gwError);
    }

    // The curve in the plane across the sweep, by two of its poles' coordinates, i and j, turned so that G = c i + s j and
    // F = c j - s i, with its slope as W² times it
    private static Pair Bent(double[] h, int n, int first, int second, double c, double s, double error, double weightError)
    {
        double[] f = new double[n + 1], g = new double[n + 1], w = new double[n + 1];
        double most = 0, heaviest = 0;
        bool even = true;
        for (int i = 0; i <= n; i++)
        {
            double x = h[(4 * i) + first], y = h[(4 * i) + second];
            (f[i], g[i], w[i]) = ((c * y) - (s * x), (c * x) + (s * y), h[(4 * i) + 3]);
            most = Math.Max(most, Math.Abs(x) + Math.Abs(y));
            heaviest = Math.Max(heaviest, w[i]);
            even &= w[i] == w[0];
        }

        double[] a = Across(g, w, n, even), b = Across(f, w, n, even);
        double[] a1 = Steps(a), b1 = Steps(b);
        double steepest = 0, steepest1 = 0;
        for (int i = 0; i < a.Length; i++)
        {
            steepest = Math.Max(steepest, Math.Max(Math.Abs(a[i]), Math.Abs(b[i])));
        }

        for (int i = 0; i < a1.Length; i++)
        {
            steepest1 = Math.Max(steepest1, Math.Max(Math.Abs(a1[i]), Math.Abs(b1[i])));
        }

        int m = a.Length - 1;
        // Each coefficient is n times a mean of products of a step of two poles, each within the error, and a pole
        double bend = 1.01 * n * ((4 * ((error * heaviest) + (most * weightError) + (error * weightError))) + (4 * most * heaviest * ProofRounding.Gamma((8 * n) + 32)));
        double halvings = MaxDepth * (m + 1) * U;
        Pair own = Bounded(f, w, g, w, error, weightError, error, weightError);
        return own with
        {
            Whole = own.Whole with { Bend = new Bend(a, b, a1, b1) },
            BendError = bend + (1.01 * steepest * halvings),
            BendStep = (2.02 * m * bend) + (1.01 * steepest1 * (halvings + (8 * U))),
        };

        // c'w - cw'
        static double[] Across(double[] c, double[] w, int n, bool even)
        {
            if (even)
            {
                double[] steps = Steps(c);
                for (int i = 0; i < steps.Length; i++)
                {
                    steps[i] *= w[0];
                }

                return steps;
            }

            double[] made = new double[2 * n];
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j <= n; j++)
                {
                    made[i + j] += n * (Binomial(n - 1, i) * Binomial(n, j) / Binomial((2 * n) - 1, i + j)) * (((c[i + 1] - c[i]) * w[j]) - (c[j] * (w[i + 1] - w[i])));
                }
            }

            return made;
        }

        // the derivative's coefficients
        static double[] Steps(double[] c)
        {
            if (c.Length == 1)
            {
                return [0];
            }

            double[] steps = new double[c.Length - 1];
            for (int i = 0; i < steps.Length; i++)
            {
                steps[i] = (c.Length - 1) * (c[i + 1] - c[i]);
            }

            return steps;
        }
    }

    /// <summary>
    /// The face's proof, or null where it isn't on a surface of revolution or extrusion of a line, a circle, an ellipse, a
    /// parabola, a Bézier or a B-spline curve, or on the offset of one (of a revolution, only where the curve is in a plane
    /// with the axis and to one side of it), an edge of it has no pcurve, or it reaches past its curve's range.
    /// </summary>
    public static SweptProof? Of(in Face face)
    {
        Surface? surface = Tool.Surface(face, out Placement location);
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }

        double offset = 0;
        Surface? crossed = surface;
        while (surface is OffsetSurface or TrimmedSurface)
        {
            offset += (surface as OffsetSurface)?.Offset ?? 0;
            surface = surface is OffsetSurface parallel ? parallel.BasisSurface : ((TrimmedSurface)surface).BasisSurface;
        }

        if (surface is not SweptSurface swept || !double.IsFinite(offset) || BrepTools.HasUnreadEdge(face))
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

        if (!(to - from < 1e10) || Arcs(curve, from, to, out double pointError, out double weightError) is not { } arcs
            || !double.IsFinite(pointError) || !double.IsFinite(weightError) || arcs.Exists(a => Array.Exists(a.Weights, w => !(w > 0) || !double.IsFinite(w))))
        {
            return null;
        }

        (Point3D origin, Direction3D direction) = surface is RevolutionSurface revolution
            ? (revolution.Origin, revolution.Axis.Direction)
            : (arcs[0].Points[0], swept.Direction);
        var proof = new SweptProof(crossed!, location.Transform, face.Orientation == Orientation.Reversed, revolved, origin, direction, (u0, u1, v0, v1), offset, curve, arcs,
                                   pointError, weightError);
        return proof._isFlat ? proof : null;
    }

    // The curve over the range as Bézier arcs, and the bounds on their points and, relatively, their weights
    private static List<(Point3D[] Points, double[] Weights, double From, double To)>? Arcs(Curve3D curve, double from, double to, out double pointError, out double weightError)
    {
        (pointError, weightError) = (double.PositiveInfinity, 4 * U);
        var arcs = new List<(Point3D[] Points, double[] Weights, double From, double To)>();
        // a hair past the face's sides, where a crossing is on its boundary
        double hair = 1e-9 * (Math.Abs(from) + Math.Abs(to) + 1);
        switch (curve)
        {
            case LineCurve3D:
                arcs.Add(([curve.Value(from - hair), curve.Value(to + hair)], [1, 1], from - hair, to + hair));
                pointError = 16 * U * (Largest() + Math.Abs(from) + Math.Abs(to));
                return arcs;
            case ParabolaCurve3D:
            {
                double a = from - hair, b = to + hair;
                curve.D1(a, out Point3D p, out Vector3D d);
                arcs.Add(([p, p.Translated(d * ((b - a) / 2)), curve.Value(b)], [1, 1, 1], a, b));
                pointError = 64 * U * (Largest() + (d.Magnitude * (b - a)));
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

                // the ends by cosine and sine, the tangent's length by tan, of an angle itself rounded
                pointError = 128 * U * (Largest() + (Math.Abs(a) + Math.Abs(b) + 1) * (curve is CircleCurve3D round ? round.Radius : ((EllipseCurve3D)curve).MajorRadius));
                weightError = 32 * U * (1 + Math.Abs(a) + Math.Abs(b));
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
                    pointError = 4 * U * Largest();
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

                if (arcs.Count == 0)
                {
                    return null;
                }

                double relative = Converted((BSplineCurve3D)curve);
                pointError = ProofRounding.PointError(relative, Largest(), Largest());
                weightError = relative + (4 * U);
                return arcs;
            }

            default:
                return null;
        }

        double Largest()
        {
            double largest = 0;
            foreach ((Point3D[] points, _, _, _) in arcs)
            {
                foreach (Point3D p in points)
                {
                    largest = Math.Max(largest, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                }
            }

            return 2 * largest;
        }

        // The bound on the converter's poles, relative to their weights, as SplinePatches.ConversionError's for a surface
        static double Converted(BSplineCurve3D spline)
        {
            double heaviest = 1, lightest = 1;
            if (spline.IsRational)
            {
                (heaviest, lightest) = (0, double.PositiveInfinity);
                for (int i = 1; i <= spline.ControlPointCount; i++)
                {
                    (heaviest, lightest) = (Math.Max(heaviest, spline.Weight(i)), Math.Min(lightest, spline.Weight(i)));
                }

                if (!(lightest > 0))
                {
                    return double.PositiveInfinity;
                }
            }

            double largestKnot = 0, leastSpan = double.PositiveInfinity;
            for (int k = 1; k <= spline.KnotCount; k++)
            {
                largestKnot = Math.Max(largestKnot, Math.Abs(spline.Knot(k)));
                leastSpan = k == 1 ? leastSpan : Math.Min(leastSpan, spline.Knot(k) - spline.Knot(k - 1));
            }

            int levels = (spline.Degree * (spline.KnotCount + (2 * spline.Degree) + 4)) + 4;
            return ProofRounding.ConversionRelative(levels, ProofRounding.DivUp(heaviest, lightest), spline.IsPeriodic ? largestKnot + spline.Period : 0,
                                                    spline.IsPeriodic ? leastSpan : 1);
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

    /// <inheritdoc/>
    public bool OfOffset => _offset != 0;

    /// <inheritdoc/>
    RayProof.Outcome ILineProof.Crossings(in Line3D line, double from, double to, List<RayProof.Crossing> found, ref int allowance) => Crossings(line, from, to, found);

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
        Vector3D direction = new(line.Direction), along = _toSurface * direction;
        double scale = along.Magnitude;
        // How far it is from the exact line: what placing it out again leaves, and the roundings
        double startError = 1.01 * scale * (new Vector3D(line.Origin, _toSpace * start).Magnitude
                                            + (16 * U * (Size(line.Origin) + Size(_toSpace * new Point3D(0, 0, 0)))));
        startError += 16 * U * (Size(start) + _size);
        double alongError = scale * ((1.01 * (direction - (_toSpace * along)).Magnitude) + (32 * U));
        int first = found.Count;
        foreach (Arc arc in _arcs)
        {
            (Pair pair, Track track) = Equations(arc, start, along, startError, alongError);
            // a revolution's line on each side of where it passes nearest the axis
            for (int side = track.Sided ? -1 : 0; side <= 1; side += 2)
            {
                int visited = 0;
                if (!Search(pair.Whole, 0, 1, 0, side, ref visited, arc, pair, track, start, along, from, to, found, first))
                {
                    RayProof.s_unproved++;
                    return RayProof.Outcome.Unproved;
                }
            }
        }

        return RayProof.Outcome.Proved;

        static double Size(in Point3D p) => new Vector3D(p.X, p.Y, p.Z).Magnitude;
    }

    // The arc's two functions and how the line moves in them
    private (Pair, Track) Equations(Arc arc, in Point3D start, in Vector3D along, double startError, double alongError)
    {
        var o = new Vector3D(_origin, start);
        double ox = o.Dot(_x), oy = o.Dot(_y), oz = o.Dot(_z), dx = along.Dot(_x), dy = along.Dot(_y), dz = along.Dot(_z);
        Enclosure Ox = Enclosure.Of(ox).Widened(startError), Oy = Enclosure.Of(oy).Widened(startError);
        Enclosure Dx = Enclosure.Of(dx).Widened(alongError), Dy = Enclosure.Of(dy).Widened(alongError);
        if (_revolved)
        {
            Enclosure square = Squared(Dx) + Squared(Dy), g1 = (Ox * Dx) + (Oy * Dy), cross = (Ox * Dy) - (Oy * Dx);
            // almost along the axis it has no nearest place worth the name
            bool sided = square.Low > 1e-12 * along.Dot(along);
            return (arc.Turned!, new Track(Enclosure.Of(oz).Widened(startError), Enclosure.Of(dz).Widened(alongError), Squared(Ox) + Squared(Oy), g1, square,
                                           sided ? Enclosure.Of(0) - (g1 / square) : default, sided ? Squared(cross) / square : default, sided,
                                           ox, oy, oz, dx, dy, dz));
        }

        // seen along the sweep: across the line (F) and along it (G). Any two axes do, taken alike for the curve and the line
        double across = Math.Sqrt((dx * dx) + (dy * dy)), c = across > 0 ? dx / across : 1, s = across > 0 ? dy / across : 0;
        int n = arc.Degree;
        double[] f = new double[n + 1], g = new double[n + 1], w = new double[n + 1];
        double most = 0;
        for (int i = 0; i <= n; i++)
        {
            double x = arc.Poles[4 * i], y = arc.Poles[(4 * i) + 1];
            (f[i], g[i], w[i]) = ((c * y) - (s * x), (c * x) + (s * y), arc.Poles[(4 * i) + 3]);
            most = Math.Max(most, Math.Abs(x) + Math.Abs(y));
        }

        double error = (1.5 * arc.Error) + (8 * U * most);
        Enclosure C = Enclosure.Of(c), S = Enclosure.Of(s);
        return (_offset != 0 ? Bent(arc.Poles, n, 0, 1, c, s, error, arc.WeightError) : Bounded(f, w, g, w, error, arc.WeightError, error, arc.WeightError),
                new Track((C * Oy) - (S * Ox), (C * Dy) - (S * Dx), (C * Ox) + (S * Oy), (C * Dx) + (S * Dy), default, default, default, false, ox, oy, oz, dx, dy, dz));
    }

    private static Enclosure Squared(Enclosure x)
    {
        double low = x.ExcludesZero ? Math.Min(Math.Abs(x.Low), Math.Abs(x.High)) : 0;
        return new Enclosure(Math.Max(0, Math.BitDecrement(low * low)), Math.BitIncrement(x.Magnitude * x.Magnitude));
    }

    private static Enclosure Both(Enclosure x, Enclosure y) => new(Math.Max(x.Low, y.Low), Math.Min(x.High, y.High));

    private static double Binomial(int n, int k)
    {
        double b = 1;
        for (int i = 1; i <= k; i++)
        {
            b = b * (n - k + i) / i;
        }

        return b;
    }

    // The crossings on the piece over [t0, t1] of the arc, on one side of the line's place nearest the axis (0 both): false
    // where they can't be settled
    private bool Search(in Piece piece, double t0, double t1, int depth, int side, ref int visited, Arc arc, Pair pair, in Track l, in Point3D start,
                        in Vector3D along, double from, double to, List<RayProof.Crossing> found, int first)
    {
        if (++visited > MostPieces)
        {
            return false;
        }

        Bounds bounds = piece.Bend is null ? default : Offset(piece, pair, t1 - t0);
        (Enclosure f, Enclosure g) = piece.Bend is null ? (Range(piece.F, piece.Fw, pair.FError), Range(piece.G, piece.Gw, pair.GError)) : (bounds.F, bounds.G);
        // the line's parameters at which it could meet the piece
        var w = new Enclosure(from, to);
        if (side != 0)
        {
            Enclosure beyond = (g - l.Nearest) / l.G2;
            if (beyond.High < 0)
            {
                return true;
            }

            var away = new Enclosure(Math.Max(0, Math.BitDecrement(Math.Sqrt(Math.Max(0, beyond.Low)))), Math.BitIncrement(Math.Sqrt(beyond.High)));
            w = Both(w, side > 0 ? l.Foot + away : l.Foot - away);
        }
        else if (!_revolved && l.G1.ExcludesZero)
        {
            w = Both(w, (g - l.G0) / l.G1);
        }

        if (l.F1.ExcludesZero && w.Low <= w.High)
        {
            w = Both(w, (f - l.F0) / l.F1);
        }

        if (!(w.Low <= w.High))
        {
            return true;
        }

        Enclosure lineF = l.F0 + (w * l.F1), two = Enclosure.Of(2);
        Enclosure lineG = _revolved ? l.G0 + (w * ((two * l.G1) + (w * l.G2))) : l.G0 + (w * l.G1);
        if (lineF.Low > f.High || lineF.High < f.Low || lineG.Low > g.High || lineG.High < g.Low)
        {
            return true;
        }

        // The Jacobian of f(t) - F(w), g(t) - G(w), each entry over the whole piece: where it can't be 0, one crossing at most
        if (piece.Bend is null)
        {
            bounds = new Bounds(f, g, pair.FError, pair.GError, Slope(piece.F, piece.Fw, f, pair.FStep, pair.FwStep), Slope(piece.G, piece.Gw, g, pair.GStep, pair.GwStep),
                                arc.Speed * (t1 - t0));
        }

        (Enclosure df, Enclosure dg) = (bounds.Df, bounds.Dg);
        // A polynomial's slope is its degree times its coefficients' steps: g is of twice f's degree for a revolution, which
        // halves the line's own slope there
        double most = 1e-9 * (1 + Math.Abs(from) + Math.Abs(to));
        Enclosure lineDg = _revolved ? l.G1 + (w.Widened(2 * most) * l.G2) : l.G1;
        Enclosure determinant = (l.F1 * dg) - (lineDg * df);
        if (determinant.ExcludesZero && Newton(piece, t1 - t0, l, w, 1 + Math.Abs(from) + Math.Abs(to), out double t, out double at))
        {
            // in the piece, or past its side or the line's end by no more than the bounds on the two equations can move it: the
            // stretch often ends at a crossing, known only to its rounding. Never by more than a rounding: another piece's
            // crossing would stand for this one's
            double run = Math.Max(Math.Abs(w.Low), Math.Abs(w.High));
            double offF = bounds.FError + (l.F0.High - l.F0.Low) + (run * (l.F1.High - l.F1.Low)), offG = bounds.GError + (l.G0.High - l.G0.Low);
            offG += _revolved ? run * ((2 * (l.G1.High - l.G1.Low)) + (run * (l.G2.High - l.G2.Low))) : run * (l.G1.High - l.G1.Low);
            double least = Math.Min(Math.Abs(determinant.Low), Math.Abs(determinant.High));
            double past = (1e-12 / (t1 - t0)) + Math.Min(1e-9, 4 * ((lineDg.Magnitude * offF) + (l.F1.Magnitude * offG)) / least);
            double slack = (1e-12 * (1 + Math.Abs(from) + Math.Abs(to))) + Math.Min(most, 4 * ((dg.Magnitude * offF) + (df.Magnitude * offG)) / least);
            if (t >= -past && t <= 1 + past && at >= w.Low - slack && at <= w.High + slack)
            {
                return Accept(t0 + ((t1 - t0) * t), at, arc, l, start, along, from, to, found, first);
            }
        }

        if (depth >= MaxDepth || (f.High - f.Low <= 8 * bounds.FError && g.High - g.Low <= 8 * bounds.GError))
        {
            // A touch, or a piece lying along the line: it settles nothing, unless it is clear of the face
            return ClearOf(t0, t1, bounds.Moved, w, arc, l);
        }

        (double[] f0, double[] f1) = Halved(piece.F);
        (double[] fw0, double[] fw1) = Halved(piece.Fw);
        (double[] g0, double[] g1) = Halved(piece.G);
        (double[] gw0, double[] gw1) = ReferenceEquals(piece.Fw, piece.Gw) ? (fw0, fw1) : Halved(piece.Gw);
        double middle = 0.5 * (t0 + t1);
        Bend? bend0 = null, bend1 = null;
        if (piece.Bend is { } bend)
        {
            ((double[] a0, double[] a1), (double[] b0, double[] b1)) = (Halved(bend.A), Halved(bend.B));
            ((double[] c0, double[] c1), (double[] d0, double[] d1)) = (Halved(bend.A1), Halved(bend.B1));
            (bend0, bend1) = (new Bend(a0, b0, c0, d0), new Bend(a1, b1, c1, d1));
        }

        return Search(new Piece(f0, fw0, g0, gw0, bend0), t0, middle, depth + 1, side, ref visited, arc, pair, l, start, along, from, to, found, first)
               && Search(new Piece(f1, fw1, g1, gw1, bend1), middle, t1, depth + 1, side, ref visited, arc, pair, l, start, along, from, to, found, first);
    }

    // The bounds of the offset curve over a piece `span` of the arc's t long: the point (g, f) of the curve moves by the offset
    // along its normal (f', -g') / |(g', f')|, and its slope is the curve's times 1 + offset x curvature
    private Bounds Offset(in Piece piece, Pair pair, double span)
    {
        Bend bend = piece.Bend!;
        Enclosure x = Range(piece.G, piece.Gw, pair.GError), y = Range(piece.F, piece.Fw, pair.FError);
        Enclosure a = Enclosure.Of(bend.A).Widened(pair.BendError), b = Enclosure.Of(bend.B).Widened(pair.BendError);
        Enclosure by = Enclosure.Of(_offset), p = x + (by * Part(b, a)), f = y - (by * Part(a, b));
        Enclosure g = _revolved ? Squared(p) : p;
        Enclosure speed2 = Squared(a) + Squared(b);
        if (!(speed2.Low > 0))
        {
            var any = new Enclosure(double.NegativeInfinity, double.PositiveInfinity);
            return new Bounds(f, g, double.PositiveInfinity, double.PositiveInfinity, any, any, double.PositiveInfinity);
        }

        Enclosure w = Enclosure.Of(piece.Fw).Widened(pair.FwStep), w2 = Squared(w);
        var speed = new Enclosure(Math.BitDecrement(Math.Sqrt(speed2.Low)), Math.BitIncrement(Math.Sqrt(speed2.High)));
        Enclosure a1 = Enclosure.Of(bend.A1).Widened(pair.BendStep), b1 = Enclosure.Of(bend.B1).Widened(pair.BendStep);
        Enclosure stretch = Enclosure.Of(1) + (by * ((a * b1) - (b * a1)) * w2 / (speed2 * speed));
        Enclosure along = stretch * Enclosure.Of(span) / w2, df = b * along, dp = a * along;
        double turned = Math.Abs(_offset) * 4 * pair.BendError / speed.Low, fError = pair.FError + turned, pError = pair.GError + turned;
        return new Bounds(f, g, fError, _revolved ? pError * ((2 * p.Magnitude) + pError) : pError, df, _revolved ? p * dp : dp, (speed * along).Magnitude);

        // a / |(a, b)| over the two ranges: it grows with a, and comes nearer 0 as |b| grows
        static Enclosure Part(Enclosure a, Enclosure b)
        {
            double near = b.ExcludesZero ? Math.Min(Math.Abs(b.Low), Math.Abs(b.High)) : 0, far = b.Magnitude;
            double low = One(a.Low, a.Low < 0 ? near : far, -1), high = One(a.High, a.High > 0 ? near : far, 1);
            return new Enclosure(Math.Max(-1, low), Math.Min(1, high)).Widened(8 * U);
        }

        // at a corner where both are 0 the direction may be any
        static double One(double a, double b, double none)
        {
            double length = Math.Sqrt((a * a) + (b * b));
            return length > 1e-150 ? a / length : none;
        }
    }

    private static (double[], double[]) Halved(double[] c)
    {
        double[] left = new double[c.Length], right = (double[])c.Clone();
        for (int i = 0; i < c.Length; i++)
        {
            left[i] = right[0];
            for (int k = 0; k < c.Length - 1 - i; k++)
            {
                right[k] = 0.5 * (right[k] + right[k + 1]);
            }
        }

        return (left, right);
    }

    // The range of c / w over the piece: each value is a mean of the coefficients' own
    private static Enclosure Range(double[] c, double[] w, double error)
    {
        double low = double.MaxValue, high = double.MinValue;
        for (int i = 0; i < c.Length; i++)
        {
            double v = c[i] / w[i];
            (low, high) = (Math.Min(low, v), Math.Max(high, v));
        }

        return new Enclosure(low, high).Widened(error);
    }

    // The range of (c / w)' over the piece, over the polynomials' degree: ((c - m w)' - (c / w - m) w') / w,
    // m the middle of c / w's range
    private static Enclosure Slope(double[] c, double[] w, Enclosure range, double step, double weightStep)
    {
        double m = 0.5 * (range.Low + range.High), low = double.MaxValue, high = double.MinValue, lowW = double.MaxValue, highW = double.MinValue;
        double least = w[0], most = w[0], before = c[0] - (m * w[0]);
        for (int i = 1; i < c.Length; i++)
        {
            double next = c[i] - (m * w[i]);
            (low, high) = (Math.Min(low, next - before), Math.Max(high, next - before));
            (lowW, highW) = (Math.Min(lowW, w[i] - w[i - 1]), Math.Max(highW, w[i] - w[i - 1]));
            (least, most) = (Math.Min(least, w[i]), Math.Max(most, w[i]));
            before = next;
        }

        Enclosure steps = new Enclosure(low, high).Widened(step + (1e-9 * Math.Max(Math.Abs(low), Math.Abs(high))));
        if (lowW == 0 && highW == 0 && weightStep <= 16 * U * most)
        {
            // weights all alike: only their rounding
            return steps.Widened((range.High - range.Low) * weightStep / least) / new Enclosure(least, most).Widened(weightStep);
        }

        return (steps - ((range - Enclosure.Of(m)) * new Enclosure(lowW, highW).Widened(weightStep))) / new Enclosure(least, most).Widened(weightStep);
    }

    // The value and the slope of c / w at t
    private static (double Value, double Slope) At(double[] c, double[] w, double t)
    {
        (double v, double dv) = Both(c, t);
        (double q, double dq) = Both(w, t);
        return (v / q, (dv - (v / q * dq)) / q);
    }

    // The offset curve's place across the sweep (its distance from the axis, for a revolution, below 0 past it) and its height,
    // or for an extrusion its place across the line, at t of the piece, and their slopes
    private (double P, double Dp, double F, double Df) At(in Piece piece, double span, double t)
    {
        Bend bend = piece.Bend!;
        double w = Both(piece.Fw, t).Value, a = Both(bend.A, t).Value, b = Both(bend.B, t).Value, length = Math.Sqrt((a * a) + (b * b));
        double along = span * (1 + (_offset * ((a * Both(bend.B1, t).Value) - (b * Both(bend.A1, t).Value)) * w * w / (length * length * length))) / (w * w);
        return ((Both(piece.G, t).Value / w) + (_offset * b / length), a * along, (Both(piece.F, t).Value / w) - (_offset * a / length), b * along);
    }

    // A polynomial's value and slope at t, by its Bernstein coefficients
    private static (double Value, double Slope) Both(double[] c, double t)
    {
        int n = c.Length - 1;
        if (n == 0)
        {
            return (c[0], 0);
        }

        Span<double> b = stackalloc double[n + 1];
        c.CopyTo(b);
        for (int k = n; k > 1; k--)
        {
            for (int i = 0; i < k; i++)
            {
                b[i] += t * (b[i + 1] - b[i]);
            }
        }

        return (b[0] + (t * (b[1] - b[0])), n * (b[1] - b[0]));
    }

    // The piece's crossing by Newton's method on the two equations, from its middle: false where it doesn't settle. Both
    // unknowns must: on a line square to the axis the height gives t in a step or two, while w still moves (decision 78005)
    private bool Newton(in Piece piece, double span, in Track l, Enclosure over, double scale, out double t, out double w)
    {
        (t, w) = (0.5, 0.5 * (over.Low + over.High));
        double f0 = Middle(l.F0), f1 = Middle(l.F1), g0 = Middle(l.G0), g1 = Middle(l.G1), g2 = Middle(l.G2), last = double.MaxValue;
        for (int i = 0; i < 20; i++)
        {
            double f, df, g, dg;
            if (piece.Bend is null)
            {
                (f, df) = At(piece.F, piece.Fw, t);
                (g, dg) = At(piece.G, piece.Gw, t);
            }
            else
            {
                (g, dg, f, df) = At(piece, span, t);
                (g, dg) = _revolved ? (g * g, 2 * g * dg) : (g, dg);
            }

            double lineDg = _revolved ? 2 * (g1 + (w * g2)) : g1;
            double offF = f - f0 - (w * f1), offG = g - g0 - (w * (_revolved ? (2 * g1) + (w * g2) : g1));
            double determinant = (f1 * dg) - (lineDg * df);
            if (determinant == 0)
            {
                return false;
            }

            double dt = ((lineDg * offF) - (f1 * offG)) / determinant, dw = ((dg * offF) - (df * offG)) / determinant;
            (t, w) = (t + dt, w + dw);
            if (!(Math.Abs(t) < 4))
            {
                return false;
            }

            // as close as rounding lets it
            double step = Math.Max(Math.Abs(dt), Math.Abs(dw) / scale);
            if (step < 1e-15 || (step < 1e-6 && step >= 0.5 * last))
            {
                return true;
            }

            last = step;
        }

        return false;

        static double Middle(Enclosure x) => 0.5 * (x.Low + x.High);
    }

    // Where the arc is at t, in the sweep's frame
    private static (double X, double Y, double Z) At(Arc arc, double t)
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

    // The surface's parameters where the arc's point at t meets the line's at w
    private (double U, double V) Parameters(double t, double w, Arc arc, in Track l)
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

        if (!_revolved)
        {
            return (Into(parameter, _u0, _u1, _period), l.Oz + (w * l.Dz) - z);
        }

        (x, y) = Across(arc, t, x, y);
        double px = l.Ox + (w * l.Dx), py = l.Oy + (w * l.Dy);
        return (Into(Math.Atan2((x * py) - (y * px), (x * px) + (y * py)), _u0, _u1, 2 * Math.PI), Into(parameter, _v0, _v1, _period));
    }

    // Where the surface of revolution is at t of the arc, across the axis, for the curve's own place there
    private (double X, double Y) Across(Arc arc, double t, double x, double y) => _offset == 0 ? (x, y) : (At(arc.Turned!.Whole, 1, t).P, 0);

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

    // Whether what is left over [t0, t1] and the line's [w.Low, w.High] is off the face, by a thousandth of its sizes at least
    private bool ClearOf(double t0, double t1, double moved, Enclosure w, Arc arc, in Track l)
    {
        double t = 0.5 * (t0 + t1), at = 0.5 * (w.Low + w.High), du = 1e-3 * (_u1 - _u0), dv = 1e-3 * (_v1 - _v0);
        (double u, double v) = Parameters(t, at, arc, l);
        // how far the arc's point and the line's move over them
        double run = 0.5 * (w.High - w.Low);
        if (!_revolved)
        {
            double reach = moved + (Math.Abs(l.Dz) * run) + dv;
            return v - reach > _v1 || v + reach < _v0
                   || (t1 - t0 < 1e-6 && (u < _u0 - du || u > _u1 + du));
        }

        (double x, double y, _) = At(arc, t);
        (x, y) = Across(arc, t, x, y);
        double radius = Math.Sqrt((x * x) + (y * y)), turn = 4 * (moved + (run * Math.Sqrt((l.Dx * l.Dx) + (l.Dy * l.Dy)))) / radius;
        return radius > 0 && t1 - t0 < 1e-6 && turn < 0.1 * du
               && ((u < _u0 - du && u + (2 * Math.PI) > _u1 + du) || (u > _u1 + du && u - (2 * Math.PI) < _u0 - du));
    }

    // The crossing found at t of the arc and w of the line, settled by Newton's method on the surface itself
    private bool Accept(double t, double w0, Arc arc, in Track l, in Point3D start, in Vector3D along, double from, double to,
                        List<RayProof.Crossing> found, int first)
    {
        double length = along.Magnitude, close = 1e-12 * (1 + _size + new Vector3D(start.X, start.Y, start.Z).Magnitude);
        double hair = 1e-7 * (1 + Math.Abs(from) + Math.Abs(to));
        (double u0, double v0) = Parameters(t, w0, arc, l);
        {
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
                    // the crossing it started from, to a rounding, and not another near by, which would stand for it
                    if (!(Math.Abs(w - w0) <= 1e-9 * (1 + Math.Abs(from) + Math.Abs(to)) + (100 * close / (Math.Abs(across) / (normal.Magnitude * length)) / length)))
                    {
                        return false;
                    }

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

            // Not settled, it is passed over only where it is off the face by a thousandth of its range. A turn is told only as
            // far from the axis as w's rounding can't swing it
            if (!settled && (!(u0 < _u0 - (1e-3 * (_u1 - _u0)) || u0 > _u1 + (1e-3 * (_u1 - _u0))) || (_revolved && !FarFromAxis(w0, l, 1e-4 * (_u1 - _u0), from, to))))
            {
                return false;
            }
        }

        return true;
    }

    private static bool FarFromAxis(double w, in Track l, double turn, double from, double to)
    {
        double x = l.Ox + (w * l.Dx), y = l.Oy + (w * l.Dy);
        return Math.Sqrt((x * x) + (y * y)) * turn > 1e-9 * (1 + Math.Abs(from) + Math.Abs(to)) * Math.Sqrt((l.Dx * l.Dx) + (l.Dy * l.Dy));
    }

    // A crossing found on two arcs, at their common end, is added once; two there that go opposite ways are a crease the
    // line may only touch: not settled
    private static bool Add(List<RayProof.Crossing> found, int first, in RayProof.Crossing crossing)
    {
        for (int i = first; i < found.Count; i++)
        {
            if (Math.Abs(found[i].W - crossing.W) <= 1e-9 * (1 + Math.Abs(crossing.W)) && Math.Abs(found[i].U - crossing.U) <= 1e-6 * (1 + Math.Abs(crossing.U))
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
