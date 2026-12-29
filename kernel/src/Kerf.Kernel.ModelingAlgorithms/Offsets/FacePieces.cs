// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// A face as boxes that hold it, of the whole and of its pieces, halved as far as asked: two faces are proved apart where no box of the one meets
/// one of the other (<see cref="IsClearOf"/>), by arithmetic alone.
/// </summary>
/// <remarks>
/// A piece is a rectangle of the surface's parameters. Its box holds every point of the surface there: of a plane, cylinder, cone, ball or ring by
/// the ranges of their formulas, of a free-form one by the poles that bear on the piece, which it lies within the hull of. A
/// piece that none of the face's edges passes through, and whose middle isn't in the face, is no part of it and is passed over: a hole.
/// </remarks>
internal sealed class FacePieces
{
    // How many times a piece is halved at most; how many pairs of pieces two faces are asked by, or how many halvings the two of a pair have had, before
    // their edges are looked at; and how many pairs of pieces in all
    private const int Deepest = 24, BeforeEdges = 60, DeepForEdges = 14, Most = 600;

    // Boxes this far from each other are apart
    private const double Clear = 2e-6;

    private readonly Face _face;
    private readonly FaceSurfaceAdaptor _surface;
    private readonly Patch _patch;
    private readonly Piece _whole;
    private Strokes? _strokes;
    private bool _strokesRead;
    private FClass2d? _classifier;

    private FacePieces(Face face, FaceSurfaceAdaptor surface, Patch patch, in Rectangle whole)
    {
        (_face, _surface, _patch) = (face, surface, patch);
        _whole = new Piece(whole, patch.Box(whole, out double[]? net), net, 0);
    }

    /// <summary>The pieces of a face, or null where its surface isn't one whose pieces have known boxes, or it has no end.</summary>
    internal static FacePieces? Of(Face face)
    {
        var surface = new FaceSurfaceAdaptor(face, false);
        if (Patch.Of(surface) is not { } patch)
        {
            return null;
        }
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        // No further than the surface goes, as CrossingFaces.Side takes it
        if (!surface.IsUPeriodic)
        {
            (u0, u1) = (Math.Max(u0, surface.FirstUParameter()), Math.Min(u1, surface.LastUParameter()));
        }
        if (!surface.IsVPeriodic)
        {
            (v0, v1) = (Math.Max(v0, surface.FirstVParameter()), Math.Min(v1, surface.LastVParameter()));
        }
        var whole = new Rectangle(u0, u1, v0, v1);
        return u1 > u0 && v1 > v0 && Math.Max(Math.Max(Math.Abs(u0), Math.Abs(u1)), Math.Max(Math.Abs(v0), Math.Abs(v1))) < 1e50 && patch.Reaches(whole)
            ? new FacePieces(face, surface, patch, whole) : null;
    }

    /// <summary>Whether the two are proved apart; false where the work allowed doesn't show it. <paramref name="work"/> counts the pairs of pieces asked.</summary>
    internal bool IsClearOf(FacePieces other, ref long work)
    {
        var left = new Stack<(Piece A, Piece B)>();
        left.Push((_whole, other._whole));
        for (int asked = 0; left.TryPop(out (Piece A, Piece B) two); asked++, work++)
        {
            (Piece a, Piece b) = two;
            if (a.Box.IsClearOf(b.Box))
            {
                continue;
            }
            if (asked >= Most)
            {
                return false;
            }
            if ((asked >= BeforeEdges || a.Depth + b.Depth >= DeepForEdges) && (IsOutside(a) || other.IsOutside(b)))
            {
                continue;
            }
            // The larger is halved
            bool first = a.Box.Size >= b.Box.Size;
            if ((first ? a : b).Depth >= Deepest)
            {
                first = !first;
                if ((first ? a : b).Depth >= Deepest)
                {
                    return false;
                }
            }
            if (first)
            {
                Halve(a);
                left.Push((a.Low!, b));
                left.Push((a.High!, b));
            }
            else
            {
                other.Halve(b);
                left.Push((a, b.Low!));
                left.Push((a, b.High!));
            }
        }
        return true;
    }

    private void Halve(Piece piece)
    {
        if (piece.Low is not null)
        {
            return;
        }
        Rectangle at = piece.At;
        bool u = _patch.IsLongerInU(at, piece.Net);
        double middle = u ? _patch.Middle(at.U0, at.U1, true) : _patch.Middle(at.V0, at.V1, false);
        Rectangle low = u ? at with { U1 = middle } : at with { V1 = middle }, high = u ? at with { U0 = middle } : at with { V0 = middle };
        (Bounds lower, Bounds upper) = _patch.Halve(low, high, piece.Net, u, out double[]? first, out double[]? second);
        piece.High = new Piece(high, upper, second, piece.Depth + 1) { Above = piece };
        piece.Low = new Piece(low, lower, first, piece.Depth + 1) { Above = piece };
    }

    // Whether a piece is shown to be no part of the face: none of its edges goes through it, and its middle is outside
    private bool IsOutside(Piece piece)
    {
        if (piece.Through is null)
        {
            if (!_strokesRead)
            {
                (_strokes, _strokesRead) = (Strokes.Of(_face, _surface), true);
            }
            if (_strokes is null)
            {
                return false;
            }
            Piece? above = piece.Above;
            if (above is not null)
            {
                IsOutside(above);
            }
            if (above is { Through.Length: 0 })
            {
                (piece.Through, piece.Outside) = ([], above.Outside);
            }
            else
            {
                piece.Through = _strokes.Through(piece.At, above?.Through);
                if (piece.Through.Length == 0)
                {
                    // As CrossingFaces.Side asks it
                    _classifier ??= new FClass2d(_face, Math.Max(_surface.UResolution(Tolerances.Linear), _surface.VResolution(Tolerances.Linear)));
                    piece.Outside = _classifier.Perform(new Point2D(0.5 * (piece.At.U0 + piece.At.U1), 0.5 * (piece.At.V0 + piece.At.V1))) == Containment.Out;
                }
            }
        }
        return piece.Outside;
    }

    private sealed class Piece(in Rectangle at, in Bounds box, double[]? net, int depth)
    {
        // Of a free-form surface, its own poles, where no knot is inside it
        internal double[]? Net { get; } = net;
        internal Rectangle At { get; } = at;
        internal Bounds Box { get; } = box;
        internal int Depth { get; } = depth;
        internal Piece? Above { get; init; }
        internal Piece? Low { get; set; }
        internal Piece? High { get; set; }

        // The strokes of the face's edges that may go through it, once asked, and whether it is no part of the face
        internal int[]? Through { get; set; }
        internal bool Outside { get; set; }
    }

    /// <summary>A rectangle of parameters.</summary>
    internal readonly record struct Rectangle(double U0, double U1, double V0, double V1);

    /// <summary>The least and the most of something.</summary>
    internal readonly record struct Span(double Low, double High)
    {
        internal static Span Of(double a, double b) => a < b ? new Span(a, b) : new Span(b, a);

        internal double Length => High - Low;

        public static Span operator +(in Span a, in Span b) => new(a.Low + b.Low, a.High + b.High);

        public static Span operator +(in Span a, double b) => new(a.Low + b, a.High + b);

        public static Span operator *(double k, in Span a) => k < 0 ? new Span(k * a.High, k * a.Low) : new Span(k * a.Low, k * a.High);

        public static Span operator *(in Span a, in Span b)
        {
            double p = a.Low * b.Low, q = a.Low * b.High, r = a.High * b.Low, s = a.High * b.High;
            return new Span(Math.Min(Math.Min(p, q), Math.Min(r, s)), Math.Max(Math.Max(p, q), Math.Max(r, s)));
        }

        /// <summary>What a cos t + b sin t takes between two angles.</summary>
        internal static Span Wave(double a, double b, double from, double to)
        {
            (double s0, double c0) = Math.SinCos(from);
            (double s1, double c1) = Math.SinCos(to);
            double most = Math.Sqrt(a * a + b * b), x = a * c0 + b * s0, y = a * c1 + b * s1, peak = Math.Atan2(b, a);
            return new Span(Turned(peak + Math.PI) ? -most : Math.Min(x, y), Turned(peak) ? most : Math.Max(x, y));

            // Whether an angle, or one whole turns from it, lies between
            bool Turned(double angle) => angle + 2 * Math.PI * Math.Ceiling((from - angle) / (2 * Math.PI) - 1e-12) <= to + 1e-12;
        }
    }

    /// <summary>A box in space.</summary>
    internal readonly record struct Bounds(Span X, Span Y, Span Z)
    {
        internal static Bounds None { get; } = new(new Span(double.PositiveInfinity, double.NegativeInfinity), new Span(double.PositiveInfinity, double.NegativeInfinity),
                                                   new Span(double.PositiveInfinity, double.NegativeInfinity));

        internal double Size => X.Length + Y.Length + Z.Length;

        internal Bounds With(double x, double y, double z) =>
            new(new Span(Math.Min(X.Low, x), Math.Max(X.High, x)), new Span(Math.Min(Y.Low, y), Math.Max(Y.High, y)), new Span(Math.Min(Z.Low, z), Math.Max(Z.High, z)));

        internal bool IsClearOf(in Bounds other) =>
            X.Low > other.X.High + Clear || other.X.Low > X.High + Clear || Y.Low > other.Y.High + Clear || other.Y.Low > Y.High + Clear
            || Z.Low > other.Z.High + Clear || other.Z.Low > Z.High + Clear;
    }

    /// <summary>A curve in space or, at height 0, in a face's parameters, with a box that holds each stretch of it.</summary>
    internal abstract class Course
    {
        internal abstract Bounds Box(double from, double to);

        /// <summary>Whether it is known all the way between two parameters.</summary>
        internal virtual bool Reaches(double from, double to) => true;

        /// <summary>Where it is best divided between two parameters.</summary>
        internal abstract IEnumerable<double> Divisions(double from, double to);

        /// <summary>Where a stretch is best halved.</summary>
        internal virtual double Middle(double from, double to) => 0.5 * (from + to);

        internal virtual bool IsStraight => false;

        internal static Course? Of(CurveAdaptorBase curve)
        {
            switch (curve.GetType())
            {
                case CurveKind.Line:
                    Line3D line = curve.Line();
                    return new Straight(new Vector3D(line.Origin.X, line.Origin.Y, line.Origin.Z), new Vector3D(line.Direction));
                case CurveKind.Circle:
                    Circle3D circle = curve.Circle();
                    return new Round(new Vector3D(circle.Origin.X, circle.Origin.Y, circle.Origin.Z), circle.Radius * new Vector3D(circle.XAxis.Direction), circle.Radius * new Vector3D(circle.YAxis.Direction));
                case CurveKind.Ellipse:
                    Ellipse3D oval = curve.Ellipse();
                    return new Round(new Vector3D(oval.Origin.X, oval.Origin.Y, oval.Origin.Z), oval.MajorRadius * new Vector3D(oval.XAxis.Direction), oval.MinorRadius * new Vector3D(oval.YAxis.Direction));
                case CurveKind.BSplineCurve:
                    BSplineCurve3D spline = curve.BSpline();
                    spline = spline.IsPeriodic ? spline.WithNonPeriodic() : spline;
                    return new Poled(Homogeneous(spline.ControlPoints.Select(static p => new Vector3D(p.X, p.Y, p.Z)), spline.IsRational ? spline.Weights : null), [.. spline.KnotSequence], spline.Degree);
                case CurveKind.BezierCurve:
                    BezierCurve3D bezier = curve.Bezier();
                    return new Poled(Homogeneous(bezier.ControlPoints.Select(static p => new Vector3D(p.X, p.Y, p.Z)), bezier.IsRational ? bezier.Weights : null), [.. bezier.KnotSequence], bezier.Degree);
                default:
                    return null;
            }
        }

        internal static Course? Of(CurveAdaptor2D curve)
        {
            switch (curve.GetType())
            {
                case CurveKind.Line:
                    Line2D line = curve.Line();
                    return new Straight(Flat(line.Origin.X, line.Origin.Y), Flat(line.Direction.X, line.Direction.Y));
                case CurveKind.Circle:
                    Circle2D circle = curve.Circle();
                    return new Round(Flat(circle.Origin.X, circle.Origin.Y), circle.Radius * Flat(circle.XAxis.Direction.X, circle.XAxis.Direction.Y), circle.Radius * Flat(circle.YAxis.Direction.X, circle.YAxis.Direction.Y));
                case CurveKind.Ellipse:
                    Ellipse2D oval = curve.Ellipse();
                    return new Round(Flat(oval.Origin.X, oval.Origin.Y), oval.MajorRadius * Flat(oval.XAxis.Direction.X, oval.XAxis.Direction.Y), oval.MinorRadius * Flat(oval.YAxis.Direction.X, oval.YAxis.Direction.Y));
                case CurveKind.BSplineCurve:
                    BSplineCurve2D spline = curve.BSpline();
                    spline = spline.IsPeriodic ? spline.WithNonPeriodic() : spline;
                    return new Poled(Homogeneous(spline.ControlPoints.Select(static p => Flat(p.X, p.Y)), spline.IsRational ? spline.Weights : null), [.. spline.KnotSequence], spline.Degree);
                case CurveKind.BezierCurve:
                    BezierCurve2D bezier = curve.Bezier();
                    return new Poled(Homogeneous(bezier.ControlPoints.Select(static p => Flat(p.X, p.Y)), bezier.IsRational ? bezier.Weights : null), [.. bezier.KnotSequence], bezier.Degree);
                default:
                    return null;
            }
        }

        private static Vector3D Flat(double x, double y) => new(x, y, 0);

        // Each pole times its weight, and the weight
        private static double[] Homogeneous(IEnumerable<Vector3D> poles, IReadOnlyList<double>? weights) =>
            [.. poles.SelectMany((p, i) => weights?[i] is { } w ? new[] { w * p.X, w * p.Y, w * p.Z, w } : [p.X, p.Y, p.Z, 1])];
    }

    private sealed class Straight(Vector3D start, Vector3D along) : Course
    {
        internal override bool IsStraight => true;

        internal override Bounds Box(double from, double to) => new(Span.Of(start.X + from * along.X, start.X + to * along.X), Span.Of(start.Y + from * along.Y, start.Y + to * along.Y),
                                                                    Span.Of(start.Z + from * along.Z, start.Z + to * along.Z));

        internal override IEnumerable<double> Divisions(double from, double to) => [];
    }

    // A circle or an ellipse: its middle, and its two half axes
    private sealed class Round(Vector3D middle, Vector3D one, Vector3D two) : Course
    {
        internal override Bounds Box(double from, double to) =>
            new(Span.Wave(one.X, two.X, from, to) + middle.X, Span.Wave(one.Y, two.Y, from, to) + middle.Y, Span.Wave(one.Z, two.Z, from, to) + middle.Z);

        internal override IEnumerable<double> Divisions(double from, double to)
        {
            int n = (int)Math.Min(64, Math.Ceiling((to - from) / (Math.PI / 12)));
            for (int i = 1; i < n; i++)
            {
                yield return from + (to - from) * i / n;
            }
        }
    }

    // A Bézier or B-spline curve, its poles by fours: each stretch lies within the hull of the poles that bear on it, or of its own where no knot is inside it
    private sealed class Poled(double[] poles, double[] knots, int degree) : Course
    {
        internal override bool Reaches(double from, double to) => Within(knots, degree, from, to) && 4 * (knots.Length - degree - 1) == poles.Length;

        internal override Bounds Box(double from, double to)
        {
            (int first, int last) = Bearing(knots, degree, from, to);
            return Hull(last - first == degree ? Own(poles, 1, knots, degree, first, from, to) : poles.AsSpan(4 * first, 4 * (last - first + 1)));
        }

        internal override double Middle(double from, double to) => Knot(knots, from, to);

        internal override IEnumerable<double> Divisions(double from, double to)
        {
            double before = from;
            foreach (double knot in knots.Distinct().Where(k => k > from && k < to).Append(to))
            {
                for (int i = 1; i < 4; i++)
                {
                    yield return before + (knot - before) * i / 4;
                }
                if (knot < to)
                {
                    yield return knot;
                }
                before = knot;
            }
        }
    }

    // The poles that bear on a stretch between two parameters: the i-th does from its knot to the one the degree and one more on
    private static (int First, int Last) Bearing(double[] knots, int degree, double from, double to)
    {
        int first = 0, last = knots.Length - degree - 2;
        while (first < last && knots[first + degree + 1] <= from)
        {
            first++;
        }
        while (last > first && knots[last] >= to)
        {
            last--;
        }
        return (first, last);
    }

    // Whether a stretch is one the knots reach over, but for rounding
    private static bool Within(double[] knots, int degree, double from, double to)
    {
        double least = knots[degree], most = knots[^(degree + 1)], close = 1e-9 * (most - least);
        return from >= least - close && to <= most + close;
    }

    // The knot inside a stretch nearest its middle, or the middle where there is none
    private static double Knot(double[] knots, double from, double to)
    {
        double middle = 0.5 * (from + to), best = double.PositiveInfinity, close = 1e-9 * (to - from);
        foreach (double knot in knots)
        {
            if (knot > from + close && knot < to - close && Math.Abs(knot - middle) < Math.Abs(best - middle))
            {
                best = knot;
            }
        }
        return double.IsInfinity(best) ? middle : best;
    }

    // The box of the points of homogeneous poles
    private static Bounds Hull(ReadOnlySpan<double> poles)
    {
        Bounds box = Bounds.None;
        for (int i = 0; i < poles.Length; i += 4)
        {
            double w = poles[i + 3];
            box = box.With(poles[i] / w, poles[i + 1] / w, poles[i + 2] / w);
        }
        return box;
    }

    // The poles of a stretch with no knot inside it, as of a curve by itself, for each of several curves side by side: pole i of curve c is at 4 (i count + c)
    // of both. The j-th is what the curve's own symmetric form takes at the stretch's end j times and at its start the rest (de Boor's steps, each at one of them)
    private static double[] Own(double[] poles, int count, double[] knots, int degree, int first, double from, double to)
    {
        int row = 4 * count;
        double[] own = new double[(degree + 1) * row], work = new double[(degree + 1) * row];
        for (int j = 0; j <= degree; j++)
        {
            Array.Copy(poles, first * row, work, 0, work.Length);
            for (int step = 1; step <= degree; step++)
            {
                double at = step <= degree - j ? from : to;
                for (int i = degree; i >= step; i--)
                {
                    double start = knots[first + i], end = knots[first + i + degree - step + 1], share = (at - start) / (end - start);
                    for (int k = 0; k < row; k++)
                    {
                        work[i * row + k] = (1 - share) * work[(i - 1) * row + k] + share * work[i * row + k];
                    }
                }
            }
            Array.Copy(work, degree * row, own, j * row, row);
        }
        return own;
    }

    /// <summary>A face's surface, with a box that holds each rectangle of it.</summary>
    internal abstract class Patch
    {
        /// <summary>A box of a rectangle, and its own poles where the surface has poles and no knot inside it.</summary>
        internal abstract Bounds Box(in Rectangle at, out double[]? net);

        /// <summary>The boxes of the two halves of a piece.</summary>
        internal virtual (Bounds Low, Bounds High) Halve(in Rectangle low, in Rectangle high, double[]? net, bool inU, out double[]? lowNet, out double[]? highNet) =>
            (Box(low, out lowNet), Box(high, out highNet));

        /// <summary>Which way a rectangle is longer on the surface, about.</summary>
        internal abstract bool IsLongerInU(in Rectangle at, double[]? net);

        internal virtual double Middle(double from, double to, bool inU) => 0.5 * (from + to);

        internal virtual bool Reaches(in Rectangle whole) => true;

        internal static Patch? Of(FaceSurfaceAdaptor surface)
        {
            switch (surface.GetType())
            {
                case SurfaceKind.Plane:
                    Plane3D plane = surface.Plane();
                    return new Turned(plane.CoordinateSystem, SurfaceKind.Plane, 0, 0, 0);
                case SurfaceKind.Cylinder:
                    Cylinder3D cylinder = surface.Cylinder();
                    return new Turned(cylinder.CoordinateSystem, SurfaceKind.Cylinder, cylinder.Radius, 0, 0);
                case SurfaceKind.Cone:
                    Cone3D cone = surface.Cone();
                    (double sin, double cos) = Math.SinCos(cone.SemiAngle.Radians);
                    return new Turned(cone.CoordinateSystem, SurfaceKind.Cone, cone.ReferenceRadius, sin, cos);
                case SurfaceKind.Sphere:
                    Sphere3D ball = surface.Sphere();
                    return new Turned(ball.CoordinateSystem, SurfaceKind.Torus, 0, ball.Radius, 0);
                case SurfaceKind.Torus:
                    Torus3D ring = surface.Torus();
                    return new Turned(ring.CoordinateSystem, SurfaceKind.Torus, ring.MajorRadius, ring.MinorRadius, 0);
                case SurfaceKind.SurfaceOfExtrusion:
                    return Course.Of(surface.BasisCurve()) is { } drawn ? new Drawn(drawn, new Vector3D(surface.Direction())) : null;
                case SurfaceKind.BSplineSurface:
                    BSplineSurface spline = surface.BSpline();
                    spline = spline.IsUPeriodic ? spline.WithUNonPeriodic() : spline;
                    spline = spline.IsVPeriodic ? spline.WithVNonPeriodic() : spline;
                    return new Netted(spline.InternalPoles(), spline.InternalWeights(), spline.UDegree, spline.VDegree, [.. spline.UKnotSequence], [.. spline.VKnotSequence]);
                case SurfaceKind.BezierSurface:
                    BezierSurface bezier = surface.Bezier();
                    return new Netted(bezier.InternalPoles(), bezier.InternalWeights(), bezier.UDegree, bezier.VDegree, [.. bezier.UKnotSequence], [.. bezier.VKnotSequence]);
                default:
                    return null;
            }
        }
    }

    // A plane; or what a line or an arc sweeps round the axis: at radius a + b v and height c v (a cylinder's and a cone's), or a + b cos v and b sin v
    private sealed class Turned : Patch
    {
        private readonly SurfaceKind _kind;
        private readonly double _a, _b, _c;
        private readonly Vector3D _origin, _x, _y, _z;

        internal Turned(in CoordinateSystem at, SurfaceKind kind, double a, double b, double c)
        {
            (_kind, _a, _b, _c) = (kind, a, b, c);
            (_origin, _x, _y, _z) = (new Vector3D(at.Origin.X, at.Origin.Y, at.Origin.Z), new Vector3D(at.XDirection), new Vector3D(at.YDirection), new Vector3D(at.ZDirection));
        }

        internal override bool IsLongerInU(in Rectangle at, double[]? net)
        {
            (double u, double v) = (at.U1 - at.U0, at.V1 - at.V0);
            return _kind switch
            {
                SurfaceKind.Plane => u >= v,
                SurfaceKind.Torus => (_a + _b) * u >= _b * v,
                _ => Math.Max(Math.Abs(_a + _b * at.V0), Math.Abs(_a + _b * at.V1)) * u >= v,
            };
        }

        internal override Bounds Box(in Rectangle at, out double[]? net)
        {
            net = null;
            var v = new Span(at.V0, at.V1);
            if (_kind == SurfaceKind.Plane)
            {
                var u = new Span(at.U0, at.U1);
                return new Bounds(_x.X * u + _y.X * v + _origin.X, _x.Y * u + _y.Y * v + _origin.Y, _x.Z * u + _y.Z * v + _origin.Z);
            }
            Span radius, height;
            if (_kind == SurfaceKind.Torus)
            {
                (radius, height) = (Span.Wave(_b, 0, at.V0, at.V1) + _a, Span.Wave(0, _b, at.V0, at.V1));
            }
            else
            {
                (radius, height) = (_b * v + _a, (_kind == SurfaceKind.Cone ? _c : 1) * v);
            }
            return new Bounds(radius * Span.Wave(_x.X, _y.X, at.U0, at.U1) + _z.X * height + _origin.X,
                              radius * Span.Wave(_x.Y, _y.Y, at.U0, at.U1) + _z.Y * height + _origin.Y,
                              radius * Span.Wave(_x.Z, _y.Z, at.U0, at.U1) + _z.Z * height + _origin.Z);
        }
    }

    // What a curve draws, moved straight
    private sealed class Drawn(Course course, Vector3D way) : Patch
    {
        internal override bool Reaches(in Rectangle whole) => course.Reaches(whole.U0, whole.U1);

        internal override bool IsLongerInU(in Rectangle at, double[]? net) => course.Box(at.U0, at.U1).Size >= at.V1 - at.V0;

        internal override double Middle(double from, double to, bool inU) => inU ? course.Middle(from, to) : 0.5 * (from + to);

        internal override Bounds Box(in Rectangle at, out double[]? net)
        {
            net = null;
            var v = new Span(at.V0, at.V1);
            Bounds drawn = course.Box(at.U0, at.U1);
            return new Bounds(drawn.X + way.X * v, drawn.Y + way.Y * v, drawn.Z + way.Z * v);
        }
    }

    // A Bézier or B-spline surface: each rectangle lies within the hull of the poles that bear on it, or of its own where no knot is inside it
    private sealed class Netted : Patch
    {
        private readonly int _uDegree, _vDegree, _vPoles;
        private readonly double[] _uKnots, _vKnots;

        // By fours, each times its weight and the weight: those of one place in u beside each other
        private readonly double[] _poles;

        internal Netted(NCollection_Array2<Point3D> poles, NCollection_Array2<double>? weights, int uDegree, int vDegree, double[] uKnots, double[] vKnots)
        {
            (_uDegree, _vDegree, _uKnots, _vKnots, _vPoles) = (uDegree, vDegree, uKnots, vKnots, poles.RowLength());
            _poles = new double[4 * poles.Length()];
            int at = 0;
            for (int i = poles.LowerRow(); i <= poles.UpperRow(); i++)
            {
                for (int j = poles.LowerCol(); j <= poles.UpperCol(); j++)
                {
                    Point3D p = poles.Value(i, j);
                    double w = weights?.Value(i, j) ?? 1;
                    (_poles[at++], _poles[at++], _poles[at++], _poles[at++]) = (w * p.X, w * p.Y, w * p.Z, w);
                }
            }
        }

        internal override bool Reaches(in Rectangle whole) =>
            4 * (_uKnots.Length - _uDegree - 1) * _vPoles == _poles.Length && _vKnots.Length == _vPoles + _vDegree + 1
            && Within(_uKnots, _uDegree, whole.U0, whole.U1) && Within(_vKnots, _vDegree, whole.V0, whole.V1);

        internal override double Middle(double from, double to, bool inU) => Knot(inU ? _uKnots : _vKnots, from, to);

        internal override bool IsLongerInU(in Rectangle at, double[]? net)
        {
            (int i0, int i1) = net is null ? Bearing(_uKnots, _uDegree, at.U0, at.U1) : (0, _uDegree);
            (int j0, int j1) = net is null ? Bearing(_vKnots, _vDegree, at.V0, at.V1) : (0, _vDegree);
            (double[] poles, int row) = net is null ? (_poles, _vPoles) : (net, _vDegree + 1);
            // Along the middle of each way: a side may be drawn together into a point
            (double u, double v) = (0, 0);
            int middle = (i0 + i1) / 2, half = (j0 + j1) / 2;
            for (int i = i0; i < i1; i++)
            {
                u += Far(i * row + half, (i + 1) * row + half);
            }
            for (int j = j0; j < j1; j++)
            {
                v += Far(middle * row + j, middle * row + j + 1);
            }
            return u >= v;

            double Far(int a, int b)
            {
                double p = poles[4 * a + 3], q = poles[4 * b + 3];
                return Math.Abs(poles[4 * a] / p - poles[4 * b] / q) + Math.Abs(poles[4 * a + 1] / p - poles[4 * b + 1] / q) + Math.Abs(poles[4 * a + 2] / p - poles[4 * b + 2] / q);
            }
        }

        internal override Bounds Box(in Rectangle at, out double[]? net)
        {
            net = null;
            (int i0, int i1) = Bearing(_uKnots, _uDegree, at.U0, at.U1);
            (int j0, int j1) = Bearing(_vKnots, _vDegree, at.V0, at.V1);
            if (i1 - i0 == _uDegree && j1 - j0 == _vDegree)
            {
                double[] across = Turned(Own(_poles, _vPoles, _uKnots, _uDegree, i0, at.U0, at.U1), _uDegree + 1, _vPoles);
                net = Turned(Own(across, _uDegree + 1, _vKnots, _vDegree, j0, at.V0, at.V1), _vDegree + 1, _uDegree + 1);
                return Hull(net);
            }
            Bounds box = Bounds.None;
            for (int i = i0; i <= i1; i++)
            {
                Bounds row = Hull(_poles.AsSpan(4 * (i * _vPoles + j0), 4 * (j1 - j0 + 1)));
                box = box.With(row.X.Low, row.Y.Low, row.Z.Low).With(row.X.High, row.Y.High, row.Z.High);
            }
            return box;
        }

        // Of a piece with its own poles, theirs by halving (de Casteljau)
        internal override (Bounds Low, Bounds High) Halve(in Rectangle low, in Rectangle high, double[]? net, bool inU, out double[]? lowNet, out double[]? highNet)
        {
            if (net is null)
            {
                return base.Halve(low, high, net, inU, out lowNet, out highNet);
            }
            (int degree, int step, int others, int between) = inU ? (_uDegree, 4 * (_vDegree + 1), _vDegree + 1, 4) : (_vDegree, 4, _uDegree + 1, 4 * (_vDegree + 1));
            (lowNet, highNet) = (new double[net.Length], (double[])net.Clone());
            for (int other = 0; other < others; other++)
            {
                for (int k = 0; k < 4; k++)
                {
                    int at = other * between + k;
                    lowNet[at] = highNet[at];
                    for (int round = 1; round <= degree; round++)
                    {
                        for (int i = 0; i <= degree - round; i++)
                        {
                            highNet[at + i * step] = 0.5 * (highNet[at + i * step] + highNet[at + (i + 1) * step]);
                        }
                        lowNet[at + round * step] = highNet[at];
                    }
                }
            }
            return (Hull(lowNet), Hull(highNet));
        }

        // Rows for columns
        private static double[] Turned(double[] poles, int rows, int columns)
        {
            double[] turned = new double[poles.Length];
            for (int i = 0; i < rows; i++)
            {
                for (int j = 0; j < columns; j++)
                {
                    Array.Copy(poles, 4 * (i * columns + j), turned, 4 * (j * rows + i), 4);
                }
            }
            return turned;
        }
    }

    /// <summary>A face's edges in its parameters, each as straight strokes or as boxes that hold it.</summary>
    internal sealed class Strokes
    {
        // A straight one from its first corner to its other, or a box; and how far off the edge may be
        private readonly record struct Stroke(double X0, double Y0, double X1, double Y1, bool IsStraight, double Loose);

        private readonly List<Stroke> _all = [];

        internal static Strokes? Of(Face face, FaceSurfaceAdaptor surface)
        {
            var strokes = new Strokes();
            bool flat = surface.GetType() == SurfaceKind.Plane;
            for (var edges = new Explorer(face.Oriented(Orientation.Forward), ShapeKind.Edge); edges.More(); edges.Next())
            {
                var edge = (Edge)edges.Current();
                if (Tool.CurveOnSurface(edge, (Face)face.Oriented(Orientation.Forward), out double from, out double to) is not { } curve || !(Math.Max(Math.Abs(from), Math.Abs(to)) < 1e50) || !(to > from)
                    || Course.Of(new CurveAdaptor2D(curve, from, to)) is not { } course || !course.Reaches(from, to))
                {
                    return null;
                }
                // A plane's parameters are lengths, and its edge may be only as near them as it is loose; in the others' a classifier asks the curves themselves
                double loose = flat ? Tool.Tolerance(edge) : 0;
                if (course.IsStraight)
                {
                    curve.D0(from, out Point2D a);
                    curve.D0(to, out Point2D b);
                    strokes._all.Add(new Stroke(a.X, a.Y, b.X, b.Y, true, loose));
                    continue;
                }
                double before = from;
                foreach (double at in course.Divisions(from, to).Append(to))
                {
                    Bounds box = course.Box(before, at);
                    strokes._all.Add(new Stroke(box.X.Low, box.Y.Low, box.X.High, box.Y.High, false, loose));
                    before = at;
                }
            }
            return strokes._all.Count == 0 ? null : strokes;
        }

        /// <summary>Which of them may go through a rectangle, of all or of those that go through one it is in.</summary>
        internal int[] Through(in Rectangle at, int[]? within)
        {
            var found = new List<int>();
            for (int k = 0; k < (within?.Length ?? _all.Count); k++)
            {
                int i = within?[k] ?? k;
                Stroke s = _all[i];
                double du = s.Loose + 1e-6 * (at.U1 - at.U0) + 1e-9, dv = s.Loose + 1e-6 * (at.V1 - at.V0) + 1e-9;
                if (Meets(s, at.U0 - du, at.U1 + du, at.V0 - dv, at.V1 + dv))
                {
                    found.Add(i);
                }
            }
            return [.. found];
        }

        private static bool Meets(in Stroke s, double u0, double u1, double v0, double v1)
        {
            if (Math.Max(s.X0, s.X1) < u0 || Math.Min(s.X0, s.X1) > u1 || Math.Max(s.Y0, s.Y1) < v0 || Math.Min(s.Y0, s.Y1) > v1)
            {
                return false;
            }
            if (!s.IsStraight)
            {
                return true;
            }
            // Every corner of the rectangle on one side of the line: apart
            double dx = s.X1 - s.X0, dy = s.Y1 - s.Y0;
            double a = dx * (v0 - s.Y0) - dy * (u0 - s.X0), b = dx * (v0 - s.Y0) - dy * (u1 - s.X0), c = dx * (v1 - s.Y0) - dy * (u0 - s.X0), d = dx * (v1 - s.Y0) - dy * (u1 - s.X0);
            return !(a > 0 && b > 0 && c > 0 && d > 0) && !(a < 0 && b < 0 && c < 0 && d < 0);
        }
    }
}
