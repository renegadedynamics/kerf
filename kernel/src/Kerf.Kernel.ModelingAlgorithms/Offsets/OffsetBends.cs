// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;

namespace Kerf.Offsets;

/// <summary>
/// Where a surface or a curve bends tighter than a distance, found so that no bend can be missed (decision 87501): each
/// polynomial span is a net of poles, whose hull holds the span and whose differences' hulls hold its derivatives, so they
/// bound how sharply it can bend. A span the bound doesn't clear is halved, until it is cleared, is found to bend, or is too
/// small, which is said rather than passed over.
/// </summary>
/// <remarks>
/// <b>What clears a span:</b> I − s·II, of the surface's two forms and the signed distance s along its normal, is positive all over
/// it: the moved surface nowhere turns back. It is allowed a hundredth (<see cref="Slack"/>), as a fold where the bend is
/// no tighter than that has a depth of its square, less than the engine's own fit. An offset surface is asked by the surface
/// it is offset from, moved by both. An extruded surface is asked by its profile, and a turned one by its meridian and its circles.
/// </remarks>
internal static class OffsetBends
{
    /// <summary>How much tighter than the distance a cleared span could bend, as a part of it.</summary>
    internal const double Slack = 0.01;

    // Cells looked at of one face, past which the answer is that it couldn't be told
    private const int MostCells = 40000;

    // Times as many where no fold was found among the first: a face that bends a little less than the distance all along, as a
    // rounding moved by 0.98 of its radius, takes most
    private const int Further = 4;

    // The smallest cell, beside the distance
    private const double Floor = 1e-3;

    /// <summary>A place that bends tighter than the distance, or near it: the middle of a cell, and half its sides.</summary>
    internal readonly record struct Place(double U, double V, double HalfU, double HalfV);

    /// <summary>The places of a surface where it may bend tighter than <paramref name="signed"/>, along its own normal (that of its
    /// parameters), and whether that is all of them: false where the surface isn't one whose bends can be bounded, or a cell
    /// couldn't be told. An extruded or a turned surface is asked along one parameter alone, the other the middle of its box.</summary>
    internal static (List<Place> Places, bool All) Of(Surface surface, double u0, double u1, double v0, double v1, double signed,
                                                      Func<double, double, bool> inside, Func<double, double, (Point3D At, Vector3D Moved)?> evaluate, CancellationToken cancellationToken)
    {
        var places = new List<Place>();
        double moved = Math.Abs(signed);
        while (true)
        {
            if (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }
            else if (surface is OffsetSurface offset)
            {
                signed += offset.Offset;
                surface = offset.BasisSurface;
            }
            else
            {
                break;
            }
        }
        if (surface is PlaneSurface || signed == 0)
        {
            return (places, true);
        }
        // Of an offset surface it is its own bend, not its basis's, that may pass by so much: d κ − 1 is |s| / d times s κ' − 1
        double slack = Slack * Math.Min(1, moved / Math.Abs(signed));
        try
        {
            switch (surface)
            {
                case ExtrusionSurface extruded:
                {
                    Vector3D z = Of(extruded.Direction);
                    var (x, y) = Across(z);
                    double v = (v0 + v1) / 2;
                    bool all = Profile(extruded.BasisCurve, u0, u1, p => (p.Dot(x), p.Dot(y)), signed, slack, turned: false, cancellationToken) is { } bends
                               && Add(bends.Bends, bends.All, u => (u, v), alongU: true);
                    return (places, all);
                }
                case RevolutionSurface turned when Meridian(turned, v0, v1) is { } plane:
                {
                    double u = (u0 + u1) / 2;
                    bool all = Profile(turned.BasisCurve, v0, v1, plane, signed, slack, turned: true, cancellationToken) is { } bends
                               && Add(bends.Bends, bends.All, v => (u, v), alongU: false);
                    return (places, all);
                }
                case BezierSurface or BSplineSurface:
                    return (places, Patches(GeomConvert.SurfaceToBSplineSurface(surface), u0, u1, v0, v1, signed, slack, inside, evaluate, places, cancellationToken));
                default:
                    return (places, false);
            }
        }
        catch (Exception e) when (e is DomainErrorException or ConstructionErrorException or OutOfRangeException)
        {
            return (places, false);
        }

        bool Add(List<(double At, double Half)> bends, bool all, Func<double, (double U, double V)> at, bool alongU)
        {
            foreach (var (t, half) in bends)
            {
                var (u, v) = at(t);
                places.Add(alongU ? new Place(u, v, half, 0) : new Place(u, v, 0, half));
            }
            return all;
        }
    }

    /// <summary>Parameters of a curve near enough to each other, wherever it bends tighter than the distance, that it turns little
    /// between them; null where its bends can't be bounded.</summary>
    internal static List<double>? Along(Curve3D curve, double from, double to, double distance, CancellationToken cancellationToken)
    {
        try
        {
            if (Arcs(curve, from, to) is not { } arcs)
            {
                return null;
            }
            var at = new List<double>();
            int left = MostCells;
            var cells = new Stack<Cell>(arcs.Select(static a => a));
            while (cells.TryPop(out Cell? cell))
            {
                Cancellation.ThrowIfRequested(cancellationToken);
                if (--left < 0)
                {
                    return null;
                }
                var (cleared, turn, _) = cell.Bend3D(distance);
                if (cleared)
                {
                    continue;
                }
                if (turn < 0.2 || cell.Half <= 1e-9 * (to - from))
                {
                    at.Add(cell.ParameterOf(curve, 0));
                    at.Add(cell.ParameterOf(curve, 0.5));
                    at.Add(cell.ParameterOf(curve, 1));
                    continue;
                }
                var (one, two) = cell.Halved();
                cells.Push(two);
                cells.Push(one);
            }
            return at;
        }
        catch (Exception e) when (e is DomainErrorException or ConstructionErrorException or OutOfRangeException)
        {
            return null;
        }
    }

    private static Vector3D Of(Point3D p) => new(p.X, p.Y, p.Z);

    private static Vector3D Of(Direction3D d) => new(d.X, d.Y, d.Z);

    private static (Vector3D X, Vector3D Y) Across(Vector3D z)
    {
        Vector3D least = Math.Abs(z.X) <= Math.Abs(z.Y) && Math.Abs(z.X) <= Math.Abs(z.Z) ? Vector3D.UnitX : Math.Abs(z.Y) <= Math.Abs(z.Z) ? Vector3D.UnitY : Vector3D.UnitZ;
        Vector3D x = least.Cross(z);
        x *= 1 / x.Magnitude;
        return (x, z.Cross(x));
    }

    // The plane of a turned surface's curve through its axis, as the distance from the axis and the height; null where the curve isn't in one
    private static Func<Vector3D, (double, double)>? Meridian(RevolutionSurface turned, double from, double to)
    {
        Vector3D z = Of(turned.Direction), centre = Of(turned.Axis.Origin);
        Vector3D furthest = default;
        for (int k = 0; k <= 32; k++)
        {
            Vector3D off = Of(turned.BasisCurve.Value(from + (to - from) * k / 32)) - centre;
            off -= z * off.Dot(z);
            if (off.Magnitude > furthest.Magnitude)
            {
                furthest = off;
            }
        }
        if (!(furthest.Magnitude > 1e-9))
        {
            return null;
        }
        Vector3D x = furthest * (1 / furthest.Magnitude), y = z.Cross(x);
        for (int k = 0; k <= 32; k++)
        {
            Vector3D off = Of(turned.BasisCurve.Value(from + (to - from) * k / 32)) - centre;
            if (Math.Abs(off.Dot(y)) > 1e-7 + 1e-9 * furthest.Magnitude || off.Dot(x) < -1e-7)
            {
                return null;
            }
        }
        return p => ((p - centre).Dot(x), (p - centre).Dot(z));
    }

    // A curve's spans between two parameters, each a net of poles; null for a curve that isn't polynomial or rational
    private static List<Cell>? Arcs(Curve3D curve, double from, double to)
    {
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        if (curve is LineCurve3D)
        {
            return [];
        }
        if (curve is not (BSplineCurve3D or BezierCurve3D or ConicCurve3D))
        {
            return null;
        }
        bool conic = curve is ConicCurve3D;
        BSplineCurve3D spline = GeomConvert.CurveToBSplineCurve(conic ? new TrimmedCurve3D(curve, from, to) : curve);
        if (!conic && !spline.IsPeriodic)
        {
            (from, to) = (Math.Max(from, spline.FirstParameter), Math.Min(to, spline.LastParameter));
        }
        var split = conic || spline.IsPeriodic && to - from >= spline.LastParameter - spline.FirstParameter - 1e-9
            ? new BSplineCurveToBezierCurve(spline)
            : new BSplineCurveToBezierCurve(spline, from, to, 1e-12 * Math.Max(1, Math.Abs(to - from)));
        var knots = new NCollection_Array1<double>(1, split.ArcCount + 1);
        split.Knots(knots);
        var cells = new List<Cell>();
        for (int i = 1; i <= split.ArcCount; i++)
        {
            BezierCurve3D arc = split.Arc(i);
            int n = arc.Degree + 1;
            var net = new double[4 * n];
            for (int k = 0; k < n; k++)
            {
                Point3D p = arc.Pole(k + 1);
                double w = arc.Weight(k + 1);
                (net[4 * k], net[4 * k + 1], net[4 * k + 2], net[4 * k + 3]) = (p.X * w, p.Y * w, p.Z * w, w);
            }
            cells.Add(new Cell(net, n, knots.Value(i), knots.Value(i + 1), conic, from));
        }
        return cells;
    }

    // Where a plane curve bends tighter than the distance on the side it is moved to: to the right of its way for a positive distance, as the normal of an
    // extruded surface is, and of one turned about the axis x = 0
    private static (List<(double At, double Half)> Bends, bool All)? Profile(Curve3D curve, double from, double to, Func<Vector3D, (double X, double Y)> plane, double signed, double slack, bool turned,
                                                                            CancellationToken cancellationToken)
    {
        if (Arcs(curve, from, to) is not { } arcs)
        {
            return null;
        }
        // The plane's origin and ways, as it is linear
        var (ox, oy) = plane(default);
        var (ax, ay) = plane(Vector3D.UnitX);
        var (bx, by) = plane(Vector3D.UnitY);
        var (cx, cy) = plane(Vector3D.UnitZ);
        foreach (Cell arc in arcs)
        {
            arc.Flatten(ox, oy, ax - ox, ay - oy, bx - ox, by - oy, cx - ox, cy - oy);
        }
        var bends = new List<(double, double)>();
        bool all = true;
        int left = MostCells;
        var cells = new Stack<Cell>(arcs);
        double least = Floor * Math.Abs(signed);
        while (cells.TryPop(out Cell? cell))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            if (--left < 0)
            {
                return (bends, false);
            }
            var (cleared, middle, most, size, turn) = cell.Bend2D(signed, slack, turned);
            if (cleared)
            {
                continue;
            }
            // A bend found, or one within a tenth of the distance's: its place is climbed from
            if (middle * Math.Abs(signed) > 1 && turn < 0.3 || size <= least && most * Math.Abs(signed) <= 1.1)
            {
                double at = cell.ParameterOf(curve, 0.5);
                bends.Add((at, Math.Max(cell.Half, Math.Max(Math.Abs(cell.ParameterOf(curve, 1) - at), Math.Abs(cell.ParameterOf(curve, 0) - at)))));
                continue;
            }
            if (size <= least)
            {
                // A curve that stops, or reaches the axis: what the ends of so short a piece say of how it turns
                if (cell.Folds(signed, turned) is not { } folds)
                {
                    all = false;
                }
                else if (folds)
                {
                    bends.Add((cell.ParameterOf(curve, 0.5), cell.Half));
                }
                continue;
            }
            var (one, two) = cell.Halved();
            cells.Push(two);
            cells.Push(one);
        }
        return (bends, all);
    }

    // A span of a curve, or a part of one: its poles by their weights, four numbers each
    private sealed class Cell(double[] net, int count, double from, double to, bool conic, double start)
    {
        public double Half => (to - from) / 2;

        // The curve's own parameter at a part of the way along: a conic's spline has another
        public double ParameterOf(Curve3D curve, double part)
        {
            while (curve is TrimmedCurve3D trimmed)
            {
                curve = trimmed.BasisCurve;
            }
            double t = from + (to - from) * part;
            if (!conic)
            {
                return t;
            }
            Span<double> h = stackalloc double[4];
            At(part, h);
            Point3D p = _point is { } solid ? solid(part) : new Point3D(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
            double at = curve switch
            {
                CircleCurve3D circle => ElCLib.Parameter(circle.Circle, p),
                EllipseCurve3D ellipse => ElCLib.Parameter(ellipse.Ellipse, p),
                HyperbolaCurve3D hyperbola => ElCLib.Parameter(hyperbola.Hyperbola, p),
                ParabolaCurve3D parabola => ElCLib.Parameter(parabola.Parabola, p),
                _ => t,
            };
            if (curve.IsPeriodic)
            {
                double period = curve.Period;
                at += period * Math.Floor((start - at) / period + 1);
                // The start itself, met from below
                at = at - start > period * (1 - 1e-9) && part < 0.5 ? start : at;
            }
            return at;
        }

        private Func<double, Point3D>? _point;

        // The net by its place in a plane, the third number nought
        public void Flatten(double ox, double oy, double ax, double ay, double bx, double by, double cx, double cy)
        {
            if (conic)
            {
                var solid = (double[])net.Clone();
                _point = part =>
                {
                    Span<double> h = stackalloc double[4];
                    Casteljau(solid, count, part, h);
                    return new Point3D(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
                };
            }
            for (int k = 0; k < count; k++)
            {
                double x = net[4 * k], y = net[4 * k + 1], z = net[4 * k + 2], w = net[4 * k + 3];
                (net[4 * k], net[4 * k + 1], net[4 * k + 2]) = (ox * w + ax * x + bx * y + cx * z, oy * w + ay * x + by * y + cy * z, 0);
            }
        }

        private void At(double part, Span<double> at) => Casteljau(net, count, part, at);

        private static void Casteljau(double[] poles, int count, double part, Span<double> at)
        {
            Span<double> h = stackalloc double[4 * count];
            poles.AsSpan(0, 4 * count).CopyTo(h);
            for (int n = count - 1; n > 0; n--)
            {
                for (int k = 0; k < 4 * n; k++)
                {
                    h[k] += (h[k + 4] - h[k]) * part;
                }
            }
            h[..4].CopyTo(at);
        }

        public (Cell, Cell) Halved()
        {
            var (one, two) = Halves(net, count, 1, 4);
            double middle = (from + to) / 2;
            Cell first = new(one, count, from, middle, conic, start), second = new(two, count, middle, to, conic, start);
            if (_point is { } solid)
            {
                first._point = part => solid(part / 2);
                second._point = part => solid(0.5 + part / 2);
            }
            return (first, second);
        }

        // Intervals of the first and second derivatives, by the part of the cell, in axes turned so that its middle goes along the first
        // where it is plane
        private bool Derivatives(Span<Interval> point, Span<Interval> d1, Span<Interval> d2, out double rx, out double ry, bool turn, Span<double> middle)
        {
            Span<double> m = stackalloc double[4];
            At(0.5, m);
            for (int c = 0; c < 3; c++)
            {
                middle[c] = m[c] / m[3];
            }
            (rx, ry) = (1, 0);
            if (turn)
            {
                double dx = net[4 * (count - 1)] / net[4 * count - 1] - net[0] / net[3], dy = net[4 * (count - 1) + 1] / net[4 * count - 1] - net[1] / net[3], length = Math.Sqrt(dx * dx + dy * dy);
                if (length > 0)
                {
                    (rx, ry) = (dx / length, dy / length);
                }
            }
            Span<double> local = stackalloc double[4 * count];
            for (int k = 0; k < count; k++)
            {
                double w = net[4 * k + 3], x = net[4 * k] - middle[0] * w, y = net[4 * k + 1] - middle[1] * w;
                (local[4 * k], local[4 * k + 1], local[4 * k + 2], local[4 * k + 3]) = (rx * x + ry * y, rx * y - ry * x, net[4 * k + 2] - middle[2] * w, w);
            }
            Interval weight = Hull(local, count, 3, 0);
            if (!(weight.Low > 0))
            {
                return false;
            }
            Interval w1 = Hull(local, count, 3, 1), w2 = Hull(local, count, 3, 2);
            for (int c = 0; c < 3; c++)
            {
                point[c] = Hull(local, count, c, 0) / weight;
                d1[c] = (Hull(local, count, c, 1) - point[c] * w1) / weight;
                d2[c] = (Hull(local, count, c, 2) - 2 * d1[c] * w1 - point[c] * w2) / weight;
            }
            return true;
        }

        // Values, or first or second differences of the poles by their factors: they hold the derivatives
        private static Interval Hull(ReadOnlySpan<double> poles, int count, int component, int order)
        {
            int degree = count - 1;
            if (order > degree)
            {
                return default;
            }
            double factor = order == 0 ? 1 : order == 1 ? degree : (double)degree * (degree - 1), low = double.PositiveInfinity, high = double.NegativeInfinity;
            for (int k = 0; k + order < count; k++)
            {
                double a = poles[4 * k + component];
                double value = order == 0 ? a : order == 1 ? poles[4 * k + 4 + component] - a : poles[4 * k + 8 + component] - 2 * poles[4 * k + 4 + component] + a;
                (low, high) = (Math.Min(low, value), Math.Max(high, value));
            }
            return new Interval(low * factor, high * factor);
        }

        // Whether a curve in space nowhere bends tighter than the distance, and about how far it turns
        public (bool Cleared, double Turn, double Size) Bend3D(double distance)
        {
            Span<Interval> p = stackalloc Interval[3], d1 = stackalloc Interval[3], d2 = stackalloc Interval[3];
            Span<double> middle = stackalloc double[3];
            if (!Derivatives(p, d1, d2, out _, out _, false, middle))
            {
                return (false, Math.PI, 0);
            }
            Interval speed = d1[0].Squared + d1[1].Squared + d1[2].Squared;
            Interval x = d1[1] * d2[2] - d1[2] * d2[1], y = d1[2] * d2[0] - d1[0] * d2[2], z = d1[0] * d2[1] - d1[1] * d2[0];
            double cross = Math.Sqrt((x.Squared + y.Squared + z.Squared).High);
            double size = Math.Sqrt(speed.High);
            if (!(speed.Low > 0))
            {
                return (false, Math.PI, size);
            }
            return (cross * distance <= speed.Low * Math.Sqrt(speed.Low), cross / speed.Low, size);
        }

        // Whether a plane curve nowhere bends tighter than the distance on its side; its curvature that way in its middle, the most it
        // can be, its length and how far it can turn
        public (bool Cleared, double Middle, double Most, double Size, double Turn) Bend2D(double signed, double slack, bool turned)
        {
            Span<Interval> p = stackalloc Interval[3], d1 = stackalloc Interval[3], d2 = stackalloc Interval[3];
            Span<double> middle = stackalloc double[3];
            double way = -Math.Sign(signed), distance = Math.Abs(signed);
            if (!Derivatives(p, d1, d2, out double rx, out double ry, true, middle))
            {
                return (false, 0, double.PositiveInfinity, double.PositiveInfinity, Math.PI);
            }
            Interval speed = d1[0].Squared + d1[1].Squared, cross = d1[0] * d2[1] - d1[1] * d2[0];
            double size = Math.Sqrt(speed.High), here = Curvature(0.5, way, turned);
            double most = speed.Low > 0 ? Math.Max(0, (way > 0 ? cross.High : -cross.Low) / (speed.Low * Math.Sqrt(speed.Low))) : double.PositiveInfinity;
            double turn = speed.Low > 0 ? Math.Max(cross.High, -cross.Low) / speed.Low : Math.PI;
            if (turned)
            {
                // The circle's own: the height's rate over the distance from the axis
                Interval height = ry * d1[0] + rx * d1[1], from = rx * p[0] - ry * p[1];
                double near = middle[0] + from.Low, rise = way > 0 ? height.High : -height.Low;
                double round = rise <= 0 ? 0 : near > 0 && speed.Low > 0 ? rise / (near * Math.Sqrt(speed.Low)) : double.PositiveInfinity;
                most = Math.Max(most, round);
            }
            return (most * distance <= 1 + slack, here, most, size, turn);
        }

        // The curvature towards the side moved to at a part of the way along, the greater of the two for a turned one; nought where it stops
        private double Curvature(double part, double way, bool turned)
        {
            Span<double> h = stackalloc double[4 * count];
            net.AsSpan(0, 4 * count).CopyTo(h);
            for (int n = count - 1; n > 2; n--)
            {
                for (int k = 0; k < 4 * n; k++)
                {
                    h[k] += (h[k + 4] - h[k]) * part;
                }
            }
            int degree = count - 1;
            Span<double> value = stackalloc double[4], first = stackalloc double[4], second = stackalloc double[4];
            for (int c = 0; c < 4; c++)
            {
                double a = h[c], b = h[4 + c], e = count > 2 ? h[8 + c] : 0;
                double ab = a + (b - a) * part, be = b + (e - b) * part;
                value[c] = count > 2 ? ab + (be - ab) * part : ab;
                first[c] = degree * (count > 2 ? be - ab : b - a);
                second[c] = count > 2 ? degree * (degree - 1.0) * (e - 2 * b + a) : 0;
            }
            double w = value[3], x = value[0] / w, dx = (first[0] - x * first[3]) / w, dy = (first[1] - value[1] / w * first[3]) / w;
            double ddx = (second[0] - 2 * dx * first[3] - x * second[3]) / w, ddy = (second[1] - 2 * dy * first[3] - value[1] / w * second[3]) / w;
            double speed = Math.Sqrt(dx * dx + dy * dy);
            if (!(speed > 0))
            {
                return 0;
            }
            double bend = way * (dx * ddy - dy * ddx) / (speed * speed * speed);
            return turned && x > 0 ? Math.Max(bend, way * dy / (x * speed)) : bend;
        }

        // Whether the ends and the middle of a short piece turn so that they pass each other when moved; null where they can't be asked
        public bool? Folds(double signed, bool turned)
        {
            var at = new List<(double X, double Y, double Nx, double Ny)>();
            Span<double> h = stackalloc double[4];
            for (int k = 0; k < 4; k++)
            {
                double part = 0.02 + 0.32 * k;
                At(part, h);
                double x = h[0] / h[3], y = h[1] / h[3];
                At(part + 1e-3, h);
                double dx = h[0] / h[3] - x, dy = h[1] / h[3] - y, length = Math.Sqrt(dx * dx + dy * dy);
                if (length > 0)
                {
                    at.Add((x, y, dy / length, -dx / length));
                }
            }
            if (at.Count < 3)
            {
                return null;
            }
            for (int i = 0; i < at.Count; i++)
            {
                // Across the axis from itself, and along
                if (turned && at[i].X > 0 && at[i].X + signed * at[i].Nx < 0)
                {
                    return true;
                }
                for (int j = 0; j < i; j++)
                {
                    double dx = at[i].X - at[j].X, dy = at[i].Y - at[j].Y;
                    if (dx * dx + dy * dy + signed * (dx * (at[i].Nx - at[j].Nx) + dy * (at[i].Ny - at[j].Ny)) < 0)
                    {
                        return true;
                    }
                }
            }
            return false;
        }
    }

    /// <summary>A spline surface asked where it passes through points, over a box of its parameters.</summary>
    internal sealed class Through
    {
        private readonly List<Patch> _spans;

        private Through(List<Patch> spans) => _spans = spans;

        /// <summary>The surface over the box, or null where it isn't a spline.</summary>
        public static Through? Of(Surface surface, double u0, double u1, double v0, double v1)
        {
            while (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }
            try
            {
                return surface is BezierSurface or BSplineSurface ? new Through(Spans(GeomConvert.SurfaceToBSplineSurface(surface), u0, u1, v0, v1)) : null;
            }
            catch (Exception e) when (e is DomainErrorException or ConstructionErrorException or OutOfRangeException)
            {
                return null;
            }
        }

        /// <summary>Whether the surface is within the tolerance of the point at parameters that are inside; null where that takes too
        /// long to tell. A part of it whose poles' box is further away holds no such point, so none is missed.</summary>
        public bool? Passes(Point3D point, double tolerance, Func<double, double, bool> inside)
        {
            int left = 4000;
            var cells = new Stack<Patch>();
            foreach (Patch span in _spans)
            {
                cells.Push(span);
                while (cells.TryPop(out Patch? cell))
                {
                    if (!cell.Near(point, tolerance))
                    {
                        continue;
                    }
                    if (--left < 0)
                    {
                        return null;
                    }
                    double sizeU = cell.Side(true), sizeV = cell.Side(false);
                    if (Math.Max(sizeU, sizeV) <= 0.25 * tolerance)
                    {
                        if (inside(cell.U, cell.V))
                        {
                            return true;
                        }
                        continue;
                    }
                    var (one, two) = cell.Halved(sizeU >= sizeV);
                    cells.Push(two);
                    cells.Push(one);
                }
            }
            return false;
        }
    }

    // A spline surface's spans over a box of its parameters
    private static List<Patch> Spans(BSplineSurface spline, double u0, double u1, double v0, double v1)
    {
        spline.ParameterBounds(out double a0, out double a1, out double b0, out double b1);
        bool whole = u0 <= a0 + 1e-9 * (a1 - a0) && u1 >= a1 - 1e-9 * (a1 - a0) && v0 <= b0 + 1e-9 * (b1 - b0) && v1 >= b1 - 1e-9 * (b1 - b0);
        var split = whole ? new BSplineSurfaceToBezierSurface(spline)
            : new BSplineSurfaceToBezierSurface(spline, spline.IsUPeriodic ? u0 : Math.Max(u0, a0), spline.IsUPeriodic ? u1 : Math.Min(u1, a1), spline.IsVPeriodic ? v0 : Math.Max(v0, b0),
                                                spline.IsVPeriodic ? v1 : Math.Min(v1, b1), 1e-12);
        var us = new NCollection_Array1<double>(1, split.UPatchCount + 1);
        var vs = new NCollection_Array1<double>(1, split.VPatchCount + 1);
        split.UKnots(us);
        split.VKnots(vs);
        var cells = new List<Patch>();
        for (int i = 1; i <= split.UPatchCount; i++)
        {
            for (int j = 1; j <= split.VPatchCount; j++)
            {
                BezierSurface patch = split.Patch(i, j);
                int m = patch.UDegree + 1, n = patch.VDegree + 1;
                var net = new double[4 * m * n];
                for (int a = 0; a < m; a++)
                {
                    for (int b = 0; b < n; b++)
                    {
                        Point3D p = patch.Pole(a + 1, b + 1);
                        double w = patch.Weight(a + 1, b + 1);
                        int k = 4 * (a * n + b);
                        (net[k], net[k + 1], net[k + 2], net[k + 3]) = (p.X * w, p.Y * w, p.Z * w, w);
                    }
                }
                cells.Add(new Patch(net, m, n, us.Value(i), us.Value(i + 1), vs.Value(j), vs.Value(j + 1)));
            }
        }
        return cells;
    }

    // The places a spline surface may bend tighter than the distance at, breadth first, so that a cell beside a bend already found is known
    private static bool Patches(BSplineSurface spline, double u0, double u1, double v0, double v1, double signed, double slack, Func<double, double, bool> inside,
                                Func<double, double, (Point3D At, Vector3D Moved)?> evaluate, List<Place> places, CancellationToken cancellationToken)
    {
        double distance = Math.Abs(signed);
        var cells = new Queue<Patch>(Spans(spline, u0, u1, v0, v1));
        bool all = true;
        int left = MostCells + cells.Count;
        bool further = false;
        var found = new List<(Point3D At, double Size)>();
        while (cells.TryDequeue(out Patch? cell))
        {
            if (--left < 0)
            {
                if (further || found.Count > 0)
                {
                    return false;
                }
                (further, left) = (true, (Further - 1) * MostCells);
            }
            if ((left & 255) == 0)
            {
                Cancellation.ThrowIfRequested(cancellationToken);
            }
            var bend = cell.Bend(signed, slack, out bool alongU);
            if (bend.Cleared)
            {
                continue;
            }
            double size = Math.Max(bend.SizeU, bend.SizeV), u = cell.U, v = cell.V;
            bool folds = bend.Middle * distance > 1;
            if (folds && size * bend.Middle < 0.5 || size <= 0.25 * distance && found.Any(f => f.At.DistanceTo(bend.At) < 2 * (size + f.Size)))
            {
                if (inside(u, v))
                {
                    if (folds)
                    {
                        found.Add((bend.At, size));
                        places.Add(new Place(u, v, cell.HalfU, cell.HalfV));
                    }
                    continue;
                }
                if (size < 0.02 * distance)
                {
                    continue;
                }
            }
            if (size <= Floor * distance)
            {
                if (!inside(u, v))
                {
                    continue;
                }
                if (bend.Most * distance <= 1.1)
                {
                    places.Add(new Place(u, v, cell.HalfU, cell.HalfV));
                }
                else if (Turns(cell) is not { } turns)
                {
                    all = false;
                }
                else if (turns)
                {
                    found.Add((bend.At, size));
                    places.Add(new Place(u, v, cell.HalfU, cell.HalfV));
                }
                continue;
            }
            var (one, two) = cell.Halved(alongU);
            cells.Enqueue(one);
            cells.Enqueue(two);
        }
        return all;

        // At a pole, where the parameters say nothing of how the surface bends: whether points of so small a cell pass each other when moved; null
        // where it has no normals
        bool? Turns(Patch cell)
        {
            var at = new List<(Point3D At, Vector3D Moved)>();
            for (int i = -1; i <= 1; i++)
            {
                for (int j = -1; j <= 1; j++)
                {
                    if (evaluate(cell.U + 0.9 * i * cell.HalfU, cell.V + 0.9 * j * cell.HalfV) is { } known)
                    {
                        at.Add(known);
                    }
                }
            }
            if (at.Count < 5)
            {
                return null;
            }
            for (int i = 0; i < at.Count; i++)
            {
                for (int j = 0; j < i; j++)
                {
                    Vector3D gap = new(at[j].At, at[i].At);
                    if (gap.Magnitude > 1e-12 && gap.Dot(gap) + gap.Dot(at[i].Moved - at[j].Moved) < 0)
                    {
                        return true;
                    }
                }
            }
            return false;
        }
    }

    // A span of a surface, or a part of one: its poles by their weights, four numbers each, those along v together
    private sealed class Patch(double[] net, int m, int n, double u0, double u1, double v0, double v1)
    {
        public double U => (u0 + u1) / 2;

        public double V => (v0 + v1) / 2;

        public double HalfU => (u1 - u0) / 2;

        public double HalfV => (v1 - v0) / 2;

        public (Patch, Patch) Halved(bool alongU)
        {
            var (one, two) = alongU ? Halves(net, m, n, 4 * n) : Halves(net, n, m, 4);
            return alongU
                ? (new Patch(one, m, n, u0, U, v0, v1), new Patch(two, m, n, U, u1, v0, v1))
                : (new Patch(one, m, n, u0, u1, v0, V), new Patch(two, m, n, u0, u1, V, v1));
        }

        // Whether the surface nowhere bends tighter than the distance; its curvature that way in the middle, the most it can be there, its
        // point there and its sides, and which way to halve it
        public (bool Cleared, double Middle, double Most, Point3D At, double SizeU, double SizeV) Bend(double signed, double slack, out bool alongU)
        {
            // The point and the derivatives in the middle, by the four-by-four of them the halvings leave
            Span<double> value = stackalloc double[4], du = stackalloc double[4], dv = stackalloc double[4], duu = stackalloc double[4], duv = stackalloc double[4], dvv = stackalloc double[4];
            Middle(value, du, dv, duu, duv, dvv);
            double w = value[3];
            Point3D at = new(value[0] / w, value[1] / w, value[2] / w);
            Vector3D p = Of(at);
            Vector3D Whole(ReadOnlySpan<double> d) => new(d[0], d[1], d[2]);
            Vector3D su = (Whole(du) - p * du[3]) * (1 / w), sv = (Whole(dv) - p * dv[3]) * (1 / w);
            Vector3D suu = (Whole(duu) - su * (2 * du[3]) - p * duu[3]) * (1 / w), suv = (Whole(duv) - su * dv[3] - sv * du[3] - p * duv[3]) * (1 / w), svv = (Whole(dvv) - sv * (2 * dv[3]) - p * dvv[3]) * (1 / w);
            double sizeU = Side(true), sizeV = Side(false), distance = Math.Abs(signed);
            alongU = sizeU >= sizeV;
            Vector3D across = su.Cross(sv);
            double area = across.Magnitude, lu = su.Magnitude, lv = sv.Magnitude;
            if (!(area > 1e-7 * lu * lv) || !(area > 0))
            {
                return (false, 0, double.PositiveInfinity, at, sizeU, sizeV);
            }
            Vector3D z = across * (1 / area), x = su * (1 / lu), y = z.Cross(x);
            // S_a = α S_u and S_b = β S_v + γ S_u are square to each other and one long in the middle
            double alpha = 1 / lu, beta = 1 / sv.Dot(y), gamma = -beta * sv.Dot(x) * alpha;
            double l = suu.Dot(z) * alpha * alpha, k2 = (beta * suv.Dot(z) + gamma * suu.Dot(z)) * alpha, nn = beta * beta * svv.Dot(z) + 2 * beta * gamma * suv.Dot(z) + gamma * gamma * suu.Dot(z);
            double way = Math.Sign(signed), mean = way * (l + nn) / 2, half = Math.Sqrt((l - nn) * (l - nn) / 4 + k2 * k2), middle = Math.Max(0, mean + half);

            // The poles about the middle, in those axes
            Span<double> local = m * n <= 128 ? stackalloc double[4 * m * n] : new double[4 * m * n];
            for (int k = 0; k < m * n; k++)
            {
                double pw = net[4 * k + 3];
                Vector3D q = new Vector3D(net[4 * k], net[4 * k + 1], net[4 * k + 2]) - p * pw;
                (local[4 * k], local[4 * k + 1], local[4 * k + 2], local[4 * k + 3]) = (q.Dot(x), q.Dot(y), q.Dot(z), pw);
            }
            Span<double> spread = stackalloc double[2];
            spread.Clear();
            Interval weight = Hull(local, 3, 0, 0, 0, spread);
            if (!(weight.Low > 0))
            {
                return (false, middle, double.PositiveInfinity, at, sizeU, sizeV);
            }
            bool rational = weight.High - weight.Low > 1e-14 * weight.High;
            Interval wu = default, wv = default, wuu = default, wuv = default, wvv = default;
            if (rational)
            {
                wu = Hull(local, 3, 1, 0, 0, spread);
                wv = Hull(local, 3, 0, 1, 0, spread);
                wuu = Hull(local, 3, 2, 0, 0, spread);
                wuv = Hull(local, 3, 1, 1, 0, spread);
                wvv = Hull(local, 3, 0, 2, 0, spread);
            }
            Span<Interval> a = stackalloc Interval[3], b = stackalloc Interval[3], aa = stackalloc Interval[3], ab = stackalloc Interval[3], bb = stackalloc Interval[3];
            double alphas = alpha * alpha * distance, mixed = Math.Abs(alpha) * (Math.Abs(beta) + Math.Abs(gamma)) * distance, betas = beta * beta * distance;
            Span<Interval> hs = stackalloc Interval[18];
            for (int c = 0; c < 3; c++)
            {
                Interval h = default;
                Interval hu = Hull(local, c, 1, 0, alpha, spread), hv = Hull(local, c, 0, 1, Math.Abs(beta), spread);
                Interval huu = Hull(local, c, 2, 0, c == 2 ? alphas : 0, spread), huv = Hull(local, c, 1, 1, c == 2 ? mixed : 0, spread), hvv = Hull(local, c, 0, 2, c == 2 ? betas : 0, spread);
                if (rational)
                {
                    h = Hull(local, c, 0, 0, 0, spread) / weight;
                    hu = (hu - h * wu) / weight;
                    hv = (hv - h * wv) / weight;
                    huu = (huu - 2 * hu * wu - h * wuu) / weight;
                    huv = (huv - hu * wv - hv * wu - h * wuv) / weight;
                    hvv = (hvv - 2 * hv * wv - h * wvv) / weight;
                }
                else
                {
                    double one = 1 / w;
                    (hu, hv, huu, huv, hvv) = (one * hu, one * hv, one * huu, one * huv, one * hvv);
                }
                (hs[c], hs[3 + c], hs[6 + c], hs[9 + c], hs[12 + c], hs[15 + c]) = (h, hu, hv, huu, huv, hvv);
                a[c] = alpha * hu;
                b[c] = beta * hv + gamma * hu;
                aa[c] = alpha * alpha * huu;
                ab[c] = alpha * (beta * huv + gamma * huu);
                bb[c] = beta * beta * hvv + 2 * beta * gamma * huv + gamma * gamma * huu;
            }
            if (spread[0] != spread[1])
            {
                alongU = spread[0] > spread[1];
            }
            Interval nx = a[1] * b[2] - a[2] * b[1], ny = a[2] * b[0] - a[0] * b[2], nz = a[0] * b[1] - a[1] * b[0], length = (nx.Squared + ny.Squared + nz.Squared).Root;
            if (!(length.Low > 0))
            {
                return (false, middle, double.PositiveInfinity, at, sizeU, sizeV);
            }
            Interval bendA = way * ((aa[0] * nx + aa[1] * ny + aa[2] * nz) / length), bendM = way * ((ab[0] * nx + ab[1] * ny + ab[2] * nz) / length),
                     bendB = way * ((bb[0] * nx + bb[1] * ny + bb[2] * nz) / length);
            Interval e = a[0].Squared + a[1].Squared + a[2].Squared, f = a[0] * b[0] + a[1] * b[1] + a[2] * b[2], g = b[0].Squared + b[1].Squared + b[2].Squared;
            // The least k for which every II − k I is negative, no less than what is asked
            bool Clears(double k)
            {
                double first = k * e.Low - bendA.High, last = k * g.Low - bendB.High;
                Interval between = bendM - k * f;
                double cross = Math.Max(between.High, -between.Low);
                return first > 0 && last > 0 && first * last >= cross * cross;
            }
            double asked = (1 + slack) / distance;
            if (Clears(asked))
            {
                return (true, middle, asked, at, sizeU, sizeV);
            }
            // Where the middle bends less than what is asked but nearly as much, the bounds above can take cells without end: how the length of a
            // derivative varies over the cell counts twice in them, in II and in I, though k I − II hardly varies at all
            if (middle * distance <= 1 && middle > 0.5 * asked && Math.Max(sizeU, sizeV) < distance)
            {
                Interval[] slopes = Slopes(local, weight, rational, 1 / w, hs, a, b, aa, ab, bb, [nx, ny, nz], length, alpha, beta, gamma);
                // k I − II is what it is in the middle, where I is one, and half a cell of its slopes each way
                bool Holds(double k)
                {
                    double first = k - way * l - Off(0, 3), last = k - way * nn - Off(2, 5), cross = Math.Abs(k2) + Off(1, 4);
                    return first > 0 && last > 0 && first * last >= cross * cross;

                    double Off(int one, int two) => 0.5 * (Most(k * slopes[one] - way * slopes[6 + one]) + Most(k * slopes[two] - way * slopes[6 + two]));
                }
                if (Holds(asked))
                {
                    return (true, middle, asked, at, sizeU, sizeV);
                }
            }
            return (false, middle, Clears(1.1 / distance) ? 1.1 / distance : double.PositiveInfinity, at, sizeU, sizeV);

            static double Most(Interval i) => Math.Max(i.High, -i.Low);
        }

        // How E, F and G, and then L, M and N, in the axes of the cell's middle, vary along u, those three, and along v, by the parts of the cell: over all of it.
        private Interval[] Slopes(ReadOnlySpan<double> local, Interval weight, bool rational, double one, ReadOnlySpan<Interval> hs, ReadOnlySpan<Interval> a, ReadOnlySpan<Interval> b,
                                  ReadOnlySpan<Interval> aa, ReadOnlySpan<Interval> ab, ReadOnlySpan<Interval> bb, ReadOnlySpan<Interval> across, Interval length, double alpha, double beta, double gamma)
        {
            Span<double> none = stackalloc double[2];
            Span<Interval> w = stackalloc Interval[9];
            if (rational)
            {
                for (int k = 0; k < 9; k++)
                {
                    w[k] = Hull(local, 3, OrdersU[k], OrdersV[k], 0, none);
                }
            }
            // S_uuu, S_uuv, S_uvv and S_vvv
            Span<Interval> third = stackalloc Interval[12];
            for (int c = 0; c < 3; c++)
            {
                for (int k = 0; k < 4; k++)
                {
                    Interval whole = Hull(local, c, 3 - k, k, 0, none);
                    if (!rational)
                    {
                        third[3 * k + c] = one * whole;
                        continue;
                    }
                    Interval s = hs[c], su = hs[3 + c], sv = hs[6 + c], suu = hs[9 + c], suv = hs[12 + c], svv = hs[15 + c];
                    third[3 * k + c] = (whole - s * w[5 + k] - k switch
                    {
                        0 => 3 * (suu * w[0]) + 3 * (su * w[2]),
                        1 => 2 * (suv * w[0]) + suu * w[1] + 2 * (su * w[3]) + sv * w[2],
                        2 => 2 * (suv * w[1]) + svv * w[0] + 2 * (sv * w[3]) + su * w[4],
                        _ => 3 * (svv * w[1]) + 3 * (sv * w[4]),
                    }) / weight;
                }
            }
            Span<Interval> unit = stackalloc Interval[3];
            for (int c = 0; c < 3; c++)
            {
                unit[c] = across[c] / length;
            }
            var slopes = new Interval[12];
            Span<Interval> da = stackalloc Interval[3], db = stackalloc Interval[3], daa = stackalloc Interval[3], dab = stackalloc Interval[3], dbb = stackalloc Interval[3], dn = stackalloc Interval[3];
            for (int along = 0; along < 2; along++)
            {
                for (int c = 0; c < 3; c++)
                {
                    // S_u, S_v, S_uu, S_uv and S_vv, each once more along u or v
                    Interval u = hs[(along == 0 ? 9 : 12) + c], v = hs[(along == 0 ? 12 : 15) + c], uu = third[3 * along + c], uv = third[3 * (along + 1) + c], vv = third[3 * (along + 2) + c];
                    da[c] = alpha * u;
                    db[c] = beta * v + gamma * u;
                    daa[c] = alpha * alpha * uu;
                    dab[c] = alpha * (beta * uv + gamma * uu);
                    dbb[c] = beta * beta * vv + 2 * beta * gamma * uv + gamma * gamma * uu;
                }
                for (int c = 0; c < 3; c++)
                {
                    int i = (c + 1) % 3, j = (c + 2) % 3;
                    dn[c] = da[i] * b[j] - da[j] * b[i] + (a[i] * db[j] - a[j] * db[i]);
                }
                Interval stretch = Dot(unit, dn);
                for (int c = 0; c < 3; c++)
                {
                    dn[c] = (dn[c] - unit[c] * stretch) / length;
                }
                slopes[3 * along] = 2 * Dot(a, da);
                slopes[3 * along + 1] = Dot(da, b) + Dot(a, db);
                slopes[3 * along + 2] = 2 * Dot(b, db);
                slopes[6 + 3 * along] = Dot(daa, unit) + Dot(aa, dn);
                slopes[6 + 3 * along + 1] = Dot(dab, unit) + Dot(ab, dn);
                slopes[6 + 3 * along + 2] = Dot(dbb, unit) + Dot(bb, dn);
            }
            return slopes;

            static Interval Dot(ReadOnlySpan<Interval> p, ReadOnlySpan<Interval> q) => p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
        }

        // The orders of the weight's derivatives: u, v, uu, uv, vv, uuu, uuv, uvv, vvv
        private static ReadOnlySpan<int> OrdersU => [1, 0, 2, 1, 0, 3, 2, 1, 0];

        private static ReadOnlySpan<int> OrdersV => [0, 1, 0, 1, 2, 0, 1, 2, 3];

        // Whether the box of its poles, which holds the cell, is within the tolerance of the point
        public bool Near(Point3D point, double tolerance)
        {
            double off = 0;
            for (int c = 0; c < 3; c++)
            {
                double low = double.PositiveInfinity, high = double.NegativeInfinity, at = c == 0 ? point.X : c == 1 ? point.Y : point.Z;
                for (int k = 0; k < m * n; k++)
                {
                    double x = net[4 * k + c] / net[4 * k + 3];
                    (low, high) = (Math.Min(low, x), Math.Max(high, x));
                }
                double gap = Math.Max(0, Math.Max(low - at, at - high));
                off += gap * gap;
            }
            return off <= tolerance * tolerance;
        }

        // How long the cell is one way: the longest of its rows of poles, by their ends and middles
        public double Side(bool alongU)
        {
            double longest = 0;
            int rows = alongU ? n : m, count = alongU ? m : n, step = 4 * (alongU ? n : 1), row = 4 * (alongU ? 1 : n);
            for (int r = 0; r < rows; r += Math.Max(1, (rows - 1) / 2))
            {
                double length = 0;
                for (int k = 1; k < count; k++)
                {
                    int one = r * row + (k - 1) * step, two = one + step;
                    double x = net[two] / net[two + 3] - net[one] / net[one + 3], y = net[two + 1] / net[two + 3] - net[one + 1] / net[one + 3], z = net[two + 2] / net[two + 3] - net[one + 2] / net[one + 3];
                    length += Math.Sqrt(x * x + y * y + z * z);
                }
                longest = Math.Max(longest, length);
            }
            return longest;
        }

        private void Middle(Span<double> value, Span<double> du, Span<double> dv, Span<double> duu, Span<double> duv, Span<double> dvv)
        {
            Span<double> bu = stackalloc double[3 * m], bv = stackalloc double[3 * n];
            Weights(m - 1, bu);
            Weights(n - 1, bv);
            for (int c = 0; c < 4; c++)
            {
                double s = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0, s5 = 0;
                for (int i = 0; i < m; i++)
                {
                    double r = 0, r1 = 0, r2 = 0;
                    for (int j = 0; j < n; j++)
                    {
                        double x = net[4 * (i * n + j) + c];
                        r += x * bv[j];
                        r1 += x * bv[n + j];
                        r2 += x * bv[2 * n + j];
                    }
                    s += bu[i] * r;
                    s1 += bu[m + i] * r;
                    s2 += bu[i] * r1;
                    s3 += bu[2 * m + i] * r;
                    s4 += bu[m + i] * r1;
                    s5 += bu[i] * r2;
                }
                (value[c], du[c], dv[c], duu[c], duv[c], dvv[c]) = (s, s1, s2, s3, s4, s5);
            }
        }

        // The Bernstein polynomials in the middle, and their first and second derivatives
        private static void Weights(int degree, Span<double> at)
        {
            int count = degree + 1;
            double scale = Math.Pow(0.5, degree), choose = 1;
            for (int i = 0; i <= degree; i++)
            {
                // B' = (i − n t) / (t (1 − t)) B at t = ½, and so on
                double b = choose * scale, r = 2.0 * (2 * i - degree);
                at[i] = b;
                at[count + i] = b * r;
                at[2 * count + i] = b * (r * r - 4.0 * degree);
                choose = choose * (degree - i) / (i + 1);
            }
        }

        private static double Factor(int degree, int order) => order == 0 ? 1 : degree * Factor(degree - 1, order - 1);

        private static double Difference(ReadOnlySpan<double> poles, int k, int down, int orderU, int orderV) =>
            orderU > 0 ? Difference(poles, k + down, down, orderU - 1, orderV) - Difference(poles, k, down, orderU - 1, orderV)
            : orderV > 0 ? Difference(poles, k + 4, down, 0, orderV - 1) - Difference(poles, k, down, 0, orderV - 1)
            : poles[k];

        // The differences of the poles by their factors, of the orders asked, and by how much they vary each way
        private Interval Hull(ReadOnlySpan<double> poles, int component, int orderU, int orderV, double by, Span<double> spread)
        {
            if (orderU > m - 1 || orderV > n - 1)
            {
                return default;
            }
            double factor = Factor(m - 1, orderU) * Factor(n - 1, orderV);
            double low = double.PositiveInfinity, high = double.NegativeInfinity;
            int rows = m - orderU, columns = n - orderV, down = 4 * n;
            Span<double> values = rows * columns <= 256 ? stackalloc double[rows * columns] : new double[rows * columns];
            for (int i = 0; i < rows; i++)
            {
                for (int j = 0; j < columns; j++)
                {
                    int k = i * down + 4 * j + component;
                    double value = (orderU, orderV) switch
                    {
                        (0, 0) => poles[k],
                        (1, 0) => poles[k + down] - poles[k],
                        (0, 1) => poles[k + 4] - poles[k],
                        (2, 0) => poles[k + 2 * down] - 2 * poles[k + down] + poles[k],
                        (0, 2) => poles[k + 8] - 2 * poles[k + 4] + poles[k],
                        (1, 1) => poles[k + down + 4] - poles[k + down] - poles[k + 4] + poles[k],
                        _ => Difference(poles, k, down, orderU, orderV),
                    };
                    values[i * columns + j] = value;
                    (low, high) = (Math.Min(low, value), Math.Max(high, value));
                }
            }
            if (by > 0)
            {
                double alongU = 0, alongV = 0;
                for (int i = 0; i < rows; i++)
                {
                    for (int j = 0; j < columns; j++)
                    {
                        alongU = Math.Max(alongU, Math.Abs(values[i * columns + j] - values[j]));
                        alongV = Math.Max(alongV, Math.Abs(values[i * columns + j] - values[i * columns]));
                    }
                }
                spread[0] += by * factor * alongU;
                spread[1] += by * factor * alongV;
            }
            return new Interval(low * factor, high * factor);
        }
    }

    // A net halved along one of its ways: count poles a step apart, in rows
    private static (double[] One, double[] Two) Halves(double[] net, int count, int rows, int step)
    {
        var one = new double[net.Length];
        var two = (double[])net.Clone();
        int row = step == 4 ? 4 * count : 4;
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < 4; c++)
            {
                int start = r * row + c;
                one[start] = two[start];
                for (int left = count - 1; left > 0; left--)
                {
                    for (int k = 0; k < left; k++)
                    {
                        two[start + k * step] = (two[start + k * step] + two[start + (k + 1) * step]) / 2;
                    }
                    one[start + (count - left) * step] = two[start];
                }
            }
        }
        return (one, two);
    }

    // The numbers between two; rounding is far below the slack allowed
    private readonly record struct Interval(double Low, double High)
    {
        public Interval Squared => Low >= 0 ? new(Low * Low, High * High) : High <= 0 ? new(High * High, Low * Low) : new(0, Math.Max(Low * Low, High * High));

        public Interval Root => new(Math.Sqrt(Math.Max(0, Low)), Math.Sqrt(Math.Max(0, High)));

        public static Interval operator +(Interval a, Interval b) => new(a.Low + b.Low, a.High + b.High);

        public static Interval operator -(Interval a, Interval b) => new(a.Low - b.High, a.High - b.Low);

        public static Interval operator *(double a, Interval b) => a >= 0 ? new(a * b.Low, a * b.High) : new(a * b.High, a * b.Low);

        public static Interval operator *(Interval a, Interval b)
        {
            double p = a.Low * b.Low, q = a.Low * b.High, r = a.High * b.Low, s = a.High * b.High;
            return new(Math.Min(Math.Min(p, q), Math.Min(r, s)), Math.Max(Math.Max(p, q), Math.Max(r, s)));
        }

        // By a positive one
        public static Interval operator /(Interval a, Interval b) => new(a.Low >= 0 ? a.Low / b.High : a.Low / b.Low, a.High >= 0 ? a.High / b.Low : a.High / b.High);
    }
}
