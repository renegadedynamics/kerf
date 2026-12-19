namespace Kerf.Modeling;

/// <summary>
/// Where the patch's measures are taken (decision 96601): on every knot span of every curve and surface a measure runs
/// along, not evenly. A measure along a curve is parted at its curve's knots, at the knots of the curves it is measured
/// against (carried onto it by their nearest points), and where its path on a face's surface crosses that surface's knot
/// lines; each part is sampled at eight points or its degree plus two, and never more thinly than 128 over the whole, and
/// every local largest refined between its neighbors. So a feature of a few short spans, a tooth between the even samples,
/// is seen. The figures stay sampled: the largest found, not a bound.
/// </summary>
internal static partial class PatchBuilder
{
    // Points a span at least, a measure's part between two breaks
    private const int SpanPoints = 8;

    /// <summary>A measure's breaks, as fractions of the way along it in [0, 1], and the points each part takes at least.</summary>
    private sealed class Breaks
    {
        private readonly SortedSet<double> _at = [0, 1];

        public int Each { get; private set; } = SpanPoints;

        public void Add(double s)
        {
            if (s > 0 && s < 1)
                _at.Add(s);
        }

        public void Take(int each) => Each = Math.Max(Each, each);

        /// <summary>The breaks strictly inside (0, 1).</summary>
        public IEnumerable<double> Inner() => _at.Where(s => s > 0 && s < 1);

        /// <summary>Where the measure is sampled: each part at Each points, or its share of MeasureSamples if more, its ends
        /// among them.</summary>
        public double[] Sites()
        {
            var at = _at.ToArray();
            var sites = new List<double>(at.Length * Each + 1);
            for (int k = 0; k + 1 < at.Length; k++)
            {
                double a = at[k], b = at[k + 1];
                if (!(b - a > 1e-15))
                    continue;
                int n = Math.Max(Each, (int)Math.Ceiling(MeasureSamples * (b - a)));
                for (int g = 0; g < n; g++)
                    sites.Add(a + (b - a) * g / n);
            }
            sites.Add(1);
            return [.. sites];
        }

        /// <summary>Where the path through the surface's parameters crosses a knot line of it, between the sites, each found by
        /// bisection to 1e-13 of the way, added as breaks.</summary>
        public void Crossings(Func<double, Point2D> path, SurfaceSpans? spans)
        {
            if (spans is null || (spans.U.Length == 0 && spans.V.Length == 0))
                return;
            Take(spans.Each);
            var sites = Sites();
            var uv = sites.Select(path).ToArray();
            for (int k = 0; k + 1 < sites.Length; k++)
                for (int axis = 0; axis < 2; axis++)
                {
                    double x0 = axis == 0 ? uv[k].X : uv[k].Y, x1 = axis == 0 ? uv[k + 1].X : uv[k + 1].Y;
                    foreach (double knot in spans.Between(axis == 0, Math.Min(x0, x1), Math.Max(x0, x1)))
                    {
                        double a = sites[k], b = sites[k + 1];
                        bool rising = x1 > x0;
                        for (int i = 0; i < 50 && b - a > 1e-13; i++)
                        {
                            double m = 0.5 * (a + b), x = axis == 0 ? path(m).X : path(m).Y;
                            if ((x < knot) == rising)
                                a = m;
                            else
                                b = m;
                        }
                        Add(0.5 * (a + b));
                    }
                }
        }
    }

    /// <summary>A face's surface's distinct knots across u and v (every period's, where it wraps, as asked), and the points a
    /// span takes: a B-spline's, a trimmed or offset surface's basis's, an extrusion's or revolution's curve's.</summary>
    private sealed record SurfaceSpans(double[] U, double[] V, double UPeriod, double VPeriod, int Each)
    {
        // The knots strictly between lo and hi, the period's repeats among them
        public IEnumerable<double> Between(bool inU, double lo, double hi)
        {
            var (knots, period) = inU ? (U, UPeriod) : (V, VPeriod);
            if (knots.Length == 0 || !(hi > lo))
                yield break;
            if (period > 0)
            {
                long first = (long)Math.Floor((lo - knots[^1]) / period), last = (long)Math.Ceiling((hi - knots[0]) / period);
                for (long turn = first; turn <= last && turn - first < 1_000_000; turn++)
                    foreach (double k in knots)
                    {
                        double x = k + turn * period;
                        if (x > lo && x < hi)
                            yield return x;
                    }
                yield break;
            }
            foreach (double k in knots)
                if (k > lo && k < hi)
                    yield return k;
        }

        public static SurfaceSpans? Of(Face face) => face.TryGetSurface(out var surface) ? Of(surface) : null;

        private static SurfaceSpans? Of(Surface? surface)
        {
            switch (surface)
            {
                case TrimmedSurface t:
                    return Of(t.BasisSurface);
                case OffsetSurface o:
                    return Of(o.BasisSurface) is { } basis ? basis with { Each = 3 * basis.Each } : null;
                case BSplineSurface b:
                    {
                        var (ub, vb) = b.Bounds;
                        return new([.. b.UKnots.Distinct().Order()], [.. b.VKnots.Distinct().Order()], b.IsUPeriodic ? ub.Maximum - ub.Minimum : 0,
                                   b.IsVPeriodic ? vb.Maximum - vb.Minimum : 0,
                                   (b.IsURational || b.IsVRational ? 2 : 1) * (Math.Max(b.UDegree, b.VDegree) + 2));
                    }
                case ExtrusionSurface e:
                    {
                        var (knots, each) = Stretches(e.BasisCurve, new Interval(e.BasisCurve.FirstParameter, e.BasisCurve.LastParameter));
                        return new(knots, [], e.BasisCurve.IsPeriodic ? e.BasisCurve.Period : 0, 0, each + 1);
                    }
                case RevolutionSurface r:
                    {
                        var (knots, each) = Stretches(r.BasisCurve, new Interval(r.BasisCurve.FirstParameter, r.BasisCurve.LastParameter));
                        return new([], knots, 0, r.BasisCurve.IsPeriodic ? r.BasisCurve.Period : 0, each + 1);
                    }
                default:
                    return null;
            }
        }
    }

    /// <summary>A 3D curve's breaks inside its range (decision 95404's stretches: a B-spline's knots, a trimmed or offset
    /// curve's basis's), and the points a span takes, its degree plus two at least.</summary>
    private static (double[] Knots, int Each) Stretches(Curve3D curve, Interval range)
    {
        var (knots, each) = NetworkBuilder.Stretches(curve, range);
        return (knots, each + 1);
    }

    /// <summary>A curve on a surface's breaks inside its range, as <see cref="Stretches(Curve3D, Interval)"/>.</summary>
    private static (double[] Knots, int Each) Stretches(Curve2D curve, Interval range)
    {
        double[] Inside(IEnumerable<double> at) => [.. at.Where(x => x > range.Minimum && x < range.Maximum).Distinct().Order()];
        IEnumerable<double> Turns(BSplineCurve2D b)
        {
            if (!b.IsPeriodic || !double.IsFinite(range.Minimum) || !double.IsFinite(range.Maximum))
                return b.Knots;
            double period = b.LastParameter - b.FirstParameter;
            int from = (int)Math.Floor((range.Minimum - b.FirstParameter) / period), to = (int)Math.Ceiling((range.Maximum - b.FirstParameter) / period);
            return Enumerable.Range(from, Math.Max(1, to - from + 1)).SelectMany(turn => b.Knots.Select(k => k + turn * period));
        }
        switch (curve)
        {
            case BSplineCurve2D b:
                return (Inside(Turns(b)), (b.IsRational ? 2 : 1) * (b.Degree + 2));
            case BezierCurve2D z:
                return ([], (z.IsRational ? 2 : 1) * (z.Degree + 2));
            case TrimmedCurve2D trimmed:
                return Stretches(trimmed.BasisCurve, range);
            case OffsetCurve2D offset:
                {
                    var (basis, each) = Stretches(offset.BasisCurve, range);
                    double[] ends = [range.Minimum, .. basis, range.Maximum];
                    var thirds = new List<double>();
                    for (int k = 0; k + 1 < ends.Length; k++)
                        for (int g = 0; g < 3; g++)
                            thirds.Add(ends[k] + (ends[k + 1] - ends[k]) * g / 3);
                    return (Inside(thirds), each);
                }
            case LineCurve2D or ConicCurve2D:
                return ([], SpanPoints);
            default:
                return double.IsFinite(range.Minimum) && double.IsFinite(range.Maximum)
                    ? (Inside(Enumerable.Range(1, 63).Select(k => range.Minimum + (range.Maximum - range.Minimum) * k / 64)), SpanPoints)
                    : ([], SpanPoints);
        }
    }

    // Where t lies along the range, as a fraction
    private static double Fraction(Interval range, double t) => (t - range.Minimum) / (range.Maximum - range.Minimum);

    /// <summary>
    /// Where a patch edge's measure parts, as fractions along it (its 3D curve and its curve on the face sharing their
    /// parameter, as the measures take them): its curve's knots, its curve on the face's, where that crosses the face's
    /// surface's knot lines, and the knots of the runs it runs along carried onto it. Their points, too, so the runs' measures
    /// part where it does.
    /// </summary>
    private static (Breaks Breaks, List<Point3D> Points) EdgeBreaks(PatchEdge edge, IEnumerable<Run> along, SurfaceSpans? spans, double accept)
    {
        var (_, curve, range, onFace, onRange) = edge;
        var breaks = new Breaks();
        var (knots, each) = Stretches(curve, range);
        breaks.Take(each);
        foreach (double t in knots)
            breaks.Add(Fraction(range, t));
        var (onKnots, onEach) = Stretches(onFace, onRange);
        breaks.Take(onEach);
        foreach (double t in onKnots)
            breaks.Add(Fraction(onRange, t));
        var onEdge = new Near(curve, range, accept);
        foreach (var run in along)
        {
            var (runKnots, runEach) = Stretches(run.Curve, run.Range);
            breaks.Take(runEach);
            foreach (double t in runKnots)
                breaks.Add(Fraction(range, onEdge.Parameter(run.Curve.Evaluate(t))));
        }
        breaks.Crossings(s => onFace.Evaluate(onRange.Minimum + (onRange.Maximum - onRange.Minimum) * s), spans);
        var points = breaks.Inner().Select(s => curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * s)).ToList();
        return (breaks, points);
    }

    /// <summary>A run's measure's breaks: its curve's knots, and the points given (the breaks of the curves it is measured
    /// against) carried onto it.</summary>
    private static Breaks RunBreaks(Run run, IEnumerable<Point3D> points, double accept)
    {
        var onRun = new Near(run.Curve, run.Range, accept);
        var breaks = new Breaks();
        var (knots, each) = Stretches(run.Curve, run.Range);
        breaks.Take(each);
        foreach (double t in knots)
        {
            double f = Fraction(run.Range, t);
            breaks.Add(run.Forward ? f : 1 - f);
        }
        foreach (var p in points)
        {
            double f = Fraction(run.Range, onRun.Parameter(p));
            breaks.Add(run.Forward ? f : 1 - f);
        }
        return breaks;
    }

    /// <summary>A support face's edge's breaks as points along it: its curve's knots, its curve on the face's, and where that
    /// crosses the face's surface's knot lines; none where it has no curve.</summary>
    private static List<Point3D> SupportPoints(Face support, Edge edge)
    {
        if (edge.IsDefault || !edge.TryGetCurve(out var curve, out var range) || curve is null)
            return [];
        var breaks = new Breaks();
        foreach (double t in Stretches(curve, range).Knots)
            breaks.Add(Fraction(range, t));
        if (edge.CurveOnFace(support).TryGetValue(out var onFace) && onFace is { } pcurve)
        {
            foreach (double t in Stretches(pcurve.Curve, pcurve.Range).Knots)
                breaks.Add(Fraction(pcurve.Range, t));
            var r = pcurve.Range;
            breaks.Crossings(s => pcurve.Curve.Evaluate(r.Minimum + (r.Maximum - r.Minimum) * s), SurfaceSpans.Of(support));
        }
        return [.. breaks.Inner().Select(s => curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * s))];
    }

    /// <summary>
    /// The nearest point of one curve to a measure's points, taken in order along it: Newton's steps from the last foot,
    /// kept where they land within <c>accept</c> of the point, else the curve's own projection (the global nearest) and the
    /// nearer of the two. On a curve of many spans the projection is costly, and a measure of every span takes thousands
    /// of points. A foot found locally is a point of the curve, so its distance is never less than the true one: a figure
    /// from it may overstate by as much as accept, never understate.
    /// </summary>
    private sealed class Near(Curve3D curve, Interval range, double accept)
    {
        private double? _t;

        public Curve3D Curve => curve;

        public Interval Range => range;

        public (double T, Point3D At) Foot(Point3D p)
        {
            (double T, Point3D At)? local = null;
            if (_t is { } t0)
            {
                local = Newton(curve, range, p, t0);
                if (local.Value.At.DistanceTo(p) <= accept)
                {
                    _t = local.Value.T;
                    return local.Value;
                }
            }
            var global = Newton(curve, range, p, ParameterNear(curve, range, p));
            if (local is { } l && l.At.DistanceTo(p) < global.At.DistanceTo(p))
                global = l;
            _t = global.T;
            return global;
        }

        public double Distance(Point3D p) => Foot(p).At.DistanceTo(p);

        public double Parameter(Point3D p) => Foot(p).T;
    }

    // Newton's steps toward the foot of p on the curve from t, within the range, each taken only if it comes nearer
    private static (double T, Point3D At) Newton(Curve3D curve, Interval range, Point3D p, double t)
    {
        t = Math.Clamp(t, range.Minimum, range.Maximum);
        var q = curve.Evaluate(t);
        for (int iteration = 0; iteration < 12; iteration++)
        {
            var d1 = curve.Derivative(t, 1);
            var d2 = curve.Derivative(t, 2);
            var r = q - p;
            double f = r.Dot(d1), df = d1.Dot(d1) + r.Dot(d2);
            if (!(df > 1e-300))
                df = d1.Dot(d1);
            if (!(df > 1e-300))
                break;
            double next = Math.Clamp(t - f / df, range.Minimum, range.Maximum);
            var moved = curve.Evaluate(next);
            if (!(moved.DistanceTo(p) < q.DistanceTo(p)))
                break;
            (t, q) = (next, moved);
            if (Math.Abs(f / df) < 1e-15 * (1 + Math.Abs(t)))
                break;
        }
        return (t, q);
    }

    // The support face's edge's curve, its feet found in order (Near); null where it has none
    private static Near? SupportNear(Edge edge, double accept) =>
        !edge.IsDefault && edge.TryGetCurve(out var curve, out var range) && curve is not null ? new Near(curve, range, accept) : null;
}
