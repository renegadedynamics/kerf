namespace Kerf.Modeling;

/// <summary>
/// The dense measure every measured figure is taken by (decisions 96601 and 98702, the owner's rule of 18 December): a
/// measure along a curve is parted at every knot of every curve and surface it runs along, each part sampled at several
/// points (its degree plus two at least), and every local largest refined between its neighbors, so a feature of a few
/// short spans, a tooth between even samples, is seen. The figures stay sampled: the largest found, not a bound; each is
/// stated through <see cref="Figure.Measured"/>, which adds its rounding (decision 98701). First written for the patch's
/// measures (<see cref="PatchBuilder"/>), shared since.
/// </summary>
internal static partial class DenseMeasure
{
    // Samples along a whole measure at least, each local largest then refined (decision 3318)
    internal const int MeasureSamples = 128;

    // Brent's steps a peak under a measure's share is first refined by (decision 98702)
    internal const int CoarseSteps = 10;

    // Points a span at least, a measure's part between two breaks
    internal const int SpanPoints = 8;

    /// <summary>A measure's breaks, as fractions of the way along it in [0, 1], and the points each part takes at least.</summary>
    internal sealed class Breaks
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
            var cancel = Cancellation.Current;
            var uv = sites.Select(path).ToArray();
            for (int k = 0; k + 1 < sites.Length; k++)
            {
                if ((k & 63) == 63)
                    Cancellation.ThrowIfRequested(cancel);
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
    }

    /// <summary>A face's surface's distinct knots across u and v (every period's, where it wraps, as asked), and the points a
    /// span takes: a B-spline's, a trimmed or offset surface's basis's, an extrusion's or revolution's curve's.</summary>
    internal sealed record SurfaceSpans(double[] U, double[] V, double UPeriod, double VPeriod, int Each)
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

        internal static SurfaceSpans? Of(Surface? surface)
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
    internal static (double[] Knots, int Each) Stretches(Curve3D curve, Interval range)
    {
        var (knots, each) = NetworkBuilder.Stretches(curve, range);
        var warps = Warps(curve, range);
        if (warps.Count > 0)
            knots = [.. knots.Concat(warps).Where(x => x > range.Minimum && x < range.Maximum).Distinct().Order()];
        return (knots, each + 1);
    }

    // How finely a rational span is parted: its control polygon into eight lengths at most
    internal const int WarpParts = 8;

    /// <summary>
    /// Breaks inside a rational B-spline's spans (PTB review 2): weights can crowd a span's parameter (a Möbius warp), so a
    /// span's shape lies in a sliver of its parameter that points even in it step over. Each span, as its rational Bézier
    /// form (the blossom of the homogeneous curve at its ends, by de Boor's algorithm), is halved in its parameter (de Casteljau) until each
    /// piece's control polygon is at most an eighth of the span's: by the convex hull property (positive weights) a
    /// piece's curve is no longer than its polygon, so every piece of the curve is short in space whatever its parameter.
    /// The pieces' ends are the breaks. A trimmed or offset curve's are its basis's. Halved 40 times at most (a piece then
    /// a trillionth of its span's parameter). None for a polynomial curve, whose parameter can't crowd that way.
    /// </summary>
    internal static List<double> Warps(Curve3D curve, Interval range)
    {
        var breaks = new List<double>();
        var basis = curve;
        while (true)
        {
            if (basis is TrimmedCurve3D t)
                basis = t.BasisCurve;
            else if (basis is OffsetCurve3D o)
                basis = o.BasisCurve;
            else
                break;
        }
        if (basis is not BSplineCurve3D b || !b.IsRational)
            return breaks;
        if (b.IsPeriodic)
            b = b.WithNonPeriodic();
        int p = b.Degree;
        var poles = b.ControlPoints;
        var weights = b.Weights;
        var u = b.KnotSequence;
        int n = poles.Count - 1;
        if (weights.Count != poles.Count || u.Count != n + p + 2)
            return breaks;
        var pw = new (double X, double Y, double Z, double W)[n + 1];
        for (int i = 0; i <= n; i++)
            pw[i] = (weights[i] * poles[i].X, weights[i] * poles[i].Y, weights[i] * poles[i].Z, weights[i]);
        var cancel = Cancellation.Current;
        // Each span of the domain (u[p] to u[n + 1]), clamped or not: its rational Bézier poles, the blossom of the
        // homogeneous curve at (a, ..., a, b, ..., b), by de Boor's algorithm with the span's ends as its arguments
        var d = new (double X, double Y, double Z, double W)[p + 1];
        var ts = new double[p + 1];
        for (int k = p; k <= n; k++)
        {
            double a = u[k], c = u[k + 1];
            if (!(c > a))
                continue;
            if (((k - p) & 63) == 63)
                Cancellation.ThrowIfRequested(cancel);
            var bezier = new (double X, double Y, double Z, double W)[p + 1];
            for (int i = 0; i <= p; i++)
            {
                for (int r = 1; r <= p; r++)
                    ts[r] = r <= p - i ? a : c;
                for (int j = 0; j <= p; j++)
                    d[j] = pw[j + k - p];
                for (int r = 1; r <= p; r++)
                    for (int j = p; j >= r; j--)
                    {
                        int at = j + k - p;
                        double alpha = (ts[r] - u[at]) / (u[at + p - r + 1] - u[at]);
                        d[j] = ((1 - alpha) * d[j - 1].X + alpha * d[j].X, (1 - alpha) * d[j - 1].Y + alpha * d[j].Y,
                                (1 - alpha) * d[j - 1].Z + alpha * d[j].Z, (1 - alpha) * d[j - 1].W + alpha * d[j].W);
                    }
                bezier[i] = d[p];
            }
            Halve(bezier, a, c, range, breaks);
        }
        return breaks;

        static double Polygon((double X, double Y, double Z, double W)[] h)
        {
            double length = 0;
            for (int i = 0; i + 1 < h.Length; i++)
            {
                double dx = h[i + 1].X / h[i + 1].W - h[i].X / h[i].W, dy = h[i + 1].Y / h[i + 1].W - h[i].Y / h[i].W, dz = h[i + 1].Z / h[i + 1].W - h[i].Z / h[i].W;
                length += Math.Sqrt(dx * dx + dy * dy + dz * dz);
            }
            return length;
        }

        static void Halve((double X, double Y, double Z, double W)[] span, double from, double to, Interval range, List<double> into)
        {
            if (!(to > range.Minimum) || !(from < range.Maximum) || !(to > from))
                return;
            double target = Polygon(span) / WarpParts;
            if (!(target > 0) || span.Any(h => !(h.W > 0)))
                return;
            var stack = new Stack<((double X, double Y, double Z, double W)[] H, double From, double To, int Depth)>();
            stack.Push((span, from, to, 0));
            while (stack.Count > 0)
            {
                var (h, t0, t1, depth) = stack.Pop();
                if (depth >= 40 || Polygon(h) <= target)
                    continue;
                // de Casteljau at the middle: the left piece's poles down the first column, the right's up the last
                int d = h.Length - 1;
                var work = ((double X, double Y, double Z, double W)[])h.Clone();
                var left = new (double X, double Y, double Z, double W)[d + 1];
                var right = new (double X, double Y, double Z, double W)[d + 1];
                left[0] = work[0];
                right[d] = work[d];
                for (int level = 1; level <= d; level++)
                {
                    for (int i = 0; i + level <= d; i++)
                        work[i] = (0.5 * (work[i].X + work[i + 1].X), 0.5 * (work[i].Y + work[i + 1].Y), 0.5 * (work[i].Z + work[i + 1].Z), 0.5 * (work[i].W + work[i + 1].W));
                    left[level] = work[0];
                    right[d - level] = work[d - level];
                }
                double middle = 0.5 * (t0 + t1);
                into.Add(middle);
                stack.Push((left, t0, middle, depth + 1));
                stack.Push((right, middle, t1, depth + 1));
            }
        }
    }

    /// <summary>A curve on a surface's breaks inside its range, as <see cref="Stretches(Curve3D, Interval)"/>.</summary>
    internal static (double[] Knots, int Each) Stretches(Curve2D curve, Interval range)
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


    /// <summary>
    /// The nearest point of one curve to a measure's points, taken in order along it: Newton's steps from the last foot,
    /// kept where they land within <c>accept</c> of the point, else the curve's own projection (the global nearest) and the
    /// nearer of the two. On a curve of many spans the projection is costly, and a measure of every span takes thousands
    /// of points. A foot found locally is a point of the curve, so its distance is never less than the true one: a figure
    /// from it may overstate by as much as accept, never understate.
    /// </summary>
    internal sealed class Near(Curve3D curve, Interval range, double accept)
    {
        // Readonly, and the last foot one double (NaN for none): one measure's own, but nothing in it reads half written
        private readonly Curve3D _curve = curve;
        private readonly Interval _range = range;
        private readonly double _accept = accept;
        private double _t = double.NaN;

        public (double T, Point3D At) Foot(Point3D p)
        {
            (double T, Point3D At)? local = null;
            if (!double.IsNaN(_t))
            {
                local = Newton(_curve, _range, p, _t);
                if (local.Value.At.DistanceTo(p) <= _accept)
                {
                    _t = local.Value.T;
                    return local.Value;
                }
            }
            var global = Newton(_curve, _range, p, ParameterNear(_curve, _range, p));
            if (local is { } l && l.At.DistanceTo(p) < global.At.DistanceTo(p))
                global = l;
            _t = global.T;
            return global;
        }

        public double Distance(Point3D p) => Foot(p).At.DistanceTo(p);

        public double Parameter(Point3D p) => Foot(p).T;
    }

    // Newton's steps toward the foot of p on the curve from t, within the range, each taken only if it comes nearer
    internal static (double T, Point3D At) Newton(Curve3D curve, Interval range, Point3D p, double t)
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


    // The largest value of f over [0, 1]: sampled at the sites given (every span of what it runs along, decision 96601;
    // 0 and 1 among them, in order), each local largest then refined by Brent's method between its neighbors (decision
    // 3318). Infinite if f is NaN anywhere it is taken (Max skips NaN, which would hide a point that can't be measured), so
    // the measure refuses it. The largest found, not a bound
    internal static double Largest(Func<double, double> given, double[] sites) => LargestAt(given, sites).Value;

    /// <summary>
    /// The largest value of <paramref name="given"/> over the sites' range and where it was found: sampled at every site
    /// (in order), and every local largest of the samples at or above <paramref name="floor"/> refined by Brent's method
    /// between its neighbors (decision 98702: every peak, not the largest few; the floor, where a producer states one, is
    /// the level below which a peak can't matter, such as rounding's). Infinite where the function is NaN anywhere taken.
    /// The caller's cancellation is honored between points. A <paramref name="precision"/> above 0 finds each peak's place to
    /// that share of its bracket (two sites' width), its value to about the square of it: a measure whose points are costly
    /// stops there rather than at rounding. A <paramref name="share"/> above 0 refines a peak sampled under that share of
    /// the largest so far coarsely first (<see cref="CoarseSteps"/> steps), and fully only where it climbs past the share:
    /// every peak is refined (a polynomial span can peak several times above its samples, so no peak is skipped), the
    /// costly full refinement kept for those that could matter. A peak's figure is never below its samples, and includes
    /// what it could still rise in its last bracket at the samples' slope beside it.
    /// </summary>
    internal static (double Value, double At) LargestAt(Func<double, double> given, double[] sites, double floor = double.NegativeInfinity, double precision = 0, double share = 0)
    {
        bool unmeasured = false;
        double F(double s)
        {
            double value = given(s);
            unmeasured |= double.IsNaN(value);
            return value;
        }
        // A measure of many spans takes long: the caller's cancellation (and any time limit set with Cancellation.Within) is honored between points
        var cancel = Cancellation.Current;
        int n = sites.Length - 1;
        var values = new double[n + 1];
        for (int k = 0; k <= n; k++)
        {
            if ((k & 63) == 63)
                Cancellation.ThrowIfRequested(cancel);
            values[k] = F(sites[k]);
        }
        if (unmeasured)
            return (double.PositiveInfinity, sites[0]);
        (double Value, double At) best = (values[0], sites[0]);
        for (int k = 1; k <= n; k++)
            if (values[k] > best.Value)
                best = (values[k], sites[k]);
        // Every local largest at or above the floor: each refined by Brent's method between its neighbors, its figure the
        // largest seen plus what it could still rise in its last bracket at the steepest slope the samples beside it show (a peak at a kink rises linearly, not quadratically, to its top). A peak sampled under the
        // share of the largest sampled is refined coarsely (CoarseSteps of Brent's), and fully only where it, with its possible
        // rise, climbs past the share of the largest so far (decision 98704: every peak, no share floor)
        var peaks = new List<int>();
        // A site inside a run of equal samples (a plateau) is looked at too: a bump between equal samples is a peak the
        // samples can't show (the review of round 2); refined coarsely, fully only where it rises above them
        var plateau = new HashSet<int>();
        for (int k = 0; k <= n; k++)
        {
            double left = k > 0 ? values[k - 1] : double.NegativeInfinity, right = k < n ? values[k + 1] : double.NegativeInfinity;
            if (values[k] < left || values[k] < right || values[k] < floor)
                continue;
            if (values[k] == left && values[k] == right)
                plateau.Add(k);
            peaks.Add(k);
        }
        // In the sites' order (a measure's feet are found from its last: Near), those sampled at or above the share first,
        // then the rest
        double level = share * best.Value;
        int done = 0;
        foreach (bool upper in new[] { true, false })
            foreach (int k in peaks)
            {
                if ((values[k] >= level) != upper)
                    continue;
                if ((++done & 15) == 15)
                    Cancellation.ThrowIfRequested(cancel);
                double lo = sites[Math.Max(0, k - 1)], hi = sites[Math.Min(n, k + 1)];
                double slope = 0;
                if (k > 0)
                    slope = Math.Max(slope, Slope(sites[k], values[k], sites[k - 1], values[k - 1], hi - lo));
                if (k < n)
                    slope = Math.Max(slope, Slope(sites[k], values[k], sites[k + 1], values[k + 1], hi - lo));
                if (plateau.Contains(k))
                {
                    var flat = RefinePeak(F, lo, hi, sites[k], values[k], slope, 0, CoarseSteps);
                    if (!(flat.Value > values[k]))
                        continue;
                }
                if (!upper)
                {
                    var coarse = RefinePeak(F, lo, hi, sites[k], values[k], slope, 0, CoarseSteps);
                    if (coarse.Value < share * best.Value)
                    {
                        // Refined coarsely, with what it could still rise, it stays under the share: kept as found so (no less
                        // than its samples, its rise included)
                        if (coarse.Value > best.Value)
                            best = coarse;
                        continue;
                    }
                }
                var found = RefinePeak(F, lo, hi, sites[k], values[k], slope, precision * (hi - lo), 60);
                if (found.Value > best.Value)
                    best = found;
            }
        return unmeasured ? (double.PositiveInfinity, best.At) : best;
    }

    // The least step a peak is sought by about x: Brent's own 1e-10 relative, 1e-12 absolute
    private static double LeastStep(double x) => 1e-10 * Math.Abs(x) + 1e-12;

    /// <summary>
    /// How steeply a measure falls from its value at x to that at another place, for what a peak could still rise: over the
    /// least step (1e-10 of x and 1e-12) at least, as the bracket it is multiplied by is a few least steps. Two breaks may
    /// be one knot found two ways, 1e-16 to 1e-13 apart, and the values' rounding over that gap is no slope (decision 99704).
    /// </summary>
    internal static double Slope(double x, double fx, double at, double value, double bracket) =>
        at == x ? 0 : Math.Abs(fx - value) / Math.Max(Math.Abs(at - x), Math.Min(LeastStep(x), 0.5 * bracket));

    // Brent's minimization of -f on [a, b] from x (golden sections and parabolic steps), returning the largest f seen
    internal static double BrentLargest(Func<double, double> f, double a, double b, double x, double fx) => BrentLargestAt(f, a, b, x, fx).Value;

    // A peak's place is found to within `absolute` in x (0: Brent's own 1e-10 relative, 1e-12 absolute); its value then to
    // the square of that, as a smooth largest is flat about its peak
    internal static (double Value, double At) BrentLargestAt(Func<double, double> f, double a, double b, double x, double fx, double absolute = 0)
    {
        var (value, at, _, _) = BrentBracket(f, a, b, x, fx, absolute, 60);
        return (value, at);
    }

    // Brent's steps on a peak (at most `steps`), then its figure: the largest seen plus the slope given times the bracket left,
    // what the function could still rise there were the peak a kink (decision 98702: a located peak may otherwise sit below
    // the truth by its slope times the bracket); never less than the value sampled
    internal static (double Value, double At) RefinePeak(Func<double, double> f, double a, double b, double x, double fx, double slope, double absolute, int steps)
    {
        var (value, at, width, near) = BrentBracket(f, a, b, x, fx, absolute, steps);
        // The steeper of the samples' slope beside the peak and that of Brent's own last points about it: a tent narrower
        // than the samples' spacing is steeper than their secant (the review of round 2)
        double steepest = Math.Max(double.IsFinite(slope) ? slope : 0, double.IsFinite(near) ? near : 0);
        return (Math.Max(fx, value + steepest * width), at);
    }

    // Brent's minimization of -f on [a, b] from x, at most `steps` steps: the largest f seen, where, the bracket's width left,
    // and the steepest slope from its best point to the other two it keeps (its last points about the peak)
    internal static (double Value, double At, double Width, double Slope) BrentBracket(Func<double, double> f, double a, double b, double x, double fx, double absolute, int steps)
    {
        const double golden = 0.3819660112501051;
        double given = b - a, w = x, v = x, fw = -fx, fv = -fx, fxm = -fx, d = 0, e = 0, largest = fx, at = x;
        for (int iteration = 0; iteration < steps; iteration++)
        {
            double m = 0.5 * (a + b), tol1 = Math.Max(LeastStep(x), 0.5 * absolute), tol2 = 2 * tol1;
            if (Math.Abs(x - m) <= tol2 - 0.5 * (b - a))
                break;
            bool goldenStep = true;
            if (Math.Abs(e) > tol1)
            {
                double r = (x - w) * (fxm - fv), q = (x - v) * (fxm - fw), p = (x - v) * q - (x - w) * r;
                q = 2 * (q - r);
                if (q > 0)
                    p = -p;
                q = Math.Abs(q);
                double previous = e;
                e = d;
                if (Math.Abs(p) < Math.Abs(0.5 * q * previous) && p > q * (a - x) && p < q * (b - x))
                {
                    d = p / q;
                    double u0 = x + d;
                    if (u0 - a < tol2 || b - u0 < tol2)
                        d = x < m ? tol1 : -tol1;
                    goldenStep = false;
                }
            }
            if (goldenStep)
            {
                e = (x < m ? b : a) - x;
                d = golden * e;
            }
            double u = Math.Abs(d) >= tol1 ? x + d : x + (d > 0 ? tol1 : -tol1);
            double fu = -f(u);
            if (-fu > largest)
                (largest, at) = (-fu, u);
            if (fu <= fxm)
            {
                if (u < x)
                    b = x;
                else
                    a = x;
                (v, fv, w, fw, x, fxm) = (w, fw, x, fxm, u, fu);
            }
            else
            {
                if (u < x)
                    a = u;
                else
                    b = u;
                if (fu <= fw || w == x)
                    (v, fv, w, fw) = (w, fw, u, fu);
                else if (fu <= fv || v == x || v == w)
                    (v, fv) = (u, fu);
            }
        }
        double slope = 0;
        foreach (var (p, fp) in new[] { (w, fw), (v, fv) })
            if (p != x && double.IsFinite(fp))
                slope = Math.Max(slope, Slope(x, fxm, p, fp, given));
        return (largest, at, b - a, slope);
    }

    internal static double ParameterNear(Curve3D curve, Interval range, Point3D p)
    {
        double best = range.Minimum, bestDistance = curve.Evaluate(range.Minimum).DistanceTo(p);
        if (curve.Evaluate(range.Maximum).DistanceTo(p) < bestDistance)
            (best, bestDistance) = (range.Maximum, curve.Evaluate(range.Maximum).DistanceTo(p));
        foreach (var foot in curve.Project(p))
        {
            var t = foot.Parameter;
            if (curve.IsPeriodic && curve.Period > 0)
            {
                while (t < range.Minimum - 1e-12)
                    t += curve.Period;
                while (t > range.Maximum + 1e-12)
                    t -= curve.Period;
            }
            if (t >= range.Minimum - 1e-12 && t <= range.Maximum + 1e-12 && foot.Distance < bestDistance)
                (best, bestDistance) = (Math.Clamp(t, range.Minimum, range.Maximum), foot.Distance);
        }
        return best;
    }

    /// <summary>
    /// Where a measure over [<paramref name="a"/>, <paramref name="b"/>] is sampled: both ends, every break strictly
    /// inside, and each part between two at <paramref name="each"/> points evenly (decision 98702: every knot span of what
    /// it runs along, several points a span). Breaks outside the range, repeated or not a number are left out.
    /// </summary>
    internal static double[] Sites(double a, double b, IEnumerable<double> breaks, int each)
    {
        var at = new SortedSet<double> { a, b };
        foreach (double x in breaks)
            if (x > a && x < b)
                at.Add(x);
        var ends = at.ToArray();
        each = Math.Max(1, each);
        var sites = new List<double>(ends.Length * each + 1);
        for (int k = 0; k + 1 < ends.Length; k++)
            for (int g = 0; g < each; g++)
                sites.Add(ends[k] + (ends[k + 1] - ends[k]) * g / each);
        sites.Add(b);
        return [.. sites];
    }

    /// <summary>
    /// The largest value of <paramref name="f"/> over a rectangle of two parameters and where it was found: sampled at
    /// every pair of the sites given across (<paramref name="us"/>) and along (<paramref name="vs"/>), each in order and
    /// placed on every knot span as <see cref="Sites"/> places them, and every local largest of the grid (no less than
    /// its eight neighbors) at or above <paramref name="floor"/> refined by Brent's method in each parameter in turn
    /// between its neighbors, until a round gains nothing (decision 98702). Infinite where f is NaN anywhere taken. The
    /// caller's cancellation is honored between rows and peaks.
    /// </summary>
    internal static (double Value, double U, double V) LargestAt(Func<double, double, double> f, double[] us, double[] vs, double floor = double.NegativeInfinity)
    {
        bool unmeasured = false;
        double F(double u, double v)
        {
            double value = f(u, v);
            unmeasured |= double.IsNaN(value);
            return value;
        }
        var cancel = Cancellation.Current;
        int nu = us.Length, nv = vs.Length;
        var values = new double[nu, nv];
        (double Value, double U, double V) best = (double.NegativeInfinity, us[0], vs[0]);
        for (int i = 0; i < nu; i++)
        {
            Cancellation.ThrowIfRequested(cancel);
            for (int j = 0; j < nv; j++)
            {
                values[i, j] = F(us[i], vs[j]);
                if (values[i, j] > best.Value)
                    best = (values[i, j], us[i], vs[j]);
            }
        }
        if (unmeasured)
            return (double.PositiveInfinity, best.U, best.V);
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
            {
                double here = values[i, j];
                if (!(here >= floor))
                    continue;
                bool peak = true, flat = true;
                for (int di = -1; di <= 1 && peak; di++)
                    for (int dj = -1; dj <= 1; dj++)
                    {
                        int a = i + di, b = j + dj;
                        if ((di == 0 && dj == 0) || a < 0 || a >= nu || b < 0 || b >= nv)
                            continue;
                        if (values[a, b] > here)
                        {
                            peak = false;
                            break;
                        }
                        flat &= values[a, b] == here;
                    }
                if (!peak || flat)
                    continue;
                Cancellation.ThrowIfRequested(cancel);
                double u0 = us[Math.Max(0, i - 1)], u1 = us[Math.Min(nu - 1, i + 1)], v0 = vs[Math.Max(0, j - 1)], v1 = vs[Math.Min(nv - 1, j + 1)];
                (double Value, double U, double V) at = (here, us[i], vs[j]);
                for (int round = 0; round < 6; round++)
                {
                    double before = at.Value;
                    var alongU = BrentLargestAt(u => F(u, at.V), u0, u1, at.U, at.Value);
                    if (alongU.Value > at.Value)
                        at = (alongU.Value, alongU.At, at.V);
                    var alongV = BrentLargestAt(v => F(at.U, v), v0, v1, at.V, at.Value);
                    if (alongV.Value > at.Value)
                        at = (alongV.Value, at.U, alongV.At);
                    if (!(at.Value > before))
                        break;
                }
                if (at.Value > best.Value)
                    best = at;
            }
        return unmeasured ? (double.PositiveInfinity, best.U, best.V) : best;
    }

    /// <summary>
    /// The largest coordinate magnitude of a curve's poles (a B-spline's or Bézier's, a trimmed or offset curve's basis's)
    /// or, for a curve with none, of the points given on it: what a measure along it rounds with (decision 98701).
    /// </summary>
    internal static double ScaleOf(Curve3D curve, IEnumerable<Point3D> points)
    {
        static double Of(Point3D p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));
        var basis = curve;
        while (true)
        {
            if (basis is TrimmedCurve3D t)
                basis = t.BasisCurve;
            else if (basis is OffsetCurve3D o)
                basis = o.BasisCurve;
            else
                break;
        }
        double most = points.Select(Of).DefaultIfEmpty(0).Max();
        IEnumerable<Point3D> poles = basis switch
        {
            BSplineCurve3D b => b.ControlPoints,
            BezierCurve3D z => z.ControlPoints,
            _ => [],
        };
        foreach (var p in poles)
            most = Math.Max(most, Of(p));
        return most;
    }

    /// <summary>The shortest chord of a curve's knot spans within its range (its whole chord where it has none): the span
    /// length a curvature's rounding grows with (decision 98701).</summary>
    internal static double ShortestSpan(Curve3D curve, Interval range)
    {
        var (knots, _) = Stretches(curve, range);
        double[] at = [range.Minimum, .. knots, range.Maximum];
        double shortest = double.PositiveInfinity;
        double whole = 0;
        var lengths = new double[at.Length - 1];
        for (int k = 0; k + 1 < at.Length; k++)
        {
            // Its polyline through its middle (a closed curve's one span isn't its ends' chord, 0)
            var (a, m, b) = (curve.Evaluate(at[k]), curve.Evaluate(0.5 * (at[k] + at[k + 1])), curve.Evaluate(at[k + 1]));
            lengths[k] = a.DistanceTo(m) + m.DistanceTo(b);
            whole += lengths[k];
        }
        // Spans under a billionth of the whole are knots within rounding of one another, inside which nothing is measured
        foreach (double length in lengths)
            if (length > 1e-9 * whole)
                shortest = Math.Min(shortest, length);
        return double.IsFinite(shortest) ? shortest : 0;
    }

    /// <summary>A curve's degree (a B-spline's or Bézier's, a trimmed or offset curve's basis's; 3 for others).</summary>
    internal static int DegreeOf(Curve3D curve) => curve switch
    {
        TrimmedCurve3D t => DegreeOf(t.BasisCurve),
        OffsetCurve3D o => DegreeOf(o.BasisCurve) + 1,
        BSplineCurve3D b => b.Degree,
        BezierCurve3D z => z.Degree,
        _ => 3,
    };

    /// <summary>A surface's larger degree (a B-spline's or Bézier's, a trimmed or offset surface's basis's; 3 for others).</summary>
    internal static int DegreeOf(Surface surface) => surface switch
    {
        TrimmedSurface t => DegreeOf(t.BasisSurface),
        OffsetSurface o => DegreeOf(o.BasisSurface) + 1,
        BSplineSurface b => Math.Max(b.UDegree, b.VDegree),
        BezierSurface z => Math.Max(z.UDegree, z.VDegree),
        _ => 3,
    };
}
