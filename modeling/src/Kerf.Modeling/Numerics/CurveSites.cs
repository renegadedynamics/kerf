namespace Kerf.Modeling;

/// <summary>Where along a curve something is measured: on every span of it, so that nothing short falls between the places (decisions 3516 and 3546).</summary>
internal static class CurveSites
{
    /// <summary>
    /// Where a curve given is to be measured (decision 3546): the parameters inside its range that part it into stretches
    /// each smooth and of one piece, and the points to take on each. A B-spline's are its knots, at its degree plus one
    /// points a span (four at least); a trimmed curve's and an offset curve's are their basis curve's, which they share
    /// their parameter with (an offset's spans each in three, since it bends more sharply than its basis); a Bézier curve,
    /// a line and a conic are one stretch. A curve of any other kind (there is none today) is parted evenly into 64.
    /// </summary>
    internal static (double[] Knots, int Each) Spans(Curve3D curve, Interval range)
    {
        double[] Inside(IEnumerable<double> at) => [.. at.Where(x => x > range.Minimum && x < range.Maximum).Distinct().Order()];
        // A periodic basis repeats its knots every period: those of every turn the range reaches
        IEnumerable<double> Turns(BSplineCurve3D b)
        {
            if (!b.IsPeriodic)
                return b.Knots;
            double period = b.LastParameter - b.FirstParameter;
            int from = (int)Math.Floor((range.Minimum - b.FirstParameter) / period), to = (int)Math.Ceiling((range.Maximum - b.FirstParameter) / period);
            return Enumerable.Range(from, Math.Max(1, to - from + 1)).SelectMany(turn => b.Knots.Select(k => k + turn * period));
        }
        switch (curve)
        {
            case BSplineCurve3D b:
                return (Inside(Turns(b)), (b.IsRational ? 2 : 1) * Math.Max(4, b.Degree + 1));
            case BezierCurve3D z:
                return ([], Math.Max(4, z.Degree + 1));
            case TrimmedCurve3D trimmed:
                return Spans(trimmed.BasisCurve, range);
            case OffsetCurve3D offset:
                {
                    var (basis, each) = Spans(offset.BasisCurve, range);
                    double[] ends = [range.Minimum, .. basis, range.Maximum];
                    var thirds = new List<double>();
                    for (int k = 0; k + 1 < ends.Length; k++)
                        for (int g = 0; g < 3; g++)
                            thirds.Add(ends[k] + (ends[k + 1] - ends[k]) * g / 3);
                    return (Inside(thirds), each);
                }
            case LineCurve3D or ConicCurve3D:
                return ([], 4);
            default:
                return (Inside(Enumerable.Range(1, 63).Select(k => range.Minimum + (range.Maximum - range.Minimum) * k / 64)), 4);
        }
    }

    /// <summary>A 3D curve's breaks inside its range (decision 3546's stretches: a B-spline's knots, a trimmed or offset
    /// curve's basis's), and the points a span takes, its degree plus two at least.</summary>
    internal static (double[] Knots, int Each) Stretches(Curve3D curve, Interval range)
    {
        var (knots, each) = Spans(curve, range);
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

    /// <summary>
    /// Where a measure over [<paramref name="a"/>, <paramref name="b"/>] is sampled: both ends, every break strictly
    /// inside, and each part between two at <paramref name="each"/> points evenly (decision 3516: every knot span of what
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
}
