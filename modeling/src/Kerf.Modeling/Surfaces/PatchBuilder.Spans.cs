using static Kerf.Modeling.DenseMeasure;

namespace Kerf.Modeling;

/// <summary>
/// Where the patch's measures are taken (decision 3573): on every knot span of every curve and surface a measure runs
/// along, not evenly. A measure along a curve is parted at its curve's knots, at the knots of the curves it is measured
/// against (carried onto it by their nearest points), and where its path on a face's surface crosses that surface's knot
/// lines; each part is sampled at eight points or its degree plus two, and never more thinly than 128 over the whole, and
/// every local largest refined between its neighbors. So a feature of a few short spans, a tooth between the even samples,
/// is seen. The figures stay sampled: the largest found, not a bound.
/// </summary>
internal static partial class PatchBuilder
{
    // Where t lies along the range, as a fraction
    private static double Fraction(Interval range, double t) => (t - range.Minimum) / (range.Maximum - range.Minimum);

    // Sites nearer together than this are one place to a peak's search (Brent's least step is 1e-10 of the way)
    private const double Twin = 1e-10;

    /// <summary>
    /// <see cref="DenseMeasure.Largest"/> for the patch's measures, whose breaks can be one knot found two ways (the patch
    /// edge's own, and the loop's edge's carried onto it): 1e-13 apart, with a part's samples between them (decision 84307).
    /// Rounding makes one of those the largest of its neighbors, which was then refined between samples 1e-14 apart, and a
    /// peak just beside the knot was never looked for. So a peak is sought between places apart; the samples left out are
    /// still measured, for the largest of them. The largest found, as before, not a bound. Peaks sampled under
    /// <paramref name="floor"/>, rounding's, aren't sought: an edge the patch follows exactly has one at every third site.
    /// </summary>
    private static double Largest(Func<double, double> measure, double[] sites, double floor = double.NegativeInfinity)
    {
        var apart = new List<double>(sites.Length);
        var twins = new List<double>();
        foreach (double s in sites)
        {
            if (apart.Count == 0 || s - apart[^1] >= Twin)
                apart.Add(s);
            // The end is kept, not the site beside it
            else if (s == sites[^1] && apart.Count > 1)
            {
                twins.Add(apart[^1]);
                apart[^1] = s;
            }
            else
                twins.Add(s);
        }
        double largest = DenseMeasure.LargestAt(measure, [.. apart], floor).Value;
        var cancel = Cancellation.Current;
        for (int k = 0; k < twins.Count; k++)
        {
            if ((k & 63) == 63)
                Cancellation.ThrowIfRequested(cancel);
            double value = measure(twins[k]);
            largest = double.IsNaN(value) ? double.PositiveInfinity : Math.Max(largest, value);
        }
        return largest;
    }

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
        var cancel = Cancellation.Current;
        foreach (var run in along)
        {
            var (runKnots, runEach) = Stretches(run.Curve, run.Range);
            breaks.Take(runEach);
            for (int k = 0; k < runKnots.Length; k++)
            {
                if ((k & 63) == 63)
                    Cancellation.ThrowIfRequested(cancel);
                breaks.Add(Fraction(range, onEdge.Parameter(run.Curve.Evaluate(runKnots[k]))));
            }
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
        var cancel = Cancellation.Current;
        int count = 0;
        foreach (var p in points)
        {
            if ((++count & 63) == 0)
                Cancellation.ThrowIfRequested(cancel);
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

    // The support face's edge's curve, its feet found in order (Near); null where it has none
    private static Near? SupportNear(Edge edge, double accept) =>
        !edge.IsDefault && edge.TryGetCurve(out var curve, out var range) && curve is not null ? new Near(curve, range, accept) : null;
}
