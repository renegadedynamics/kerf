using static Kerf.Modeling.DenseMeasure;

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
