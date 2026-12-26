// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Construction.Surfaces;

/// <summary>
/// A crease of a Gordon surface: the largest turn of its normal (radians) across a knot line, whether the line is one of
/// constant u (it runs along the guides), its parameter, and the point.
/// </summary>
internal readonly record struct GordonCrease(double Angle, bool IsConstantU, double Line, Point3D Point);

/// <summary>
/// Kerf (decision 84103): the creases of a Gordon surface, measured in one place for the choice of surface and for the
/// warning. A crease can only lie on a knot repeated as often as the degree, where the surface's row of poles is its line
/// there and the rows either side give the slopes across, so the turn is computed from the poles, not by differences.
/// </summary>
internal static class GordonCreases
{
    // Parameters nearer than this are one, as everywhere in the Gordon construction
    private const double Same = 1e-9;

    // How much more than a curve's own corner the surface may turn between it and the next curve and still be excused by it:
    // between two curves with corners the turn can peak above both, as in a wavy network of polylines
    private const double Excused = 1.5;

    /// <summary>
    /// The largest crease on the lines where no curve across turns a corner of its own (<c>Free</c>), and on the others
    /// where the surface turns by more than those corners explain (<c>Beside</c>): a corner is its curve's own, and as far as
    /// the curves either side of that one a turn of up to <see cref="Excused"/> times it is taken for it, and nothing said.
    /// A line that turns by more, or farther off, is said to turn by the most it does anywhere. <paramref name="profiles"/> and <paramref name="guides"/> are the curves the
    /// surface was made through, <paramref name="profileV"/> and <paramref name="guideU"/> their parameters on it. Every
    /// peak that could pass <paramref name="limit"/> is refined; with <paramref name="isFull"/> false, not once a sample
    /// has passed it on a free line, as the answer is then known.
    /// </summary>
    public static (GordonCrease? Free, GordonCrease? Beside) Of(BSplineSurface surface, IReadOnlyList<BSplineCurve3D> profiles, IReadOnlyList<double> profileV,
                                                                IReadOnlyList<BSplineCurve3D> guides, IReadOnlyList<double> guideU, double limit, bool isFull)
    {
        GordonCrease? free = null, beside = null;
        bool isRational = surface.IsURational || surface.IsVRational;
        foreach (bool isConstantU in (bool[])[true, false])
        {
            var s = isConstantU ? surface : surface.SwappedUV();
            var (across, at) = isConstantU ? (profiles, profileV) : (guides, guideU);
            bool isRound = s.IsUPeriodic;
            int rows = s.UControlPointCount, each = (isRational ? 2 : 1) * (Math.Max(s.UDegree, s.VDegree) + 2), row = 0;
            double first = s.UKnot(1), length = s.UKnot(s.UKnotCount) - first;
            // Round a closed surface the seam is a line like the others, its row of poles the first
            for (int k = isRound ? 1 : 2; k < s.UKnotCount; k++)
            {
                Cancellation.ThrowIfRequested();
                row += k == 1 ? 0 : s.UMultiplicity(k);
                if (s.UMultiplicity(k) < s.UDegree)
                    continue;
                BSplineCurve3D before = Row(s, (row + rows - 1) % rows), line = Row(s, row), after = Row(s, (row + 1) % rows);
                double unit = (s.UKnot(k) - first) / length;
                double[] corners = [.. Enumerable.Range(0, across.Count).Where(i => HasCorner(across[i], unit)).Select(i => at[i]).Order()];
                GordonCrease On(double from, double to)
                {
                    var (angle, where) = Largest(Turn, s, from, to, each, limit, isFull || corners.Length > 0);
                    return new GordonCrease(angle, isConstantU, s.UKnot(k), line.Evaluate(where));
                }
                if (corners.Length == 0)
                {
                    if (On(s.VKnot(1), s.VKnot(s.VKnotCount)) is var whole && whole.Angle > (free?.Angle ?? 0))
                        free = whole;
                    if (!isFull && free is { } known && known.Angle > limit)
                        return (free, beside);
                    continue;
                }
                // Between each two curves, what the corners of those two excuse: the surface's own turn at the curve, as a
                // smooth curve has none there whatever its speed. What is said of the line is then its largest turn anywhere
                double[] sides = [s.VKnot(1), .. at.Where(t => t > s.VKnot(1) + Same && t < s.VKnot(s.VKnotCount) - Same).Order(), s.VKnot(s.VKnotCount)];
                double[] own = [.. sides.Select(t => corners.Any(c => Math.Abs(c - t) <= Same || (s.IsVPeriodic && Math.Abs(Math.Abs(c - t) - (sides[^1] - sides[0])) <= Same)) ? Excused * Turn(t) : 0)];
                GordonCrease[] cells = [.. Enumerable.Range(0, sides.Length - 1).Select(c => On(sides[c], sides[c + 1]))];
                if (cells.Where((cell, c) => cell.Angle > limit && cell.Angle > Math.Max(own[c], own[c + 1])).Any()
                    && cells.MaxBy(cell => cell.Angle) is var worst && worst.Angle > (beside?.Angle ?? 0))
                    beside = worst;

                double Turn(double t)
                {
                    Point3D p = line.Evaluate(t);
                    Vector3D along = line.Derivative(t, 1), a = (p - before.Evaluate(t)).Cross(along), b = (after.Evaluate(t) - p).Cross(along);
                    // Where a side has collapsed (a tip) there is no normal to turn
                    double least = 1e-12 * along.Magnitude * along.Magnitude;
                    return a.Magnitude > least && b.Magnitude > least ? Math.Atan2(a.Cross(b).Magnitude, a.Dot(b)) : 0;
                }
            }
        }
        return (free, beside);
    }

    /// <summary>Whether the curve turns a corner at a fraction of its range: a knot there of its degree's multiplicity, its
    /// poles either side in different directions.</summary>
    internal static bool HasCorner(BSplineCurve3D curve, double unit)
    {
        double first = curve.FirstParameter, length = curve.LastParameter - first;
        int pole = 1, poles = curve.ControlPointCount;
        bool Turns(Point3D from, Point3D at, Point3D to)
        {
            Vector3D before = at - from, after = to - at;
            return Math.Atan2(before.Cross(after).Magnitude, before.Dot(after)) > GordonSmoothing.LeastCrease;
        }
        // The seam of a closed one
        if (unit <= Same)
            return curve.Pole(1).DistanceTo(curve.Pole(poles)) <= Same * length
                ? Turns(curve.Pole(poles - 1), curve.Pole(1), curve.Pole(2)) : curve.IsPeriodic && Turns(curve.Pole(poles), curve.Pole(1), curve.Pole(2));
        for (int k = 2; k < curve.KnotCount; k++)
        {
            pole += curve.Multiplicity(k);
            if (curve.Multiplicity(k) >= curve.Degree && Math.Abs((curve.Knot(k) - first) / length - unit) <= Same)
                return Turns(curve.Pole(pole - 1), curve.Pole(pole), curve.Pole(pole % poles + 1));
        }
        return false;
    }

    // The largest turn from one parameter to another: at `each` points on every span, and every peak of them that could
    // pass the limit, or be the largest, refined by golden sections
    private static (double Angle, double At) Largest(Func<double, double> turn, BSplineSurface s, double from, double to, int each, double limit, bool isFull)
    {
        // The share of the largest a sample must read for its peak to be refined: samples this close read a peak only a little low
        const double Peak = 0.25;
        List<double> sites = [from];
        for (int j = 1; j < s.VKnotCount; j++)
        {
            double low = Math.Max(from, s.VKnot(j)), high = Math.Min(to, s.VKnot(j + 1));
            for (int g = 0; high - low > Same && g < each; g++)
                sites.Add(low + (high - low) * (g + 0.5) / each);
        }
        sites.Add(to);
        double[] values = [.. sites.Select(turn)];
        int most = Enumerable.Range(0, values.Length).MaxBy(i => values[i]);
        var (angle, at) = (values[most], sites[most]);
        if ((!isFull && angle > limit) || angle < Peak * limit)
            return (angle, at);
        for (int i = 0; i < values.Length; i++)
        {
            if (values[i] < Peak * angle || (i > 0 && values[i - 1] > values[i]) || (i + 1 < values.Length && values[i + 1] > values[i]))
                continue;
            const double Golden = 0.6180339887498949;
            double a = sites[Math.Max(0, i - 1)], b = sites[Math.Min(sites.Count - 1, i + 1)];
            double x = b - Golden * (b - a), y = a + Golden * (b - a), fx = turn(x), fy = turn(y);
            for (int step = 0; step < 30; step++)
                if (fx > fy)
                    (b, y, fy, x, fx) = (y, x, fx, y - Golden * (y - a), turn(y - Golden * (y - a)));
                else
                    (a, x, fx, y, fy) = (x, y, fy, x + Golden * (b - x), turn(x + Golden * (b - x)));
            if (Math.Max(fx, fy) > angle)
                (angle, at) = fx > fy ? (fx, x) : (fy, y);
        }
        return (angle, at);
    }

    // The row's poles (from 0) as a curve in v
    private static BSplineCurve3D Row(BSplineSurface surface, int row)
    {
        int count = surface.VControlPointCount;
        bool isRational = surface.IsURational || surface.IsVRational;
        var poles = new Point3D[count];
        double[] weights = isRational ? new double[count] : [];
        for (int k = 0; k < count; k++)
        {
            poles[k] = surface.Pole(row + 1, k + 1);
            if (isRational)
                weights[k] = surface.Weight(row + 1, k + 1);
        }
        return new BSplineCurve3D(poles, [.. surface.VKnots], [.. surface.VMultiplicities], surface.VDegree, surface.IsVPeriodic, weights);
    }
}
