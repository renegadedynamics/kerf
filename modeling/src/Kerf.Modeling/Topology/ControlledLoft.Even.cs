namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    // How finely a face's reparametrization may be cut before it is given up (and the face warned of)
    private const int MostMapSpans = 256;
    // How far a reparametrized curve may lie from the section's curve at its mapped parameter, at most, proved span by span
    // (decision 90101): a tenth of the edges' tolerance, so the checks after it still hold the section to 1e-7
    private const double FitTolerance = EdgeTolerance / 10;
    // Far from the origin, the fit's tolerance is at least this share of the curve's furthest pole from it: there 1e-8 mm
    // is within the rounding of the coordinates and of the bound that proves the fit (at 4e5 mm, 1e-8 is 450 units of the
    // last place, and the bound adds a few such units for every coefficient), which no degree can beat. At a high degree
    // the bound's own rounding allowance, 4 (3p + 1)(p + 1) units for each coefficient, is more, and twice that is the floor
    private const double FitRounding = 1e-13;

    // How many poles a column's fit at the exact composition's degree may take, its spans cut finer where rounding asks,
    // before it is given up (and the face warned of)
    private const int MostEvenPoles = 4096;

    // The kernel's highest B-spline degree
    private const int MostDegree = 25;

    /// <summary>
    /// A section's curve across a column in a form whose parameter is known in closed form: u ↦ the section's parameter,
    /// and back. A line or a B-spline as made (its parameter mapped linearly), a conic as its exact rational quadratic.
    /// </summary>
    private sealed record Base(HCurve Curve, Func<double, double> T, Func<double, double> Inverse);

    /// <summary>
    /// Brings a column's sections to pair within <see cref="PairingTolerance"/> (decision 3075), where as made they don't:
    /// one section (the reference) is kept as it is, and each other whose fraction strays from the reference's by more
    /// than half the tolerance is reparametrized, C(φ(u)) with φ a strictly increasing cubic spline fitted so that its
    /// fraction at u is the reference's within a quarter of the tolerance. C(φ(u)) is then fitted at the column's degree
    /// (the largest of its sections' and <paramref name="least"/>, which they are raised to anyway), or the least degree
    /// above it that serves, up to three times the curve's, on one knot vector for every changed section, proved within <see cref="FitTolerance"/> of C(φ(u)) and within a quarter of the pairing's
    /// tolerance of its length (decision 90101; decision 3075 composed it exactly, at three times its degree). Where any
    /// step can't be done the column is left as made, and the departure measured after says so. Returns whether it
    /// changed any section's curve.
    /// </summary>
    private static bool Evened(List<Section> sections, Column column, LoftPairing pairing, bool closed, bool[] approximated, int least)
    {
        var k = sections.Count;
        var curves = column.Curves;
        if (Enumerable.Range(0, k).All(s => sections[s].Pieces[column.Piece[s]].Kind == PieceKind.Line))
            return false;
        if (ColumnDeparture(sections, column, pairing, closed).Largest <= PairingTolerance)
            return false;

        // Each section's fraction as made, at 33 rulings, to choose the reference by
        const int rulings = 32;
        var made = new double[k, rulings + 1];
        for (int s = 0; s < k; s++)
            for (int i = 0; i <= rulings; i++)
                made[s, i] = Fraction(sections, column, s, (double)i / rulings, pairing);
        var bases = new Base?[k];
        for (int s = 0; s < k; s++)
            bases[s] = approximated[s] && sections[s].Pieces[column.Piece[s]].Kind != PieceKind.Conic ? null : BaseOf(sections[s].Pieces[column.Piece[s]], column.TA[s], column.TB[s], curves[s], k > 2 || closed);

        // The reference: the one that leaves the face of the least degree, then changes the fewest sections
        (int Reference, List<int> Changed, int Degree)? chosen = null;
        for (int r = 0; r < k; r++)
        {
            var changed = new List<int>();
            for (int s = 0; s < k; s++)
            {
                if (s == r)
                    continue;
                double apart = 0;
                for (int i = 0; i <= rulings; i++)
                    apart = Math.Max(apart, Math.Abs(made[s, i] - made[r, i]));
                if (apart > PairingTolerance / 2)
                    changed.Add(s);
            }
            if (changed.Any(s => bases[s] is null))
                continue;
            // Chosen as when the changed curves were composed exactly, at three times their degree (decision 3075), so the
            // loft is that loft within the fit's tolerance (decision 90101); no longer held to the kernel's degree 25
            var degree = Enumerable.Range(0, k).Max(s => changed.Contains(s) ? 3 * bases[s]!.Curve.Degree : curves[s].Degree);
            if (chosen is not { } c || degree < c.Degree || (degree == c.Degree && changed.Count < c.Changed.Count))
                chosen = (r, changed, degree);
        }
        if (chosen is not { } pick)
            return false;
        var reference = pick.Reference;

        // The reference's fraction at u, each asked once
        var referenceAt = new Dictionary<double, double>();
        double Reference(double u)
        {
            if (!referenceAt.TryGetValue(u, out var f))
                referenceAt[u] = f = Fraction(sections, column, reference, u, pairing);
            return f;
        }
        // A changed section's fraction on its base curve at x, and the x at a fraction
        var pieceOf = (int s) => sections[s].Pieces[column.Piece[s]];
        double Own(int s, double x)
        {
            var piece = pieceOf(s);
            var (c0, c1) = (piece.CoordinateOf(column.TA[s], pairing), piece.CoordinateOf(column.TB[s], pairing));
            if (x <= 0 || x >= 1)
                return Math.Clamp(x, 0, 1);
            return (piece.CoordinateOf(bases[s]!.T(x), pairing) - c0) / (c1 - c0);
        }
        double Back(int s, double y)
        {
            var piece = pieceOf(s);
            if (y <= 0 || y >= 1)
                return Math.Clamp(y, 0, 1);
            var (c0, c1) = (piece.CoordinateOf(column.TA[s], pairing), piece.CoordinateOf(column.TB[s], pairing));
            return Math.Clamp(bases[s]!.Inverse(piece.TAt(c0 + y * (c1 - c0), pairing)), 0, 1);
        }

        // The maps, on nodes shared by every changed section, each span halved where any misses a quarter of the tolerance
        var nodes = new List<double> { 0, 0.25, 0.5, 0.75, 1 };
        var targets = pick.Changed.ToDictionary(s => s, _ => new Dictionary<double, double>());
        var maps = new Dictionary<int, LoftMap>();
        for (int round = 0; ; round++)
        {
            var marked = new bool[nodes.Count - 1];
            foreach (var s in pick.Changed)
            {
                var values = new double[nodes.Count];
                for (int i = 0; i < nodes.Count; i++)
                {
                    if (!targets[s].TryGetValue(nodes[i], out var x))
                        targets[s][nodes[i]] = x = i == 0 ? 0 : i == nodes.Count - 1 ? 1 : Back(s, Reference(nodes[i]));
                    values[i] = x;
                }
                var map = LoftMap.Interpolating(nodes, values);
                if (map is null || !map.Increasing)
                {
                    Array.Fill(marked, true);
                    continue;
                }
                maps[s] = map;
                for (int j = 0; j + 1 < nodes.Count; j++)
                    for (int m = 1; m <= 7 && !marked[j]; m++)
                    {
                        var u = nodes[j] + (nodes[j + 1] - nodes[j]) * m / 8;
                        if (!(Math.Abs(Own(s, map.At(u)) - Reference(u)) <= PairingTolerance / 4))
                            marked[j] = true;
                    }
            }
            if (!marked.Any(x => x))
                break;
            if (nodes.Count - 1 + marked.Count(x => x) > MostMapSpans)
                return false;
            for (int j = nodes.Count - 2; j >= 0; j--)
                if (marked[j])
                    nodes.Insert(j + 1, (nodes[j] + nodes[j + 1]) / 2);
        }

        // Fitted, every changed section or none (decision 90101), each within the fit's tolerance of C(φ(u)) and, so the
        // pairing keeps within its tolerance, within a quarter of it times the curve's length (at least its 32-chord
        // polygon's): at the column's degree, or the least above it that comes within the tolerance on the exact
        // composition's own spans, so on no more faces than the composition's (cutting spans finer to reach 1e-8 mm at a
        // low degree makes many thin faces, which the fold proof can't part far from the origin); at the composition's
        // degree, three times the curve's, the fit's space holds the composition itself, so it comes within it to
        // rounding, its spans cut finer only where rounding asks
        var composed = pick.Changed.Select(s => new LoftComposition(bases[s]!.Curve, maps[s])).ToList();
        var tolerances = pick.Changed.Select(s => Math.Min(Math.Max(FitTolerance, RoundingShare(bases[s]!.Curve.Degree) * Reach(bases[s]!.Curve)), PairingTolerance / 4 * Chords(bases[s]!.Curve))).ToList();
        var own = Math.Max(least, Enumerable.Range(0, k).Max(s => pick.Changed.Contains(s) ? bases[s]!.Curve.Degree : curves[s].Degree));
        var top = composed.Max(c => 3 * c.Curve.Degree);
        (HCurve[] Curves, double[] Bounds)? fit = null;
        // (up to the kernel's degree 25, where spans are halved if 3p is past it: review of 90101, S1)
        var most = Math.Min(MostDegree, Math.Max(own, top));
        for (int degree = own; fit is null && degree <= most; degree++)
            fit = LoftFit.Fit(composed, degree, tolerances, MostEvenPoles, finer: degree >= Math.Min(top, MostDegree));
        if (fit is null)
            return false;
        for (int i = 0; i < pick.Changed.Count; i++)
        {
            var s = pick.Changed[i];
            curves[s] = fit.Value.Curves[i];
            var (map, t) = (maps[s], bases[s]!.T);
            column.Guess[s] = u => t(map.At(u));
        }
        return true;
    }

    /// <summary>The share of a curve's reach below which its fit, at degree <paramref name="p"/>, can't be told from rounding.</summary>
    private static double RoundingShare(int p) => Math.Max(FitRounding, 2 * 4 * (3 * p + 1) * (p + 1) * 1.2e-16);

    /// <summary>A curve's furthest pole from the origin.</summary>
    private static double Reach(HCurve curve) => curve.Poles.Max(h => (h.Point - new Point3D(0, 0, 0)).Magnitude);

    /// <summary>A curve's length along a polygon of 32 chords: no more than its arc length.</summary>
    private static double Chords(HCurve curve)
    {
        double sum = 0;
        var last = curve.PointAt(0);
        for (int i = 1; i <= 32; i++)
        {
            var next = curve.PointAt(i / 32.0);
            sum += next.DistanceTo(last);
            last = next;
        }
        return sum;
    }

    /// <summary>
    /// A section's base form across a column: a line's or B-spline's curve as made (its parameter linear in the
    /// section's); a conic's arc as its exact rational quadratic (weights 1, cos h, 1 for a half-angle h), whose parameter
    /// maps to the angle by tan(α / 2) = (2u − 1) tan(h / 2), α from the middle. Up to 120° that is the base (its weight
    /// dips to (1 + cos h) / 2); beyond, raised to a cubic (weights 1, (1 + 2 cos h) / 3, ..., 1, positive up to half a
    /// turn, where the quadratic's middle pole is at infinity). Where <paramref name="flat"/> asks (three sections or more,
    /// where the surface between them is a rational interpolation of theirs, and sections whose weights change at
    /// different rates bend it: the review's handle folded beside its edges), an arc wider than 52° is instead the
    /// quadratic with numerator and denominator both times 1 + 2(1 − cos h)·u(1 − u): the same curve and parameter, a
    /// quartic whose weight 1 − (1 − cos h)²·(2u(1 − u))² has no slope at its ends and stays within [0.75, 1].
    /// </summary>
    private static Base? BaseOf(Piece piece, double ta, double tb, HCurve made, bool flat)
    {
        switch (piece.Kind)
        {
            case PieceKind.Line or PieceKind.Spline:
                return new Base(made, x => ta + (tb - ta) * x, t => (t - ta) / (tb - ta));
            case PieceKind.Conic:
            {
                var h = Math.Abs(tb - ta) / 2;
                var middle = (ta + tb) / 2;
                var sign = Math.Sign(tb - ta);
                var w = Math.Cos(h);
                var (p0, p2, pm) = (piece.At(ta), piece.At(tb), piece.At(middle));
                // The middle pole times its weight, from the arc's middle point: S(1/2) = (P0 + 2wP1 + P2) / (2 + 2w)
                var o = new Point3D(0, 0, 0);
                var wp1 = (pm - o) * (1 + w) - ((p0 - o) + (p2 - o)) / 2;
                var (h0, h1, h2) = (H4.Of(p0, 1), new H4(wp1.X, wp1.Y, wp1.Z, w), H4.Of(p2, 1));
                HCurve curve;
                if (w >= 0.9 || (!flat && w >= 0.5))
                    curve = new HCurve(2, [0, 0, 0, 1, 1, 1], [h0, h1, h2]);
                else if (!flat)
                    // Raised to a cubic: weights 1, (1 + 2w) / 3, (1 + 2w) / 3, 1, positive up to half a turn
                    curve = new HCurve(3, [0, 0, 0, 0, 1, 1, 1, 1], [h0, (1.0 / 3) * (h0 + 2 * h1), (1.0 / 3) * (2 * h1 + h2), h2]);
                else
                {
                    // Times the quadratic whose Bernstein coefficients are 1, 2 − w, 1: the product's, degree 4
                    var q = 2 - w;
                    curve = new HCurve(4, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1],
                        [h0, 0.5 * (q * h0 + h1), (1.0 / 6) * (h0 + 4 * q * h1 + h2), 0.5 * (h1 + q * h2), h2]);
                }
                var spread = Math.Tan(h / 2);
                return new Base(curve,
                    x => middle + sign * 2 * Math.Atan((2 * x - 1) * spread),
                    t => (Math.Tan(sign * (t - middle) / 2) / spread + 1) / 2);
            }
            default:
                return null;
        }
    }
}
