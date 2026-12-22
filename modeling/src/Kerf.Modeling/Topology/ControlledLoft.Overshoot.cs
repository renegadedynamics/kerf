using System.Globalization;
using Kerf.Engine.Numerics;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    // Past these shares of the largest section's size a loft warns that it strays past its sections (decision 3301): a
    // Smooth loft bulges a few per cent between its sections as a matter of course (a vase of three circles 3.7%), so it
    // warns past five per cent; the other rules past what rounding leaves
    private const double SmoothOvershoot = 5e-2;
    private const double RuleOvershoot = 1e-6;
    // The measure's samples: across each interval of a column's u, along each span, and golden-section steps about a peak
    private const int OvershootAcross = 8;
    private const int OvershootAlong = 12;
    private const int GoldenSteps = 24;
    // Bisection steps to where two sections' coordinates cross (a 2^-20 share of a sample's interval)
    private const int CrossingSteps = 20;

    /// <summary>
    /// How far the loft strays past its sections between neighbors (decision 3301), as a share of the largest section's
    /// size. Each cell (a span, a column, an interval of the column's u) is first proved from its poles, where it can be:
    /// with the poles' rational weights constant along the span, every point is a convex combination over the active
    /// poles of their ways along the span, so in each coordinate it keeps between the span's two section points where every way keeps between
    /// its own ends, all the same way (or stays put), or where the ways are one affine family a·G + b of a common G that
    /// keeps between 0 and 1. About the span's axis, it keeps within the larger of the two sections' radii where the ways
    /// across the axis are one such family in both coordinates together (the point then runs along a segment, and a
    /// segment's distance from a line is convex). Only the cells not proved are measured: at eight u in each interval and
    /// at every u where the two sections' coordinates (or distances from the axis) cross, where the overshoot gathers, each
    /// the span's largest excess along it from twelve samples refined by golden section about each peak; the loft's four
    /// largest are then refined in u by golden section between their neighbors. In a span whose sections turn to each
    /// other, a point is also compared with the region the sections sweep along the bend, by the rigid screw motion between
    /// their frames (<see cref="BendExcess"/>), and the smaller excess stands: a point within either region, between its
    /// sections straight or round the bend, hasn't strayed past them. Both regions are set by the sections alone.
    /// </summary>
    private static LoftReport.OvershootReport Overshoot(IReadOnlyList<Station> sections, Column[] columns, double[] v,
                                                        bool closed, Frame loftFrame, Point3D[,] points, double size)
    {
        var k = sections.Count;
        var spans = closed ? k : k - 1;
        var scale = sections.Max(x => x.Size);
        var tolerance = 1e-12 * Math.Max(1, size);
        // Each span's frame, about the line through its sections' centers
        var spanFrames = new Frame[spans];
        for (int s = 0; s < spans; s++)
        {
            var (a, b) = (sections[s], sections[(s + 1) % k]);
            var axis = b.Centroid - a.Centroid;
            spanFrames[s] = Frame.Toward(a.Centroid, axis.Magnitude > 1e-9 * Math.Max(1, size) ? axis : a.Normal, points[s, 0]);
        }
        Frame BoxFrame(int s) => closed ? spanFrames[s] : loftFrame;
        // The spans that bend, measured also in their frames (the smaller figure stands)
        var bends = Bends(sections, closed, loftFrame, size);

        var proved = true;
        // Decision 99004: the most any proved cell may stray past its sections, its rounding bounded (CellBound)
        double provedBound = 0;
        // Every unproved cell's samples and crossings; the largest of all are refined after
        var candidates = new List<(double Excess, double U, double V, int Span, double U0, double U1, CellMeasure Measure)>();
        LoftBasis? lastBasis = null;
        var inner = new List<double>();
        foreach (var column in columns)
        {
            var vBasis = column.VBasis;
            var q = vBasis.Degree;
            // The sections' parameters along the loft that lie within it, each made a knot as many times as the degree (made
            // once for the columns that share the loft's basis)
            if (!ReferenceEquals(vBasis, lastBasis))
            {
                (lastBasis, inner) = (vBasis, []);
                for (int s = 1; s < spans; s++)
                    for (int n = vBasis.Knots.Count(x => x == v[s]); n < q; n++)
                        inner.Add(v[s]);
            }
            var grid = column.Grid;
            var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
            // Each u-pole's way along the loft, cut at the sections, and its first pole at each section
            var ways = new H4[nu][];
            // Decision 99004: each way's poles' rounding bound carried through the insertions (decision 98205), the grid's
            // poles as the face stores them within 4u, and S bounding the grid's points (every way's poles in their hull)
            var wayBounds = new double[nu][];
            var poleScale = PatchScale(grid, []);
            int[] first = new int[spans + 1];
            for (int i = 0; i < nu; i++)
            {
                var poles = new H4[nv];
                for (int m = 0; m < nv; m++)
                    poles[m] = grid[i, m];
                var way = new HCurve(q, [.. vBasis.Knots], poles);
                double[]? carried = Enumerable.Repeat(4 * ProofRounding.U, nv).ToArray();
                way.InsertKnots(inner, ref carried);
                ways[i] = way.Poles;
                wayBounds[i] = carried!;
                if (i == 0)
                {
                    first[spans] = way.Poles.Length - 1;
                    for (int s = 1; s < spans; s++)
                        first[s] = Array.IndexOf(way.Knots, v[s]) - 1;
                }
            }
            // The u-poles' rows, so the loft's poles along v at a u are found without copying
            var rows = new H4[nv][];
            for (int m = 0; m < nv; m++)
            {
                rows[m] = new H4[nu];
                for (int i = 0; i < nu; i++)
                    rows[m][i] = grid[i, m];
            }
            var uBasis = column.Basis;
            var (uValues, _) = uBasis.Distinct();
            for (int a = 0; a + 1 < uValues.Length; a++)
            {
                var (u0, u1) = (uValues[a], uValues[a + 1]);
                var top = uBasis.Span((u0 + u1) / 2);
                var open = new List<int>();
                for (int s = 0; s < spans; s++)
                    if (!CellProved(ways, top - uBasis.Degree, top, first[s], first[s + 1], BoxFrame(s), spanFrames[s], tolerance))
                        open.Add(s);
                    else
                        provedBound = Math.Max(provedBound, CellBound(ways, wayBounds, top - uBasis.Degree, top, first[s], first[s + 1], BoxFrame(s), spanFrames[s], tolerance, poleScale));
                if (open.Count == 0)
                    continue;
                proved = false;
                var measure = new CellMeasure(rows, uBasis, vBasis, v, spanFrames, BoxFrame, bends, size, column.RailAllowance);
                foreach (var s in open)
                    foreach (var (u, excess, at) in measure.Candidates(s, u0, u1))
                        candidates.Add((excess, u, at, s, u0, u1, measure));
            }
        }
        // Every peak refined in u by golden section between its neighbors (decision 98702): each candidate past the floor that
        // is no less than the samples either side of it in its cell (in u), and every crossing, where the largest gathers
        (double Excess, double U, double V, int Span, CellMeasure? Measure) best = (0, 0, 0, 0, null);
        for (int i = 0; i < candidates.Count; i++)
        {
            var (excess, u, at, s, u0, u1, measure) = candidates[i];
            if (!(excess > measure.Floor))
                continue;
            if (excess > best.Excess)
                best = (excess, u, at, s, measure);
            if (!IsPeak(candidates, i))
                continue;
            Cancellation.ThrowIfRequested();
            var step = (u1 - u0) / OvershootAcross;
            var found = GoldenMax(x => measure.AlongSpan(s, x).Excess, Math.Max(u0, u - step), Math.Min(u1, u + step), u, excess);
            if (found.F > best.Excess)
                best = (found.F, found.X, measure.AlongSpan(s, found.X).At, s, measure);
        }
        // Each span's own figure (decision 3206): its candidates' largest, the worst span's the refined one
        var each = new double[spans];
        var lengths = new double[spans];
        for (int s = 0; s < spans; s++)
            lengths[s] = (sections[(s + 1) % k].Centroid - sections[s].Centroid).Magnitude / scale;
        foreach (var candidate in candidates)
            if (candidate.Excess > candidate.Measure.Floor)
                each[candidate.Span] = Math.Max(each[candidate.Span], candidate.Excess / scale);
        // What the share rounds with (decision 98701): the loft's poles' magnitude over the largest section's size
        double rounding = ColumnsScale(columns) / scale;
        // Decision 99004: every cell proved, its rounding bounded: the loft strays no further than the bound, Proved. Never
        // below what the dense measure would state there (decision 98701: nothing measured, every cell proved, so its
        // allowance alone): where the proof's bound is under the measure's rounding allowance it is raised to it, so a
        // Proved figure never reads below the Measured one the same loft would state unproved. Proof: CellBound
        if (proved && double.IsFinite(provedBound))
        {
            double bound = provedBound == 0 ? 0 : ProofRounding.DivUp(provedBound, ProofRounding.Down(scale));
            return new LoftReport.OvershootReport { Largest = new Figure(Math.Max(bound, Figure.Measured(0, rounding).Value), FigureBasis.Proved), Span = 0, At = points[0, 0], Proved = proved, Spans = [.. each], Lengths = [.. lengths] };
        }
        if (best.Measure is not { } worst)
            // Nothing found past the floor (rounding's, 1e-12 of the size) on every span with every peak refined, or every cell
            // proved but its bound not read: measured (decision 98702)
            return new LoftReport.OvershootReport { Largest = Figure.Measured(0, rounding), Span = 0, At = points[0, 0], Proved = proved, Spans = [.. each], Lengths = [.. lengths] };
        each[best.Span] = best.Excess / scale;
        // Every span sampled, every peak refined (decision 98702): measured, raised by its rounding (decision 98701)
        return new LoftReport.OvershootReport { Largest = Figure.Measured(best.Excess / scale, rounding), Span = best.Span, At = worst.PointAt(best.U, best.V), Proved = proved, Spans = [.. each], Lengths = [.. lengths] };
    }

    // Whether candidate i (a sample in u of its cell and span, or a crossing) is a peak: a crossing always; a sample where it
    // is no less than the samples of the same cell and span next to it in u (candidates are listed cell by cell, samples
    // first in order, then crossings)
    private static bool IsPeak(List<(double Excess, double U, double V, int Span, double U0, double U1, CellMeasure Measure)> candidates, int i)
    {
        var c = candidates[i];
        bool Same(int j) => j >= 0 && j < candidates.Count && ReferenceEquals(candidates[j].Measure, c.Measure) && candidates[j].Span == c.Span
                            && candidates[j].U0 == c.U0 && candidates[j].U1 == c.U1;
        var step = (c.U1 - c.U0) / OvershootAcross;
        // A crossing is off the samples' even places
        var place = (c.U - c.U0) / step - 0.5;
        if (Math.Abs(place - Math.Round(place)) > 1e-9)
            return true;
        foreach (var j in new[] { i - 1, i + 1 })
            if (Same(j) && Math.Abs(Math.Abs(candidates[j].U - c.U) - step) <= 1e-9 * step && candidates[j].Excess > c.Excess)
                return false;
        return true;
    }

    // The largest coordinate magnitude of the columns' poles
    private static double ColumnsScale(Column[] columns)
    {
        double most = 0;
        foreach (var column in columns)
            foreach (var h in column.Grid)
                if (h.W != 0)
                    most = Math.Max(most, Math.Max(Math.Abs(h.Point.X), Math.Max(Math.Abs(h.Point.Y), Math.Abs(h.Point.Z))));
        return most;
    }

    /// <summary>Whether a cell is proved to keep between its sections (see <see cref="Overshoot"/>).</summary>
    private static bool CellProved(H4[][] ways, int i0, int i1, int m0, int m1, Frame box, Frame span, double tolerance)
    {
        var n = m1 - m0 + 1;
        // A span of degree 1 is a segment between its sections' points at every u, whatever the rational weights
        if (n == 2)
            return true;
        for (int i = i0; i <= i1; i++)
        {
            var w0 = ways[i][m0].W;
            for (int m = m0 + 1; m <= m1; m++)
                if (Math.Abs(ways[i][m].W - w0) > 1e-12 * Math.Abs(w0))
                    return false;
        }
        var count = i1 - i0 + 1;
        var ordinates = new double[3, count, n];
        var lateral = new (double X, double Y)[count, n];
        for (int i = 0; i < count; i++)
            for (int m = 0; m < n; m++)
            {
                var p = ways[i0 + i][m0 + m].Point;
                (ordinates[0, i, m], ordinates[1, i, m], ordinates[2, i, m]) = box.Of(p);
                var (x, y, _) = span.Of(p);
                lateral[i, m] = (x, y);
            }
        for (int c = 0; c < 3; c++)
            if (!OneWay(ordinates, c, count, n, tolerance) && !Affine(ordinates, c, count, n, tolerance))
                return false;
        return JointAffine(lateral, count, n, tolerance);
    }

    /// <summary>
    /// Decision 99004: the most a cell <see cref="CellProved"/> proves may stray past its sections, in the frames' own
    /// coordinates (each frame's axes as stored), with the proof's tolerance and every rounding it rests on. A span of
    /// degree 1 is the segment between its sections' points, exactly: 0. Otherwise each way's pole is within δ of the
    /// exact one in every frame coordinate (its point within Reach, from the carried ρ and S, then <see cref="Offset"/>),
    /// so each of the proof's three tests holds of the exact poles with the tolerance τ widened by 2δ, and of the exact
    /// points, as its comment derives, within 2τ + 8δ along a coordinate (one way: 2(τ + 2δ); one affine family: τ, the
    /// slack's share of 2δ, and each pole's own residue τ + 2δ(1 + |g|) and its rounding, under 6γ_4·M) and
    /// τ(1 + √2) + 12δ about the axis (the family's residue in both coordinates, √2 of it), M the largest frame coordinate.
    /// The ways' weights equal only within η relatively (the computed spread, under 1e-12, and the poles' bound 3ρ), each
    /// point's coefficients and each way's own blend move by under 2.1η of themselves, adding at most 16η·M; so
    /// 3τ + 16δ + (12γ_4 + 32η)·M bounds every case. Infinite where the poles' bound can't be read.
    /// </summary>
    private static double CellBound(H4[][] ways, double[][] bounds, int i0, int i1, int m0, int m1, Frame box, Frame span, double tolerance, double scale)
    {
        if (m1 - m0 + 1 == 2)
            return 0;
        double rho = 0, eta = 0;
        for (int i = i0; i <= i1; i++)
        {
            var w0 = ways[i][m0].W;
            for (int m = m0; m <= m1; m++)
            {
                rho = Math.Max(rho, bounds[i][m]);
                eta = Math.Max(eta, ProofRounding.DivUp(Math.Abs(ways[i][m].W - w0), ProofRounding.Down(w0)));
            }
        }
        if (!(rho < 0.25) || !double.IsFinite(scale))
            return double.PositiveInfinity;
        eta = ProofRounding.AddUp(ProofRounding.Up(eta), ProofRounding.MulUp(3, rho));
        var reach = ProofRounding.PointError(rho, scale, ProofRounding.MulUp(2, scale));
        double delta = 0, most = 0;
        for (int i = i0; i <= i1; i++)
            for (int m = m0; m <= m1; m++)
            {
                var p = ways[i][m].Point;
                foreach (var (origin, axis) in (ReadOnlySpan<(Point3D, Vector3D)>)[(box.Origin, box.E1), (box.Origin, box.E2), (box.Origin, box.E3), (span.Origin, span.E1), (span.Origin, span.E2)])
                {
                    var (low, high) = Offset(p, origin, axis, reach);
                    var c = (p - origin).Dot(axis);
                    delta = Math.Max(delta, Math.Max(ProofRounding.Up(high - c), ProofRounding.Up(c - low)));
                    most = Math.Max(most, Math.Max(Math.Abs(low), Math.Abs(high)));
                }
            }
        var share = ProofRounding.AddUp(ProofRounding.MulUp(12, ProofRounding.Gamma(4)), ProofRounding.MulUp(32, eta));
        return ProofRounding.AddUp(ProofRounding.AddUp(ProofRounding.MulUp(3, tolerance), ProofRounding.MulUp(16, delta)), ProofRounding.MulUp(share, most));
    }

    // Every way keeps between its own ends, and all run the same way (or stay put)
    private static bool OneWay(double[,,] o, int c, int count, int n, double tolerance)
    {
        bool up = true, down = true;
        for (int i = 0; i < count; i++)
        {
            var (start, end) = (o[c, i, 0], o[c, i, n - 1]);
            if (end < start - tolerance)
                up = false;
            if (end > start + tolerance)
                down = false;
            var (low, high) = (Math.Min(start, end) - tolerance, Math.Max(start, end) + tolerance);
            for (int m = 1; m < n - 1; m++)
                if (o[c, i, m] < low || o[c, i, m] > high)
                    return false;
        }
        return up || down;
    }

    // The ways are one affine family a·G + b, with G from 0 to 1 and between them
    private static bool Affine(double[,,] o, int c, int count, int n, double tolerance)
    {
        int reference = 0;
        for (int i = 1; i < count; i++)
            if (Math.Abs(o[c, i, n - 1] - o[c, i, 0]) > Math.Abs(o[c, reference, n - 1] - o[c, reference, 0]))
                reference = i;
        var range = o[c, reference, n - 1] - o[c, reference, 0];
        if (!(Math.Abs(range) > tolerance))
            return false;
        var slack = tolerance / Math.Abs(range);
        Span<double> g = stackalloc double[n];
        for (int m = 0; m < n; m++)
        {
            g[m] = (o[c, reference, m] - o[c, reference, 0]) / range;
            if (g[m] < -slack || g[m] > 1 + slack)
                return false;
        }
        for (int i = 0; i < count; i++)
        {
            var r = o[c, i, n - 1] - o[c, i, 0];
            for (int m = 1; m < n - 1; m++)
                if (Math.Abs(o[c, i, m] - o[c, i, 0] - r * g[m]) > tolerance)
                    return false;
        }
        return true;
    }

    // The ways across the span's axis are one affine family in both coordinates together
    private static bool JointAffine((double X, double Y)[,] l, int count, int n, double tolerance)
    {
        int reference = 0;
        double most = 0;
        for (int i = 0; i < count; i++)
        {
            var (dx, dy) = (l[i, n - 1].X - l[i, 0].X, l[i, n - 1].Y - l[i, 0].Y);
            var length = Math.Sqrt(dx * dx + dy * dy);
            if (length > most)
                (most, reference) = (length, i);
        }
        if (!(most > tolerance))
        {
            // None moves across the axis from end to end: all must stay put
            for (int i = 0; i < count; i++)
                for (int m = 1; m < n - 1; m++)
                    if (Math.Abs(l[i, m].X - l[i, 0].X) > tolerance || Math.Abs(l[i, m].Y - l[i, 0].Y) > tolerance)
                        return false;
            return true;
        }
        var (rx, ry) = (l[reference, n - 1].X - l[reference, 0].X, l[reference, n - 1].Y - l[reference, 0].Y);
        var slack = tolerance / most;
        Span<double> g = stackalloc double[n];
        for (int m = 0; m < n; m++)
        {
            var (dx, dy) = (l[reference, m].X - l[reference, 0].X, l[reference, m].Y - l[reference, 0].Y);
            g[m] = (dx * rx + dy * ry) / (most * most);
            if (g[m] < -slack || g[m] > 1 + slack)
                return false;
        }
        for (int i = 0; i < count; i++)
        {
            var (ex, ey) = (l[i, n - 1].X - l[i, 0].X, l[i, n - 1].Y - l[i, 0].Y);
            for (int m = 1; m < n - 1; m++)
                if (Math.Abs(l[i, m].X - l[i, 0].X - ex * g[m]) > tolerance || Math.Abs(l[i, m].Y - l[i, 0].Y - ey * g[m]) > tolerance)
                    return false;
        }
        return true;
    }

    /// <summary>The measure of a column's interval of u: the loft's poles along v at a u, and the excess past the sections there.</summary>
    private sealed class CellMeasure(H4[][] rows, LoftBasis uBasis, LoftBasis vBasis, double[] v, Frame[] spanFrames, Func<int, Frame> boxFrame,
                                     BendSpan?[]? bends, double size, Func<int, double, double, double>? railAllowance = null)
    {
        private readonly H4[] _along = new H4[rows.Length];
        public double Floor { get; } = 1e-12 * Math.Max(1, size);
        private double _u = double.NaN;

        // The loft's poles along v at u, made once for each u
        private void At(double u)
        {
            if (u == _u)
                return;
            for (int m = 0; m < rows.Length; m++)
                _along[m] = uBasis.Evaluate(rows[m], u);
            _u = u;
        }

        private Point3D Point(double at) => vBasis.Evaluate(_along, at).Point;

        // The two sections' points at u, in the span's box frame and their distances from its axis
        private (double X, double Y, double Z, double Ra, double Rb, (double X, double Y, double Z) A, (double X, double Y, double Z) B) Ends(int s, double u)
            => Ends(s, u, out _, out _);

        private (double X, double Y, double Z, double Ra, double Rb, (double X, double Y, double Z) A, (double X, double Y, double Z) B) Ends(int s, double u, out Point3D pa, out Point3D pb)
        {
            At(u);
            (pa, pb) = (Point(v[s]), Point(v[s + 1]));
            var (box, span) = (boxFrame(s), spanFrames[s]);
            var (a, b) = (box.Of(pa), box.Of(pb));
            var (ax, ay, _) = span.Of(pa);
            var (bx, by, _) = span.Of(pb);
            return (b.X - a.X, b.Y - a.Y, b.Z - a.Z, Math.Sqrt(ax * ax + ay * ay), Math.Sqrt(bx * bx + by * by), a, b);
        }

        // How far past both sections' points at u the loft is at `at` along span s
        // In a span that bends, the smaller of that and its excess in the span's frame (see BendExcess)
        private double Excess(int s, double at, (double X, double Y, double Z) a, (double X, double Y, double Z) b, double ra, double rb, BendEnds? bent)
        {
            var p = Point(at);
            var excess = PastBoth(s, p, a, b, ra, rb);
            if (excess > 0 && bent is { } ends && BendExcess(bends![s]!, v[s], v[s + 1], p, at, ends, size) is { } inFrame)
                excess = Math.Min(excess, inFrame);
            // Beside rails, what the rails' maps carry the sections to is the maker's, and allowed in their shares
            // (decision 3283; review 1, S2): only what the loft adds beyond it counts
            if (excess > 0 && railAllowance is not null)
                excess = Math.Max(0, excess - railAllowance(s, _u, at));
            return excess;
        }

        // How far p lies past both of a span's ends in each coordinate of its box frame, or further from its axis
        private double PastBoth(int s, Point3D p, (double X, double Y, double Z) a, (double X, double Y, double Z) b, double ra, double rb)
        {
            var (x, y, z) = boxFrame(s).Of(p);
            var excess = Math.Max(Past(x, a.X, b.X), Math.Max(Past(y, a.Y, b.Y), Past(z, a.Z, b.Z)));
            var (sx, sy, _) = spanFrames[s].Of(p);
            return Math.Max(excess, Math.Sqrt(sx * sx + sy * sy) - Math.Max(ra, rb));
        }

        // The places along a span between two sections: its basis's knots strictly between them, each part at the degree
        // plus two places, and OvershootAlong over the whole at least
        private double[] Along(double v0, double v1)
        {
            var inner = vBasis.Knots.Where(x => x > v0 && x < v1).Distinct().ToArray();
            var each = inner.Length == 0 ? OvershootAlong : Math.Max(vBasis.Degree + 2, (OvershootAlong + inner.Length) / (inner.Length + 1));
            return DenseMeasure.Sites(v0, v1, inner, each);
        }

        // The largest excess along span s at u, and where along it
        public (double Excess, double At) AlongSpan(int s, double u)
        {
            var (_, _, _, ra, rb, a, b) = Ends(s, u, out var pa, out var pb);
            var (v0, v1) = (v[s], v[s + 1]);
            BendEnds? bent = bends?[s] is { } bend
                ? BendEnds.Of(bend, pa, pb)
                : null;
            // Every span of the loft's basis between the two sections (decision 98702): twelve places over the span where it is
            // one, else the degree plus two a knot span (at least twelve in all); the ends are the sections, 0 there
            var sites = Along(v0, v1);
            var n = sites.Length - 1;
            var f = new double[n + 1];
            for (int m = 1; m < n; m++)
                f[m] = Excess(s, sites[m], a, b, ra, rb, bent);
            (double Excess, double At) best = (0, v0);
            for (int m = 1; m < n; m++)
            {
                // Peaks at rounding's level (the bend's region reads like sections that follow it to 1e-14) aren't refined
                if (!(f[m] > Floor) || f[m] < f[m - 1] || f[m] < f[m + 1])
                    continue;
                var found = GoldenMax(t => Excess(s, t, a, b, ra, rb, bent), sites[m - 1], sites[m + 1], sites[m], f[m]);
                if (found.F > best.Excess)
                    best = (found.F, found.X);
            }
            return best;
        }

        /// <summary>
        /// Span s's excess at u from u0 to u1, each with where along the span it is largest: at the samples and at every u
        /// where the two sections' coordinates (or their distances from the span's axis) cross, found by bisection.
        /// </summary>
        public List<(double U, double Excess, double V)> Candidates(int s, double u0, double u1)
        {
            var step = (u1 - u0) / OvershootAcross;
            Span<double> us = stackalloc double[OvershootAcross + 2];
            us[0] = u0;
            us[OvershootAcross + 1] = u1;
            for (int m = 0; m < OvershootAcross; m++)
                us[m + 1] = u0 + step * (m + 0.5);
            var candidates = new List<(double U, double Excess, double V)>();
            for (int m = 1; m <= OvershootAcross; m++)
            {
                var (e, t) = AlongSpan(s, us[m]);
                candidates.Add((us[m], e, t));
            }
            Span<double> d = stackalloc double[(OvershootAcross + 2) * 4];
            for (int m = 0; m < OvershootAcross + 2; m++)
            {
                var (dx, dy, dz, ra, rb, _, _) = Ends(s, us[m]);
                (d[4 * m], d[4 * m + 1], d[4 * m + 2], d[4 * m + 3]) = (dx, dy, dz, rb - ra);
            }
            for (int c = 0; c < 4; c++)
                for (int m = 0; m + 1 < OvershootAcross + 2; m++)
                {
                    var (da, db) = (d[4 * m + c], d[4 * (m + 1) + c]);
                    if (!(da * db < 0))
                        continue;
                    var (lo, hi) = (us[m], us[m + 1]);
                    for (int i = 0; i < CrossingSteps; i++)
                    {
                        var middle = (lo + hi) / 2;
                        var e = Ends(s, middle);
                        var dm = c switch { 0 => e.X, 1 => e.Y, 2 => e.Z, _ => e.Rb - e.Ra };
                        if (dm * da > 0)
                            lo = middle;
                        else
                            hi = middle;
                    }
                    var root = (lo + hi) / 2;
                    var (value, at) = AlongSpan(s, root);
                    candidates.Add((root, value, at));
                }
            return candidates;
        }

        /// <summary>The loft's point at (u, v).</summary>
        public Point3D PointAt(double u, double at)
        {
            At(u);
            return Point(at);
        }
    }

    /// <summary>
    /// The warning that the loft strays past its sections by more than its rule's share (decision 3301): where, by how
    /// much, the twist between the span's sections where it turns more than a tenth of a degree, and for a NoOvershoot
    /// loft with an end condition, the largest weight of each that keeps its end span within its sections, where that
    /// span doesn't bend (round a bend no weight is promised to).
    /// </summary>
    private static void WarnOvershoot(LoftReport.OvershootReport overshoot, LoftInterpolation rule, List<Kerf.Geometry.Angle> twists, Column[] columns,
                                      double[] v, Frame frame, ModelLoftOptions options, HashSet<int> conditioned, IReadOnlyList<Station> sections,
                                      Func<double, (bool Proved, double? Largest)>? provedAt = null)
    {
        var k = sections.Count;
        bool Turns(int span) => sections[span].Normal.Cross(sections[(span + 1) % k].Normal).Magnitude > LeastBend;
        var threshold = rule == LoftInterpolation.Smooth ? SmoothOvershoot : RuleOvershoot;
        if (!(overshoot.Largest.Value > threshold))
            return;
        var s = overshoot.Span;
        var at = overshoot.At;
        var twist = twists[s].Degrees;
        var why = Math.Abs(twist) > 0.1
            ? string.Create(CultureInfo.InvariantCulture, $" The sections turn {twist:G3}° about the loft between them, and no rule follows a turn without straying.")
            : Turns(s)
                ? " The sections turn to each other here, and round a bend only Straight is sure to keep within them; more sections along the bend keep the loft closer to it."
                : rule == LoftInterpolation.Smooth
                    ? " A smooth loft bends through all its sections at once, so sections close together beside ones far apart, or an end condition's weight, carry it out: NoOvershoot keeps between them."
                    : "";
        // A curvature end's quintic end span (decision 3265) is the cause where it is one (decision 3267): named, and the
        // loft built again with its curvature ends' weights at a half, a quarter and a tenth, the largest the pole proof
        // keeps within its sections given (at most three more builds, only where it warns). The weight reaches only the end
        // span of a NoOvershoot loft (its other spans are Fritsch and Carlson's, set by the sections), so where the loft
        // strays further from a curvature end, no weight of it can keep the loft within, and nothing is built again. The
        // trials stop at the first that doesn't come closer than the one before it (the loft itself first), or isn't
        // built: the weight isn't what carries it past (review 5, S1)
        var curving = new[] { (0, options.Start, "start"), (k - 1, options.End, "end") }.Where(e => e.Item2 is SectionCondition.Curvature).ToList();
        double? proved = null;
        if (rule == LoftInterpolation.NoOvershoot && curving.Count > 0 && curving.Any(e => (e.Item1 == 0 ? 0 : k - 2) == s))
        {
            var named = string.Join(" and ", curving.Select(e => $"section {e.Item1 + 1}"));
            var its = curving.Count > 1 ? "their weights" : "its weight";
            var hint = "";
            if (provedAt is not null)
            {
                var before = overshoot.Largest.Value;
                foreach (var f in new[] { 0.5, 0.25, 0.1 })
                {
                    var (holds, largest) = provedAt(f);
                    if (holds)
                    {
                        proved = f;
                        hint = string.Create(CultureInfo.InvariantCulture, $" At {f:G2} of {its} ({string.Join(", ", curving.Select(e => (WeightOf(e.Item2)!.Value * f).ToString("G3", CultureInfo.InvariantCulture)))}) the loft is proved to keep within its sections.");
                        break;
                    }
                    if (largest is null)
                    {
                        hint = string.Create(CultureInfo.InvariantCulture, $" At {f:G2} of {its} the loft isn't built, so no smaller weight was tried.");
                        break;
                    }
                    if (!(largest < before))
                    {
                        hint = string.Create(CultureInfo.InvariantCulture, $" At {f:G2} of {its} it strays {largest:G3} of its largest section's size, no closer, so the weight isn't what carries it past and no smaller weight was tried.");
                        break;
                    }
                    before = largest.Value;
                    if (f == 0.1)
                        hint = " Neither a half, a quarter nor a tenth of its weight is proved to keep within its sections.";
                }
            }
            why += $" The curvature end at {named} bends its end span as the faces do, which can carry a NoOvershoot loft past its sections as far as a Smooth loft, or further.{hint}";
        }
        var warning = Diagnostic.Warning(ModelingDiagnostics.LoftOvershoot, string.Create(CultureInfo.InvariantCulture,
            $"The loft strays past its sections between sections {s + 1} and {(s + 1) % k + 1} by {overshoot.Largest.Value:G3} of its largest section's size, at ({at.X:G6}, {at.Y:G6}, {at.Z:G6}), past {threshold:G1} for a {rule} loft.{why}"))
            .WithValue("largest", overshoot.Largest.Value).WithValue("span", s).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z)
            .WithValue("threshold", threshold);
        if (proved is { } factor)
            foreach (var (_, condition, name) in curving)
                warning = warning.WithValue($"{name}-weight-proved-without-overshoot", WeightOf(condition)!.Value * factor);
        if (rule == LoftInterpolation.NoOvershoot)
            foreach (var (end, condition, name) in new[] { (0, options.Start, "start"), (k - 1, options.End, "end") })
            {
                // Not for a curvature end (decision 3265): its span is a quintic, which Fritsch and Carlson's box doesn't
                // keep within its sections at any weight
                if (!conditioned.Contains(end) || condition is SectionCondition.Curvature || WeightOf(condition) is not { } weight || Turns(end == 0 ? 0 : k - 2))
                    continue;
                if (WeightWithoutOvershoot(columns, v, frame, end, weight) is { } most && most > 0)
                    warning = warning.WithValue($"largest-{name}-weight-without-overshoot", Down(most));
            }
        WarningLog.Raise(warning);
    }

    // A function's largest value on [lo, hi] by golden section, from a known value at `start`; its figure the largest seen
    // plus what it could still rise in the last bracket at the steepest slope seen from the start (a peak at a kink rises
    // linearly to its top: decision 98702)
    private static (double X, double F) GoldenMax(Func<double, double> f, double lo, double hi, double start, double value)
    {
        const double r = 0.6180339887498949;
        var best = (X: start, F: value);
        if (!(hi > lo))
            return best;
        double a = hi - r * (hi - lo), b = lo + r * (hi - lo);
        double fa = f(a), fb = f(b);
        double slope = Math.Max(a != start ? Math.Abs(fa - value) / Math.Abs(a - start) : 0, b != start ? Math.Abs(fb - value) / Math.Abs(b - start) : 0);
        for (int i = 0; ; i++)
        {
            if (fa > best.F)
                best = (a, fa);
            if (fb > best.F)
                best = (b, fb);
            if (i == GoldenSteps)
            {
                // The steeper of the start's slope and that of the last two points about the peak (a narrow kink's)
                foreach (var (x, fx) in new[] { (a, fa), (b, fb) })
                    if (x != best.X && double.IsFinite(fx))
                        slope = Math.Max(slope, Math.Abs(fx - best.F) / Math.Abs(x - best.X));
                return (best.X, best.F + (double.IsFinite(slope) ? slope * (hi - lo) : 0));
            }
            if (fa > fb)
            {
                (hi, b, fb) = (b, a, fa);
                a = hi - r * (hi - lo);
                fa = f(a);
            }
            else
            {
                (lo, a, fa) = (a, b, fb);
                b = lo + r * (hi - lo);
                fb = f(b);
            }
        }
    }
}
