using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// The outline of a tapered wire that isn't one of lines and arcs alone, followed exactly from the profile to the far end
/// with no kernel offset (decision 2937): where it changes shape, its area at each distance, and the volume its taper
/// holds.
/// </summary>
/// <remarks>
/// <para>
/// Each side is offset exactly (a line parallel to itself, an arc about its centre, a free-form curve along its normal) and
/// carried on past its ends where a corner needs it (round its end's circle of curvature, decision 2936); each sharp
/// corner is where its two sides' offsets cross, followed from the profile in steps, each crossing solved from the one a
/// step before, so it stays the same corner (<see cref="Cross"/>, the ruled build's own solve); a smooth join stays at its
/// two sides' ends. It changes shape where a side's trims pass each other (the side shrinks away), an arc's offset radius
/// reaches zero, a corner's offsets stop meeting, a free-form side's offset folds (a cusp forms where its radius of
/// curvature equals the distance moved, 1 + κ·d = 0, found from the curvature's extremes along it), the outline's area
/// falls to nothing, or two of its pieces that aren't neighbours meet (a gap closing, a corner reaching another side, the
/// outline splitting), found from polylines of the pieces and confirmed on the exact curves. The step where that first
/// happens is halved to a billionth of the far end's distance, as <see cref="MitredOutline"/> does for lines and arcs.
/// </para>
/// <para>
/// Its area at each distance is Green's theorem on the exact offsets between their trims, by adaptive Gauss–Legendre
/// quadrature, and the taper's volume is Simpson's rule over the distances, doubled from 16 to 1,024 steps until
/// Richardson's estimate of its error is a part in 10¹⁰ (three samples where every corner is between two lines, as the
/// area is then a quadratic).
/// </para>
/// </remarks>
internal sealed partial class TaperOutline
{
    // Each wire's trace, made when first asked for; null where its sides can't be read exactly (the kernel's offset then
    // judges it, as before)
    private readonly Dictionary<int, Traced?> _traced = [];

    private sealed class Traced
    {
        public required List<Side> Sides;
        public required List<Corner> Corners;     // corner k: side k ends there, side k + 1 starts
        public required int Turning;              // +1 anticlockwise, −1 clockwise
        public required double Size;              // the wire's extent, for tolerances
        public required List<(double U, double Kappa)>?[] Curvature;   // a free-form side's, with its extremes
    }

    // The outline at one distance: each corner's parameter on the side ending there (U) and the side starting there (W)
    private sealed record TraceState(double S, double[] U, double[] W);

    // Thrown where the outline can't be followed even by the shortest step, which the shape check has passed: said as the
    // taper not being made, never as a figure
    private sealed class TraceLost(string why) : Exception(why);

    private Traced? TraceOf(int i)
    {
        if (_traced.TryGetValue(i, out var made))
            return made;
        try
        {
            made = MakeTrace(i);
        }
        catch (RuledFailure)
        {
            made = null;
        }
        _traced[i] = made;
        return made;
    }

    private Traced MakeTrace(int i)
    {
        var sides = SidesFor(i);
        var far = _far[i];
        // A side whose curve stops (its speed falling to nothing) has no normal there to offset along (a round has no
        // speed at the profile, where its radius is nothing, but its normal is its radius's)
        foreach (var side in sides.Where(s => !s.IsRound))
            for (int k = 0; k <= 16; k++)
                if (!(side.At(side.T0 + (side.T1 - side.T0) * k / 16).D1.Length > 1e-12 * Math.Max(1, side.T1 - side.T0)))
                    throw new RuledFailure("a free-form side's curve stops, its speed falling to nothing");
        var corners = new List<Corner>();
        for (int k = 0; k < sides.Count; k++)
        {
            var corner = new Corner { A = sides[k], B = sides[(k + 1) % sides.Count] };
            // Smooth as the ruled build takes it: the two sides' far ends, carried straight from the vertex, within the fit
            var (a, b) = (corner.A, corner.B);
            var (ta, tb) = (a.Tangent(a.EndParameter), b.Tangent(b.StartParameter));
            corner.Smooth = a.IsRound || b.IsRound || (ta.Dot(tb) > 0 && (a.NormalAt(a.EndParameter) - b.NormalAt(b.StartParameter)).Length * Math.Abs(far) <= TrimFit);
            corners.Add(corner);
        }
        double size = 0;
        foreach (var side in sides)
            for (int k = 0; k <= 8; k++)
            {
                var p = side.At(side.T0 + (side.T1 - side.T0) * k / 8).P;
                size = Math.Max(size, Math.Max(Math.Abs(p.X), Math.Abs(p.Y)));
            }
        return new Traced
        {
            Sides = sides, Corners = corners, Turning = Turning(sides), Size = Math.Max(1, size + Math.Abs(far)),
            Curvature = [.. sides.Select(s => s.Kind == SideKind.Free ? CurvatureOf(s) : null)],
        };
    }

    // ---- Where it changes shape ----

    // Each traced wire's change of shape, worked out once
    private readonly Dictionary<int, (double Distance, string Why, (double X, double Y)? Parted, (double X, double Y)? Unsolved)?> _changes = [];

    private (double Distance, string Why, (double X, double Y)? Parted, (double X, double Y)? Unsolved)? TracedChangeKept(int i)
    {
        if (!_changes.TryGetValue(i, out var change))
            _changes[i] = change = TracedChange(i);
        return change;
    }

    /// <summary>Whether wire <paramref name="i"/> is followed exactly (decision 2937) and keeps its shape to the far end.</summary>
    private bool KeepsItsShapeTraced(int i) => _mitred[i] is null && TraceOf(i) is not null && TracedChangeKept(i) is null;

    /// <summary>
    /// Where wire <paramref name="i"/>, followed exactly to the far end, first changes shape: the distance moved there
    /// (of the far end's sign) and what happens; or null if it keeps its shape. Only for a wire <see cref="TraceOf"/> made.
    /// </summary>
    private (double Distance, string Why, (double X, double Y)? Parted, (double X, double Y)? Unsolved)? TracedChange(int i)
    {
        var trace = TraceOf(i)!;
        var far = _far[i];
        var state = Start(trace);
        double clear = 0;
        for (int j = 1; j <= MitredOutline.Steps; j++)
        {
            var d = far * j / MitredOutline.Steps;
            var (next, why, lost) = Step(trace, state, d);
            if (why is not null)
            {
                // The step from the last distance the outline kept its shape at, halved
                var (hi, reason, corner) = (d, why, lost);
                var resolution = 1e-9 * Math.Max(1, Math.Abs(far));
                while (Math.Abs(hi - clear) > resolution)
                {
                    var middle = (clear + hi) / 2;
                    var (at, because, gone) = Step(trace, state, middle);
                    if (because is not null)
                        (hi, reason, corner) = (middle, because, gone);
                    else
                        (clear, state) = (middle, at!);
                }
                if (corner is not { } k)
                    return (hi, reason, null, null);
                // A corner's crossing that couldn't be solved is a lost corner only where the two offsets have truly
                // parted; where they still meet, the solve failed, and that is said as Kerf's, not as the taper's
                if (StillMeet(trace, state, k, hi, far))
                {
                    var vertex = trace.Corners[k].A.At(trace.Corners[k].A.EndParameter).P;
                    return (hi, reason, null, (vertex.X, vertex.Y));
                }
                return (hi, reason, PartedRunOn(trace, state, k), null);
            }
            (clear, state) = (d, next!);
        }
        return null;
    }

    // Where corner k's sides stop meeting and one of them meets it carried on past its own end (its run-on along its
    // circle of curvature, decision 2936), the profile's vertex there: no taper is defined past it. Null where the sides
    // stop meeting at their own crossing, a change of shape
    private static (double X, double Y)? PartedRunOn(Traced trace, TraceState clear, int k)
    {
        var corner = trace.Corners[k];
        var (a, b) = (corner.A, corner.B);
        bool Past(Side side, double t) => side.Kind != SideKind.Line && (t < side.T0 || t > side.T1);
        if (!Past(a, clear.U[k]) && !Past(b, clear.W[k]))
            return null;
        var vertex = a.At(a.EndParameter).P;
        return (vertex.X, vertex.Y);
    }

    // Whether corner k's two offsets, carried on as far as they need, still meet a step past `lost`, where their crossing
    // couldn't be solved, followed from where it was at the last state kept: their nearest points (Levenberg and
    // Marquardt's, from that crossing) within the tolerance a meeting is judged by. Two offsets that have truly parted
    // move apart as fast as they move (the 4's line and circle by twice the move), so a step past the distance they part
    // at, a sixty-fourth of the far end's, they lie well apart
    private static bool StillMeet(Traced trace, TraceState clear, int k, double lost, double far)
    {
        var corner = trace.Corners[k];
        var (a, b) = (corner.A, corner.B);
        static (double Lo, double Hi) Reach(Side side) => side.Kind == SideKind.Arc
            ? (side.T0 - 2 * Math.PI, side.T1 + 2 * Math.PI)
            : (side.T0 - Math.Max(1, side.T1 - side.T0), side.T1 + Math.Max(1, side.T1 - side.T0));
        var past = lost + far / MitredOutline.Steps;
        var (_, _, gap) = Nearest(a, b, past, Reach(a), Reach(b), clear.U[k], clear.W[k]);
        return gap <= 1e-10 * trace.Size;
    }

    /// <summary>
    /// For tests only: a corner whose crossing is to be taken as unsolved at a distance, so the words for a solve that
    /// fails where the offsets still meet can be tested (no outline probed makes the solve fail where they meet).
    /// </summary>
    internal static readonly AsyncLocal<Func<int, double, bool>?> UnsolvedForTests = new();

    // A corner whose sides' offsets stop meeting
    private sealed class CornerLost(int corner) : Exception
    {
        public int Corner { get; } = corner;
    }

    private static TraceState Start(Traced trace) =>
        new(0, [.. trace.Corners.Select(c => c.A.EndParameter)], [.. trace.Corners.Select(c => c.B.StartParameter)]);

    // The outline moved on from `from` to the distance s, and what changes there (null if nothing)
    private static (TraceState? Next, string? Why, int? Lost) Step(Traced trace, TraceState from, double s)
    {
        TraceState next;
        try
        {
            next = Advance(trace, from, s);
        }
        catch (CornerLost lost)
        {
            return (null, "loses a corner, its sides' offsets no longer meeting", lost.Corner);
        }
        return (next, Check(trace, next), null);
    }

    // Each corner's crossing at the distance s, solved from where it was at `from`
    private static TraceState Advance(Traced trace, TraceState from, double s)
    {
        var n = trace.Corners.Count;
        var (u, w) = (new double[n], new double[n]);
        for (int k = 0; k < n; k++)
        {
            var corner = trace.Corners[k];
            try
            {
                if (UnsolvedForTests.Value is { } unsolved && !corner.Smooth && unsolved(k, s))
                    throw new RuledFailure("a corner's crossing didn't converge (a test's)");
                (u[k], w[k]) = corner.Smooth ? (corner.A.EndParameter, corner.B.StartParameter) : Cross(corner, from.U[k], from.W[k], s, from.S);
            }
            catch (RuledFailure)
            {
                throw new CornerLost(k);
            }
        }
        return new(s, u, w);
    }

    // Side k's trims at a state: where it starts and ends as the wire runs
    private static (double Start, double End) Trims(Traced trace, TraceState state, int k) =>
        (state.W[(k + trace.Sides.Count - 1) % trace.Sides.Count], state.U[k]);

    // What has changed in the outline at this state, or null if it keeps the profile's shape
    private static string? Check(Traced trace, TraceState state)
    {
        var s = state.S;
        for (int k = 0; k < trace.Sides.Count; k++)
        {
            var side = trace.Sides[k];
            var (start, end) = Trims(trace, state, k);
            if (side.Sense * (end - start) <= 0)
                return side.Kind == SideKind.Arc ? "loses an arc, shrunk away" : "loses a side, shrunk away";
            if (side.Kind == SideKind.Arc && !(side.Radius + side.Away * s > 0))
                return "loses an arc, shrunk to a point";
            if (side.Kind == SideKind.Free && LeastStretch(trace.Curvature[k]!, side, Math.Min(start, end), Math.Max(start, end), s) <= 0)
                return "folds back on itself: a cusp forms where a free-form side curves more tightly than the taper has moved it, its radius of curvature there equal to the distance";
        }
        if (!(AreaOf(trace, state) > 0))
            return "closes up";
        if (MeetsItself(trace, state))
            return "meets itself, a gap closing, a corner reaching another side or the outline splitting";
        return null;
    }

    // A free-form side's curvature along it (signed positive where it is convex, Convexity),
    // sampled densely by its knot spans, with each local extreme between samples found by golden sections: its offset by
    // d folds where 1 + κ·d reaches zero, so the extremes are where it first does
    private static List<(double U, double Kappa)> CurvatureOf(Side side)
    {
        double Kappa(double u) => Convexity(side, u);
        var breaks = new List<double> { side.T0, side.T1 };
        if (side.Basis is BSplineCurve3D spline)
            breaks.AddRange(spline.Knots.Where(k => k > side.T0 && k < side.T1));
        breaks = [.. breaks.Distinct().Order()];
        var samples = new List<(double U, double Kappa)>();
        for (int b = 0; b + 1 < breaks.Count; b++)
        {
            const int each = 32;
            for (int k = 0; k <= each; k++)
            {
                var u = breaks[b] + (breaks[b + 1] - breaks[b]) * k / each;
                if (samples.Count == 0 || u > samples[^1].U)
                    samples.Add((u, Kappa(u)));
            }
        }
        var extremes = new List<(double, double)>();
        for (int k = 1; k + 1 < samples.Count; k++)
        {
            var (before, here, after) = (samples[k - 1].Kappa, samples[k].Kappa, samples[k + 1].Kappa);
            foreach (var sign in (ReadOnlySpan<double>)[1, -1])
                if (sign * here >= sign * before && sign * here >= sign * after)
                {
                    // The extreme of sign·κ between the neighbours (golden sections find a least, so of its negative)
                    var u = GoldenAt(x => -sign * Kappa(x), samples[k - 1].U, samples[k + 1].U);
                    extremes.Add((u, Kappa(u)));
                }
        }
        samples.AddRange(extremes);
        samples.Sort((a, b) => a.U.CompareTo(b.U));
        return samples;
    }

    // The least of 1 + κ·s over a free-form side between lo and hi (the part of it between its trims; κ is zero where
    // it's carried on round its end's circle of curvature, whose curvature is the end's), from its curvature's samples and
    // extremes and its value at the two ends
    private static double LeastStretch(List<(double U, double Kappa)> curvature, Side side, double lo, double hi, double s)
    {
        double Kappa(double u) => Convexity(side, u);
        var least = Math.Min(1 + Kappa(lo) * s, 1 + Kappa(hi) * s);
        foreach (var (u, kappa) in curvature)
            if (u >= lo && u <= hi)
                least = Math.Min(least, 1 + kappa * s);
        return least;
    }

    // The point between a and b where f is least, by golden sections
    private static double GoldenAt(Func<double, double> f, double a, double b)
    {
        const double r = 0.6180339887498949;
        double c = b - r * (b - a), d = a + r * (b - a), fc = f(c), fd = f(d);
        for (int step = 0; step < 60 && b - a > 1e-15 * Math.Max(1, Math.Abs(a)); step++)
        {
            if (fc < fd)
            {
                (b, d, fd) = (d, c, fc);
                c = b - r * (b - a);
                fc = f(c);
            }
            else
            {
                (a, c, fc) = (c, d, fd);
                d = a + r * (b - a);
                fd = f(d);
            }
        }
        return fc < fd ? c : d;
    }

    // ---- Whether two of its pieces meet ----

    private readonly record struct Segment(int Side, int Index, Flat P, Flat Q, double U0, double U1, double Sag);

    // Whether two pieces of the outline that aren't neighbours meet, or a piece meets itself or its neighbour away from
    // their corner: polylines of the exact pieces, each segment knowing how far its chord may be from its piece, give the
    // pairs that may meet; each is decided on the exact curves (PiecesMeet)
    private static bool MeetsItself(Traced trace, TraceState state)
    {
        var s = state.S;
        var n = trace.Sides.Count;
        var segments = new List<Segment>();
        var ranges = new (double Lo, double Hi)[n];
        var lasts = new int[n];
        for (int k = 0; k < n; k++)
        {
            var side = trace.Sides[k];
            var (start, end) = Trims(trace, state, k);
            ranges[k] = (Math.Min(start, end), Math.Max(start, end));
            var count = side.Kind switch
            {
                SideKind.Line => 1,
                SideKind.Arc => Math.Max(2, (int)Math.Ceiling(Math.Abs(end - start) / (2 * Math.PI / 180))),
                _ => Math.Clamp(16 * SpansBetween(side, ranges[k].Lo, ranges[k].Hi), 32, 2048),
            };
            var previous = (U: start, P: side.Offset(start, s).O);
            for (int j = 1; j <= count; j++)
            {
                var u = start + (end - start) * j / count;
                var p = side.Offset(u, s).O;
                var sag = 0.0;
                if (side.Kind != SideKind.Line)
                {
                    // The chord's distance from the piece at its middle, doubled for what lies between
                    var mid = side.Offset((previous.U + u) / 2, s).O;
                    var chord = p - previous.P;
                    var length = chord.Length;
                    sag = 2 * (length > 0 ? Math.Abs(chord.Cross(mid - previous.P)) / length : (mid - p).Length);
                }
                segments.Add(new(k, j - 1, previous.P, p, previous.U, u, sag));
                previous = (u, p);
            }
            lasts[k] = count - 1;
        }
        var tolerance = 1e-10 * trace.Size;
        // Sweep and prune along x
        var order = segments.OrderBy(g => Math.Min(g.P.X, g.Q.X) - g.Sag).ToList();
        for (int a = 0; a < order.Count; a++)
        {
            var first = order[a];
            var reachX = Math.Max(first.P.X, first.Q.X) + first.Sag;
            for (int b = a + 1; b < order.Count; b++)
            {
                var second = order[b];
                if (Math.Min(second.P.X, second.Q.X) - second.Sag > reachX + tolerance)
                    break;
                var (g, h) = first.Side < second.Side || (first.Side == second.Side && first.Index < second.Index) ? (first, second) : (second, first);
                // Segments one after the other along a piece touch at their shared end
                if (g.Side == h.Side && Math.Abs(g.Index - h.Index) <= 1)
                    continue;
                // and the last of a piece and the first of the next at their corner (or of the next but a round, whose
                // two sides leave its vertex within twice the distance moved of each other)
                if (Follows(trace, g.Side, h.Side) && g.Index == lasts[g.Side] && h.Index == 0
                    || Follows(trace, h.Side, g.Side) && h.Index == lasts[h.Side] && g.Index == 0)
                    continue;
                var margin = g.Sag + h.Sag + tolerance;
                if (SegmentGap(g.P, g.Q, h.P, h.Q) > margin)
                    continue;
                // A round, an arc of a circle turning less than a half turn, never meets itself, though while its radius
                // is within the tolerance all of it is (decision 2923)
                if (g.Side == h.Side && trace.Sides[g.Side].IsRound)
                    continue;
                if (PiecesMeet(trace, state, ranges, g, h, tolerance))
                    return true;
            }
        }
        return false;
    }

    // Whether side h follows side g round the wire: next to it, or next but a round between them (decision 2923), whose two
    // sides meet as neighbours do, at the round's vertex, when the distance moved is nothing
    private static bool Follows(Traced trace, int g, int h)
    {
        var n = trace.Sides.Count;
        return (g + 1) % n == h || (g + 2) % n == h && trace.Sides[(g + 1) % n].IsRound;
    }

    // Where side g's run ends and the side following it (Follows) starts, at the corner they share or the round between
    private static (double End, double Start) Joined(Traced trace, TraceState state, int g, int h) =>
        (g + 1) % trace.Sides.Count == h ? (state.U[g], state.W[g]) : (state.U[g], state.W[(g + 1) % trace.Sides.Count]);

    // How many of a free-form side's knot spans lie between lo and hi (one at least)
    private static int SpansBetween(Side side, double lo, double hi) =>
        1 + (side.Basis is BSplineCurve3D spline ? spline.Knots.Count(k => k > lo && k < hi) : 0);

    // The least distance between two segments
    private static double SegmentGap(Flat a, Flat b, Flat c, Flat d)
    {
        var (d1, d2) = (Turn(c, d, a), Turn(c, d, b));
        var (d3, d4) = (Turn(a, b, c), Turn(a, b, d));
        if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)))
            return 0;
        return Math.Min(Math.Min(PointGap(a, c, d), PointGap(b, c, d)), Math.Min(PointGap(c, a, b), PointGap(d, a, b)));

        static double Turn(Flat o, Flat p, Flat q) => (p - o).Cross(q - o);
    }

    private static double PointGap(Flat p, Flat a, Flat b)
    {
        var ab = b - a;
        var length = ab.Dot(ab);
        var t = length > 0 ? Math.Clamp((p - a).Dot(ab) / length, 0, 1) : 0;
        return (p - (a + t * ab)).Length;
    }

    // Whether the pieces of two segments meet about there, on the exact curves: their nearest points, sought by a damped
    // Newton's method on the squared distance within the pieces' trims (Levenberg and Marquardt's), from the segments'
    // nearest points and from their middles, and where that hasn't closed in, a crossing settled by Newton's method. A
    // meeting is the two within the tolerance of each other, so the halving of the step closes on the very distance at
    // which they first touch (a polyline's crossing alone is late by its chords' sag: the P's hole read 1.009 for 1.0075).
    // A meeting at the corner two neighbouring pieces share, or of a piece with itself at one point, is no meeting
    private static bool PiecesMeet(Traced trace, TraceState state, (double Lo, double Hi)[] ranges, Segment g, Segment h, double tolerance)
    {
        var s = state.S;
        var n = trace.Sides.Count;
        var (a, b) = (trace.Sides[g.Side], trace.Sides[h.Side]);
        var (ra, rb) = (ranges[g.Side], ranges[h.Side]);
        var (ta, tb) = NearestAlong(g.P, g.Q, h.P, h.Q);
        // Two neighbours leaving their corner within a small angle of each other (a font's Béziers meet their lines at a
        // fraction of a degree) lie within the tolerance of each other for a way beside it, so a meeting found along that
        // way is their corner, not a meeting. It is that way where every point of the one between the corner and the
        // meeting lies within the tolerance of the other; neighbours that part and come back together (a curve hovering
        // over the line it leaves, its offset drawn down onto the line's) meet truly however near their corner. (A fixed
        // allowance beside the corner, a ten-thousandth of the part's size, missed such a meeting 0.03 mm from the corner
        // of a part a metre long)
        bool CornerContact(Side first, Side second, (double Lo, double Hi) range, double atCorner, double onSecond, double meeting, double meetingOnSecond)
        {
            const int samples = 16;
            for (int j = 1; j < samples; j++)
            {
                var t = j / (double)samples;
                var u = atCorner + t * (meeting - atCorner);
                var (_, _, gap) = Nearest(first, second, s, (u, u), range, u, onSecond + t * (meetingOnSecond - onSecond));
                if (gap > 2 * tolerance)
                    return false;
            }
            return true;
        }
        bool Counts(double u, double w)
        {
            // Not the corner two neighbours share, nor the way beside it they lie together (two sides with a round between
            // them alike, from the round's two ends)
            if (Follows(trace, g.Side, h.Side) && Joined(trace, state, g.Side, h.Side) is var (endG, startH)
                && CornerContact(a, b, rb, endG, startH, u, w))
                return false;
            if (Follows(trace, h.Side, g.Side) && Joined(trace, state, h.Side, g.Side) is var (endH, startG)
                && CornerContact(b, a, ra, endH, startG, w, u))
                return false;
            // Nor a piece meeting itself at one point
            return g.Side != h.Side || Math.Abs(u - w) > 1e-7 * Math.Max(1, ra.Hi - ra.Lo);
        }
        foreach (var (u0, w0) in (ReadOnlySpan<(double, double)>)[(g.U0 + ta * (g.U1 - g.U0), h.U0 + tb * (h.U1 - h.U0)), ((g.U0 + g.U1) / 2, (h.U0 + h.U1) / 2)])
        {
            var (u, w, gap) = Nearest(a, b, s, ra, rb, u0, w0);
            if (gap <= tolerance && Counts(u, w))
                return true;
            if (Newton(a, b, u, w, s) is { } crossing)
            {
                var slack = 1e-12 * Math.Max(1, Math.Abs(ra.Hi) + Math.Abs(rb.Hi));
                if (crossing.U >= ra.Lo - slack && crossing.U <= ra.Hi + slack && crossing.W >= rb.Lo - slack && crossing.W <= rb.Hi + slack
                    && Counts(crossing.U, crossing.W))
                    return true;
            }
        }
        return false;
    }

    // The nearest points of a's and b's offsets by s within the trims, from (u, w): Levenberg and Marquardt's damped Newton
    // on half the squared distance, its second derivatives' curve terms by central differences, each step held within the
    // trims (a variable at its bound and pushed past it is held there); and the distance between them
    private static (double U, double W, double Gap) Nearest(Side a, Side b, double s, (double Lo, double Hi) ra, (double Lo, double Hi) rb, double u, double w)
    {
        Flat Second(Side side, double t, (double Lo, double Hi) range)
        {
            var h = 1e-6 * Math.Max(1e-9, range.Hi - range.Lo);
            return (1 / (2 * h)) * (side.Offset(t + h, s).DO - side.Offset(t - h, s).DO);
        }
        (u, w) = (Math.Clamp(u, ra.Lo, ra.Hi), Math.Clamp(w, rb.Lo, rb.Hi));
        var damping = 1e-3;
        var (pa, da) = a.Offset(u, s);
        var (pb, db) = b.Offset(w, s);
        var gap = (pa - pb).Length;
        for (int step = 0; step < 60 && gap > 0; step++)
        {
            var r = pa - pb;
            var (aa, bb) = (Second(a, u, ra), Second(b, w, rb));
            // The gradient and Hessian of ½|r|²
            var (gu, gw) = (r.Dot(da), -r.Dot(db));
            var (huu, hww, huw) = (da.Dot(da) + r.Dot(aa), db.Dot(db) - r.Dot(bb), -da.Dot(db));
            var scale = Math.Max(huu, hww);
            var moved = false;
            for (int tries = 0; tries < 20 && !moved; tries++)
            {
                var (muu, mww) = (huu + damping * scale, hww + damping * scale);
                var det = muu * mww - huw * huw;
                if (!(det > 0))
                {
                    damping *= 10;
                    continue;
                }
                var du = -(mww * gu - huw * gw) / det;
                var dw = -(muu * gw - huw * gu) / det;
                var (nu, nw) = (Math.Clamp(u + du, ra.Lo, ra.Hi), Math.Clamp(w + dw, rb.Lo, rb.Hi));
                var (qa, ea) = a.Offset(nu, s);
                var (qb, eb) = b.Offset(nw, s);
                var next = (qa - qb).Length;
                if (next < gap)
                {
                    var settled = Math.Abs(nu - u) <= 1e-15 * Math.Max(1, Math.Abs(u)) && Math.Abs(nw - w) <= 1e-15 * Math.Max(1, Math.Abs(w));
                    (u, w, pa, da, pb, db, gap, moved) = (nu, nw, qa, ea, qb, eb, next, true);
                    damping = Math.Max(1e-12, damping / 10);
                    if (settled)
                        return (u, w, gap);
                }
                else
                    damping *= 10;
            }
            if (!moved)
                break;
        }
        return (u, w, gap);
    }

    // Where along each of two segments (0 to 1) their nearest points are
    private static (double T, double W) NearestAlong(Flat a, Flat b, Flat c, Flat d)
    {
        var (ab, cd) = (b - a, d - c);
        var best = (Gap: double.PositiveInfinity, T: 0.5, W: 0.5);
        void Keep(double t, double w)
        {
            var gap = ((a + t * ab) - (c + w * cd)).Length;
            if (gap < best.Gap)
                best = (gap, t, w);
        }
        var det = ab.Cross(cd);
        if (det != 0)
        {
            var t = (c - a).Cross(cd) / det;
            var w = (c - a).Cross(ab) / det;
            if (t >= 0 && t <= 1 && w >= 0 && w <= 1)
                return (t, w);
        }
        double Along(Flat p, Flat o, Flat v) => v.Dot(v) > 0 ? Math.Clamp((p - o).Dot(v) / v.Dot(v), 0, 1) : 0;
        Keep(0, Along(a, c, cd));
        Keep(1, Along(b, c, cd));
        Keep(Along(c, a, ab), 0);
        Keep(Along(d, a, ab), 1);
        return (best.T, best.W);
    }

    // ---- Its area and the taper's volume ----

    // The outline's area at a state: Green's theorem, half the integral of x·y′ − y·x′ along each piece between its trims
    // as the wire runs, by adaptive Gauss–Legendre quadrature split at a free-form side's knots
    private static double AreaOf(Traced trace, TraceState state)
    {
        var s = state.S;
        double twice = 0;
        for (int k = 0; k < trace.Sides.Count; k++)
        {
            var side = trace.Sides[k];
            var (start, end) = Trims(trace, state, k);
            if (side.Kind == SideKind.Line)
            {
                // Exact for a segment: x₀y₁ − y₀x₁
                var (p, q) = (side.Offset(start, s).O, side.Offset(end, s).O);
                twice += p.Cross(q);
                continue;
            }
            var breaks = new List<double> { start, end };
            if (side.Kind == SideKind.Free)
            {
                breaks.AddRange(new[] { side.T0, side.T1 }.Where(t => t > Math.Min(start, end) && t < Math.Max(start, end)));
                if (side.Basis is BSplineCurve3D spline)
                    breaks.AddRange(spline.Knots.Where(t => t > Math.Min(start, end) && t < Math.Max(start, end)));
            }
            breaks = [.. breaks.Distinct().Order()];
            var piece = 0.0;
            for (int b = 0; b + 1 < breaks.Count; b++)
                piece += Integrate(u => { var (o, d) = side.Offset(u, s); return o.Cross(d); }, breaks[b], breaks[b + 1], 0);
            twice += end >= start ? piece : -piece;
        }
        return trace.Turning * twice / 2;
    }

    // ∫ f from a to b, by 16-point Gauss–Legendre, halved until the halves agree with the whole to rounding
    private static double Integrate(Func<double, double> f, double a, double b, int depth)
    {
        var whole = GaussLegendre(f, a, b);
        if (depth >= 12)
            return whole;
        var middle = (a + b) / 2;
        var (left, right) = (GaussLegendre(f, a, middle), GaussLegendre(f, middle, b));
        if (Math.Abs(left + right - whole) <= 1e-14 * Math.Max(1, Math.Abs(whole)))
            return left + right;
        return Integrate(f, a, middle, depth + 1) + Integrate(f, middle, b, depth + 1);
    }

    private static double GaussLegendre(Func<double, double> f, double a, double b)
    {
        var (half, centre) = ((b - a) / 2, (a + b) / 2);
        double sum = 0;
        for (int k = 0; k < GaussNodes.Length; k++)
            sum += GaussWeights[k] * (f(centre + half * GaussNodes[k]) + f(centre - half * GaussNodes[k]));
        return half * sum;
    }

    // The 16-point rule's positive nodes and their weights
    private static readonly double[] GaussNodes =
    [
        0.0950125098376374401853193, 0.2816035507792589132304605, 0.4580167776572273863424194, 0.6178762444026437484466718,
        0.7554044083550030338951012, 0.8656312023878317438804679, 0.9445750230732325760779884, 0.9894009349916499325961542,
    ];

    private static readonly double[] GaussWeights =
    [
        0.1894506104550684962853967, 0.1826034150449235888667637, 0.1691565193950025381893121, 0.1495959888165767320815017,
        0.1246289712555338720524763, 0.0951585116824927848099251, 0.0622535239386478928628438, 0.0271524594117540948517806,
    ];

    // Each traced wire's outline at equal steps to the far end, by the number of steps (64 at least followed, so each
    // corner stays itself: fewer are every so many of those, more are the steps between halved, each followed from the
    // one before it), and each state's area
    private readonly Dictionary<(int Wire, int Steps), (TraceState State, double Area)[]> _tracedSteps = [];

    // The outline's areas at `steps` equal steps from the profile to the far end (steps a power of two)
    private double[] TracedAreas(int i, int steps) => [.. TracedStates(i, steps).Select(t => t.Area)];

    private (TraceState State, double Area)[] TracedStates(int i, int steps)
    {
        if (_tracedSteps.TryGetValue((i, steps), out var kept))
            return kept;
        var trace = TraceOf(i)!;
        var far = _far[i];
        (TraceState, double)[] made;
        if (steps < MitredOutline.Steps)
        {
            var fine = TracedStates(i, MitredOutline.Steps);
            made = [.. Enumerable.Range(0, steps + 1).Select(j => fine[j * (MitredOutline.Steps / steps)])];
        }
        else if (steps == MitredOutline.Steps)
        {
            made = new (TraceState, double)[steps + 1];
            var state = Start(trace);
            made[0] = (state, AreaOf(trace, state));
            for (int j = 1; j <= steps; j++)
            {
                state = Advanced(trace, state, far * j / steps);
                made[j] = (state, AreaOf(trace, state));
            }
        }
        else
        {
            var coarse = TracedStates(i, steps / 2);
            made = new (TraceState, double)[steps + 1];
            for (int j = 0; j <= steps; j++)
            {
                if (j % 2 == 0)
                    made[j] = coarse[j / 2];
                else
                {
                    var state = Advanced(trace, coarse[j / 2].State, far * j / steps);
                    made[j] = (state, AreaOf(trace, state));
                }
            }
        }
        _tracedSteps[(i, steps)] = made;
        return made;
    }

    // Advance, a failure said as the outline lost
    private static TraceState Advanced(Traced trace, TraceState from, double s)
    {
        try
        {
            return Advance(trace, from, s);
        }
        catch (CornerLost)
        {
            throw new TraceLost("a corner's sides stop meeting");
        }
    }

    /// <summary>
    /// The volume the taper of traced wire <paramref name="i"/> holds over the height, and the estimate of the rule's error
    /// (zero where every corner lies between two lines, as the area is then a quadratic).
    /// </summary>
    private (double Volume, double Error) TracedVolume(int i)
    {
        static double Simpson(double[] areas, double height)
        {
            var pieces = areas.Length - 1;
            double sum = 0;
            for (int k = 0; k <= pieces; k++)
                sum += (k == 0 || k == pieces ? 1 : k % 2 == 1 ? 4 : 2) * areas[k];
            return height / (3 * pieces) * sum;
        }
        if (_quadratic[i])
            return (Simpson(TracedAreas(i, 2), _height), 0);
        double volume = 0, error = 0;
        for (int steps = 16; steps <= 1024; steps *= 2)
        {
            var areas = TracedAreas(i, steps);
            volume = Simpson(areas, _height);
            error = Math.Abs(volume - Simpson([.. areas.Where((_, k) => k % 2 == 0)], _height)) / 15;
            if (error <= 1e-10 * Math.Abs(volume))
                break;
        }
        return (volume, error);
    }

    // The traced outline's area at the far end
    private double TracedFarArea(int i) => TracedStates(i, MitredOutline.Steps)[^1].Area;

    // The words for a traced outline that couldn't be followed after its shape was judged
    private ModelingException Lost(int i, TraceLost lost)
    {
        var which = _wires.Count == 1 ? "The profile's outline" : i == 0 ? "The profile's outer outline"
                    : _wires.Count == 2 ? "The profile's hole" : $"Hole {i} of the profile's {_wires.Count - 1}";
        var message = string.Create(CultureInfo.InvariantCulture,
            $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} can't be built: {which} couldn't be followed exactly to the far end, "
            + $"as {lost.Message}, so Kerf can't say what the taper holds. A straight extrusion needs no offset.");
        return Failures.Failed([Diagnostic.Error(ModelingDiagnostics.TaperNotOffset, message).WithShapes([(Shape)_profile])]);
    }
}
