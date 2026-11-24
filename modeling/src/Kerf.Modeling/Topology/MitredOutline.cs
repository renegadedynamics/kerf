namespace Kerf.Modeling;

/// <summary>
/// A closed wire of lines and arcs in the XY plane whose every corner lies between two lines (a line or arc meeting the
/// next smoothly being no corner), offset with sharp corners worked out by hand: its area at each distance, and where it
/// first changes shape. Each side is carried straight on: a line stays parallel to itself, an arc keeps its centre and
/// sweep, each corner moves along its mitre.
/// </summary>
/// <remarks>
/// <para>
/// Offset by d (positive outwards, as the kernel's Offset2D takes it), such a wire's area is A + P·d + K·d², where K is
/// the sum of tan(φ/2) over its corners' turns φ and half the sum of its arcs' sweeps, each signed as the wire turns
/// (Steiner's formula, a corner between lines adding the mitre's two triangles): exact while it keeps its shape. A line's
/// length changes by d·(tan(φ₁/2) + tan(φ₂/2)) for the turns at its ends, an arc's radius by ±d; the shape changes where
/// one reaches zero (a side shrinks away), or, for a wire that isn't convex, where the sides carried straight on first
/// cross each other (a gap closes, the outline splits, a corner reaches another side), which is found by testing the
/// offset polygon for crossings. A wire with arcs that isn't convex, or that has a corner beside an arc, isn't one of
/// these (<see cref="Of"/> gives null) and is left to the kernel's offset.
/// </para>
/// <para>This costs no kernel offset: a taper of a polygon, a disc or a rounded rectangle is checked by arithmetic.</para>
/// </remarks>
internal sealed class MitredOutline
{
    private readonly Side[] _sides;
    private readonly double[] _turns;      // the turn at the start of each side, from the side before it
    private readonly double _orientation;  // +1 anticlockwise, −1 clockwise
    private readonly bool _convex;
    private readonly bool _arcs;

    private readonly record struct Side(bool IsArc, double X0, double Y0, double X1, double Y1, double Length,
                                        double Cx, double Cy, double Radius, double Sweep);

    private MitredOutline(Side[] sides, double[] turns, double orientation, double area, double perimeter, double k)
    {
        _sides = sides;
        _turns = turns;
        _orientation = orientation;
        Area = area;
        Perimeter = perimeter;
        K = k;
        _arcs = sides.Any(s => s.IsArc);
        _convex = turns.All(t => orientation * t >= -1e-12) && sides.All(s => !s.IsArc || orientation * s.Sweep >= 0);
    }

    /// <summary>The area the wire encloses.</summary>
    public double Area { get; }

    /// <summary>The wire's length.</summary>
    public double Perimeter { get; }

    /// <summary>The coefficient of d² in the offset's area.</summary>
    public double K { get; }

    /// <summary>The area enclosed by the wire offset by <paramref name="distance"/>, while it keeps its shape.</summary>
    public double AreaAt(double distance) => Area + Perimeter * distance + K * distance * distance;

    /// <summary>
    /// The wire, if it is one of these: lines and circular arcs, closed, every corner between two lines, and if it has
    /// arcs, convex; null otherwise.
    /// </summary>
    public static MitredOutline? Of(Wire wire)
    {
        var edges = wire.OrderedEdges().ToList();
        if (edges.Count == 0 || edges.Any(e => e.GeomType is not (GeomType.Line or GeomType.Circle)))
            return null;
        // Each side as the wire travels: the first as its curve runs, each next from where the one before ended
        var sides = new Side[edges.Count];
        var starts = new (double X, double Y)[edges.Count];
        var startTangents = new (double X, double Y)[edges.Count];
        var endTangents = new (double X, double Y)[edges.Count];
        (double X, double Y) previousEnd = default;
        for (int k = 0; k < edges.Count; k++)
        {
            var e = edges[k];
            var (p0, p1) = (e.PositionAt(0), e.PositionAt(1));
            var (t0, t1) = (e.TangentAt(0.0).Normalized(), e.TangentAt(1.0).Normalized());
            bool reversed = k > 0 && Distance(previousEnd, (p1.X, p1.Y)) < Distance(previousEnd, (p0.X, p0.Y));
            if (reversed)
                (p0, p1, t0, t1) = (p1, p0, -t1, -t0);
            starts[k] = (p0.X, p0.Y);
            startTangents[k] = (t0.X, t0.Y);
            endTangents[k] = (t1.X, t1.Y);
            previousEnd = (p1.X, p1.Y);
            if (e.GeomType == GeomType.Line)
                sides[k] = new(false, p0.X, p0.Y, p1.X, p1.Y, Distance((p0.X, p0.Y), (p1.X, p1.Y)), 0, 0, 0, 0);
            else
            {
                var (centre, radius) = (e.ArcCenter, e.Radius);
                // The sweep, signed as the travel turns: left (anticlockwise) where the centre lies to its left
                var left = t0.X * (centre.Y - p0.Y) - t0.Y * (centre.X - p0.X) > 0;
                var length = e.Length;
                sides[k] = new(true, p0.X, p0.Y, p1.X, p1.Y, length, centre.X, centre.Y, radius, (left ? 1 : -1) * length / radius);
            }
        }
        if (edges.Count > 1 && Distance(previousEnd, starts[0]) > 1e-7 * Math.Max(1, Math.Abs(starts[0].X) + Math.Abs(starts[0].Y)))
            return null;
        // The turns at the corners, and whether each is beside an arc
        var turns = new double[edges.Count];
        for (int k = 0; k < edges.Count; k++)
        {
            var (a, b) = (endTangents[(k + edges.Count - 1) % edges.Count], startTangents[k]);
            var turn = Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y);
            if (Math.Abs(Math.Sin(turn)) <= SmoothJoin && Math.Cos(turn) > 0)
                turn = 0;
            else if (sides[k].IsArc || sides[(k + edges.Count - 1) % edges.Count].IsArc || Math.Abs(turn) > Math.PI - 1e-9)
                return null;   // a corner beside an arc, whose corner moves along a curve, or a spike
            turns[k] = turn;
        }
        var total = turns.Sum() + sides.Where(s => s.IsArc).Sum(s => s.Sweep);
        if (Math.Abs(Math.Abs(total) - 2 * Math.PI) > 1e-6)
            return null;
        var orientation = Math.Sign(total);
        // The area by Green's theorem: each line's ½(x₀y₁ − y₀x₁), each arc's ½(r²θ + cx(y₁ − y₀) − cy(x₁ − x₀))
        double twice = 0;
        foreach (var s in sides)
            twice += s.IsArc
                ? s.Radius * s.Radius * s.Sweep + s.Cx * (s.Y1 - s.Y0) - s.Cy * (s.X1 - s.X0)
                : s.X0 * s.Y1 - s.Y0 * s.X1;
        var k2 = orientation * (turns.Sum(t => Math.Tan(t / 2)) + sides.Where(s => s.IsArc).Sum(s => s.Sweep) / 2);
        var outline = new MitredOutline(sides, turns, orientation, Math.Abs(twice) / 2, sides.Sum(s => s.Length), k2);
        return outline._arcs && !outline._convex ? null : outline;
    }

    /// <summary>
    /// Where the wire, offset towards <paramref name="far"/>, first changes shape: the distance (of <paramref name="far"/>'s
    /// sign, no further than it) and what happens there; or null if it keeps its shape all the way.
    /// </summary>
    public (double Distance, string Why)? FirstChange(double far)
    {
        var n = _sides.Length;
        // A side shrinking away: a line's length, an arc's radius, each linear in the distance
        double? first = null;
        string why = "";
        for (int k = 0; k < n; k++)
        {
            var s = _sides[k];
            double rate = s.IsArc
                ? _orientation * Math.Sign(s.Sweep)
                : _orientation * (Math.Tan(_turns[k] / 2) + Math.Tan(_turns[(k + 1) % n] / 2));
            var size = s.IsArc ? s.Radius : s.Length;
            if (rate == 0)
                continue;
            var at = -size / rate;
            if (at * far > 0 && Math.Abs(at) <= Math.Abs(far) && (first is null || Math.Abs(at) < Math.Abs(first.Value)))
                (first, why) = (at, s.IsArc ? "loses an arc, shrunk to a point" : "loses a side, shrunk away");
        }
        if (_convex)
            return first is { } d ? (d, why) : null;
        // A gap closing, a corner reaching another side, the outline splitting: the sides carried straight on cross. Tried
        // at sixteenths of the way to the first side lost (or the far end), then the step where they first cross is halved
        var reach = first ?? far;
        double? crossed = null;
        double clear = 0;
        for (int k = 1; k <= 16; k++)
        {
            var d = reach * k / 16 * (k == 16 && first is not null ? 1 - 1e-9 : 1);
            if (Crosses(d))
            {
                crossed = d;
                break;
            }
            clear = d;
        }
        if (crossed is not { } hi)
            return first is { } f ? (f, why) : null;
        var resolution = 1e-9 * Math.Max(1, Math.Abs(far));
        while (Math.Abs(hi - clear) > resolution)
        {
            var middle = (clear + hi) / 2;
            if (Crosses(middle))
                hi = middle;
            else
                clear = middle;
        }
        return (hi, "meets itself, a gap closing or the outline splitting");
    }

    // Whether the polygon of the lines carried straight on, offset by d, crosses or touches itself (lines only: a wire with
    // arcs here is convex and never does)
    private bool Crosses(double d)
    {
        var n = _sides.Length;
        var xs = new double[n];
        var ys = new double[n];
        for (int k = 0; k < n; k++)
        {
            // The corner at the start of side k moves along its mitre: (n₁ + n₂) / (1 + n₁·n₂), n the sides' outward normals
            var (a, b) = (Normal(_sides[(k + n - 1) % n]), Normal(_sides[k]));
            var scale = d / (1 + a.X * b.X + a.Y * b.Y);
            xs[k] = _sides[k].X0 + scale * (a.X + b.X);
            ys[k] = _sides[k].Y0 + scale * (a.Y + b.Y);
        }
        var size = _sides.Max(s => Math.Max(Math.Abs(s.X0), Math.Abs(s.Y0))) + Math.Abs(d);
        var tolerance = 1e-12 * size * size;
        for (int i = 0; i < n; i++)
            for (int j = i + 2; j < n; j++)
            {
                if (i == 0 && j == n - 1)
                    continue;   // they share the first corner
                var (j1, i1) = ((j + 1) % n, (i + 1) % n);
                if (SegmentsMeet(xs[i], ys[i], xs[i1], ys[i1], xs[j], ys[j], xs[j1], ys[j1], tolerance))
                    return true;
            }
        return false;
    }

    private (double X, double Y) Normal(Side s)
    {
        var length = Distance((s.X0, s.Y0), (s.X1, s.Y1));
        var (tx, ty) = ((s.X1 - s.X0) / length, (s.Y1 - s.Y0) / length);
        // Outwards is to the right of an anticlockwise wire's travel
        return (_orientation * ty, -_orientation * tx);
    }

    private static bool SegmentsMeet(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy, double tolerance)
    {
        static double Cross(double ox, double oy, double px, double py, double qx, double qy) => (px - ox) * (qy - oy) - (py - oy) * (qx - ox);
        var (d1, d2) = (Cross(cx, cy, dx, dy, ax, ay), Cross(cx, cy, dx, dy, bx, by));
        var (d3, d4) = (Cross(ax, ay, bx, by, cx, cy), Cross(ax, ay, bx, by, dx, dy));
        if (((d1 > tolerance && d2 < -tolerance) || (d1 < -tolerance && d2 > tolerance))
            && ((d3 > tolerance && d4 < -tolerance) || (d3 < -tolerance && d4 > tolerance)))
            return true;
        // Touching: an end on the other segment
        static bool On(double ox, double oy, double px, double py, double qx, double qy, double cross, double tolerance) =>
            Math.Abs(cross) <= tolerance && Math.Min(ox, px) - 1e-12 <= qx && qx <= Math.Max(ox, px) + 1e-12
            && Math.Min(oy, py) - 1e-12 <= qy && qy <= Math.Max(oy, py) + 1e-12;
        return On(cx, cy, dx, dy, ax, ay, d1, tolerance) || On(cx, cy, dx, dy, bx, by, d2, tolerance)
            || On(ax, ay, bx, by, cx, cy, d3, tolerance) || On(ax, ay, bx, by, dx, dy, d4, tolerance);
    }

    private static double Distance((double X, double Y) a, (double X, double Y) b) => Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y));

    // The sine of the angle under which two sides meet smoothly
    private const double SmoothJoin = 1e-6;
}
