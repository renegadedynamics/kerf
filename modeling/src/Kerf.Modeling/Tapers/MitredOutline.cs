namespace Kerf.Modeling;

/// <summary>
/// A closed wire of lines and circular arcs in the XY plane, offset with sharp corners worked out by hand: the outline at
/// each distance, its area, and where it first changes shape. Each side is carried straight on: a line stays parallel to
/// itself, an arc keeps its centre while its radius grows or shrinks by the distance; a corner is where its two sides'
/// offsets meet (two lines', a line's and a circle's, two circles'), and a smooth join moves along the normal its two sides
/// share there.
/// </summary>
/// <remarks>
/// <para>
/// Neighbouring sides on one line or one circle, joined smoothly, are taken as one side first, so a side split in two
/// isn't taken to shrink away on its own. The outline is followed from the profile to the far end in <see cref="Steps"/>
/// steps, each corner taken as the meeting of its sides' offsets nearest where it was a step before, so it stays the same
/// corner all the way. It changes shape where a line's corners pass each other (the line shrinks away), an arc's radius
/// reaches zero or its sweep closes (it shrinks to a point), a corner's two offsets stop meeting, or, for a wire that
/// isn't convex, where two of its sides that aren't neighbours first cross or touch (a gap closing, a corner reaching
/// another side, the outline splitting). The step where that first happens is halved to a billionth of the far end's
/// distance.
/// </para>
/// <para>
/// Its area at each step is exact, by Green's theorem (each line's ½(x₀y₁ − y₀x₁), each arc's ½(r²θ + cx(y₁ − y₀) −
/// cy(x₁ − x₀))), and the taper's volume is Simpson's rule over the steps. Where every corner lies between two lines (or
/// there is none) the area is a quadratic in the distance (Steiner's formula) and three samples are exact; where an arc
/// meets a corner, the corner moves along a curve and the area is smooth but no quadratic, so the steps are doubled until
/// Richardson's estimate of the rule's error is a part in 10¹⁰.
/// </para>
/// <para>This costs no kernel offset: arithmetic only.</para>
/// </remarks>
internal sealed class MitredOutline
{
    /// <summary>How many steps the outline is followed in from the profile to the far end, to find where it changes shape.</summary>
    public const int Steps = 64;

    private readonly Side[] _sides;
    private readonly double[] _turns;      // the turn at the start of each side, from the side before it
    private readonly double _orientation;  // +1 anticlockwise, −1 clockwise
    private readonly bool _convex;
    private readonly double _size;

    private readonly record struct Side(bool IsArc, double X0, double Y0, double X1, double Y1, double Length,
                                        double Tx, double Ty, double Cx, double Cy, double Radius, double Sweep);

    // The outline at one distance: each side's start corner, and each arc's sweep (a line's is unused)
    private readonly record struct State(double[] Xs, double[] Ys, double[] Sweeps);

    private MitredOutline(Side[] sides, double[] turns, double orientation, double area)
    {
        _sides = sides;
        _turns = turns;
        _orientation = orientation;
        Area = area;
        Perimeter = sides.Sum(s => s.Length);
        _convex = turns.All(t => orientation * t >= -1e-12) && sides.All(s => !s.IsArc || orientation * s.Sweep >= 0);
        var n = sides.Length;
        Quadratic = Enumerable.Range(0, n).All(k => turns[k] == 0 || !(sides[k].IsArc || sides[(k + n - 1) % n].IsArc));
        _size = sides.Max(s => Math.Max(Math.Abs(s.X0), Math.Abs(s.Y0)) + (s.IsArc ? s.Radius : 0));
    }

    /// <summary>The area the wire encloses.</summary>
    public double Area { get; }

    /// <summary>The wire's length.</summary>
    public double Perimeter { get; }

    /// <summary>Whether every corner lies between two lines (a smooth join being no corner): the offset's area is then a quadratic.</summary>
    public bool Quadratic { get; }

    /// <summary>
    /// Whether two neighbouring sides of the wire lie on one line or one circle, joined smoothly: a side split in two, which
    /// a draft would carry on as two.
    /// </summary>
    public static bool HasSplitSide(Wire wire) => Sides(wire) is { } read && read.Merged;

    /// <summary>
    /// The wire made again of its sides, those that continue each other (<see cref="HasSplitSide"/>) made one, each corner
    /// merged away within Kerf.Modeling's linear tolerance of the side that replaces it, with the edges of
    /// <paramref name="wire"/> each side was made of; null if none were merged.
    /// </summary>
    public static (Wire Wire, IReadOnlyList<(Edge Side, IReadOnlyList<Edge> Of)> Sides)? Merged(Wire wire)
    {
        if (Sides(wire) is not { Merged: true } read)
            return null;
        var edges = new List<Edge>();
        foreach (var s in read.Sides)
        {
            var (start, finish) = (new Point3D(s.X0, s.Y0, 0), new Point3D(s.X1, s.Y1, 0));
            if (!s.IsArc)
                edges.Add(ShapeBuilders.LineEdge(start, finish));
            else if (Math.Abs(Math.Abs(s.Sweep) - 2 * Math.PI) < 1e-9)
                edges.Add(ShapeBuilders.CircularEdge(s.Radius, Frame3D.At(new Point3D(s.Cx, s.Cy, 0), zDirection: new Vector3D(0, 0, Math.Sign(s.Sweep)))));
            else
            {
                var middle = Math.Atan2(s.Y0 - s.Cy, s.X0 - s.Cx) + s.Sweep / 2;
                edges.Add(ShapeBuilders.ThreePointArcEdge(start, new Point3D(s.Cx + s.Radius * Math.Cos(middle), s.Cy + s.Radius * Math.Sin(middle), 0), finish));
            }
        }
        return (WireExtensions.MakeWireOrEmpty(edges), [.. edges.Zip(read.Of)]);
    }

    /// <summary>The wire, if it is one of these (closed, of lines and circular arcs, no spike); null otherwise.</summary>
    public static MitredOutline? Of(Wire wire)
    {
        if (Sides(wire) is not { } read)
            return null;
        var (sides, turns) = (read.Sides, read.Turns);
        var total = turns.Sum() + sides.Where(s => s.IsArc).Sum(s => s.Sweep);
        if (Math.Abs(Math.Abs(total) - 2 * Math.PI) > 1e-6)
            return null;
        double twice = 0;
        foreach (var s in sides)
            twice += s.IsArc
                ? s.Radius * s.Radius * s.Sweep + s.Cx * (s.Y1 - s.Y0) - s.Cy * (s.X1 - s.X0)
                : s.X0 * s.Y1 - s.Y0 * s.X1;
        return new MitredOutline(sides, turns, Math.Sign(total), Math.Abs(twice) / 2);
    }

    // The wire's sides as it travels, neighbours on one line or circle joined smoothly merged into one, and the turn at the
    // start of each, and the edges each was made of; null if it isn't of lines and arcs, isn't closed, or has a spike
    private static (Side[] Sides, double[] Turns, bool Merged, List<List<Edge>> Of)? Sides(Wire wire)
    {
        var edges = wire.OrderedEdges().ValueOrFailure().ToList();
        if (edges.Count == 0 || edges.Any(e => e.GeometryKind is not (GeometryKind.Line or GeometryKind.Circle)))
            return null;
        var sides = new List<Side>();
        (double X, double Y) previousEnd = default;
        foreach (var e in edges)
        {
            var (p0, p1) = (e.PositionAt(0), e.PositionAt(1));
            var (t0, t1) = (e.TangentAt(0.0).Normalized(), e.TangentAt(1.0).Normalized());
            bool reversed = sides.Count > 0 && Distance(previousEnd, (p1.X, p1.Y)) < Distance(previousEnd, (p0.X, p0.Y));
            if (reversed)
                (p0, p1, t0) = (p1, p0, -t1);
            previousEnd = (p1.X, p1.Y);
            if (e.GeometryKind == GeometryKind.Line)
                sides.Add(new(false, p0.X, p0.Y, p1.X, p1.Y, Distance((p0.X, p0.Y), (p1.X, p1.Y)), t0.X, t0.Y, 0, 0, 0, 0));
            else
            {
                // Read as an arc, the edge is a circle's, so it has a centre and a radius
                var (centre, radius) = (e.ArcCenter ?? throw new InvalidOperationException("A mitred outline's arc has no centre."),
                                        e.Radius ?? throw new InvalidOperationException("A mitred outline's arc has no radius."));
                // The sweep, signed as the travel turns: left (anticlockwise) where the centre lies to its left
                var left = t0.X * (centre.Y - p0.Y) - t0.Y * (centre.X - p0.X) > 0;
                var length = e.Length;
                sides.Add(new(true, p0.X, p0.Y, p1.X, p1.Y, length, t0.X, t0.Y, centre.X, centre.Y, radius, (left ? 1 : -1) * length / radius));
            }
        }
        var scale = Math.Max(1, sides.Max(s => Math.Abs(s.X0) + Math.Abs(s.Y0)));
        if (sides.Count > 1 && Distance(previousEnd, (sides[0].X0, sides[0].Y0)) > 1e-7 * scale)
            return null;
        // A side that continues the one before it (on the same line, or the same circle the same way) is merged into it; the
        // corners merged away are kept, so each is within the tolerance of the side that replaces it
        bool merged = false;
        var gone = sides.Select(_ => new List<(double X, double Y)>()).ToList();
        var of = edges.Select(e => new List<Edge> { e }).ToList();
        for (int k = sides.Count - 1; k > 0; k--)
            if (Continues(sides[k - 1], sides[k], [.. gone[k - 1], .. gone[k]], scale))
            {
                gone[k - 1].AddRange(gone[k]);
                gone[k - 1].Add((sides[k].X0, sides[k].Y0));
                sides[k - 1] = Join(sides[k - 1], sides[k]);
                sides.RemoveAt(k);
                gone.RemoveAt(k);
                of[k - 1].AddRange(of[k]);
                of.RemoveAt(k);
                merged = true;
            }
        if (sides.Count > 1 && Continues(sides[^1], sides[0], [.. gone[^1], .. gone[0]], scale))
        {
            gone[0].AddRange(gone[^1]);
            gone[0].Add((sides[0].X0, sides[0].Y0));
            sides[0] = Join(sides[^1], sides[0]);
            sides.RemoveAt(sides.Count - 1);
            of[0].AddRange(of[^1]);
            of.RemoveAt(of.Count - 1);
            merged = true;
        }
        var n = sides.Count;
        var turns = new double[n];
        for (int k = 0; k < n; k++)
        {
            var (a, b) = (EndTangent(sides[(k + n - 1) % n]), (X: sides[k].Tx, Y: sides[k].Ty));
            var turn = Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y);
            if (Math.Abs(Math.Sin(turn)) <= Smooth(sides[(k + n - 1) % n], sides[k]) && Math.Cos(turn) > 0)
                turn = 0;
            else if (Math.Abs(turn) > Math.PI - 1e-9)
                return null;   // a spike
            turns[k] = turn;
        }
        return ([.. sides], turns, merged, of);
    }

    // Whether b continues a: two lines going the same way whose corner (and every corner already merged into either) lies
    // within Kerf.Modeling's linear tolerance (Constants.Tolerance, 1e-6) of the one line from a's start to b's end, so the
    // two are one line to the tolerance shapes are equal to; or two arcs of one circle the same way, joined smoothly
    private static bool Continues(Side a, Side b, List<(double X, double Y)> merged, double scale)
    {
        if (a.IsArc != b.IsArc)
            return false;
        var end = EndTangent(a);
        if (end.X * b.Tx + end.Y * b.Ty <= 0)
            return false;
        if (a.IsArc)
            return Math.Abs(end.X * b.Ty - end.Y * b.Tx) <= Smooth(a, b)
                   && Distance((a.Cx, a.Cy), (b.Cx, b.Cy)) <= 1e-9 * scale && Math.Abs(a.Radius - b.Radius) <= 1e-9 * scale
                   && Math.Sign(a.Sweep) == Math.Sign(b.Sweep);
        var length = Distance((a.X0, a.Y0), (b.X1, b.Y1));
        if (length == 0)
            return false;
        var (tx, ty) = ((b.X1 - a.X0) / length, (b.Y1 - a.Y0) / length);
        double Off((double X, double Y) p) => Math.Abs((p.X - a.X0) * ty - (p.Y - a.Y0) * tx);
        return Off((a.X1, a.Y1)) <= Constants.Tolerance && merged.All(p => Off(p) <= Constants.Tolerance);
    }

    private static Side Join(Side a, Side b)
    {
        if (a.IsArc)
            return a with { X1 = b.X1, Y1 = b.Y1, Length = a.Length + b.Length, Sweep = a.Sweep + b.Sweep };
        // The one line from a's start to b's end
        var length = Distance((a.X0, a.Y0), (b.X1, b.Y1));
        return a with { X1 = b.X1, Y1 = b.Y1, Length = length, Tx = (b.X1 - a.X0) / length, Ty = (b.Y1 - a.Y0) / length };
    }

    private static (double X, double Y) EndTangent(Side s)
    {
        if (!s.IsArc)
            return (s.Tx, s.Ty);
        // The start tangent turned through the sweep
        var (c, si) = (Math.Cos(s.Sweep), Math.Sin(s.Sweep));
        return (s.Tx * c - s.Ty * si, s.Tx * si + s.Ty * c);
    }

    /// <summary>
    /// Where the wire, offset towards <paramref name="far"/> (positive outwards, as the kernel's Offset2D takes it), first
    /// changes shape: the distance (of <paramref name="far"/>'s sign, no further than it) and what happens there; or null if
    /// it keeps its shape all the way.
    /// </summary>
    public (double Distance, string Why)? FirstChange(double far) => FirstChangeOrParting(far) is { } change ? (change.Distance, change.Why) : null;

    /// <summary>
    /// <see cref="FirstChange"/>, and where the change is a corner whose sides, carried on past their ends (an arc round
    /// its circle, a line along itself), stop meeting, that corner's index and where it is on the profile
    /// (decision 2936: no taper is defined there).
    /// </summary>
    public (double Distance, string Why, (double X, double Y)? Parted)? FirstChangeOrParting(double far)
    {
        var state = Start();
        double clear = 0;
        for (int j = 1; j <= Steps; j++)
        {
            var d = far * j / Steps;
            if (Next(state, d, true, out var next) is { } why)
            {
                // The step from the last distance the outline kept its shape at, halved
                var (hi, reason) = (d, why);
                var resolution = 1e-9 * Math.Max(1, Math.Abs(far));
                while (Math.Abs(hi - clear) > resolution)
                {
                    var middle = (clear + hi) / 2;
                    if (Next(state, middle, true, out var at) is { } because)
                        (hi, reason) = (middle, because);
                    else
                        (clear, state) = (middle, at);
                }
                return (hi, reason, reason == LostCorner ? PartedRunOn(state, hi) : null);
            }
            (clear, state) = (d, next);
        }
        return null;
    }

    private const string LostCorner = "loses a corner, its sides no longer meeting";

    // The corner of the last state that keeps its shape whose sides stop meeting by `d`, where one of them meets it past its
    // own end (carried on), and the profile's vertex there; null if the corner lost is the sides' own crossing
    private (double X, double Y)? PartedRunOn(State clear, double d)
    {
        var n = _sides.Length;
        for (int k = 0; k < n; k++)
        {
            var (a, b) = (_sides[(k + n - 1) % n], _sides[k]);
            if (_turns[k] == 0 || n == 1 || Meet(a, b, d, clear.Xs[k], clear.Ys[k]) is not null)
                continue;
            var (x, y) = (clear.Xs[k], clear.Ys[k]);
            if (PastEnd(a, x, y, true) || PastEnd(b, x, y, false))
                return (b.X0, b.Y0);
        }
        return null;
    }

    // Whether a point by a side's offset lies past its end (`atEnd`) or before its start, along it: an arc's by its angle
    // about its centre, a line's by its projection
    private static bool PastEnd(Side s, double x, double y, bool atEnd)
    {
        var (ex, ey) = atEnd ? (s.X1, s.Y1) : (s.X0, s.Y0);
        if (!s.IsArc)
        {
            var along = atEnd ? EndTangent(s) : (X: s.Tx, Y: s.Ty);
            var ahead = (x - ex) * along.X + (y - ey) * along.Y;
            return atEnd ? ahead > 0 : ahead < 0;
        }
        var turn = Math.Atan2(y - s.Cy, x - s.Cx) - Math.Atan2(ey - s.Cy, ex - s.Cx);
        turn = Math.IEEERemainder(turn, 2 * Math.PI) * Math.Sign(s.Sweep);
        return atEnd ? turn > 0 : turn < 0;
    }

    /// <summary>
    /// The volume the taper of the wire holds over <paramref name="height"/>, its offset running linearly from nothing to
    /// <paramref name="far"/>, where it keeps its shape (<see cref="FirstChange"/> found no change), and the estimate of the
    /// rule's error (zero where the area is a quadratic).
    /// </summary>
    public (double Volume, double Error) Volume(double far, double height)
    {
        if (Quadratic)
            return (Simpson(Areas(far, 2), height), 0);
        double volume = 0, error = 0;
        for (int steps = 16; steps <= 1024; steps *= 2)
        {
            var areas = Areas(far, steps);
            volume = Simpson(areas, height);
            error = Math.Abs(volume - Simpson([.. areas.Where((_, k) => k % 2 == 0)], height)) / 15;
            if (error <= 1e-10 * Math.Abs(volume))
                break;
        }
        return (volume, error);
    }

    /// <summary>
    /// The outline offset by <paramref name="far"/>, where it keeps its shape: its corners and smooth joins, one where each
    /// side starts, and its area.
    /// </summary>
    public (IReadOnlyList<(double X, double Y)> Points, double Area) At(double far)
    {
        var state = Start();
        for (int j = 1; j <= Steps; j++)
            Next(state, far * j / Steps, false, out state);
        return ([.. state.Xs.Zip(state.Ys)], AreaOf(state, far));
    }

    /// <summary>
    /// The wire with its corners at <paramref name="at"/> rounded (decision 2923): before each side starting there, a round, an
    /// arc of no radius about the vertex turning through the corner's turn, so offset by d it is the arc about the vertex of
    /// radius |d| tangent to both sides' offsets, followed in closed form as any arc is; the corner's two joins smooth. Null
    /// where a point isn't a corner of the wire, as it reads its corners (a join it takes as smooth is none), so the caller
    /// follows the outline otherwise.
    /// </summary>
    public MitredOutline? WithRounds(IReadOnlyList<(double X, double Y)> at)
    {
        var n = _sides.Length;
        var near = 1e-9 * Math.Max(1, _size);
        var (sides, turns) = (new List<Side>(), new List<double>());
        var found = 0;
        for (int k = 0; k < n; k++)
        {
            var b = _sides[k];
            if (!at.Any(p => Distance(p, (b.X0, b.Y0)) <= near))
            {
                sides.Add(b);
                turns.Add(_turns[k]);
                continue;
            }
            if (_turns[k] == 0 || n == 1)
                return null;
            var into = EndTangent(_sides[(k + n - 1) % n]);
            sides.Add(new(true, b.X0, b.Y0, b.X0, b.Y0, 0, into.X, into.Y, b.X0, b.Y0, 0, _turns[k]));
            turns.Add(0);
            sides.Add(b);
            turns.Add(0);
            found++;
        }
        return found == at.Count ? new MitredOutline([.. sides], [.. turns], _orientation, Area) : null;
    }

    // Whether a side is a round, an arc of no radius about a vertex
    private static bool IsRound(Side s) => s.IsArc && s.Radius == 0;

    /// <summary>How many sides the wire has, those on one line or circle joined smoothly counted as one.</summary>
    public int SideCount => _sides.Length;

    private static double Simpson(double[] areas, double height)
    {
        var pieces = areas.Length - 1;
        double sum = 0;
        for (int k = 0; k <= pieces; k++)
            sum += (k == 0 || k == pieces ? 1 : k % 2 == 1 ? 4 : 2) * areas[k];
        return height / (3 * pieces) * sum;
    }

    // The outline's area at each step to the far end, followed step by step so each corner stays itself
    private double[] Areas(double far, int steps)
    {
        var areas = new double[steps + 1];
        var state = Start();
        areas[0] = Area;
        for (int j = 1; j <= steps; j++)
        {
            var d = far * j / steps;
            Next(state, d, false, out state);
            areas[j] = AreaOf(state, d);
        }
        return areas;
    }

    private State Start() => new([.. _sides.Select(s => s.X0)], [.. _sides.Select(s => s.Y0)], [.. _sides.Select(s => s.Sweep)]);

    // The outline offset by d, its corners the meetings nearest those of the state before: null if it keeps its shape,
    // otherwise what changes
    private string? Next(State before, double d, bool checkCrossing, out State next)
    {
        var n = _sides.Length;
        var xs = new double[n];
        var ys = new double[n];
        var sweeps = new double[n];
        next = new(xs, ys, sweeps);
        for (int k = 0; k < n; k++)
        {
            var (a, b) = (_sides[(k + n - 1) % n], _sides[k]);
            if (b.IsArc && RadiusAt(b, d) <= 0)
                return "loses an arc, shrunk to a point";
            if (_turns[k] == 0 || n == 1)
            {
                // A smooth join moves along the normal its sides share (a round's, which has no radius at the profile, its
                // side before's)
                var (nx, ny) = IsRound(b) ? OutwardAt(a, a.X1, a.Y1) : OutwardAt(b, b.X0, b.Y0);
                (xs[k], ys[k]) = (b.X0 + d * nx, b.Y0 + d * ny);
            }
            else if (Meet(a, b, d, before.Xs[k], before.Ys[k]) is { } corner)
                (xs[k], ys[k]) = corner;
            else
                return LostCorner;
        }
        for (int k = 0; k < n; k++)
        {
            var s = _sides[k];
            var (x0, y0, x1, y1) = (xs[k], ys[k], xs[(k + 1) % n], ys[(k + 1) % n]);
            if (!s.IsArc)
            {
                if ((x1 - x0) * s.Tx + (y1 - y0) * s.Ty <= 0)
                    return "loses a side, shrunk away";
                continue;
            }
            if (n == 1)
            {
                sweeps[k] = s.Sweep;
                continue;
            }
            // The sweep from corner to corner, of the turns about the centre the one nearest what it was a step before
            var turn = Math.Atan2(y1 - s.Cy, x1 - s.Cx) - Math.Atan2(y0 - s.Cy, x0 - s.Cx);
            turn += 2 * Math.PI * Math.Round((before.Sweeps[k] - turn) / (2 * Math.PI));
            if (turn * s.Sweep <= 0)
                return "loses an arc, shrunk away";
            sweeps[k] = turn;
        }
        if (checkCrossing && !_convex && Crosses(next, d))
            return "meets itself, a gap closing or the outline splitting";
        return null;
    }

    private double RadiusAt(Side s, double d) => s.Radius + _orientation * Math.Sign(s.Sweep) * d;

    // A side's outward normal at a point of it: to the right of an anticlockwise wire's travel
    private (double X, double Y) OutwardAt(Side s, double x, double y)
    {
        if (!s.IsArc)
            return (_orientation * s.Ty, -_orientation * s.Tx);
        var (ux, uy) = (x - s.Cx, y - s.Cy);
        var length = Math.Sqrt(ux * ux + uy * uy);
        var sense = _orientation * Math.Sign(s.Sweep);
        return (sense * ux / length, sense * uy / length);
    }

    // Where the offsets of sides a and b (a before b) meet, the meeting nearest (nearX, nearY), or null if they don't
    private (double X, double Y)? Meet(Side a, Side b, double d, double nearX, double nearY)
    {
        if (!a.IsArc && !b.IsArc)
        {
            var (na, nb) = (OutwardAt(a, 0, 0), OutwardAt(b, 0, 0));
            var (px, py) = (a.X0 + d * na.X, a.Y0 + d * na.Y);
            var (qx, qy) = (b.X0 + d * nb.X, b.Y0 + d * nb.Y);
            var cross = a.Tx * b.Ty - a.Ty * b.Tx;
            if (Math.Abs(cross) < 1e-15)
                return null;
            var along = ((qx - px) * b.Ty - (qy - py) * b.Tx) / cross;
            return (px + along * a.Tx, py + along * a.Ty);
        }
        if (a.IsArc && b.IsArc)
            return Nearest(CircleCircle(a.Cx, a.Cy, RadiusAt(a, d), b.Cx, b.Cy, RadiusAt(b, d)), nearX, nearY);
        var (line, arc) = a.IsArc ? (b, a) : (a, b);
        var normal = OutwardAt(line, 0, 0);
        return Nearest(LineCircle(line.X0 + d * normal.X, line.Y0 + d * normal.Y, line.Tx, line.Ty, arc.Cx, arc.Cy, RadiusAt(arc, d)), nearX, nearY);
    }

    private static (double X, double Y)? Nearest(List<(double X, double Y)> points, double x, double y) =>
        points.Count == 0 ? null : points.MinBy(p => (p.X - x) * (p.X - x) + (p.Y - y) * (p.Y - y));

    // Where the line through p along the unit vector t meets the circle
    private static List<(double X, double Y)> LineCircle(double px, double py, double tx, double ty, double cx, double cy, double r)
    {
        var (fx, fy) = (px - cx, py - cy);
        var b = fx * tx + fy * ty;
        var disc = b * b - (fx * fx + fy * fy - r * r);
        if (disc < 0)
            return [];
        var root = Math.Sqrt(disc);
        return [(px + (-b - root) * tx, py + (-b - root) * ty), (px + (-b + root) * tx, py + (-b + root) * ty)];
    }

    private static List<(double X, double Y)> CircleCircle(double ax, double ay, double ra, double bx, double by, double rb)
    {
        var (dx, dy) = (bx - ax, by - ay);
        var dist = Math.Sqrt(dx * dx + dy * dy);
        if (dist == 0 || dist > ra + rb || dist < Math.Abs(ra - rb))
            return [];
        var along = (ra * ra - rb * rb + dist * dist) / (2 * dist);
        var h = Math.Sqrt(Math.Max(0, ra * ra - along * along));
        var (mx, my) = (ax + along * dx / dist, ay + along * dy / dist);
        return [(mx - h * dy / dist, my + h * dx / dist), (mx + h * dy / dist, my - h * dx / dist)];
    }

    private double AreaOf(State state, double d)
    {
        var n = _sides.Length;
        double twice = 0;
        for (int k = 0; k < n; k++)
        {
            var s = _sides[k];
            var (x0, y0, x1, y1) = (state.Xs[k], state.Ys[k], state.Xs[(k + 1) % n], state.Ys[(k + 1) % n]);
            if (s.IsArc)
            {
                var r = RadiusAt(s, d);
                twice += r * r * state.Sweeps[k] + s.Cx * (y1 - y0) - s.Cy * (x1 - x0);
            }
            else
                twice += x0 * y1 - y0 * x1;
        }
        return _orientation * twice / 2;
    }

    // Whether the outline crosses or touches itself: two sides that aren't neighbours meeting
    private bool Crosses(State state, double d)
    {
        var n = _sides.Length;
        var size = _size + Math.Abs(d);
        for (int i = 0; i < n; i++)
            for (int j = i + 2; j < n; j++)
            {
                if (i == 0 && j == n - 1)
                    continue;   // they share the first corner
                if (Meets(state, i, j, d, 1e-12 * size))
                    return true;
            }
        return false;
    }

    private bool Meets(State state, int i, int j, double d, double tolerance)
    {
        var n = _sides.Length;
        var (a, b) = (_sides[i], _sides[j]);
        var (ax0, ay0, ax1, ay1) = (state.Xs[i], state.Ys[i], state.Xs[(i + 1) % n], state.Ys[(i + 1) % n]);
        var (bx0, by0, bx1, by1) = (state.Xs[j], state.Ys[j], state.Xs[(j + 1) % n], state.Ys[(j + 1) % n]);
        if (!a.IsArc && !b.IsArc)
            return SegmentsMeet(ax0, ay0, ax1, ay1, bx0, by0, bx1, by1, tolerance * (_size + Math.Abs(d)));
        if (a.IsArc && b.IsArc)
            return CircleCircle(a.Cx, a.Cy, RadiusAt(a, d) + tolerance, b.Cx, b.Cy, RadiusAt(b, d) + tolerance)
                   .Any(p => OnArc(a, state, i, p, d, tolerance) && OnArc(b, state, j, p, d, tolerance));
        var (arcIndex, sx, sy, ex, ey) = a.IsArc ? (i, bx0, by0, bx1, by1) : (j, ax0, ay0, ax1, ay1);
        var arc = _sides[arcIndex];
        var length = Math.Sqrt((ex - sx) * (ex - sx) + (ey - sy) * (ey - sy));
        if (length == 0)
            return false;
        var (tx, ty) = ((ex - sx) / length, (ey - sy) / length);
        foreach (var p in LineCircle(sx, sy, tx, ty, arc.Cx, arc.Cy, RadiusAt(arc, d) + tolerance))
        {
            var along = (p.X - sx) * tx + (p.Y - sy) * ty;
            if (along >= -tolerance && along <= length + tolerance && OnArc(arc, state, arcIndex, p, d, tolerance))
                return true;
        }
        return false;
    }

    // Whether a point on an arc's circle lies within the arc as it is at this step
    private bool OnArc(Side s, State state, int k, (double X, double Y) p, double d, double tolerance)
    {
        var start = Math.Atan2(state.Ys[k] - s.Cy, state.Xs[k] - s.Cx);
        var sweep = state.Sweeps[k];
        var delta = Math.Atan2(p.Y - s.Cy, p.X - s.Cx) - start;
        delta = sweep > 0 ? Mod(delta, 2 * Math.PI) : -Mod(-delta, 2 * Math.PI);
        var slack = tolerance / Math.Max(RadiusAt(s, d), tolerance);
        return Math.Abs(delta) <= Math.Abs(sweep) + slack || Math.Abs(delta) >= 2 * Math.PI - slack;
    }

    private static double Mod(double x, double m) => ((x % m) + m) % m;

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

    // The sine of the angle under which two sides meet smoothly. Two lines only where they are one line to the rounding of
    // their directions: a corner turned by 1e-7 (common in an imported drawing) is a corner, as the profile's clean leaves it
    // one and the draft keeps both its faces, so the outline, the draft and its far end agree; merged here, the outline was a
    // side short of the draft, which was refused and the loft then judged against the merged outline (the review of
    // 28e131b86). A join beside an arc is smooth within 1e-6, as a fillet's tangency is made only to about that, and a tangent
    // join taken as a corner would ask a line and a circle that only touch where they meet.
    private static double Smooth(Side a, Side b) => a.IsArc || b.IsArc ? 1e-6 : 1e-12;
}
