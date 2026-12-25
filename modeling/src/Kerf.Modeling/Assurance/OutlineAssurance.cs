using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// What faces made from curves in a plane (<c>FindRegions</c>, <c>FillOutline</c>) may say of how sure they are (decision
/// 84501), read from the faces as they came out and the curves as they were given, never from how they were made.
/// </summary>
/// <remarks>
/// <para>
/// <b>Exact</b> needs all of these, each to rounding (<see cref="Allowed"/>), not to a tolerance: every face is on a plane;
/// every edge is a line or a circle in it, and lies all along lines or circles given; the ends of every edge are its
/// vertices' points, and every vertex joins edges; every edge's curve on its face is the same line or circle; no
/// tolerance, of the faces or of the curves used, is above the default; and no piece of a curve given all but lies along an
/// edge. What the curves given leave open, in a side or at a corner, is within that rounding in all.
/// </para>
/// <para>
/// Failing that, where every edge still is a piece of a curve given, the faces are Unverified as made and
/// <see cref="ModelShape.Verify"/> settles them by proving their edges, as it does an import's. Where an edge isn't (edges
/// joined into a new curve, a gap bridged), nothing says how far it is from what was given, and they stay Unverified.
/// </para>
/// </remarks>
internal static class OutlineAssurance
{
    // Curves this near each other run together in the general fuse: one of them is the edge, the other was close to it and is
    // gone. Measured (decision 84501): curves of the default tolerance up to 1.32e-6 apart were taken as one, and further only
    // where another stretch of the same curve lay within 1e-6 of the edge, which is found here. More where tolerances are looser
    private const double Alongside = 2e-6;

    // An arc whose centre or radius is past this isn't Exact: working out a point of it rounds by as much as a gap may be
    private const double Widest = 1e6;

    // A line or circle, in place, and the part of it an edge uses
    private sealed record Carrier(Edge Edge, Curve3D Curve, Interval Range, Point3D Start, Point3D End, double Reach)
    {
        internal LineCurve3D? Line => Curve as LineCurve3D;

        internal CircleCurve3D? Circle => Curve as CircleCurve3D;

        internal static Carrier? Of(Edge edge) =>
            edge.IsDegenerate || !edge.TryGetCurve(out var curve, out var range) ? null
            : new(edge, curve is TrimmedCurve3D { BasisCurve: LineCurve3D or CircleCurve3D } trimmed ? trimmed.BasisCurve : curve, range,
                  curve.Evaluate(range.Minimum), curve.Evaluate(range.Maximum), ReachOf(curve));

        // The largest coordinate working out a point of it goes through: a wide arc's centre may be far off
        private static double ReachOf(Curve3D curve) => curve is CircleCurve3D c ? Largest(c.Circle.Frame.Origin) + c.Circle.Radius : 0;
    }

    /// <summary>
    /// What counts as rounding at coordinates up to <paramref name="reach"/>, a wide arc's centre and radius among them: 50 ε of
    /// them, and never more than a hundredth of the default tolerance (1e-9), so far from the origin a gap isn't taken for
    /// rounding. It is the most a gap may be in all, not a share of it.
    /// </summary>
    private static double Allowed(double reach) => Math.Min(ToleranceRule.NumericFactor * Math.Max(reach, 1), Tolerances.Linear / 100);

    private static double Largest(Point3D p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));

    /// <summary>States, for the step running, what <paramref name="faces"/> made from <paramref name="given"/> are.</summary>
    internal static void State(IReadOnlyList<Face> faces, IReadOnlyList<Edge> given)
    {
        var (exact, kept, why) = Judge(faces, given);
        if (exact)
            Assured.Exact("flat faces bounded by the lines and arcs given: exact by representation");
        else if (kept)
            Assured.FromCurves($"faces bounded by the curves given, not exact by representation ({why}): unverified until Verify");
        else
            Assured.Unsettled($"faces made from curves, whose distance from the curves given isn't stated ({why})");
    }

    /// <summary>
    /// Whether the faces are exact; if not, whether every edge of them is a piece of the curves given; and why they aren't exact.
    /// </summary>
    internal static (bool Exact, bool Kept, string Why) Judge(IReadOnlyList<Face> faces, IReadOnlyList<Edge> given)
    {
        string? why = null;
        void Not(string reason) => why ??= reason;

        var curves = given.Select(Carrier.Of).OfType<Carrier>().ToList();
        double extent = 0;
        foreach (var face in faces)
            foreach (var vertex in face.SubShapes<Vertex>())
                extent = Math.Max(extent, Largest(vertex.Point));
        bool kept = true;
        var corners = new List<Point3D>();
        var sides = new List<Carrier>();
        foreach (var face in faces)
        {
            if (!face.TryGetSurface(out var surface) || surface is not PlaneSurface flat)
            {
                Not("a face isn't on a plane");
                kept = false;
                continue;
            }
            if (Above(face.Tolerance, Allowed(extent)))
                Not($"a face's tolerance is {Number(face.Tolerance)}, above the default");
            var plane = flat.Plane;
            // The ends that meet at each vertex: where, how far from there the curve given may be, and how much of that is stopping short
            var joins = new Dictionary<Shape, List<(Carrier Edge, Point3D At, End Given, double Allowed)>>(ShapeComparer.Same);
            // What is open inside each edge, between the curves it lies on
            var within = new Dictionary<Carrier, double>(ReferenceEqualityComparer.Instance);
            foreach (var edge in face.SubShapes<Edge>())
            {
                Cancellation.ThrowIfRequested();
                if (Carrier.Of(edge) is not { } own)
                {
                    Not("an edge has no curve");
                    kept = false;
                    continue;
                }
                double allowed = Allowed(Math.Max(extent, own.Reach));
                var (givenStart, givenEnd) = (new End(), new End());
                if (own.Line is null && own.Circle is null)
                {
                    Not($"an edge is a {own.Curve.Kind}, not a line or an arc");
                    kept &= curves.Any(c => PieceOf(own, c));
                }
                else
                {
                    sides.Add(own);
                    if (own.Reach > Widest)
                        Not($"an edge is an arc of radius {Number(own.Circle!.Circle.Radius)}, too wide or far off for its points to be told to rounding");
                    var under = curves.Select(c => (Curve: c, Off: Aside(own, c))).Where(c => c.Off <= allowed).ToList();
                    if (Covered(own, under, allowed) is { } covered)
                        (givenStart, givenEnd, within[own]) = covered;
                    else
                    {
                        Not("an edge doesn't lie on the curves given all along it");
                        kept = false;
                    }
                    foreach (var (c, _) in under)
                        if (ToleranceOf(c.Edge) is var tolerance && Above(tolerance, allowed))
                            Not($"a curve given has a tolerance {Number(tolerance - Tolerances.Linear)} above the default");
                    if (OffPlane(own, plane) is var off && off > allowed)
                        Not($"an edge is {Number(off)} off its face's plane");
                    if (!SameOnFace(edge, own, face, flat, allowed))
                        Not("an edge's curve on its face isn't the same line or arc to rounding");
                }
                if (ToleranceOf(edge) is var loosest && Above(loosest, Allowed(Math.Max(extent, own.Reach))))
                    Not($"an edge or a vertex has a tolerance {Number(loosest - Tolerances.Linear)} above the default");
                var vertices = edge.SubShapes<Vertex>().ToList();
                if (vertices.Count == 0)
                {
                    Not("an edge has no vertices");
                    continue;
                }
                foreach (var (end, givenThere) in new[] { (own.Start, givenStart), (own.End, givenEnd) })
                {
                    var vertex = vertices.MinBy(v => v.Point.DistanceTo(end));
                    double gap = vertex.Point.DistanceTo(end);
                    if (gap > allowed)
                        Not($"an edge ends {Number(gap)} from its vertex, so the edges there only nearly meet");
                    corners.Add(vertex.Point);
                    if (!joins.TryGetValue(vertex, out var ends))
                        joins[vertex] = ends = [];
                    ends.Add((own, end, givenThere, allowed));
                }
            }
            // The edges one side is in, where it goes on over a vertex as the same line or circle
            var onward = new Dictionary<Carrier, List<(Carrier Next, double Off)>>(ReferenceEqualityComparer.Instance);
            foreach (var ends in joins.Values)
            {
                if (ends.Count < 2)
                    Not("an outline doesn't close at a vertex");
                // How far the corner is from the curves given is how far apart the edges' ends are and the curves from those, together
                for (int i = 0; i < ends.Count; i++)
                    for (int j = i + 1; j < ends.Count; j++)
                    {
                        double off = ends[i].At.DistanceTo(ends[j].At) + ends[i].Given.Off + ends[j].Given.Off;
                        if (off <= Math.Max(ends[i].Allowed, ends[j].Allowed))
                        {
                            var (one, other) = (ends[i].Edge, ends[j].Edge);
                            if (ends.Count == 2 && !ReferenceEquals(one, other) && Aside(one, other) <= ends[i].Allowed)
                            {
                                (onward.TryGetValue(one, out var next) ? next : onward[one] = []).Add((other, off));
                                (onward.TryGetValue(other, out next) ? next : onward[other] = []).Add((one, off));
                            }
                            continue;
                        }
                        // A gap only where stopping short is most of it: curves that cross do meet
                        Not(ends[i].Given.Short + ends[j].Given.Short > off / 2
                            ? $"the curves given leave a gap of up to {Number(off)} at a corner, so they only nearly meet"
                            : $"a corner is off by up to {Number(off)} from where the curves given meet");
                    }
            }
            // Each gap is within rounding; along one side they count together
            var counted = new HashSet<Carrier>(ReferenceEqualityComparer.Instance);
            foreach (var first in onward.Keys)
            {
                if (!counted.Add(first))
                    continue;
                double twice = 0, inside = 0, reach = extent;
                var ahead = new Queue<Carrier>([first]);
                while (ahead.TryDequeue(out var edge))
                {
                    inside += within.GetValueOrDefault(edge);
                    reach = Math.Max(reach, edge.Reach);
                    foreach (var (next, off) in onward[edge])
                    {
                        twice += off;   // met from both its edges
                        if (counted.Add(next))
                            ahead.Enqueue(next);
                    }
                }
                if (twice / 2 + inside is var open && open > Allowed(reach))
                    Not($"the curves given leave gaps of up to {Number(open)} in all along a side, so they only nearly meet");
            }
        }
        // Last, as it takes longest, and only what is Exact so far needs it
        if (why is null && LostBeside(sides, curves, corners, extent))
            Not("a curve given runs beside an edge without lying on it, or may");
        return (why is null && faces.Count > 0, kept && faces.Count > 0, why ?? "");
    }

    // The general fuse adds to a vertex's tolerance the distances of the ends it joins, so ends that meet to rounding leave
    // rounding on it, and joining edges into a wire leaves 1e-11. Neither hides a gap: every end is measured to its vertex
    private static bool Above(double tolerance, double allowed) => tolerance > Tolerances.Linear + Math.Max(allowed, 2e-11);

    private static double ToleranceOf(Edge edge) => edge.SubShapes<Vertex>().Select(v => v.Tolerance).Append(edge.Tolerance).Max();

    private static string Number(double value) => value.ToString("G3", CultureInfo.InvariantCulture);

    // How far a line or circle's edge goes from the plane: a line's ends, a circle's centre and its tilt
    private static double OffPlane(Carrier own, Plane3D plane) =>
        own.Circle is { } circle
            ? plane.DistanceTo(circle.Circle.Frame.Origin) + circle.Circle.Radius * Turn(circle.Circle.Frame.ZDirection, plane.Axis.Direction)
            : Math.Max(plane.DistanceTo(own.Start), plane.DistanceTo(own.End));

    private static double Turn(Direction3D a, Direction3D b) => a.ToVector().Cross(b.ToVector()).Magnitude;

    // A free-form edge on the very curve of one given, within its range: not a copy, nor a new curve joined from several
    private static bool PieceOf(Carrier own, Carrier given)
    {
        if (!own.Edge.TryGetLocalCurve(out var a, out var ra, out var pa) || !given.Edge.TryGetLocalCurve(out var b, out var rb, out var pb))
            return false;
        double hair = 1e-12 * Math.Max(1, Math.Abs(rb.Maximum - rb.Minimum));
        return ReferenceEquals(a, b) && TopoUtil.IsSamePlacement(pa, pb) && ra.Minimum >= rb.Minimum - hair && ra.Maximum <= rb.Maximum + hair;
    }

    // How far a curve given strays from the edge's own line or circle, over all of it; infinite for another kind
    private static double Aside(Carrier own, Carrier given) =>
        own.Line is { } line && given.Line is not null ? Math.Max(Off(line, given.Start), Off(line, given.End))
        : own.Circle is { } a && given.Circle is { } b ? Apart(a.Circle, b.Circle)
        : double.PositiveInfinity;

    private static double Off(LineCurve3D line, Point3D p) => (p - line.Axis.Origin).Cross(line.Axis.Direction.ToVector()).Magnitude;

    private static double Apart(Circle3D a, Circle3D b) =>
        a.Frame.Origin.DistanceTo(b.Frame.Origin) + Math.Abs(a.Radius - b.Radius) + a.Radius * Turn(a.Frame.ZDirection, b.Frame.ZDirection);

    private static double Along(LineCurve3D line, Point3D p) => (p - line.Axis.Origin).Dot(line.Axis.Direction.ToVector());

    // The curve given at an end of an edge: how far from the end it may be, and how much of that is stopping short of it
    private readonly record struct End(double Off, double Short);

    /// <summary>
    /// Whether the parts of the edge's line or circle the given curves run over leave no more open in it than
    /// <paramref name="allowed"/>, all the gaps along it and what each curve strays added up: the curves at the edge's start
    /// and end, and what is open between them, or null where more is open.
    /// </summary>
    private static (End Start, End End, double Within)? Covered(Carrier own, List<(Carrier Curve, double Off)> under, double allowed)
    {
        // As lengths along the edge
        var spans = new List<(double From, double To, double Off)>();
        double scale = 1;
        if (own.Line is { } line)
        {
            foreach (var (c, off) in under)
            {
                double a = Along(line, c.Start), b = Along(line, c.End);
                spans.Add((Math.Min(a, b), Math.Max(a, b), off));
            }
        }
        else
        {
            var circle = own.Circle!.Circle;
            if (circle.Radius <= 4 * allowed)
                return null;
            scale = circle.Radius;
            var (centre, x, y) = (circle.Frame.Origin, circle.Frame.XDirection.ToVector(), circle.Frame.YDirection.ToVector());
            foreach (var (c, off) in under)
            {
                var d = c.Start - centre;
                double start = Math.Atan2(d.Dot(y), d.Dot(x)), sweep = c.Range.Maximum - c.Range.Minimum;
                if (c.Circle!.Circle.Frame.ZDirection.ToVector().Dot(circle.Frame.ZDirection.ToVector()) < 0)
                    start -= sweep;
                // Every turn of it that reaches the edge's range, and one either side, which may stop just short of it
                for (double k = Math.Floor((own.Range.Minimum - start - sweep) / Math.Tau); start + k * Math.Tau <= own.Range.Maximum + allowed / scale; k++)
                    spans.Add(((start + k * Math.Tau) * scale, (start + k * Math.Tau + sweep) * scale, off));
            }
        }
        double first = own.Range.Minimum * scale, last = own.Range.Maximum * scale;
        // Of the ways from the start to the end, from curve to curve, the one that leaves least open in all: the least up to the
        // end of each, in the order they end
        spans = [.. spans.Where(s => s.To >= first - allowed && s.From <= last + allowed).OrderBy(s => s.To)];
        var least = new (double Open, End Start)[spans.Count];
        (double Open, End Start, End End)? all = null;
        for (int i = 0; i < spans.Count; i++)
        {
            var (from, to, off) = spans[i];
            double before = Math.Max(0, from - first);
            least[i] = (before + off, new End(before + off, before));
            for (int j = 0; j < i; j++)
                if (least[j].Open + Math.Max(0, from - spans[j].To) + off is var open && open < least[i].Open)
                    least[i] = (open, least[j].Start);
            double after = Math.Max(0, last - to);
            if (least[i].Open + after <= allowed && (all is not { } best || least[i].Open + after < best.Open))
                all = (least[i].Open + after, least[i].Start, new End(after + off, after));
        }
        return all is { } found ? (found.Start, found.End, Math.Max(0, found.Open - found.Start.Off - found.End.Off)) : null;
    }

    // ---- curves given that run beside an edge ----

    /// <summary>
    /// Whether some piece of a curve given may have been taken as lying on an edge it is only near, and so be gone: a piece
    /// between two places where the fuse cuts curves (its ends, where it meets the edge or another curve given, the edge's
    /// ends and the corners), all of it within reach of the edge, and off it by more than rounding.
    /// </summary>
    private static bool LostBeside(List<Carrier> sides, List<Carrier> given, List<Point3D> corners, double extent)
    {
        var others = given.Select(c => (Curve: c, Box: Box.Of(c), Tolerance: ToleranceOf(c.Edge))).ToList();
        foreach (var own in sides)
        {
            Cancellation.ThrowIfRequested();
            var box = Box.Of(own);
            double loose = ToleranceOf(own.Edge);
            foreach (var (c, around, tolerance) in others)
            {
                double reach = Alongside * Math.Max(1, (loose + tolerance) / (2 * Tolerances.Linear));
                if (!box.Meets(around, reach))
                    continue;
                double allowed = Allowed(Math.Max(extent, Math.Max(own.Reach, c.Reach)));
                if (Aside(own, c) <= allowed)
                    continue;
                if (c.Line is null && c.Circle is null)
                {
                    // A free-form curve that left no edge (one that had would be no line or arc): where it comes near one,
                    // nothing here says which pieces of it were taken as the edge
                    if (Kerf.Measurement.MeasureOperations.Distance(own.Edge, c.Edge).TryGetValue(out var apart) && apart.Value > reach)
                        continue;
                    return true;
                }
                if (Beside(own, c, others.Where(o => !ReferenceEquals(o.Curve, c) && o.Box.Meets(box, reach) && o.Box.Meets(around, reach)).Select(o => o.Curve), corners, reach, allowed))
                    return true;
            }
        }
        return false;
    }

    // As above, of one curve given, a line or a circle
    private static bool Beside(Carrier own, Carrier c, IEnumerable<Carrier> others, List<Point3D> corners, double reach, double allowed)
    {
        // Where the curve is cut, as parameters of it
        var cuts = new List<double> { c.Range.Minimum, c.Range.Maximum };
        void Cut(Point3D p)
        {
            if (ParameterNear(c, p) is { } t && c.Curve.Evaluate(t).DistanceTo(p) <= 2 * reach)
                cuts.Add(t);
        }
        foreach (var p in Meetings(c, own, allowed))
            Cut(p);
        Cut(own.Start);
        Cut(own.End);
        foreach (var corner in corners)
            Cut(corner);
        foreach (var other in others)
        {
            if (other.Line is null && other.Circle is null)
                return true;   // where it cuts isn't known, and it comes near both
            foreach (var p in Meetings(c, other, allowed))
                Cut(p);
            Cut(other.Start);
            Cut(other.End);
        }
        cuts.Sort();
        double speed = c.Circle?.Circle.Radius ?? 1;
        for (int i = 0; i + 1 < cuts.Count; i++)
        {
            double from = cuts[i], to = cuts[i + 1];
            // Shorter than the tolerance, it is a corner, which is measured as one
            if ((to - from) * speed <= Tolerances.Linear)
                continue;
            // All of it within reach of the edge, which it may be past an end of
            if (NearestOf(own, c.Curve.Evaluate((from + to) / 2)) > reach)
                continue;
            double most = Furthest(own, c, from, to);
            if (most <= reach && (most > allowed || c.Reach > Widest))
                return true;
        }
        return false;
    }

    // The furthest a piece of a line or circle goes from the edge's whole line or circle: at its ends, or where it runs level with
    // it or, of two circles, on the line of their centres
    private static double Furthest(Carrier own, Carrier c, double from, double to)
    {
        double Off(double t)
        {
            var p = c.Curve.Evaluate(t);
            return own.Line is { } line ? OutlineAssurance.Off(line, p) : FromCircle(own.Circle!.Circle, p);
        }
        double most = Math.Max(Off(from), Off(to));
        void At(double t)
        {
            if (t > from && t < to)
                most = Math.Max(most, Off(t));
        }
        if (c.Circle is { } arc)
        {
            var frame = arc.Circle.Frame;
            Vector3D towards = own.Line is { } line
                ? line.Axis.Direction.ToVector().Cross(frame.ZDirection.ToVector())
                : own.Circle!.Circle.Frame.Origin - frame.Origin;
            if (towards.Magnitude > 0)
            {
                double angle = Math.Atan2(towards.Dot(frame.YDirection.ToVector()), towards.Dot(frame.XDirection.ToVector()));
                for (double t = angle + Math.PI * Math.Ceiling((from - angle) / Math.PI); t < to; t += Math.PI)
                    At(t);
            }
        }
        else if (own.Circle is { } circle)
            At(Along(c.Line!, circle.Circle.Frame.Origin));
        return most;
    }

    private static double FromCircle(Circle3D circle, Point3D p)
    {
        var d = p - circle.Frame.Origin;
        double up = d.Dot(circle.Frame.ZDirection.ToVector());
        double across = (d - circle.Frame.ZDirection.ToVector() * up).Magnitude - circle.Radius;
        return Math.Sqrt(up * up + across * across);
    }

    // How far a point is from an edge on a line or circle, its ends counted
    private static double NearestOf(Carrier own, Point3D p) =>
        ParameterNear(own, p) is { } t ? own.Curve.Evaluate(t).DistanceTo(p) : Math.Min(own.Start.DistanceTo(p), own.End.DistanceTo(p));

    // The parameter of an edge on a line or circle nearest a point, an end's where that is nearest
    private static double? ParameterNear(Carrier c, Point3D p)
    {
        if (c.Line is { } line)
            return Math.Clamp(Along(line, p), c.Range.Minimum, c.Range.Maximum);
        if (c.Circle is not { } circle)
            return null;
        var frame = circle.Circle.Frame;
        var d = p - frame.Origin;
        double t = Math.Atan2(d.Dot(frame.YDirection.ToVector()), d.Dot(frame.XDirection.ToVector()));
        t += Math.Tau * Math.Ceiling((c.Range.Minimum - t) / Math.Tau);
        if (t <= c.Range.Maximum)
            return t;
        return t - c.Range.Maximum < c.Range.Minimum + Math.Tau - t ? c.Range.Maximum : c.Range.Minimum;
    }

    // Where two whole lines or circles in one plane meet, on the first. Where they touch, or cross so nearly level that between the
    // two places they are apart by rounding, the one place they are nearest
    private static IEnumerable<Point3D> Meetings(Carrier a, Carrier b, double allowed)
    {
        if (a.Line is { } line)
        {
            var (origin, way) = (line.Axis.Origin, line.Axis.Direction.ToVector());
            if (b.Line is { } other)
            {
                var toOther = other.Axis.Direction.ToVector();
                var normal = way.Cross(toOther);
                double square = normal.Dot(normal);
                if (square > 0)
                    yield return origin + way * ((other.Axis.Origin - origin).Cross(toOther).Dot(normal) / square);
                yield break;
            }
            if (b.Circle is not { } round)
                yield break;
            double foot = Along(line, round.Circle.Frame.Origin), r = round.Circle.Radius;
            foreach (double half in Halves(r, Off(line, round.Circle.Frame.Origin), allowed))
            {
                yield return origin + way * (foot - half);
                yield return origin + way * (foot + half);
            }
            yield break;
        }
        if (a.Circle is not { } first)
            yield break;
        if (b.Circle is null)
        {
            foreach (var p in Meetings(b, a, allowed))
                yield return p;
            yield break;
        }
        var (c1, r1, c2, r2) = (first.Circle.Frame.Origin, first.Circle.Radius, b.Circle.Circle.Frame.Origin, b.Circle.Circle.Radius);
        var between = c2 - c1;
        double apart = between.Magnitude;
        if (!(apart > 0))
            yield break;
        var unit = between / apart;
        var side = first.Circle.Frame.ZDirection.ToVector().Cross(unit);
        // Where the line through the two meetings crosses that of the centres
        double at = (apart + (r1 - r2) * (r1 + r2) / apart) / 2;
        foreach (double half in Halves(r1, Math.Abs(at), allowed))
        {
            double along = half > 0 ? at : Math.CopySign(r1, at);
            yield return c1 + unit * along + side * half;
            yield return c1 + unit * along - side * half;
        }
    }

    // Half the chord of a circle that a line cuts at this distance from its centre: none where it passes by; 0 where it touches,
    // or cuts off less than rounding
    private static double[] Halves(double radius, double distance, double allowed) =>
        distance > radius + allowed ? [] : radius - distance <= allowed ? [0.0] : [Math.Sqrt((radius - distance) * (radius + distance))];

    // An upright box round an edge on a line or circle: all of a circle's, whatever part of it the edge is; a free-form edge's own
    private readonly record struct Box(Point3D Low, Point3D High)
    {
        internal static Box Of(Carrier c)
        {
            if (c.Circle is { } circle)
            {
                var (o, r) = (circle.Circle.Frame.Origin, circle.Circle.Radius);
                // Half a turn or less lies within the box of its ends and middle, taken by the sagitta; more, the whole circle's
                double sweep = c.Range.Maximum - c.Range.Minimum;
                if (sweep > Math.PI)
                    return new(o - new Vector3D(r, r, r), o + new Vector3D(r, r, r));
                double bulge = r * (1 - Math.Cos(sweep / 2));
                return Round(c.Start, c.End, bulge);
            }
            if (c.Line is not null)
                return Round(c.Start, c.End, 0);
            var box = ((Shape)c.Edge).BoxWithWarnings(optimal: false);
            return new(box.Minimum, box.Maximum);
        }

        private static Box Round(Point3D p, Point3D q, double by) =>
            new(new(Math.Min(p.X, q.X) - by, Math.Min(p.Y, q.Y) - by, Math.Min(p.Z, q.Z) - by), new(Math.Max(p.X, q.X) + by, Math.Max(p.Y, q.Y) + by, Math.Max(p.Z, q.Z) + by));

        internal bool Meets(Box o, double by) =>
            Low.X <= o.High.X + by && o.Low.X <= High.X + by && Low.Y <= o.High.Y + by && o.Low.Y <= High.Y + by && Low.Z <= o.High.Z + by && o.Low.Z <= High.Z + by;
    }

    // Whether the edge's curve on the face is a line for a line and a circle for a circle, at the same places: both run evenly,
    // so agreeing at five places they agree everywhere
    private static bool SameOnFace(Edge edge, Carrier own, Face face, PlaneSurface surface, double allowed)
    {
        if (!edge.CurveOnFace(face).TryGetValue(out var found) || found is not var (curve, range))
            return false;
        if (curve is TrimmedCurve2D trimmed)
            curve = trimmed.BasisCurve;
        if (own.Line is not null ? curve is not LineCurve2D : curve is not CircleCurve2D)
            return false;
        for (int k = 0; k <= 4; k++)
        {
            var uv = curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * k / 4);
            var p = own.Curve.Evaluate(own.Range.Minimum + (own.Range.Maximum - own.Range.Minimum) * k / 4);
            if (surface.Evaluate(uv.X, uv.Y).DistanceTo(p) > allowed)
                return false;
        }
        return true;
    }
}
