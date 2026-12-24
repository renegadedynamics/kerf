using System.Collections.Immutable;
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
/// tolerance, of the faces or of the curves used, is above the default; and no curve given all but lies along an edge.
/// </para>
/// <para>
/// Failing that, where every edge still is a piece of a curve given, the faces are Unverified as made and
/// <see cref="ModelShape.Verify"/> settles them by proving their edges, as it does an import's. Where an edge isn't (edges
/// joined into a new curve, a gap bridged), nothing says how far it is from what was given, and they stay Unverified.
/// </para>
/// </remarks>
internal static class OutlineAssurance
{
    // Curves this near each other run together in the general fuse (each edge's tolerance and a margin): one of them is the
    // edge, the other was close to it
    private const double Alongside = 5e-7;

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
    /// What counts as rounding at coordinates up to <paramref name="reach"/>: 50 ε of them, and never more than a hundredth of
    /// the default tolerance, so far from the origin a gap isn't taken for rounding.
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
            var joins = new Dictionary<Shape, int>(ShapeComparer.Same);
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
                if (own.Line is null && own.Circle is null)
                {
                    Not($"an edge is a {own.Curve.Kind}, not a line or an arc");
                    kept &= curves.Any(c => PieceOf(own, c));
                }
                else
                {
                    var under = curves.Where(c => Along(own, c, allowed)).ToList();
                    if (!Covered(own, under, allowed))
                    {
                        Not("an edge doesn't lie on the curves given all along it");
                        kept = false;
                    }
                    foreach (var c in under)
                        if (ToleranceOf(c.Edge) is var tolerance && Above(tolerance, allowed))
                            Not($"a curve given has a tolerance {Number(tolerance - Tolerances.Linear)} above the default");
                    if (curves.Any(c => !Along(own, c, allowed) && Beside(own, c)))
                        Not("a curve given runs beside an edge without lying on it");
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
                foreach (var end in new[] { own.Start, own.End })
                {
                    var vertex = vertices.MinBy(v => v.Point.DistanceTo(end));
                    double gap = vertex.Point.DistanceTo(end);
                    if (gap > allowed)
                        Not($"an edge ends {Number(gap)} from its vertex, so the edges there only nearly meet");
                    joins[vertex] = joins.GetValueOrDefault(vertex) + 1;
                }
            }
            if (joins.Values.Any(n => n < 2))
                Not("an outline doesn't close at a vertex");
        }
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

    // Whether a curve given lies on the edge's own line or circle, all of it
    private static bool Along(Carrier own, Carrier given, double allowed)
    {
        if (own.Line is { } line && given.Line is not null)
            return Off(line, given.Start) <= allowed && Off(line, given.End) <= allowed;
        if (own.Circle is { } a && given.Circle is { } b)
            return Apart(a.Circle, b.Circle) <= allowed;
        return false;
    }

    private static double Off(LineCurve3D line, Point3D p) => (p - line.Axis.Origin).Cross(line.Axis.Direction.ToVector()).Magnitude;

    private static double Apart(Circle3D a, Circle3D b) =>
        a.Frame.Origin.DistanceTo(b.Frame.Origin) + Math.Abs(a.Radius - b.Radius) + a.Radius * Turn(a.Frame.ZDirection, b.Frame.ZDirection);

    // Whether a curve given all but lies along the edge: within what the fuse takes as one, over more than a touch
    private static bool Beside(Carrier own, Carrier given)
    {
        if (own.Circle is { } a && given.Circle is { } b)
            return Apart(a.Circle, b.Circle) <= Alongside;
        if (own.Line is not { } line || given.Line is null)
            return false;
        double from = Along(line, given.Start), to = Along(line, given.End);
        if (Math.Abs(to - from) <= Alongside)
            return false;
        double low = Math.Max(own.Range.Minimum, Math.Min(from, to)), high = Math.Min(own.Range.Maximum, Math.Max(from, to));
        if (high - low <= 10 * Alongside)
            return false;
        Point3D At(double t) => given.Start + (given.End - given.Start) * ((t - from) / (to - from));
        return Off(line, At(low)) <= Alongside && Off(line, At(high)) <= Alongside;
    }

    private static double Along(LineCurve3D line, Point3D p) => (p - line.Axis.Origin).Dot(line.Axis.Direction.ToVector());

    // Whether the parts of the edge's line or circle the given curves run over leave no gap in it
    private static bool Covered(Carrier own, List<Carrier> under, double allowed)
    {
        var spans = new List<(double From, double To)>();
        double hair;
        if (own.Line is { } line)
        {
            hair = 4 * allowed;
            foreach (var c in under)
            {
                double a = Along(line, c.Start), b = Along(line, c.End);
                spans.Add((Math.Min(a, b), Math.Max(a, b)));
            }
        }
        else
        {
            var circle = own.Circle!.Circle;
            if (circle.Radius <= 4 * allowed)
                return false;
            hair = 4 * allowed / circle.Radius;
            var (centre, x, y) = (circle.Frame.Origin, circle.Frame.XDirection.ToVector(), circle.Frame.YDirection.ToVector());
            foreach (var c in under)
            {
                var d = c.Start - centre;
                double start = Math.Atan2(d.Dot(y), d.Dot(x)), sweep = c.Range.Maximum - c.Range.Minimum;
                if (c.Circle!.Circle.Frame.ZDirection.ToVector().Dot(circle.Frame.ZDirection.ToVector()) < 0)
                    start -= sweep;
                // Every turn of it that reaches the edge's range
                for (double k = Math.Floor((own.Range.Minimum - start - sweep) / Math.Tau); start + k * Math.Tau <= own.Range.Maximum; k++)
                    spans.Add((start + k * Math.Tau, start + k * Math.Tau + sweep));
            }
        }
        double reached = own.Range.Minimum;
        foreach (var (from, to) in spans.OrderBy(s => s.From))
        {
            if (from > reached + hair)
                break;
            reached = Math.Max(reached, to);
        }
        return reached >= own.Range.Maximum - hair;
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
