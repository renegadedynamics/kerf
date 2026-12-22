namespace Kerf.Modeling;

/// <summary>
/// The pieces a target's faces cut a body into, and which of them hold one of the body's ends: how a revolution up to a target
/// and a rib find where they stop (decisions 81205 and 81206). The body runs past anything it could stop at, so a piece that holds
/// its far end is one nothing stopped.
/// </summary>
internal static class Cells
{
    /// <summary>The body's pieces outside the target and inside it; a target of loose faces only divides it.</summary>
    internal static List<Solid> Of(Solid body, Shape target)
    {
        var parts = TopoUtil.TopLevelShapes(target).Where(s => !s.IsEmpty).ToList();
        var solids = parts.SelectMany(s => s.Solids()).Select(s => (Shape)s).ToList();
        var pieces = new List<Solid> { body };
        if (solids.Count > 0)
            pieces = [.. Outside(body, solids), .. TopoUtil.BoolOp([body], solids, BooleanKind.Common).Solids()];
        var loose = parts.Where(s => s.Solids().Count == 0).ToList();
        if (loose.Count > 0)
            pieces = [.. pieces.SelectMany(p => TopoUtil.BoolOp([p], loose, BooleanKind.Split).Solids())];
        return pieces;
    }

    /// <summary>The target's faces that are no solid's, which divide a body and have no inside.</summary>
    internal static List<Shape> Sheets(Shape target) =>
        [.. TopoUtil.TopLevelShapes(target).Where(s => !s.IsEmpty && s.Solids().Count == 0).SelectMany(s => s.Faces()).Select(f => (Shape)f)];

    /// <summary>
    /// What of a body, swept from <paramref name="start"/> to <paramref name="end"/>, its way reaches before the first face of the target it
    /// meets; or up to the last (<paramref name="last"/>), all of it but what going back from the end reaches. Null where the start is
    /// partly inside the target and partly out, so that no one face comes first.
    /// </summary>
    /// <param name="body">The body, running past all of the target.</param>
    /// <param name="target">What is in its way.</param>
    /// <param name="start">The face it starts at.</param>
    /// <param name="end">The face it ends at.</param>
    /// <param name="flow">Its way.</param>
    /// <param name="back">Its way from the end.</param>
    /// <param name="last">Up to the last face met, not the first.</param>
    internal static Stop? UpTo(Solid body, Shape target, Face start, Face end, Flow flow, Flow back, bool last)
    {
        var (pieces, sheets) = (Of(body, target), Sheets(target));
        if (last)
        {
            var free = new List<Solid>();
            var cut = false;
            foreach (var piece in pieces.Where(p => On(p, end) > 0))
            {
                try
                {
                    free.AddRange(back.Reached(piece, end, sheets, out var hidden));
                    cut |= hidden;
                }
                catch (Flow.Untold) when (On(piece, start) > 0)
                {
                    return new Stop([], [piece], false, false, false);
                }
            }
            if (free.Any(p => On(p, start) > 0))
                return new Stop([], free, cut, false, false);
            var kept = free.Count == 0 ? [body] : TopoUtil.BoolOp([body], free.Select(p => (Shape)p), BooleanKind.Cut).Solids().ToList();
            return new Stop(kept, free, cut, true, false);
        }
        var holding = pieces.Where(p => On(p, start) > 0).ToList();
        if (holding.Count != 1)
            return null;
        List<Solid> reached;
        bool some;
        try
        {
            reached = flow.Reached(holding[0], start, sheets, out some);
        }
        catch (Flow.Untold) when (On(holding[0], end) > 0)
        {
            // How far each part goes isn't told, but there is a way right past the target, which is refused just the same
            return new Stop([], holding, false, false, false);
        }
        var inside = target.Solids().Count > 0 && !Outside(body, target.Solids().Select(s => (Shape)s)).Any(p => On(p, start) > 0);
        return new Stop(reached, reached, some, !reached.Any(p => On(p, end) > 0), inside);
    }

    /// <summary>What stops a body: see <see cref="UpTo"/>.</summary>
    /// <param name="Kept">The body up to where it stops: its pieces, which together are one.</param>
    /// <param name="Free">What was reached, from the start or (up to the last face) from the end: its other faces are where the target is met.</param>
    /// <param name="Hidden">Whether an obstacle hid some of it.</param>
    /// <param name="Whole">Whether all of it is stopped.</param>
    /// <param name="Inside">Whether it starts inside the target.</param>
    internal sealed record Stop(List<Solid> Kept, List<Solid> Free, bool Hidden, bool Whole, bool Inside);

    /// <summary>The body's pieces outside the solids.</summary>
    internal static List<Solid> Outside(Solid body, IEnumerable<Shape> solids) => [.. TopoUtil.BoolOp([body], solids, BooleanKind.Cut).Solids()];

    /// <summary>
    /// How much of one of the body's ends a piece holds: the area of its faces that lie on it. A face lies on the end where its edges do,
    /// at points along them, and, on a planar end, where it is in the end's plane.
    /// </summary>
    internal static double On(Solid piece, Shape end) => Lying(piece.Faces(), end).Sum(f => f.Area);

    /// <summary>Whether a face lies on an end, as <see cref="On"/> reads it.</summary>
    internal static bool Lies(Face face, Shape end) => Lying([face], end).Count > 0;

    /// <summary>The faces that lie on an end, as <see cref="On"/> reads it.</summary>
    internal static List<Face> Lying(IEnumerable<Face> faces, Shape end)
    {
        using var measuring = WarningLog.Trying();
        var box = end.BoxWithWarnings();
        var far = Math.Max(Math.Abs(box.Minimum.X), Math.Max(Math.Abs(box.Minimum.Y), Math.Abs(box.Minimum.Z)));
        var within = 1e-6 + 1e-9 * box.Diagonal + 1e-12 * (far + box.Diagonal);
        Frame3D? plane = end.TryAs<Face>(out var cap) && cap.TryGetPlane(out _) ? Frame3D.Of(cap) : null;
        return faces.Where(OnIt).ToList();

        bool OnIt(Face face) =>
            !(plane is { } frame && !(face.TryGetPlane(out _) && Points(face).All(p => Math.Abs((p - frame.Origin).Dot(frame.ZDirection.ToVector())) <= within)))
            && Points(face).All(p => Near(box, p, within) && end.DistanceTo(p) <= within);

        static IEnumerable<Point3D> Points(Face face) => face.Edges().SelectMany(e => new[] { 0, 0.31, 0.5, 0.77 }.Select(t => e.PositionAt(t)));
    }

    private static bool Near(in BoundingBox box, Point3D p, double within) =>
        p.X >= box.Minimum.X - within && p.X <= box.Maximum.X + within && p.Y >= box.Minimum.Y - within && p.Y <= box.Maximum.Y + within
        && p.Z >= box.Minimum.Z - within && p.Z <= box.Maximum.Z + within;
}
