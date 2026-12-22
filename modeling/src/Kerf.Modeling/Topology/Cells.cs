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

    /// <summary>The body's pieces outside the solids.</summary>
    internal static List<Solid> Outside(Solid body, IEnumerable<Shape> solids) => [.. TopoUtil.BoolOp([body], solids, BooleanKind.Cut).Solids()];

    /// <summary>
    /// How much of one of the body's ends a piece holds: the area of its faces that lie on it. A face lies on the end where its edges do,
    /// at points along them, and, on a planar end, where it is in the end's plane.
    /// </summary>
    internal static double On(Solid piece, Shape end)
    {
        var box = end.BoxWithWarnings();
        var far = Math.Max(Math.Abs(box.Minimum.X), Math.Max(Math.Abs(box.Minimum.Y), Math.Abs(box.Minimum.Z)));
        var within = 1e-6 + 1e-9 * box.Diagonal + 1e-12 * (far + box.Diagonal);
        Frame3D? plane = end.TryAs<Face>(out var cap) && cap.TryGetPlane(out _) ? Frame3D.Of(cap) : null;
        double area = 0;
        foreach (var face in piece.Faces())
        {
            if (plane is { } frame && !(face.TryGetPlane(out _) && Points(face).All(p => Math.Abs((p - frame.Origin).Dot(frame.ZDirection.ToVector())) <= within)))
                continue;
            if (Points(face).All(p => Near(box, p, within) && end.DistanceTo(p) <= within))
                area += face.Area;
        }
        return area;

        static IEnumerable<Point3D> Points(Face face) => face.Edges().SelectMany(e => new[] { 0, 0.31, 0.5, 0.77 }.Select(t => e.PositionAt(t)));
    }

    private static bool Near(in BoundingBox box, Point3D p, double within) =>
        p.X >= box.Minimum.X - within && p.X <= box.Maximum.X + within && p.Y >= box.Minimum.Y - within && p.Y <= box.Maximum.Y + within
        && p.Z >= box.Minimum.Z - within && p.Z <= box.Maximum.Z + within;
}
