using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// Where two of the faces thickened meet at an edge in a corner, and what slabs of the two, each thickened by itself, leave there
/// (decision 3669): outside the corner a gap, as each slab ends square to its own face, and inside one sharper than 90° the slabs'
/// ends sticking out through each other's face. <see cref="ThickenSheets"/> joins such corners (decision 88801); one it can't is
/// said here.
/// </summary>
internal static class ThickenCorners
{
    // Places along an edge between faces that aren't both flat, where the corner's angle can change
    private const int Samples = 5;

    /// <summary>
    /// A corner between two of the faces: the edge they meet at, how far apart the slabs' ends stand outside it at the widest
    /// (nought where nowhere), how far they stick out inside it at the furthest, and a point where it folds inwards, if it does.
    /// </summary>
    internal sealed record Corner(Edge Edge, int First, int Second, double Gap, Point3D GapAt, double Through, Point3D ThroughAt, Point3D? InwardAt)
    {
        /// <summary>Whether slabs of the two faces, fused, are sure to be wrong there.</summary>
        internal bool Wrong => Gap > 0 || Through > 0;
    }

    /// <summary>
    /// The corners between faces that share an edge, in the order of the edges among the faces, where the two faces' far sides
    /// stand more than <paramref name="tolerance"/> apart, the thickening's own (below it their ends are one wall, which the fuse
    /// joins). Not where they run on smoothly, nor where they are thickened to different sides of the corner.
    /// </summary>
    /// <param name="faces">The faces thickened.</param>
    /// <param name="ways">Each face's thickness along its normal at the edge, signed: one, or one each way.</param>
    /// <param name="tolerance">The thickening's coincidence tolerance.</param>
    public static List<Corner> Of(IReadOnlyList<Face> faces, IReadOnlyList<double[]> ways, double tolerance)
    {
        var corners = new List<Corner>();
        if (faces.Count < 2)
            return corners;
        foreach (var (edge, at) in Meeting(faces))
        {
            for (int a = 0; a < at.Count; a++)
                for (int b = a + 1; b < at.Count; b++)
                    // Not a seam: one face meeting itself
                    if (at[a].Face != at[b].Face && Between(edge, faces, ways, at[a], at[b], tolerance) is { } corner)
                        corners.Add(corner);
        }
        return corners;
    }

    /// <summary>Each edge more than one of the faces has, or one has twice, with the faces and the edge as each has it, in the
    /// order met; degenerate edges left out.</summary>
    internal static List<(Edge Edge, List<(int Face, Edge As)> At)> Meeting(IReadOnlyList<Face> faces)
    {
        var meeting = new Dictionary<Edge, List<(int Face, Edge As)>>(ShapeComparer<Edge>.Same);
        var order = new List<Edge>();
        for (int i = 0; i < faces.Count; i++)
            foreach (var edge in faces[i].SubShapes<Edge>())
            {
                if (!meeting.TryGetValue(edge, out var at))
                {
                    meeting.Add(edge, at = []);
                    order.Add(edge);
                }
                at.Add((i, edge));
            }
        return [.. order.Where(e => meeting[e].Count > 1 && !e.IsDegenerate).Select(e => (e, meeting[e]))];
    }

    // The corner of two faces at an edge of both, or null where there is none
    private static Corner? Between(Edge edge, IReadOnlyList<Face> faces, IReadOnlyList<double[]> ways, (int Face, Edge As) a, (int Face, Edge As) b,
                                   double tolerance)
    {
        var (first, second) = (faces[a.Face], faces[b.Face]);
        var flat = first.GeometryKind == GeometryKind.Plane && second.GeometryKind == GeometryKind.Plane;
        (double Size, Point3D At) gap = default, out_ = default;
        Point3D? inward = null;
        for (int s = 1; s <= (flat ? 1 : Samples); s++)
        {
            var share = flat ? 0.5 : s / (Samples + 1.0);
            if (Across(first, a.As, share) is not { } here || Across(second, b.As, share) is not { } there)
                continue;
            for (int w = 0; w < ways[a.Face].Length; w++)
            {
                var (d1, d2) = (ways[a.Face][w] * here.Normal, ways[b.Face][w] * there.Normal);
                var (out1, out2) = (d1.Dot(there.Into), d2.Dot(here.Into));
                var apart = (d1 - d2).Magnitude;
                if (!(apart > tolerance))
                    continue;
                // Both slabs lean away from the other's face: outside the corner, the gap its ends are apart
                if (out1 < 0 && out2 < 0)
                {
                    if (apart > gap.Size)
                        gap = (apart, here.At);
                }
                else if (out1 > 0 && out2 > 0)
                {
                    inward ??= here.At;
                    // Both lean over it, past square: each end's far corner is through the other's face
                    if (-d1.Dot(d2) / Math.Max(d1.Magnitude, d2.Magnitude) is var through && through > tolerance && through > out_.Size)
                        out_ = (through, here.At);
                }
            }
        }
        return gap.Size > 0 || inward is not null ? new(edge, a.Face, b.Face, gap.Size, gap.At, out_.Size, out_.At, inward) : null;
    }

    /// <summary>
    /// Warns (<see cref="ModelingDiagnostics.ThickenCornerNotJoined"/>) of the corners left as slabs of the faces leave them:
    /// a wedge missing outside, the ends sticking out inside, where, and why they weren't joined.
    /// </summary>
    /// <param name="corners">The corners not joined; those the slabs leave right are passed over, but said where nothing is wrong
    /// for certain and <paramref name="why"/> is given, as nothing then told whether they are.</param>
    /// <param name="why">Why they weren't, as a clause, or null where nothing was tried.</param>
    public static void Warn(IReadOnlyList<Corner> corners, string? why)
    {
        var wrong = corners.Where(c => c.Wrong).ToList();
        if (wrong.Count == 0)
        {
            var inside = why is null ? [] : corners.Where(c => c.InwardAt is not null).ToList();
            if (inside.Count == 0)
                return;
            var at = inside[0].InwardAt!.Value;
            List<Shape> bends = [.. inside.Select(c => (Shape)c.Edge).Distinct(ShapeComparer.Same)];
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.ThickenCornerNotJoined, string.Create(CultureInfo.InvariantCulture,
                    $"Faces that meet at {(bends.Count == 1 ? "an edge" : $"{bends.Count} edges")} couldn't be thickened as one sheet ({why}), so each was thickened by itself: their ends lap inside the corner at {Formatting.Point(at, "G6")}, and whether they stick out through each other's face, as where the faces' other edges aren't square to it, wasn't checked."))
                .WithValue("count", bends.Count).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z).WithShapes([.. bends]));
            return;
        }
        var gap = wrong.MaxBy(c => c.Gap)!;
        var through = wrong.MaxBy(c => c.Through)!;
        List<Shape> edges = [.. wrong.Select(c => (Shape)c.Edge).Distinct(ShapeComparer.Same)];
        var where = gap.Gap > 0 ? gap.GapAt : through.ThroughAt;
        static string Said(Point3D p) => Formatting.Point(p, "G6");
        var parts = new List<string>();
        if (gap.Gap > 0)
            parts.Add(string.Create(CultureInfo.InvariantCulture, $"a wedge is missing outside the corner at {Said(gap.GapAt)}, where their ends stand {gap.Gap:G3} mm apart, a gap"));
        if (through.Through > 0)
            parts.Add(string.Create(CultureInfo.InvariantCulture, $"inside the corner at {Said(through.ThroughAt)}, sharper than 90°, their ends stick out {through.Through:G3} mm through each other's face"));
        var warning = Diagnostic.Warning(ModelingDiagnostics.ThickenCornerNotJoined, string.Create(CultureInfo.InvariantCulture,
                $"Faces that meet at {(edges.Count == 1 ? "an edge" : $"{edges.Count} edges")} couldn't be thickened as one sheet{(why is null ? "" : $" ({why})")}, so each was thickened by itself: {string.Join("; ", parts)}. Offset or Hollow the solid they bound, or fill or trim the corner."))
            .WithValue("count", edges.Count).WithValue("x", where.X).WithValue("y", where.Y).WithValue("z", where.Z).WithShapes([.. edges]);
        if (gap.Gap > 0)
            warning = warning.WithValue("gap", gap.Gap);
        if (through.Through > 0)
            warning = warning.WithValue("through", through.Through);
        WarningLog.Raise(warning);
    }

    // A point of the edge, the face's normal there and the way into the face across the edge (as MaterialSide finds it: a
    // face keeps its material on the left of each edge as it walks it); null where the surface has no normal there
    private static (Point3D At, Vector3D Normal, Vector3D Into)? Across(Face face, Edge edge, double share)
    {
        var curve = edge.ToCurve();
        var d = curve.Derivatives(curve.Range.Minimum + share * (curve.Range.Maximum - curve.Range.Minimum), 1);
        var tangent = edge.Orientation == Orientation.Reversed ? d.FirstDerivative.Reversed() : d.FirstDerivative;
        if (!(tangent.Magnitude > 0))
            return null;
        face.TryGetSurface(out var surface);
        if (surface is null || !surface.TryProjectNearest(d.Point, out var nearest))
            return null;
        var normal = TopoUtil.FaceNormalVector(face, nearest.U, nearest.V);
        if (!(normal.Magnitude > 0))
            return null;
        normal = normal.Normalized();
        return (d.Point, normal, normal.Cross(tangent.Normalized()));
    }
}
