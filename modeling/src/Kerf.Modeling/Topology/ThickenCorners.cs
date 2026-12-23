using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// What a thickening of several faces, each thickened by itself, leaves where two of them meet at an edge (decision 83304):
/// outside the corner, a gap, as each slab ends square to its own face; inside a corner sharper than 90°, the slabs' ends
/// sticking out through each other's face. Kerf doesn't join them yet, so it says so.
/// </summary>
internal static class ThickenCorners
{
    // Places along an edge between faces that aren't both flat, where the corner's angle can change
    private const int Samples = 5;

    /// <summary>
    /// Warns (<see cref="ModelingDiagnostics.ThickenCornerNotJoined"/>) where the slabs of two faces that share an edge leave
    /// a gap wider than <paramref name="tolerance"/>, the thickening's own (below it their ends are one wall, which the fuse
    /// joins), or stick out by more. Faces that run on smoothly, that meet in a corner of 90° or more on the side thickened,
    /// or that are thickened to different sides of the corner leave neither.
    /// </summary>
    /// <param name="faces">The faces thickened.</param>
    /// <param name="ways">Each face's thickness along its normal at the edge, signed: one, or one each way.</param>
    /// <param name="tolerance">The thickening's coincidence tolerance.</param>
    public static void Warn(IReadOnlyList<Face> faces, IReadOnlyList<double[]> ways, double tolerance)
    {
        if (faces.Count < 2)
            return;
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
        List<Shape> edges = [];
        (double Size, Point3D At) gap = default, out_ = default;
        foreach (var edge in order)
        {
            var at = meeting[edge];
            if (at.Count < 2 || edge.IsDegenerate)
                continue;
            var found = false;
            for (int a = 0; a < at.Count; a++)
                for (int b = a + 1; b < at.Count; b++)
                {
                    // A seam: one face meeting itself
                    if (at[a].Face == at[b].Face)
                        continue;
                    var (first, second) = (faces[at[a].Face], faces[at[b].Face]);
                    var flat = first.GeometryKind == GeometryKind.Plane && second.GeometryKind == GeometryKind.Plane;
                    for (int s = 1; s <= (flat ? 1 : Samples); s++)
                    {
                        var share = flat ? 0.5 : s / (Samples + 1.0);
                        if (Across(first, at[a].As, share) is not { } here || Across(second, at[b].As, share) is not { } there)
                            continue;
                        for (int w = 0; w < ways[at[a].Face].Length; w++)
                        {
                            var (d1, d2) = (ways[at[a].Face][w] * here.Normal, ways[at[b].Face][w] * there.Normal);
                            var (out1, out2) = (d1.Dot(there.Into), d2.Dot(here.Into));
                            // Both slabs lean away from the other's face: outside the corner, the gap its ends are apart
                            if (out1 < 0 && out2 < 0 && (d1 - d2).Magnitude is var apart && apart > tolerance)
                            {
                                found = true;
                                if (apart > gap.Size)
                                    gap = (apart, here.At);
                            }
                            // Both lean over it, past square: each end's far corner is through the other's face
                            else if (out1 > 0 && out2 > 0 && -d1.Dot(d2) / Math.Max(d1.Magnitude, d2.Magnitude) is var through && through > tolerance)
                            {
                                found = true;
                                if (through > out_.Size)
                                    out_ = (through, here.At);
                            }
                        }
                    }
                }
            if (found)
                edges.Add(edge);
        }
        if (edges.Count == 0)
            return;
        var where = gap.Size > 0 ? gap.At : out_.At;
        static string Said(Point3D p) => string.Create(CultureInfo.InvariantCulture, $"({p.X:G6}, {p.Y:G6}, {p.Z:G6})");
        var parts = new List<string>();
        if (gap.Size > 0)
            parts.Add(string.Create(CultureInfo.InvariantCulture, $"outside the corner at {Said(gap.At)} their ends stand {gap.Size:G3} mm apart, a gap"));
        if (out_.Size > 0)
            parts.Add(string.Create(CultureInfo.InvariantCulture, $"inside the corner at {Said(out_.At)}, sharper than 90°, their ends stick out {out_.Size:G3} mm through each other's face"));
        var warning = Diagnostic.Warning(ModelingDiagnostics.ThickenCornerNotJoined, string.Create(CultureInfo.InvariantCulture,
                $"Faces that meet at {(edges.Count == 1 ? "an edge" : $"{edges.Count} edges")} are thickened each by itself, and their corners left as that leaves them: {string.Join("; ", parts)}. To join them, Offset or Hollow the solid they bound, or fill or trim the corner."))
            .WithValue("count", edges.Count).WithValue("x", where.X).WithValue("y", where.Y).WithValue("z", where.Z).WithShapes([.. edges]);
        if (gap.Size > 0)
            warning = warning.WithValue("gap", gap.Size);
        if (out_.Size > 0)
            warning = warning.WithValue("through", out_.Size);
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
