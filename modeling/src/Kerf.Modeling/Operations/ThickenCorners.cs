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
    /// (nought where nowhere), how far they stick out inside it at the furthest, a point where it folds inwards, if it does, and
    /// how far apart the two far sides stand at the most.
    /// </summary>
    internal sealed record Corner(Edge Edge, int First, int Second, double Gap, Point3D GapAt, double Through, Point3D ThroughAt, Point3D? InwardAt, double Apart)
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

    /// <summary>Whether each edge of <paramref name="shell"/> is on two of its faces, or twice on one.</summary>
    internal static bool Closed(Shell shell)
    {
        List<Face> faces = [.. shell.SubShapes<Face>()];
        var paired = Meeting(faces).Where(m => m.At.Count == 2).Select(m => m.Edge).ToHashSet(ShapeComparer<Edge>.Same);
        return faces.SelectMany(f => f.SubShapes<Edge>()).All(e => e.IsDegenerate || paired.Contains(e));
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

    /// <summary>
    /// The corners between faces that lie edge to edge, within <paramref name="reach"/>, but share no edge there: found where an
    /// edge that only one face has lies along another such, at two or more of the places tried along it (decision 88804).
    /// </summary>
    /// <param name="faces">The faces thickened.</param>
    /// <param name="ways">Each face's thickness along its normal, as <see cref="Of"/> takes them.</param>
    /// <param name="tolerance">The thickening's coincidence tolerance.</param>
    /// <param name="reach">How far apart two edges may lie and still touch.</param>
    /// <param name="opposed">Given the edges where two of the faces, and no third, lie so but are thickened to opposite sides of the
    /// sheet they make, as their normals disagree there (decision 88808); null where that isn't asked.</param>
    public static List<Corner> Touching(IReadOnlyList<Face> faces, IReadOnlyList<double[]> ways, double tolerance, double reach,
                                        List<(int First, int Second, Edge Edge)>? opposed = null)
    {
        var corners = new List<Corner>();
        if (faces.Count < 2 || AllOneWay(faces, ways, tolerance))
            return corners;
        static BoundingBox Box(Shape shape) => Kerf.Measurement.MeasureOperations.Bounds(shape, optimal: false).ValueOrFailure();
        var boxes = faces.Select(f => Box(f).Enlarged(reach)).ToList();
        HashSet<Edge>? shared = null;
        var own = new List<(Edge Edge, BoundingBox Box)>?[faces.Count];
        List<(Edge Edge, BoundingBox Box)> Own(int i) => own[i] ??= [.. faces[i].SubShapes<Edge>()
            .Where(e => !e.IsDegenerate && !(shared ??= new(Meeting(faces).Select(m => m.Edge), ShapeComparer<Edge>.Same)).Contains(e))
            .Select(e => (e, Box(e).Enlarged(reach)))];
        for (int i = 0; i < faces.Count; i++)
            for (int j = i + 1; j < faces.Count; j++)
            {
                if (!boxes[i].Intersects(boxes[j]) || AllOneWay([faces[i], faces[j]], [ways[i], ways[j]], tolerance))
                    continue;
                foreach (var (one, box) in Own(i))
                    foreach (var (other, near) in Own(j))
                    {
                        if (!box.Intersects(near))
                            continue;
                        var turned = false;
                        if ((Between(one, faces, ways, (i, one), (j, other), tolerance, out var against, reach)
                             ?? Between(other, faces, ways, (j, other), (i, one), tolerance, out turned, reach)) is { } corner)
                            corners.Add(corner);
                        else if (opposed is not null && (against || turned) && (against ? one : other) is var edge && !Third(i, j, edge))
                            opposed.Add((i, j, edge));
                    }
            }
        return corners;

        // Whether another face has an edge along there too: of three at one edge, two always disagree
        bool Third(int i, int j, Edge edge)
        {
            var box = Box(edge).Enlarged(reach);
            List<Point3D>? places = null;
            return Enumerable.Range(0, faces.Count).Any(k => k != i && k != j && boxes[k].Intersects(box)
                && faces[k].SubShapes<Edge>().Any(e => !e.IsDegenerate
                    && (places ??= [.. Enumerable.Range(1, Samples).Select(s => edge.PositionAt(s / (Samples + 1.0)))]).Count(p => e.DistanceTo(p) <= reach) >= 2));
        }
    }

    // Whether the faces are all flat and moved the same way, so that none can meet another at a corner
    private static bool AllOneWay(IReadOnlyList<Face> faces, IReadOnlyList<double[]> ways, double tolerance)
    {
        Vector3D? first = null;
        for (int i = 0; i < faces.Count; i++)
        {
            if (faces[i].GeometryKind != GeometryKind.Plane)
                return false;
            var moved = ways[i][0] * faces[i].NormalAt();
            if (!((moved - (first ??= moved)).Magnitude <= tolerance))
                return false;
        }
        return true;
    }

    // The corner of two faces at an edge of both, or, given a reach, where an edge of one lies that near one of the other; null
    // where there is none
    internal static Corner? Between(Edge edge, IReadOnlyList<Face> faces, IReadOnlyList<double[]> ways, (int Face, Edge As) a, (int Face, Edge As) b,
                                   double tolerance, double? reach = null) => Between(edge, faces, ways, a, b, tolerance, out _, reach);

    // The same, and whether the two would make a corner were one thickened the other way, as one leans over the other's face and the
    // other away from it
    private static Corner? Between(Edge edge, IReadOnlyList<Face> faces, IReadOnlyList<double[]> ways, (int Face, Edge As) a, (int Face, Edge As) b,
                                   double tolerance, out bool opposed, double? reach = null)
    {
        opposed = false;
        var (first, second) = (faces[a.Face], faces[b.Face]);
        var flat = reach is null && first.GeometryKind == GeometryKind.Plane && second.GeometryKind == GeometryKind.Plane;
        int along = 0;
        (double Size, Point3D At) gap = default, out_ = default;
        Point3D? inward = null;
        double furthest = 0;
        for (int s = 1; s <= (flat ? 1 : Samples); s++)
        {
            var share = flat ? 0.5 : s / (Samples + 1.0);
            if (Across(first, a.As, share) is not { } here)
                continue;
            var there = here;
            if (reach is not { } near)
            {
                if (Across(second, b.As, share) is not { } same)
                    continue;
                there = same;
            }
            else
            {
                if (Across(second, b.As, here.At, near) is not { } beside)
                    continue;
                there = beside;
                along++;
            }
            for (int w = 0; w < ways[a.Face].Length; w++)
            {
                var (d1, d2) = (ways[a.Face][w] * here.Normal, ways[b.Face][w] * there.Normal);
                var (out1, out2) = (d1.Dot(there.Into), d2.Dot(here.Into));
                // Both ways, faces that look opposite ways have the second's other side beside the first's one
                if (ways[a.Face].Length > 1 && out1 < 0 != out2 < 0)
                    (d2, out2) = (-1 * d2, -out2);
                var apart = (d1 - d2).Magnitude;
                if (!(apart > tolerance))
                    continue;
                if (out1 < 0 == out2 < 0)
                    furthest = Math.Max(furthest, apart);
                else
                    opposed |= (d1 + d2).Magnitude > tolerance;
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
        // Crossing at one place, they don't lie along each other
        if (reach is not null && along < 2)
        {
            opposed = false;
            return null;
        }
        return gap.Size > 0 || inward is not null ? new(edge, a.Face, b.Face, gap.Size, gap.At, out_.Size, out_.At, inward, furthest) : null;
    }

    /// <summary>
    /// Whether slabs of the faces, fused, are sure to be right at <paramref name="corner"/>, inside which they lap: both faces are flat,
    /// the bend straight, no third face is at its ends, and each face's edges there leave it square and all its others are further
    /// off than the thickness, so that each slab's end lies whole within the other (decision 88801).
    /// </summary>
    internal static bool Square(Corner corner, IReadOnlyList<Face> faces, double amount)
    {
        if (corner.Wrong || corner.Edge.GeometryKind != GeometryKind.Line)
            return false;
        var bend = corner.Edge;
        var (from, to) = (bend.PositionAt(0), bend.PositionAt(1));
        var along = (to - from).Normalized();
        List<Vertex> ends = [.. bend.SubShapes<Vertex>()];
        if (faces.Where((f, i) => i != corner.First && i != corner.Second).Any(f => f.SubShapes<Vertex>().Any(v => ends.Any(e => e.IsSame(v)))))
            return false;
        foreach (var face in new[] { faces[corner.First], faces[corner.Second] })
        {
            if (face.GeometryKind != GeometryKind.Plane)
                return false;
            foreach (var edge in face.SubShapes<Edge>())
            {
                if (edge.IsSame(bend))
                    continue;
                if (!edge.SubShapes<Vertex>().Any(v => ends.Any(e => e.IsSame(v))))
                {
                    if (!(edge.DistanceTo(bend) > Math.Abs(amount)))
                        return false;
                }
                else if (edge.GeometryKind != GeometryKind.Line || !(edge.Length > Math.Abs(amount))
                         || !(Math.Abs((edge.PositionAt(1) - edge.PositionAt(0)).Dot(along)) <= 1e-9 * edge.Length))
                    return false;
            }
        }
        return true;
    }

    /// <summary>Warns (<see cref="ModelingDiagnostics.ThickenCornerNotJoined"/>) of the corners between faces thickened to opposite
    /// sides of the sheet they make, as their normals disagree (decision 88808).</summary>
    public static void WarnOpposed(IReadOnlyList<Edge> edges)
    {
        if (edges.Count == 0)
            return;
        var at = edges[0].PositionAt(0.5);
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.ThickenCornerNotJoined, string.Create(CultureInfo.InvariantCulture,
                $"Faces that meet at {(edges.Count == 1 ? "an edge" : $"{edges.Count} edges")} are thickened to opposite sides of the sheet they make, as their normals disagree, so they aren't joined as one, as at {Formatting.Point(at, "G6")}. Turn one over, or give a NormalOverride."))
            .WithValue("count", edges.Count).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z)
            .WithShapes([.. edges.Select(e => (Shape)e)]));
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
        return AcrossAt(face, edge, curve, curve.Range.Minimum + share * (curve.Range.Maximum - curve.Range.Minimum));
    }

    // The same at the point of the edge nearest one given, or null where that is out of reach
    private static (Point3D At, Vector3D Normal, Vector3D Into)? Across(Face face, Edge edge, Point3D near, double reach)
    {
        // By the edge first: the curve runs on past its ends
        if (edge.DistanceTo(near) > reach || !edge.TryGetCurve(out var placed, out _) || !placed.TryProjectNearest(near, out var nearest))
            return null;
        return AcrossAt(face, edge, edge.ToCurve(), nearest.Parameter);
    }

    private static (Point3D At, Vector3D Normal, Vector3D Into)? AcrossAt(Face face, Edge edge, EdgeCurve curve, double parameter)
    {
        var d = curve.Derivatives(parameter, 1);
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
