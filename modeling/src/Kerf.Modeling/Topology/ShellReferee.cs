using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// The check of a shell the kernel's 3D offset made (a hollow, or an offset with openings): one solid in is one solid out,
/// and points across each face it made lie at the thickness from the input's surface, by Kerf's proved distances
/// (decision 3225). A failure is a proof that the shell is wrong; a pass proves nothing beyond the points measured.
/// </summary>
/// <remarks>
/// <para>
/// A face the offset made is any face of the shell not lying on the input (a kept wall) nor in the plane of an opening (the
/// rim it leaves). At up to 16 points inside the triangles of a coarse mesh of it, the distance to the input's
/// boundary is measured with its allowance. With the arc join every such point is the thickness from the input, the
/// boundary's points within it being exactly those the offset moved. With the intersection join a face's offset is
/// carried on to meet its neighbours', so near a corner a point may be nearer than the thickness (inwards, by a concave
/// edge) or further (outwards, beyond a convex one): there the nearest point of the input is an edge or a vertex, and only
/// that side of the thickness is required; where it is inside a face, the thickness exactly.
/// </para>
/// <para>
/// The allowance is the shell's tolerance (what the caller asked the kernel's offset to keep) and twice the distance's
/// own allowance: a face off by more is a shell that isn't the solid's offset, and is refused with
/// <see cref="ModelingDiagnostics.OffsetFailed"/>, its values <c>largest</c> (the furthest off) and <c>thickness</c>.
/// </para>
/// </remarks>
internal static class ShellReferee
{
    /// <summary>Null where the shell passes; otherwise the failure, carrying the shell.</summary>
    internal static ModelingException? Check(Shape input, Shape shell, double thickness, JoinKind join, IReadOnlyCollection<Face> openings, double tolerance)
    {
        var solidsIn = input.Solids().Count;
        var solidsOut = shell.Solids().Count;
        if (solidsIn > 0 && solidsOut != solidsIn)
            return Wrong(shell, thickness, double.NaN,
                         $"it came out in {solidsOut} solid{(solidsOut == 1 ? "" : "s")} from {solidsIn}, so a wall is missing or cut through somewhere");
        // The input's surface less its openings, which the shell doesn't offset; each face with its box, so a point is
        // measured only against the faces whose boxes come within the thickness and a little of it
        var faces = input.Faces().Where(f => !openings.Any(o => o.IsSame(f))).Select(f => (Face: f, Box: f.Bounds())).ToList();
        // The edges and vertices of the openings, where the walls meet them
        var rims = openings.SelectMany(o => o.Edges().Select(e => (Shape)e).Concat(o.Vertices().Select(v => (Shape)v))).ToList();
        var size = Math.Max(1, input.Bounds().Diagonal);
        var depth = Math.Abs(thickness);
        var onInput = Math.Max(tolerance, 1e-7 * size);
        var openingSurfaces = openings.Select(f => f.AsSurface()).ToList();
        double largest = 0;
        Point3D? worst = null;
        foreach (var face in shell.Faces())
        {
            var points = Points(face);
            if (points.Count == 0)
                continue;
            // The rim an opening leaves lies on its surface (within the opening inwards, carried on past it outwards)
            if (openingSurfaces.Any(o => points.All(p => o.TryProjectNearest(p, out var on) && on.Point.DistanceTo(p) <= onInput)))
                continue;
            var measured = new List<(double D, double Allowance, SupportKind Support)>();
            foreach (var p in points)
            {
                // The faces whose boxes come within reach: the least of their boxes' far corners bounds the distance, and
                // only a box nearer than that can hold a nearer point
                var gaps = faces.Select(f => (f.Face, Near: Gap(f.Box, p), Far: Reach(f.Box, p))).ToList();
                var bound = gaps.Min(g => g.Far);
                (double D, double Allowance, SupportKind Support)? best = null;
                foreach (var (candidate, near, _) in gaps.Where(g => g.Near <= bound).OrderBy(g => g.Near))
                {
                    if (best is { } b && near > b.D + b.Allowance)
                        break;
                    // A point whose foot on the face's surface lies on the face is that far from it: the surface's own
                    // nearest point, cheaply; elsewhere (by its edges) Kerf's proved distance
                    var (surface, inside) = Foot(candidate, p);
                    if (inside)
                    {
                        if (best is not { } kept0 || surface < kept0.D)
                            best = (surface, 0, SupportKind.Face);
                        continue;
                    }
                    // Off the face, the point is no nearer to it than to its surface
                    if (best is { } kept1 && surface >= kept1.D)
                        continue;
                    if (Proved(candidate, p, rims) is { } proved && (best is not { } kept || proved.D < kept.D))
                        best = proved;
                }
                if (best is { } found)
                    measured.Add(found);
            }
            // A face lying on the input is one it kept
            if (measured.Count == 0 || measured.All(m => m.D <= onInput + 2 * m.Allowance))
                continue;
            for (int k = 0; k < measured.Count; k++)
            {
                var (d, allowance, support) = measured[k];
                if (support == OpeningEdge)
                    continue;
                double off;
                if (join == JoinKind.Arc || support == SupportKind.Face)
                    off = Math.Abs(d - depth);
                else
                    off = thickness < 0 ? Math.Max(0, d - depth) : Math.Max(0, depth - d);
                off -= 2 * allowance;
                if (off > largest)
                    (largest, worst) = (off, points[k]);
            }
        }
        if (largest <= tolerance || worst is not { } at)
            return null;
        // A failure is said only as Kerf's proved distances find it: the worst point measured again, face by face
        var depth2 = depth;
        (double D, double Allowance, SupportKind Support)? confirmed = null;
        foreach (var f in faces)
            if (Proved(f.Face, at, rims) is { } m && (confirmed is not { } c || m.D < c.D))
                confirmed = m;
        if (confirmed is not { } sure || sure.Support == OpeningEdge)
            return null;
        var offSure = (join == JoinKind.Arc || sure.Support == SupportKind.Face ? Math.Abs(sure.D - depth2)
                       : thickness < 0 ? Math.Max(0, sure.D - depth2) : Math.Max(0, depth2 - sure.D)) - 2 * sure.Allowance;
        if (offSure <= tolerance)
            return null;
        largest = offSure;
        return Wrong(shell, thickness, largest, string.Create(CultureInfo.InvariantCulture,
            $"a face it made has a point, at ({Formatting.Number(at.X)}, {Formatting.Number(at.Y)}, {Formatting.Number(at.Z)}), {Formatting.Number(largest)} further from "
            + $"or nearer to the solid's surface than the thickness, past the tolerance of {Formatting.Number(tolerance)}"));
    }

    private static ModelingException Wrong(Shape shell, double thickness, double largest, string why)
    {
        var message = $"The shell {Formatting.Number(Math.Abs(thickness))} thick the kernel's offset made isn't right: {why}. Kerf checks a shell "
                      + "the kernel makes at points across each face it made; another kind of join may work.";
        var error = Diagnostic.Error(ModelingDiagnostics.OffsetFailed, message).WithValue("thickness", Math.Abs(thickness));
        if (double.IsFinite(largest))
            error = error.WithValue("largest", largest);
        return Failures.Failed([error.WithShapes([shell])]);
    }

    // The distance from a point to the face's surface, and whether its foot there lies on the face (then it is the distance to
    // the face); a surface with no foot found reads as at no distance and not on it, so the face is measured
    private static (double Surface, bool Inside) Foot(Face face, Point3D p)
    {
        var surface = face.AsSurface();
        if (!surface.TryProjectNearest(p, out var nearest))
            return (0, false);
        // Classified by its parameters, which the projection gives: no second projection, as a point's classification makes
        var inside = MeasureOperations.Classify(face, new Point2D(nearest.U, nearest.V)) is Containment.In or Containment.On;
        return (nearest.Point.DistanceTo(p), inside);
    }

    // Kerf's proved distance from a point to a face, with its allowance and what its nearest point lies on
    private static (double D, double Allowance, SupportKind Support)? Proved(Face face, Point3D p, IReadOnlyCollection<Shape>? openingRims = null)
    {
        var got = MeasureOperations.Distance(Vertex.Make(p), face);
        if (!got.TryGetValue(out var distance) || distance.Solutions.IsDefaultOrEmpty)
            return null;
        var nearest = distance.Solutions[0];
        // Nearest an opening's edge: the shell carries its walls on to the opening's surface, past where the solid's own
        // offset would reach, so the point says nothing of the thickness (a slanted taper's walls meeting its open top)
        if (nearest.SupportB != SupportKind.Face && openingRims is not null && openingRims.Any(r => r.IsSame(nearest.SupportShapeB)))
            return (distance.Value, distance.Allowance, OpeningEdge);
        return (distance.Value, distance.Allowance, nearest.SupportB);
    }

    // What a point nearest an opening's edge or vertex is marked with: not measured
    private const SupportKind OpeningEdge = (SupportKind)(-1);

    // How far a point is from a box, at least and at most
    private static double Gap(BoundingBox box, Point3D p)
    {
        var (min, max) = (box.Min, box.Max);
        double dx = Math.Max(0, Math.Max(min.X - p.X, p.X - max.X)), dy = Math.Max(0, Math.Max(min.Y - p.Y, p.Y - max.Y)), dz = Math.Max(0, Math.Max(min.Z - p.Z, p.Z - max.Z));
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static double Reach(BoundingBox box, Point3D p)
    {
        var (min, max) = (box.Min, box.Max);
        double dx = Math.Max(Math.Abs(p.X - min.X), Math.Abs(p.X - max.X)), dy = Math.Max(Math.Abs(p.Y - min.Y), Math.Abs(p.Y - max.Y)), dz = Math.Max(Math.Abs(p.Z - min.Z), Math.Abs(p.Z - max.Z));
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    // The most points measured on a face
    internal const int Most = 16;

    // Points on a face: inside the triangles of a coarse mesh of it, at each one's centre and towards each of its corners
    // (a quarter of the way from the centre), put on the face's surface; at most Most of them, spread through the mesh.
    // A mesh's triangles cover the face, and points inside them are away from its edges, where a join's corner makes its
    // own rule (a grid of its parameters needs each point classified against its trimming, which the kernel's shells can
    // mislead: the bottom of a cylinder shelled open at its top and side read two of a 4 × 4 grid's corners, 0.6 outside
    // its disc, as on it; and its nodes alone, for a plane, are its corners)
    private static List<Point3D> Points(Face face)
    {
        var size = Math.Max(1e-3, face.Bounds().Diagonal);
        var deflection = 0.05 * size;
        var (vertices, triangles) = face.Tessellate(deflection, 0.5);
        var surface = face.AsSurface();
        var inside = new List<Point3D>();
        foreach (var (i, j, k) in triangles)
        {
            var (a, b, c) = (vertices[i], vertices[j], vertices[k]);
            var centre = new Point3D((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3);
            // (a point the surface's projection doesn't find, finds further than the mesh's sag, or finds on the surface
            // past the face's trimming, is left out: it would read as off the thickness; the bottle's fillets, tori, read
            // one point a face 3.7e-3 off so, its foot on the torus past the face)
            foreach (var q in new[] { centre, Between(centre, a), Between(centre, b), Between(centre, c) })
                if (surface.TryProjectNearest(q, out var on) && on.Point.DistanceTo(q) <= 1.5 * deflection
                    && MeasureOperations.Classify(face, new Point2D(on.U, on.V)) == Containment.In)
                    inside.Add(on.Point);
        }
        if (inside.Count <= Most)
            return inside;
        var step = (double)inside.Count / Most;
        return [.. Enumerable.Range(0, Most).Select(n => inside[(int)(n * step + step / 2)])];
    }

    private static Point3D Between(Point3D centre, Point3D corner) =>
        new(centre.X + 0.25 * (corner.X - centre.X), centre.Y + 0.25 * (corner.Y - centre.Y), centre.Z + 0.25 * (corner.Z - centre.Z));
}
