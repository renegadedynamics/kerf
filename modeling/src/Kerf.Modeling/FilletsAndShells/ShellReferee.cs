using System.Globalization;
using Kerf.Measurement;
using Kerf.Offsets;

namespace Kerf.Modeling;

/// <summary>
/// The check of a shell the kernel's 3D offset made (a hollow, or an offset with openings): one solid in is one solid out
/// unless the kernel says how many its wall falls into (its decision 89307),
/// and points across each face it made lie at the thickness from the input's surface, by Kerf's proved distances
/// (decision 2922). A failure is a proof that the shell is wrong; a pass proves nothing beyond the points measured.
/// </summary>
/// <remarks>
/// <para>
/// A face the offset made is any face of the shell not lying on the input (a kept wall) nor in the plane of an opening (the
/// rim it leaves). At up to 16 points inside the triangles of a coarse mesh of it, the distance to the input's
/// boundary is measured with its allowance. With the arc join every such point is the thickness from the input, the
/// boundary's points within it being exactly those the offset moved. With the intersection join a face's offset is
/// carried on to meet its neighbours', so near a corner a point may lie further than the thickness from the input, inwards
/// (the offsets of a concave edge's faces carried on past it to meet) and outwards (beyond a convex edge) alike, never
/// nearer: there the nearest point of the input is an edge or a vertex, and only nearer than the thickness counts; where it
/// is inside a face, the thickness exactly. A small face the offset left out isn't seen here (its neighbours' points can
/// all be right): the kernel's own check, <c>offset.face-left-out</c>, covers that.
/// </para>
/// <para>
/// The allowance is the shell's tolerance (what the caller asked the kernel's offset to keep) and twice the distance's
/// own allowance: a face off by more is a shell that isn't the solid's offset, and is refused with
/// <see cref="ModelingDiagnostics.OffsetFailed"/>, its values <c>largest</c> (the furthest off) and <c>thickness</c>.
/// </para>
/// <para>
/// Not measured, as the thickness says nothing of them: a point nearest an opening's edge, and a point of an opening's walls
/// where they go straight in from a rounded edge of a flat opening (kernel decision 75003): no deeper than the thickness,
/// right under the edge, its foot there the thickness from the surface.
/// </para>
/// </remarks>
internal static class ShellReferee
{
    /// <summary>Null where the shell passes; otherwise the failure, carrying the shell. <paramref name="several"/>: the number of solids the kernel
    /// said its wall is, having found each to be a wall asked for and clear of the others (kernel decision 89307); null where it said nothing of it.</summary>
    internal static ModelingException? Check(Shape input, Shape shell, double thickness, JoinKind join, IReadOnlyCollection<Face> openings, double tolerance, int? several = null)
    {
        var solidsIn = input.Solids().Count;
        var solidsOut = shell.Solids().Count;
        if (solidsIn > 0 && solidsOut != (several ?? solidsIn))
            return Wrong(shell, thickness, double.NaN,
                         $"it came out in {solidsOut} solid{(solidsOut == 1 ? "" : "s")} from {solidsIn}, so a wall is missing or cut through somewhere");
        // The input's surface less its openings, which the shell doesn't offset; each face with its box, so a point is
        // measured only against the faces whose boxes come within the thickness and a little of it
        var faces = input.Faces().Where(f => !openings.Any(o => o.IsSame(f))).Select(f => (Face: f, Box: f.BoxWithWarnings(), Uv: Classifier(f))).ToList();
        // The edges and vertices of the openings, where the walls meet them
        var rims = openings.SelectMany(o => o.Edges().Select(e => (Shape)e).Concat(o.Vertices().Select(v => (Shape)v))).ToList();
        var size = Math.Max(1, input.BoxWithWarnings().Diagonal);
        var depth = Math.Abs(thickness);
        var onInput = Math.Max(tolerance, 1e-7 * size);
        var openingSurfaces = openings.Select(f => f.AsSurface()).ToList();
        // The rounded edges of the flat openings, from which an opening's walls go straight in (kernel decision 75003)
        var rounded = thickness < 0 ? openings.SelectMany(o => Rounded(o, faces)).ToList() : [];
        // Under such an edge, no deeper than the thickness, the solid is as thick beside the wall as the round there leaves it.
        // Only where the wall's foot, the thickness below the edge, is the thickness from the solid's surface: past a round
        // tighter than that it isn't, and a wall there is a wrong one. And only the rounds beside the opening may be nearer than
        // the thickness: a bore in one of them is measured as anywhere
        bool Straight(Point3D p) => rounded.Any(r => (r.At - p).Dot(r.Out) is var down && down >= -onInput && down <= depth + onInput
                                                     && r.Edge.DistanceTo(p + down * r.Out) <= onInput
                                                     && Nearest(faces, rims, p + (down - depth) * r.Out, depth, tolerance) is { } foot
                                                     && foot.D + 2 * foot.Allowance + tolerance >= depth
                                                     && (r.Others.Count == 0 || Nearest(r.Others, rims, p, depth, tolerance) is { } other
                                                         && other.D + 2 * other.Allowance + tolerance >= depth));
        // Each point measured off the thickness by more than the tolerance, with how far, paired with its point
        var suspects = new List<(double Off, Point3D At, bool Near)>();
        // Faces that couldn't be sampled at all (their mesh failed) and don't lie on the input: none of their points is
        // known, which is no pass
        var unsampled = 0;
        foreach (var face in shell.Faces())
        {
            // A face of no width has no triangle, and is measured along its edges, which are all there is of it (kernel decision 96153)
            if ((Points(face) ?? OfNoWidth(face, tolerance)) is not { } points)
            {
                if (Nearest(faces, rims, face.Center(), depth, tolerance) is not { } kept || kept.D > onInput + 2 * kept.Allowance)
                    unsampled++;
                continue;
            }
            if (points.Count == 0)
                continue;
            // The rim an opening leaves lies on its surface (within the opening inwards, carried on past it outwards)
            if (openingSurfaces.Any(o => points.All(p => o.TryProjectNearest(p, out var on) && on.Point.DistanceTo(p) <= onInput)))
                continue;
            var measured = new List<(Point3D At, double D, double Allowance, ClosestFeatureKind Support)>();
            foreach (var p in points)
                if (!Straight(p) && Nearest(faces, rims, p, depth, tolerance) is { } found)
                    measured.Add((p, found.D, found.Allowance, found.Support));
            // A face lying on the input is one it kept
            if (measured.Count == 0 || measured.All(m => m.D <= onInput + 2 * m.Allowance))
                continue;
            foreach (var (at, d, allowance, support) in measured)
                if (support != OpeningEdge && Off(d + (Seams.Value?.CheapBias?.Invoke(at) ?? 0), support, depth, join) - 2 * allowance is var off && off > tolerance)
                    suspects.Add((off, at, d < depth));
        }
        // Mitred and inwards, a point further than the thickness is right in a mitre, as beside a step lower than the wall, whose upper face,
        // and not its edge, is nearest: by the kernel's own rule of where a wall can be, which no point of a room is within (kernel decision 89304).
        // A point nearer than the thickness is wrong in a mitre as anywhere: a hollow left inside the wall
        if (join == JoinKind.Intersection && thickness < 0 && suspects.Count > 0)
        {
            var mitred = OffsetVolumes.InMitres(input, thickness, openings, [.. suspects.Select(s => s.At)], tolerance);
            suspects = [.. suspects.Where((s, i) => s.Near || !mitred[i])];
        }
        // A failure is said only as Kerf's proved distances find it: each suspect, worst first, measured again face by face.
        // One that no face's proof confirms (every measure failing, or the nearest an opening's edge) is no pass: the rest
        // are tried, and if any stays unconfirmed the shell is refused as unconfirmed (the re-review of b6afdc2b0: one
        // suspect proved right waved another through)
        var unconfirmed = 0;
        foreach (var (_, at, _) in suspects.OrderByDescending(s => s.Off))
        {
            (double D, double Allowance, ClosestFeatureKind Support)? confirmed = null;
            foreach (var f in faces)
                if (Proved(f.Face, at, rims) is { } m && (confirmed is not { } c || m.D < c.D))
                    confirmed = m;
            if (confirmed is not { } sure || sure.Support == OpeningEdge)
            {
                unconfirmed++;
                continue;
            }
            var offSure = Off(sure.D, sure.Support, depth, join) - 2 * sure.Allowance;
            if (offSure <= tolerance)
                continue;
            return Wrong(shell, thickness, offSure, string.Create(CultureInfo.InvariantCulture,
                $"a face it made has a point, at {Formatting.Point(at, Formatting.Number)}, {Formatting.Number(offSure)} "
                + $"{(sure.D < depth ? "nearer to" : "further from")} the solid's surface than the thickness, past the tolerance of {Formatting.Number(tolerance)}"));
        }
        if (unconfirmed > 0)
            return Wrong(shell, thickness, suspects.Max(s => s.Off), string.Create(CultureInfo.InvariantCulture,
                $"{unconfirmed} of the {suspects.Count} point{(suspects.Count == 1 ? "" : "s")} of the faces it made that measured off the thickness, the "
                + $"furthest by {Formatting.Number(suspects.Max(s => s.Off))}, couldn't be confirmed either way by Kerf's proved distances"));
        if (unsampled > 0)
            return Wrong(shell, thickness, double.NaN,
                         $"{unsampled} face{(unsampled == 1 ? "" : "s")} it made couldn't be meshed to be measured, so the shell couldn't be confirmed");
        return null;
    }

    // The edges of a flat opening where a curved face runs on from it smoothly, each with a point of the opening's plane, the
    // way out of it, and the kept faces that don't run on smoothly from the opening, at an edge or a corner of it
    private static IEnumerable<(Edge Edge, Point3D At, Vector3D Out, List<(Face Face, BoundingBox Box, Lazy<FaceParameterClassifier> Uv)> Others)> Rounded(
        Face opening, List<(Face Face, BoundingBox Box, Lazy<FaceParameterClassifier> Uv)> kept)
    {
        if (opening.GeometryKind != GeometryKind.Plane)
            yield break;
        var outwards = opening.NormalAt().Normalized();
        bool Smooth(Face face, Point3D at)
        {
            if (!face.AsSurface().TryProjectNearest(at, out var on))
                return false;
            var normal = TopoUtil.FaceNormalVector(face, on.U, on.V);
            // No normal at a pole, which is where a round corner of three rounds comes to the opening's corner
            return normal.Magnitude <= 1e-12 || normal.Dot(outwards) > (1 - 1e-6) * normal.Magnitude;
        }
        var curved = kept.Where(f => f.Face.GeometryKind != GeometryKind.Plane).ToList();
        var edges = opening.Edges().Select(e => (Edge: e, Beside: curved.Where(f => f.Face.Edges().Any(x => x.IsSame(e)))
            .Any(f => new[] { 0.25, 0.5, 0.75 }.All(t => Smooth(f.Face, e.PositionAt(t)))))).Where(e => e.Beside).Select(e => e.Edge).ToList();
        if (edges.Count == 0)
            yield break;
        var corners = opening.Vertices();
        // Beneath an opening nothing that rises from a round at its foot has a wall (kernel decision 89313)
        var level = opening.Center();
        bool Rises(Face face) => face.Vertices().Count > 0 && face.Vertices().All(v => (v.Center() - level).Dot(outwards) > -1e-6);
        var others = kept.Where(f => !Rises(f.Face)).Where(f => !curved.Contains(f) || !(f.Face.Edges().Any(x => edges.Any(e => e.IsSame(x)))
            || f.Face.Vertices().Any(v => corners.Any(c => c.IsSame(v)) && Smooth(f.Face, v.Center())))).ToList();
        foreach (var edge in edges)
            yield return (edge, edge.PositionAt(0.5), outwards, others);
    }

    // How far a point at distance d from the input is off the thickness: with the arc join, or where its nearest point is
    // inside a face, either way; by an edge or a vertex with the intersection join, only nearer than the thickness counts,
    // as the faces' offsets carried on to meet at a corner lie further than it from the input, inwards (at a concave edge)
    // and outwards (at a convex one) alike (the review of e7b02401d: an L prism shelled inwards was refused)
    private static double Off(double d, ClosestFeatureKind support, double depth, JoinKind join) =>
        join == JoinKind.Arc || support == ClosestFeatureKind.Face ? Math.Abs(d - depth) : Math.Max(0, depth - d);

    // A point's distance to the input's surface (less its openings): the faces whose boxes come within reach, nearest first,
    // each by its surface's foot where that lies on the face, else by Kerf's proved distance
    private static (double D, double Allowance, ClosestFeatureKind Support)? Nearest(List<(Face Face, BoundingBox Box, Lazy<FaceParameterClassifier> Uv)> faces, List<Shape> rims, Point3D p, double depth, double tolerance)
    {
        // The least of the boxes' far corners bounds the distance, and only a box nearer than that can hold a nearer point
        var gaps = faces.Select(f => (f.Face, f.Uv, Near: Gap(f.Box, p), Far: Reach(f.Box, p))).ToList();
        var bound = gaps.Min(g => g.Far);
        (double D, double Allowance, ClosestFeatureKind Support)? best = null;
        foreach (var (candidate, uv, near, _) in gaps.Where(g => g.Near <= bound).OrderBy(g => g.Near))
        {
            if (best is { } b && near > b.D + b.Allowance)
                break;
            var (surface, inside, onEdge) = Foot(candidate, uv, p);
            if (inside)
            {
                // A foot on the face's own boundary may be on the opening's edge, where the point isn't measured: the last
                // digits decide whether it classifies as on the face or off it, so the proved distance says which (3728).
                // Only where it is no nearer than the thickness, as a wall carried on past the rim is: a point nearer is a
                // wrong rim, and stays measured
                if (onEdge && (best is not { } nearer || surface < nearer.D) && Proved(candidate, p, rims) is { Support: OpeningEdge } atRim
                    && atRim.D + 2 * atRim.Allowance + tolerance >= depth && (best is not { } known || atRim.D < known.D))
                {
                    best = atRim;
                    continue;
                }
                if (best is not { } kept0 || surface < kept0.D)
                    best = (surface, 0, ClosestFeatureKind.Face);
                continue;
            }
            // Off the face, the point is no nearer to it than to its surface
            if (best is { } kept1 && surface >= kept1.D)
                continue;
            if (Proved(candidate, p, rims) is { } proved && (best is not { } kept || proved.D < kept.D))
                best = proved;
        }
        return best;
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

    // The distance from a point to the face's surface, whether its foot there lies on the face (then it is the distance to
    // the face), and whether that is on the face's boundary; a surface with no foot found reads as at no distance and not on
    // it, so the face is measured
    private static (double Surface, bool Inside, bool OnEdge) Foot(Face face, Lazy<FaceParameterClassifier> uv, Point3D p)
    {
        var surface = face.AsSurface();
        if (!surface.TryProjectNearest(p, out var nearest))
            return (0, false, false);
        // Classified by its parameters, which the projection gives: no second projection, as a point's classification makes
        var at = uv.Value.Classify(new Point2D(nearest.U, nearest.V)).ValueOrFailure();
        return (nearest.Point.DistanceTo(p), at is Containment.In or Containment.On, at == Containment.On);
    }

    // Kerf's proved distance from a point to a face, with its allowance and what its nearest point lies on
    /// <summary>
    /// Ways a test forces the check's rarer paths, on its own flow only: a face whose mesh fails, a point no proof settles,
    /// a bias on the cheap measure that makes right points suspects.
    /// </summary>
    internal sealed record TestSeams(Func<Face, bool>? MeshFails = null, Func<Point3D, bool>? Unprovable = null, Func<Point3D, double>? CheapBias = null);

    internal static readonly AsyncLocal<TestSeams?> Seams = new();

    private static (double D, double Allowance, ClosestFeatureKind Support)? Proved(Face face, Point3D p, IReadOnlyCollection<Shape>? openingRims = null)
    {
        if (Seams.Value?.Unprovable?.Invoke(p) == true)
            return null;
        var got = MeasureOperations.Distance(Kerf.Construction.ShapeFactory.VertexAt(p), face);
        // A distance the kernel couldn't prove the least (measure.distance-unproven) proves nothing of the thickness here
        if (!got.TryGetValue(out var distance) || !got.Diagnostics.IsEmpty || distance.Solutions.IsDefaultOrEmpty)
            return null;
        var nearest = distance.Solutions[0];
        // Nearest an opening's edge: the shell carries its walls on to the opening's surface, past where the solid's own
        // offset would reach, so the point says nothing of the thickness (a slanted taper's walls meeting its open top)
        if (nearest.FeatureKindB != ClosestFeatureKind.Face && openingRims is not null && openingRims.Any(r => r.IsSame(nearest.FeatureB)))
            return (distance.Value, distance.Uncertainty, OpeningEdge);
        return (distance.Value, distance.Uncertainty, nearest.FeatureKindB);
    }

    // What a point nearest an opening's edge or vertex is marked with: not measured
    private const ClosestFeatureKind OpeningEdge = (ClosestFeatureKind)(-1);

    // How far a point is from a box, at least and at most
    private static double Gap(BoundingBox box, Point3D p)
    {
        var (min, max) = (box.Minimum, box.Maximum);
        double dx = Math.Max(0, Math.Max(min.X - p.X, p.X - max.X)), dy = Math.Max(0, Math.Max(min.Y - p.Y, p.Y - max.Y)), dz = Math.Max(0, Math.Max(min.Z - p.Z, p.Z - max.Z));
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static double Reach(BoundingBox box, Point3D p)
    {
        var (min, max) = (box.Minimum, box.Maximum);
        double dx = Math.Max(Math.Abs(p.X - min.X), Math.Abs(p.X - max.X)), dy = Math.Max(Math.Abs(p.Y - min.Y), Math.Abs(p.Y - max.Y)), dz = Math.Max(Math.Abs(p.Z - min.Z), Math.Abs(p.Z - max.Z));
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    // The most points measured on a face
    internal const int Most = 16;

    // Points on a face: inside the triangles of a coarse mesh of it, taken in the mesh's own parameters (each triangle's
    // centre and the points a quarter of the way from it towards each corner) and put on the surface by its own evaluation,
    // so each lies on the surface exactly. The samples are chosen first, at most Most spread through the mesh, and only
    // those in a triangle touching the face's boundary are classified, where a chord of a curved boundary can leave a point
    // past the face; one inside the mesh is inside the face. (A grid of the face's parameters needed every point classified,
    // and its classifications misled; a point projected onto a torus could fall past the face: the review of e7b02401d.)
    private static List<Point3D>? Points(Face face)
    {
        var size = Math.Max(1e-3, face.BoxWithWarnings().Diagonal);
        var meshed = Kerf.Meshing.Mesher.Mesh(face, new Kerf.Meshing.MeshOptions { LinearDeflection = 0.05 * size, AngularDeflection = Angle.FromRadians(0.5), Parallel = false });
        if (Seams.Value?.MeshFails?.Invoke(face) == true || !meshed.TryGetValue(out var mesh))
            return null;
        var candidates = new List<(Point2D UV, bool ByBoundary)>();
        foreach (var faceMesh in mesh.Faces)
        {
            var uv = faceMesh.ToSurfaceParameterArray();
            var triangles = faceMesh.ToTriangleArray();
            if (uv.Length == 0)
                continue;
            // A boundary edge of the mesh is one only a single triangle has
            var uses = new Dictionary<(int, int), int>();
            void Use(int i, int j)
            {
                var key = i < j ? (i, j) : (j, i);
                uses[key] = uses.GetValueOrDefault(key) + 1;
            }
            foreach (var t in triangles)
            {
                Use(t.A, t.B);
                Use(t.B, t.C);
                Use(t.C, t.A);
            }
            var onBoundary = new HashSet<int>();
            foreach (var ((i, j), n) in uses)
                if (n == 1)
                {
                    onBoundary.Add(i);
                    onBoundary.Add(j);
                }
            foreach (var t in triangles)
            {
                var (pa, pb, pc) = (uv[t.A], uv[t.B], uv[t.C]);
                var byBoundary = onBoundary.Contains(t.A) || onBoundary.Contains(t.B) || onBoundary.Contains(t.C);
                foreach (var (wa, wb, wc) in Weights)
                    candidates.Add((new Point2D(wa * pa.X + wb * pb.X + wc * pc.X, wa * pa.Y + wb * pb.Y + wc * pc.Y), byBoundary));
            }
        }
        var chosen = candidates.Count <= Most ? candidates
            : [.. Enumerable.Range(0, Most).Select(n => candidates[(int)((n + 0.5) * candidates.Count / Most)])];
        var surface = face.AsSurface();
        var inFace = Classifier(face);
        var points = new List<Point3D>();
        foreach (var (at, byBoundary) in chosen)
            if (!byBoundary || inFace.Value.Classify(at).ValueOrFailure() == Containment.In)
                points.Add(surface.Evaluate(at.X, at.Y));
        return points;
    }

    // How near its other edges each point of a flat face's edges is, and how near an edge each point inside it can be, for it to have no width: a tenth
    // of the tolerance the shell is checked to, and no less than two points are told apart by
    private const double OfTolerance = 0.1, Apart = 1e-7;

    // The points at which edges are measured against one another, and those of them the face is measured at: none is an end, which may lie on an opening's rim
    private const int AlongEdge = 8;

    /// <summary>
    /// Points along the edges of a flat face that couldn't be meshed, where it is proved to have no width; null of any other. Where a riser's flat is just
    /// used up by the wall and the round at its foot, its offset is two edges laid on each other. A face with any width shows it in one of two ways: some edge
    /// of it lies away from all its others, or it has an area. (A point inside it further than w from every edge is the middle of a disc of radius w in it.)
    /// </summary>
    internal static List<Point3D>? OfNoWidth(Face face, double tolerance)
    {
        if (face.GeometryKind != GeometryKind.Plane || face.Wires().Count != 1)
            return null;
        var width = Math.Max(Apart, OfTolerance * tolerance);
        var edges = face.Edges();
        // Two straight edges are nowhere further apart than at an end of one of them; a curved one bends between its points, and proves nothing
        if (edges.Count < 2 || edges.Any(e => e.GeometryKind != GeometryKind.Line)
            || !face.AsShape().IntegrateArea().TryGetValue(out var area) || !(Math.Abs(area) <= Math.PI * width * width))
            return null;
        var points = new List<Point3D>();
        foreach (var edge in edges)
            for (var i = 0; i <= AlongEdge; i++)
            {
                var at = edge.PositionAt((double)i / AlongEdge);
                if (!edges.Any(o => !o.IsSame(edge) && o.DistanceTo(at) <= width))
                    return null;
                if (i is > 0 and < AlongEdge)
                    points.Add(at);
            }
        return points;
    }

    // A face's classifier by parameters (decision 3025), made at its first point and held by this check alone: its points share it, and it
    // goes when the check does, so a result kept for hours keeps none
    private static Lazy<FaceParameterClassifier> Classifier(Face face) => new(() => face.ParameterClassifier(), LazyThreadSafetyMode.None);

    // A triangle's centre, and a quarter of the way from it towards each corner
    private static readonly (double, double, double)[] Weights = [(1 / 3.0, 1 / 3.0, 1 / 3.0), (0.5, 0.25, 0.25), (0.25, 0.5, 0.25), (0.25, 0.25, 0.5)];
}
