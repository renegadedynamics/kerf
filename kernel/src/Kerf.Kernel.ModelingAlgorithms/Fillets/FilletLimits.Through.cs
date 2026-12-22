// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;

namespace Kerf.Fillets;

// Rounds that run into something else of the part (lane FF; decisions 3175 to 3180). On a straight convex edge
// between planes whose ends are square, the round is the edge's two faces' own: the material between them, the edge and the
// cylinder, cut away along the edge. ChFi3d makes that cylinder, but where it runs into the rest of the part it can go wrong
// without a word: through a thin wall into the space behind it, its face crossing the faces there (a shelled box rounded
// wider than its wall), or resting its ball on the edge of a hole in a face beside the edge, which keeps the hole's rim and
// leaves material the round would cut (a B-spline patch, not the cylinder). Here the round is cut as that region instead, the
// same answer whether the hole or the wall's far side came before the round or after it.
internal static partial class FilletLimits
{
    /// <summary>
    /// The fillet cut as its round's region, for a convex straight edge between planes, the edges apart and their ends
    /// square, where ChFi3d's own result can't be used; null if the edges aren't all such, or the cut doesn't check out.
    /// </summary>
    public static EngineOutcome? RoundCut(Shape shape, EdgeFillet[] specs, FilletOptions options) => RoundCut(shape, specs, options, out _, out _);

    /// <inheritdoc cref="RoundCut(Shape, EdgeFillet[], FilletOptions)"/>
    // opens: Whether what the cut took away reaches a face of the part that isn't beside the edges, their ends' or a
    // hole's in a face beside them: a wall broken through (decision 3185).
    // outside: Whether the cut was refused as its tools took something outside the corners: something stands proud
    // of a face beside the edge, as a boss, which a ball can't pass through, so the round of the bare edge isn't the answer either
    // (review 1's B1; decision 3186).
    public static EngineOutcome? RoundCut(Shape shape, EdgeFillet[] specs, FilletOptions options, out bool opens, out bool outside)
    {
        bool opened = false, beside = false;
        opens = outside = false;
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(static s => s.Varies))
        {
            return null;
        }
        // The cuts of straight convex edges between planes, apart, each end a corner of three faces square to the edge, or whole
        // circles between a plane, a cylinder or a cone about their axis (decision 3189's S2 part)
        var blocked = new Blocked();
        EngineOutcome? cut = Safely(() => (StraightCuts(shape, specs.Select(static s => (s.Edge, (s.Radius, s.Radius), (double?)s.Radius)), null, blocked)
                                           ?? RimCuts(shape, specs)) is { } cuts ? CutThrough(shape, cuts, flushToo: false, out opened, out beside) : null);
        opens = opened;
        // Over a shelf, material proud of the faces leaves no right answer to stand on: not ChFi3d's patch either (decision 93505)
        outside = beside && !blocked.Shelf;
        return cut;
    }

    /// <summary>The chamfer cut as its section's region, under the same conditions as <see cref="RoundCut(Shape, EdgeFillet[], FilletOptions)"/>; by distances only.</summary>
    public static EngineOutcome? ChamferCut(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options) => ChamferCut(shape, specs, referenceFaces, options, false, out _);

    /// <inheritdoc cref="ChamferCut(Shape, EdgeChamfer[], Face[], ChamferOptions)"/>
    // flushToo: Where the tools standing out past the faces take something outside the corners, as a pin joined under a
    // face beside the edge, the tools flush with the faces instead: asked only where ChFi3d has failed, so that nothing it built is
    // replaced by it (decisions 3186 and 3188).
    // opens: As RoundCut's.
    public static EngineOutcome? ChamferCut(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options, bool flushToo, out bool opens)
    {
        bool opened = false;
        opens = false;
        if (options.Mode != ChamferMode.ByDistances)
        {
            return null;
        }
        var blocked = new Blocked();
        // Not flush over a shelf: material proud of the faces there leaves no right answer (decision 93505, placeholder)
        EngineOutcome? cut = Safely(() => ChamferSizes(shape, specs) is { } sizes && StraightCuts(shape, sizes, referenceFaces, blocked) is { } cuts
            ? CutThrough(shape, cuts, flushToo && !blocked.Shelf, out opened, out _) : null);
        opens = opened;
        return cut;
    }

    // Each spec's two lengths, the first on its reference face. A distance d and an angle α on an edge whose faces are planes
    // meeting at θ is the triangle with d on the reference face and α at its contact there, so its side on the other face is
    // d sin α / sin(θ + α) by the sines (the third angle π − θ − α), the same chamfer exactly (decision 3104's identity; review 5's
    // S1). Null where an angle's edge isn't straight between planes, or its triangle doesn't close
    private static (Edge Edge, (double A, double B) Sizes, double? Radius)[]? ChamferSizes(Shape shape, EdgeChamfer[] specs)
    {
        Neighbours? neighbours = null;
        var sizes = new (Edge, (double, double), double?)[specs.Length];
        for (int i = 0; i < specs.Length; i++)
        {
            EdgeChamfer s = specs[i];
            if (s.Angle?.Radians is not { } angle)
            {
                sizes[i] = (s.Edge, (s.Distance, s.SecondDistance ?? s.Distance), null);
                continue;
            }
            neighbours ??= new Neighbours(shape);
            if (Read(neighbours, s.Edge) is not { } corner || corner.Angle + angle >= Math.PI - 1e-9)
            {
                return null;
            }
            sizes[i] = (s.Edge, (s.Distance, s.Distance * Math.Sin(angle) / Math.Sin(corner.Angle + angle)), null);
        }
        return sizes;
    }

    /// <summary>
    /// Whether ChFi3d deleted a face of the input that doesn't lie wholly in what the round or chamfer takes away, as a hole or a bore
    /// beside the edge whose rim the round's region reaches (review 1's S1; decision 3189): deleting a feature isn't
    /// rounding an edge. Where the cut of 3178 applies, a deleted face is asked against the round's region; where it doesn't, against
    /// the result, which a face the round took away lies outside of (review 7's B1). The faces at the edges' vertices (those beside the
    /// edges and at their ends, which every fillet changes) aren't asked. False where nothing was deleted, at the cost of a lookup a face.
    /// True with pastBoth set where the size runs past both faces' ends somewhere along an edge: refused as such, not as a lost feature.
    /// </summary>
    // runs: The chains ChFi3d laid the edges out in, whose faces and ends bound what the round may take (decision 81116).
    // stands: Whether what was lost stands outside the round's region, as a boss or a lug, and not in its way, as a hole.
    public static bool LostBeside(Shape shape, EdgeFillet[] specs, FilletOptions options, Func<Shape, bool> isDeleted, Shape result, IReadOnlyList<EdgeRun> runs,
                                  out bool pastBoth, out bool stands) =>
        LostBeside(shape, specs.Select(static s => s.Edge), isDeleted, FilletCutters(shape, specs, options), result, runs, out pastBoth, out stands);

    /// <inheritdoc cref="LostBeside(Shape, EdgeFillet[], FilletOptions, Func{Shape, bool}, Shape, IReadOnlyList{EdgeRun}, out bool, out bool)"/>
    public static bool LostBeside(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options, Func<Shape, bool> isDeleted, Shape result,
                                  IReadOnlyList<EdgeRun> runs, out bool pastBoth, out bool stands) =>
        LostBeside(shape, specs.Select(static s => s.Edge), isDeleted, ChamferCutters(shape, specs, referenceFaces, options), result, runs, out pastBoth, out stands);

    private static bool LostBeside(Shape shape, IEnumerable<Edge> edges, Func<Shape, bool> isDeleted, Func<Blocked, Cutter[]?> cutters, Shape result,
                                   IReadOnlyList<EdgeRun> runs, out bool pastBoth, out bool stands)
    {
        pastBoth = stands = false;
        Edge[] own = [.. edges];
        var local = new HashSet<Shape>(ShapeHasher.Instance);
        List<Face>? lost = null;
        foreach (Face face in shape.AllFaces())
        {
            if (!isDeleted(face))
            {
                continue;
            }
            if (local.Count == 0)
            {
                var neighbours = new Neighbours(shape);
                foreach (Edge edge in own)
                {
                    foreach (Vertex vertex in edge.AllVertices())
                    {
                        foreach (Face at in neighbours.Faces(vertex))
                        {
                            local.Add(at);
                        }
                    }
                    foreach (Face at in neighbours.Faces(edge))
                    {
                        local.Add(at);
                    }
                }
            }
            if (!local.Contains(face))
            {
                (lost ??= []).Add(face);
            }
        }
        if (lost is null)
        {
            return false;
        }
        Cutter[]? cuts;
        var blocked = new Blocked();
        try
        {
            cuts = cutters(blocked);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return true;
        }
        if (cuts is null && blocked.PastBoth)
        {
            pastBoth = true;
            return true;
        }
        // No cut known (a loop, a circle, a concave edge, a variable radius, a throat chamfer): each deleted face is asked against the
        // result instead (review 7's B1). One the result took away lies outside it; a pocket it filled in has its walls in it
        // Nor is one that stands out of a face beside the edges what a round or a chamfer takes away, though it lies outside the result
        // too: a boss or a rib whose foot the contacts pass all round (lane VRF, review 2's blocker)
        if (cuts is not null)
        {
            return lost.Any(face => !WhollyRemoved(face, cuts));
        }
        if (lost.Any(face => !OutsideResult(face, result)))
        {
            return true;
        }
        // And nothing that stands outside the round's own region is its to take, wherever on the part it stands: on a face beside the
        // edges, on a face that ends the chain, on any other (review 3's H1; decision 81116, FilletLimits.Region.cs)
        stands = StandsProud(shape, own, lost) || OutsideRegion(shape, runs, lost, result) != Standing.Within;
        return stands;
    }

    // Whether any of the faces deleted stands out of a face beside the edges that it, or a deleted face it is joined to through others,
    // shares an edge with: a point of it, at its vertices or on a 5 x 5 grid inside it, lies on the outer side of that face's surface by
    // more than the two faces' tolerances. What a round takes away of a face beside its edge lies behind that face, as a dimple does
    private static bool StandsProud(Shape shape, Edge[] own, List<Face> lost)
    {
        var neighbours = new Neighbours(shape);
        var beside = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Edge edge in own)
        {
            beside.UnionWith(neighbours.Faces(edge).Select(static f => (Shape)f));
        }
        var left = new HashSet<Shape>(lost.Select(static f => (Shape)f), ShapeHasher.Instance);
        while (left.Count > 0)
        {
            // One group of deleted faces joined to one another, and the faces beside the edges it stands on or goes into
            var group = new List<Face>();
            var bases = new List<Face>();
            var open = new Queue<Face>();
            Face start = lost.First(f => left.Contains(f));
            left.Remove(start);
            open.Enqueue(start);
            while (open.Count > 0)
            {
                Face face = open.Dequeue();
                group.Add(face);
                foreach (Edge edge in face.AllEdges())
                {
                    foreach (Face next in neighbours.Faces(edge))
                    {
                        if (left.Remove(next))
                        {
                            open.Enqueue(next);
                        }
                        else if (beside.Contains(next) && !bases.Any(b => b.IsSame(next)))
                        {
                            bases.Add(next);
                        }
                    }
                }
            }
            foreach (Face on in bases)
            {
                var adaptor = new FaceSurfaceAdaptor(on);
                bool flat = adaptor.GetType() == SurfaceKind.Plane;
                Surface? surface = flat ? null : Tool.Surface(on);
                Point3D origin = flat ? adaptor.Plane().Origin : default;
                Vector3D up = flat ? new Vector3D(OutwardNormal(on, adaptor.Plane())) : default;
                foreach (Face face in group)
                {
                    double tolerance = Math.Max(Tolerance, 2 * (Tool.Tolerance(face) + Tool.Tolerance(on)));
                    foreach (Point3D p in Points(face))
                    {
                        double above;
                        if (flat)
                        {
                            above = new Vector3D(origin, p).Dot(up);
                        }
                        else
                        {
                            if (surface is null)
                            {
                                break;
                            }
                            var projection = new ProjectPointOnSurface(p, surface);
                            if (projection.NbPoints() == 0)
                            {
                                continue;
                            }
                            projection.LowerDistanceParameters(out double u, out double v);
                            adaptor.D1(u, v, out Point3D foot, out Vector3D du, out Vector3D dv);
                            Vector3D normal = du.Cross(dv);
                            if (!(normal.Magnitude > 0))
                            {
                                continue;
                            }
                            above = new Vector3D(foot, p).Dot(normal) / normal.Magnitude * (on.Orientation == Orientation.Reversed ? -1 : 1);
                        }
                        if (above > tolerance)
                        {
                            return true;
                        }
                    }
                }
            }
        }
        return false;

        static IEnumerable<Point3D> Points(Face face)
        {
            foreach (Vertex vertex in face.AllVertices())
            {
                yield return Tool.Pnt(vertex);
            }
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            var surface = new FaceSurfaceAdaptor(face);
            for (int i = 0; i <= 4; i++)
            {
                for (int j = 0; j <= 4; j++)
                {
                    Point2D uv = new(u1 + (u2 - u1) * i / 4, v1 + (v2 - v1) * j / 4);
                    if (PointInFace(face, uv))
                    {
                        yield return surface.Value(uv.X, uv.Y);
                    }
                }
            }
        }
    }

    // Whether no part of the face asked lies in the solid or on its boundary (review 8's B1): the solid in common with the face, as a
    // sheet, has no area. Exact as the Boolean is; a Boolean that fails counts as inside, so the face is lost and the edge fails loud
    // (decision 3189, round 11). Only where ChFi3d deleted a face and no cut is known
    private static bool OutsideResult(Face face, Shape result)
    {
        if (result.AllSolids().Length == 0)
        {
            return false;
        }
        Shape? common = Boolean(new EngineCommon(), result, [face], out _);
        if (common is null)
        {
            return false;
        }
        return common.Value.AllFaces().Length == 0 || Integral.Area(common.Value) <= 1e-9 * Integral.Area(face);
    }

    // The fillet's cuts for LostBeside
    private static Func<Blocked, Cutter[]?> FilletCutters(Shape shape, EdgeFillet[] specs, FilletOptions options) =>
        blocked => options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(static s => s.Varies) ? null
            : StraightCuts(shape, specs.Select(static s => (s.Edge, (s.Radius, s.Radius), (double?)s.Radius)), null, blocked);

    // The chamfer's cuts for LostBeside
    private static Func<Blocked, Cutter[]?> ChamferCutters(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options) =>
        blocked => options.Mode != ChamferMode.ByDistances ? null
            : ChamferSizes(shape, specs) is { } sizes ? StraightCuts(shape, sizes, referenceFaces, blocked) : null;

    // Whether every point of the face asked lies in what one of the cuts takes away: its vertices, seventeen points along each of its
    // edges and a 9 x 9 grid inside it. Before review 3 of lane VRF, the vertices and a 5 x 5 grid: a dimple in the face at an edge's end,
    // a fifth of its wall inside the round and the rest in what the round takes, had none of those points in the part kept, and the
    // result that had deleted it, filling the dimple in, was let through (on the base too)
    private static bool WhollyRemoved(Face face, Cutter[] cuts)
    {
        double tolerance = Math.Max(Tolerance, 2 * Tool.Tolerance(face));
        foreach (Vertex vertex in face.AllVertices())
        {
            Point3D p = Tool.Pnt(vertex);
            if (!cuts.Any(c => c.Removes(p, tolerance)))
            {
                return false;
            }
        }
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            for (int i = 0; i <= 16; i++)
            {
                Point3D p = curve.Value(a + (b - a) * i / 16);
                if (!cuts.Any(c => c.Removes(p, tolerance)))
                {
                    return false;
                }
            }
        }
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        var surface = new FaceSurfaceAdaptor(face);
        for (int i = 0; i <= 8; i++)
        {
            for (int j = 0; j <= 8; j++)
            {
                Point2D uv = new(u1 + (u2 - u1) * i / 8, v1 + (v2 - v1) * j / 8);
                if (!PointInFace(face, uv))
                {
                    continue;
                }
                Point3D p = surface.Value(uv.X, uv.Y);
                if (!cuts.Any(c => c.Removes(p, tolerance)))
                {
                    return false;
                }
            }
        }
        return true;
    }

    /// <summary>The failure where ChFi3d deleted a face of the part away from the edges that the fillet or chamfer isn't shown to take
    /// away (by its cut's region where that's known, else by lying outside the result), and no cut was built in its place.</summary>
    // stands: What was lost stands outside the round's or chamfer's own region (decision 81116), as a boss beside the edge or a lug on
    // the face at its end, and isn't a hole or a pocket in its way.
    public static Diagnostic LostFailure(Edge[] edges, double value, string what, string size, bool stands = false) =>
        Diagnostic.Error(FilletDiagnostics.OffRound,
            stands
                ? $"The {what} with a {size} of {value:G6} on {Edges(edges)} reaches something that stands on the part where it runs, such as a boss, a rib or a lug on "
                  + $"a face beside the edge or on the face at its end, which the algorithm removed: no {(what == "fillet" ? "round" : "chamfer")} takes away what stands outside the space between the edge's two faces and its own surface. A smaller {size}, or one that ends before it, keeps clear."
                : $"The {what} with a {size} of {value:G6} on {Edges(edges)} runs into a feature beside the edge, such as a hole or a pocket, which the algorithm "
                  + $"removed where the edge's {(what == "fillet" ? "round" : "chamfer")} isn't shown to take it all away, and it couldn't be cut there in its place.")
            .WithShapes(edges.Select(static e => (Shape)e));

    /// <summary>
    /// A fillet past the end of a face beside its edges, built as the round of the edge as if the face went on, cut where the part is
    /// (decision 3183): on convex straight edges between planes with square ends, or whole circles between a plane, a
    /// cylinder or a cone about their axis, apart, where each face the round runs past ends at a convex edge, the next face turning
    /// away. Null where that isn't so, or the cut doesn't check out: the size is then refused, as before (decision 1898).
    /// </summary>
    public static EngineOutcome? PastFaceEnd(Shape shape, EdgeFillet[] specs, FilletOptions options, out bool opens)
    {
        bool opened = false;
        opens = false;
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(static s => s.Varies))
        {
            return null;
        }
        EngineOutcome? cut = Safely(() => OverflowCuts(shape, specs.Select(static s => (s.Edge, (s.Radius, s.Radius), (double?)s.Radius)), null) is { } cuts
            ? CutThrough(shape, cuts, flushToo: false, out opened, out _) : null);
        opens = opened;
        return cut;
    }

    /// <summary>A chamfer past the end of a face beside its edges, as <see cref="PastFaceEnd(Shape, EdgeFillet[], FilletOptions, out bool)"/>; by distances only.</summary>
    public static EngineOutcome? PastFaceEnd(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options, out bool opens)
    {
        bool opened = false;
        opens = false;
        if (options.Mode != ChamferMode.ByDistances || specs.Any(static s => s.Angle?.Radians is not null))
        {
            return null;
        }
        EngineOutcome? cut = Safely(() => OverflowCuts(shape, specs.Select(static s => (s.Edge, (s.Distance, s.SecondDistance ?? s.Distance), (double?)null)), referenceFaces) is { } cuts
            ? CutThrough(shape, cuts, flushToo: false, out opened, out _) : null);
        opens = opened;
        return cut;
    }

    /// <summary>The warning on a fillet or chamfer built past the end of a face beside its edge (decision 3183).</summary>
    // sampled: The limit is the least width of the face found at the points checked along the edge, its far edge not straight
    // along it (decision 3197): what fits is at most that, not known to be that
    // (Without DiagnosticValue.Limit then: a limit is what fits, and the least width found may be more than that; review 5's N5)
    public static Diagnostic PastFaceEndWarning(Edge[] edges, double value, string what, string size, double limit, bool sampled = false)
    {
        Diagnostic warned = Diagnostic.Warning(FilletDiagnostics.PastFaceEnd,
            $"The {what} with a {size} of {value:G6} on {Edges(edges)} runs past the end of a face beside the edge, "
            + (sampled ? $"which is {limit:G12} wide where it's narrowest of the eleven points checked along the edge (it may be narrower between them): " : $"which a {size} of {limit:G12} uses up: ")
            + $"it's the edge's {(what == "fillet" ? "round" : "chamfer")} as if that face went on, cut where the part is, so it meets the face past that end at an edge, "
            + (sampled ? $"not tangent. A {size} less than the face's least width keeps the face." : $"not tangent. A {size} of {limit:G12} or less keeps the face."))
            .WithShapes(edges.Select(static e => (Shape)e));
        return sampled ? warned : warned.WithValue(DiagnosticValue.Limit, limit);
    }

    /// <summary>
    /// Whether a face ChFi3d made for these edges isn't on its round: every face it builds on a straight edge between planes is
    /// the cylinder, unless its ball has come to rest on something it ran into (decision 3177). False where the
    /// edges aren't all convex straight edges between planes with square ends, apart, of one constant radius each.
    /// </summary>
    public static bool OffRound(Shape shape, EdgeFillet[] specs, FilletOptions options, IEnumerable<Shape> filletFaces)
    {
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(static s => s.Varies))
        {
            return false;
        }
        // Every face a cylinder, as ChFi3d makes the round between planes: nothing to ask, at the cost of a surface type a face
        Shape[] faces = [.. filletFaces.Where(static f => f.Type == ShapeKind.Face)];
        SurfaceKind[] kinds = [.. faces.Select(static f => new FaceSurfaceAdaptor(ShapeCasts.Face(f)).GetType())];
        if (kinds.All(static k => k == SurfaceKind.Cylinder))
        {
            return false;
        }

        // And a whole circle's is a torus, or a sphere where the ball's centre reaches the axis (review 1's S2: a hole beside a disc's
        // rim). Asked only where a face isn't one of those
        if (kinds.All(static k => k is SurfaceKind.Cylinder or SurfaceKind.Torus or SurfaceKind.Sphere)
            && specs.All(static s => new EdgeCurveAdaptor(s.Edge).GetType() != CurveKind.Line))
        {
            return false;
        }
        Cutter[]? cuts;
        try
        {
            // A notch under a contact with something of the part in it, within the corner's depth, is cut now, where nothing stands
            // proud (decision 93505, placeholder; it failed off-round here before, review 3's S1): its faces are held to the cut's
            // round as any, and RoundCut fails off-round where the cut doesn't check out
            cuts = StraightCuts(shape, specs.Select(static s => (s.Edge, (s.Radius, s.Radius), (double?)s.Radius)), null, new Blocked()) ?? RimCuts(shape, specs);
        }
        catch (Exception e) when (ExpectedFailures.Is(e))
        {
            // Unconfirmed: the cut is asked, and fails off-round if it can't be built (loud), rather than ChFi3d's faces passing unasked
            return true;
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return false;
        }
        if (cuts is null)
        {
            return false;
        }
        foreach (Shape made in faces)
        {
            Face face = ShapeCasts.Face(made);
            if (!cuts.Any(c => c.IsNewFace(face)))
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>The failure where the size runs past the ends of both faces beside an edge at the same place along it, and the
    /// algorithm's result there isn't proved the edge's round or chamfer as if both faces went on (decision 93504, placeholder).</summary>
    // removesEnd: the round or chamfer as if both faces went on would take the whole of the part's section at an end of the edge
    public static Diagnostic PastBothFailure(Edge[] edges, double value, string what, string size, bool removesEnd = false) =>
        Diagnostic.Error(FilletDiagnostics.TooLarge,
            $"The {what} with a {size} of {value:G6} on {Edges(edges)} runs past the ends of both faces beside the edge at the same place along it, "
            + (removesEnd
                ? $"and there the edge's {(what == "fillet" ? "round" : "chamfer")} as if both faces went on would take the whole of the part's section, "
                  + "removing the part's end, so it isn't built. "
                : $"and what the algorithm made there couldn't be shown to be the edge's {(what == "fillet" ? "round" : "chamfer")} as if both faces went on, so it "
                  + "isn't built. ")
            + $"A smaller {size} keeps it on at least one of them.")
            .WithShapes(edges.Select(static e => (Shape)e));

    private const string RemovingEnd = "removing the part's end";

    // Where the cut past a face's end would take the whole of the part's section beside the corner at an end of the edge (93506)
    private static Diagnostic RemovesEndFailure(Cutter[] cuts)
    {
        bool round = cuts[0].Radius is not null;
        string what = round ? "fillet" : "chamfer", size = round ? "radius" : "length";
        Edge[] edges = [.. cuts.Select(static c => c.Corner.Edge)];
        double value = cuts.Max(static c => c.Radius ?? Math.Max(c.On1, c.On2));
        return Diagnostic.Error(FilletDiagnostics.TooLarge,
            $"The {what} with a {size} of {value:G6} on {Edges(edges)} runs past the end of a face beside the edge, and there the edge's "
            + $"{(round ? "round" : "chamfer")} as if the face went on would take the whole of the part's section beside the corner at an end of the "
            + $"edge, {RemovingEnd}, so it isn't built. A smaller {size} keeps it.")
            .WithShapes(edges.Select(static e => (Shape)e));
    }

    /// <summary>Whether a chamfer ChFi3d built past a face's end (Judge found the length above a face's width) has taken the part's
    /// section beside the corner at an end of an edge (decision 93506, placeholder): the failure saying so, else null. Null where an
    /// edge isn't straight between planes, as nothing is known there.</summary>
    public static Diagnostic? ChamferRemovesEnd(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, Shape made)
    {
        try
        {
            if (ChamferSizes(shape, specs) is not { } sizes)
            {
                return null;
            }
            var neighbours = new Neighbours(shape);
            var cuts = new Cutter[sizes.Length];
            for (int i = 0; i < sizes.Length; i++)
            {
                // Ends square to the edge, which the check's end planes are (SCP review 4's R4-1: an end at a slanted face was refused)
                if (Read(neighbours, sizes[i].Edge) is not { IsConvex: true } corner || !EndsSquare(neighbours, corner))
                {
                    return null;
                }
                bool referenceIsOne = referenceFaces is null || corner.One.Face.IsSame(referenceFaces[i]);
                cuts[i] = new Cutter(corner, referenceIsOne ? sizes[i].Sizes.A : sizes[i].Sizes.B, referenceIsOne ? sizes[i].Sizes.B : sizes[i].Sizes.A, null)
                          with { Past = true };
            }
            return KeepsEnds(made, cuts) ? null : RemovesEndFailure(cuts);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            // Not checked is not kept: refused, loud (the chamfer is past a face's end here, Judge's)
            return Diagnostic.Error(FilletDiagnostics.Failed,
                $"The chamfer on {Edges([.. specs.Select(static s => s.Edge)])} runs past the end of a face beside the edge, and whether it keeps the part's "
                + "section beside the corner at the edge's ends couldn't be checked, so it isn't built.").WithShapes(specs.Select(static s => (Shape)s.Edge));
        }
    }

    /// <summary>
    /// ChFi3d's own result where the size runs past the ends of both faces beside a straight edge at the same place along it (decision
    /// 93504, placeholder; the owner's ruling, overnight 17 December): returned, with 3183's <c>fillet.past-face-end</c> saying it runs
    /// past both, where it's proved the round (or chamfer) as if both faces went on, cut where the part is. That's 3178's cut, defined
    /// under its conditions (straight convex edges between planes with square ends, apart, one size each); the proof, without building
    /// the cut: every face the algorithm made for the edges is on an edge's round (3177's test); nothing of the result lies in what the
    /// cut takes away (the result in common with the tools has no volume); and the result's volume is the part's less what the tools
    /// take from it (the part in common with them), to 3178's part in a million. A lip kept on something it ran into fails the second,
    /// and anything kept or taken beside the corner the third. Null where any of that doesn't hold, or the edges aren't such: the size
    /// is then refused, as before. Asked only where it was refused as past both, so nothing else pays.
    /// </summary>
    // removesEnd: refused as what's left would have lost the part's end at an end of an edge (SCP review 2's F1)
    public static EngineOutcome? PastBothAccepted(Shape shape, EdgeFillet[] specs, FilletOptions options, EngineOutcome built, IEnumerable<Shape> madeFaces,
                                                  out bool removesEnd)
    {
        bool lost = false;
        removesEnd = false;
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(static s => s.Varies))
        {
            return null;
        }
        EngineOutcome? accepted = Safely(() => PastBothAccepted(shape, blocked => StraightCuts(shape, specs.Select(static s => (s.Edge, (s.Radius, s.Radius), (double?)s.Radius)), null, blocked),
                                                                built, madeFaces, "fillet", "radius", out lost));
        removesEnd = lost;
        return accepted;
    }

    /// <inheritdoc cref="PastBothAccepted(Shape, EdgeFillet[], FilletOptions, EngineOutcome, IEnumerable{Shape}, out bool)"/>
    public static EngineOutcome? PastBothAccepted(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options, EngineOutcome built,
                                                  IEnumerable<Shape> madeFaces, out bool removesEnd)
    {
        bool lost = false;
        removesEnd = false;
        if (options.Mode != ChamferMode.ByDistances)
        {
            return null;
        }
        EngineOutcome? accepted = Safely(() => PastBothAccepted(shape, blocked => ChamferSizes(shape, specs) is { } sizes ? StraightCuts(shape, sizes, referenceFaces, blocked) : null,
                                                                built, madeFaces, "chamfer", "length", out lost));
        removesEnd = lost;
        return accepted;
    }

    private static EngineOutcome? PastBothAccepted(Shape shape, Func<Blocked, Cutter[]?> cutters, EngineOutcome built, IEnumerable<Shape> madeFaces, string what, string size,
                                                   out bool removesEnd)
    {
        removesEnd = false;
        var blocked = new Blocked();
        if (cutters(blocked) is not null || blocked.PastBothCuts is not { } cuts)
        {
            return null;
        }
        // ChFi3d's own, where it's proved; else 3178's cut, exact by construction and checked as every cut is (the second Boolean,
        // what's taken inside the corners, the volume identity, validity), with the same warning (CutWith's). The double taper's
        // R2.5, ChFi3d's 123.1931, has the right volume but a B-spline face reaching 25 off the round, to z −20 (vertices outside
        // the part's box): not proved, so the cut stands in
        // Either way, past both the corner's region can take the whole of the part's section, which no round or chamfer as if the faces
        // went on leaves: a cross-section gone in the middle splits the part (refused: one solid asked), and at an end of the edge
        // shortens it (the double taper C2.5 ended at x 35 for 40; a taper to 0.5, 12 of 40 gone). That's 1898's class, the face
        // used up, so refused, saying so (SCP review 2's F1; decision 93506, placeholder)
        if (built.IsDone && ProvedPastBoth(shape, cuts, built, madeFaces, what, size) is { } proved)
        {
            if (KeepsEnds(proved.Shape(), cuts))
            {
                return proved;
            }
            removesEnd = true;
            return null;
        }
        if (CutThrough(shape, cuts, flushToo: false, out _, out _) is { } cut)
        {
            if (cut.IsDone)
            {
                return cut;
            }
            removesEnd = cut.Failure is { } failure && failure.Message.Contains(RemovingEnd, StringComparison.Ordinal);
        }
        return null;
    }

    // Whether what's left still has the part's section next to the corner at each end of each edge cut past a face's end (past one
    // or both): on the plane square to the edge through that end, something of what's left within the parallelogram the corner
    // spans to its contacts (on each face, along its way in, as far as the contact on it). Local: material elsewhere on the end
    // plane (a rib behind, a foot below) doesn't count (SCP review 3's R3-1). The ends are square to the edge (the cut's
    // conditions); a cut that took the whole of the section beside the corner there leaves nothing of it, and no round or chamfer
    // as if the faces went on does that: 1898's class, the face used up (decision 93506, placeholder)
    private static bool KeepsEnds(Shape made, Cutter[] cuts)
    {
        // A whole circle has no ends
        Cutter[] past = [.. cuts.Where(static c => c.Rim is null && (c.Past || c.PastBoth || c.PastWidth is not null))];
        if (past.Length == 0)
        {
            return true;
        }
        Face[]? planes = null;
        var classifier = new Kerf.Engine.Classification.SolidClassifier(made);
        foreach (Cutter cut in past)
        {
            foreach ((Point3D end, double way) in new[] { (cut.Corner.Start, 1.0), (cut.Corner.End, -1.0) })
            {
                // First, cheaply: a point of the parallelogram, outside what the cut takes, just inside the end along the edge, in what's
                // left proves the section there survives (SCP review 4's R4-2: the area's Boolean was 2.6 times a chamfer's cost).
                // Points within a tolerance band inside the end aren't on the end plane exactly, which the area asks; the band is the
                // shape's own (ten times its tolerance), where the two can't be told apart. Only where none is found, the area
                if (SectionPointKept(classifier, cut, end, way))
                {
                    continue;
                }
                planes ??= [.. made.AllFaces().Where(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane)];
                Shape[] onEnd = [.. planes.Where(f =>
                {
                    Plane3D plane = new FaceSurfaceAdaptor(f).Plane();
                    return Math.Abs(plane.Axis.Direction.Dot(cut.Corner.Along)) >= 1 - 1e-9 && plane.DistanceTo(end) <= Math.Max(Tolerance, Tool.Tolerance(f));
                }).Select(static f => (Shape)f)];
                if (onEnd.Length == 0 || NearCorner(onEnd, cut, end) <= Tolerance * (cut.On1 + cut.On2))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // Whether a point of the parallelogram the corner spans to its contacts at this end, off what the cut takes away and a band of ten
    // tolerances in from the end along the edge, lies in what's left: on a 4 x 4 grid, its far corner first
    private static bool SectionPointKept(Kerf.Engine.Classification.SolidClassifier classifier, in Cutter cut, in Point3D end, double way)
    {
        double band = Math.Max(1e-6, 10 * Tolerance);
        Vector3D in1 = new Vector3D(cut.Corner.One.Inward) * cut.On1, in2 = new Vector3D(cut.Corner.Two.Inward) * cut.On2;
        Point3D from = end.Translated(new Vector3D(cut.Corner.Along) * (way * band));
        foreach (double s in new[] { 0.99, 0.75, 0.5, 0.25 })
        {
            foreach (double t in new[] { 0.99, 0.75, 0.5, 0.25 })
            {
                Point3D p = from.Translated(in1 * s + in2 * t);
                if (cut.Removes(p, Tolerance))
                {
                    continue;
                }
                classifier.Perform(p, Tolerance);
                if (classifier.State() == Containment.In)
                {
                    return true;
                }
            }
        }
        return false;
    }

    // The area of these faces (on the end plane through `end`) within the parallelogram from the corner's end along each face's way
    // in to its contact: their common with that parallelogram's prism, a little either side of the plane
    private static double NearCorner(Shape[] faces, in Cutter cut, in Point3D end)
    {
        Vector3D in1 = new Vector3D(cut.Corner.One.Inward) * cut.On1, in2 = new Vector3D(cut.Corner.Two.Inward) * cut.On2;
        double slab = Math.Max(1e-6, 10 * Tolerance);
        Vector3D back = new Vector3D(cut.Corner.Along) * -slab;
        Point3D p0 = end.Translated(back), p1 = p0.Translated(in1), p2 = p1.Translated(in2), p3 = p0.Translated(in2);
        var wire = new Kerf.Engine.Construction.Api.MakeWire();
        wire.Add(new Kerf.Engine.Construction.Api.MakeEdge(p0, p1).Edge());
        wire.Add(new Kerf.Engine.Construction.Api.MakeEdge(p1, p2).Edge());
        wire.Add(new Kerf.Engine.Construction.Api.MakeEdge(p2, p3).Edge());
        wire.Add(new Kerf.Engine.Construction.Api.MakeEdge(p3, p0).Edge());
        Face section = new Kerf.Engine.Construction.Api.MakeFace(new Plane3D(p0, cut.Corner.Along), wire.Wire()).Face();
        Shape prism = new Kerf.Engine.Construction.Api.ApiMakePrism(section, new Vector3D(cut.Corner.Along) * (2 * slab)).Shape();
        var builder = new BrepBuilder();
        var compound = new Compound();
        builder.MakeCompound(ref compound);
        foreach (Shape face in faces)
        {
            builder.Add(compound, face);
        }
        Shape? common = Boolean(new EngineCommon(), compound, [prism], out _);
        // A Boolean that fails keeps nothing proved: counted as lost, refused, loud
        return common is null || common.Value.AllFaces().Length == 0 ? 0 : Integral.Area(common.Value);
    }

    private static EngineOutcome? ProvedPastBoth(Shape shape, Cutter[] cuts, EngineOutcome built, IEnumerable<Shape> madeFaces, string what, string size)
    {
        Shape made = built.Shape();
        Face[] faces = [.. madeFaces.Where(static f => f.Type == ShapeKind.Face).Select(static f => ShapeCasts.Face(f))];
        if (made.AllSolids().Length != 1 || faces.Length == 0 || !faces.All(f => cuts.Any(c => c.IsNewFace(f) || OnRound(f, c))))
        {
            return null;
        }
        Shape[] tools = [.. cuts.Select(static c => c.Tool(false))];
        Shape? taken = Boolean(new EngineCommon(), shape, tools, out _);
        Shape? left = Boolean(new EngineCommon(), made, tools, out _);
        if (taken is null || left is null || !InsideCorners(taken.Value, cuts))
        {
            return null;
        }
        double before = Integral.Volume(shape), after = Integral.Volume(made);
        double takenVolume = taken.Value.AllSolids().Length == 0 ? 0 : Integral.Volume(taken.Value);
        double leftVolume = left.Value.AllSolids().Length == 0 ? 0 : Integral.Volume(left.Value);
        // As the cut's own check (Checked, with no area change): a part in a million of the shape's, and what its tolerance can move
        // a face by over its area
        double slack = Tolerance * Math.Max(Integral.Area(shape), Integral.Area(made));
        double allowed = Allowed(before - takenVolume, ownSize: true) + slack;
        if (leftVolume > allowed || Math.Abs(after - (before - takenVolume)) > allowed)
        {
            return null;
        }

        // And nothing of it outside the part (SCP review 2's F2): with nothing in the tools, nothing outside the part, and the volume
        // the part's less what the tools take, it's the part less the tools, but for a set of no volume (decision 93506, placeholder)
        Shape? added = Boolean(new EngineCut(), made, [shape], out _);
        if (added is null || (added.Value.AllSolids().Length > 0 && Integral.Volume(added.Value) > allowed))
        {
            return null;
        }
        Cutter[] past = [.. cuts.Where(static c => c.PastWidth is not null)];
        Diagnostic warned = PastBothWarning([.. cuts.Select(static c => c.Corner.Edge)], cuts.Max(static c => c.Radius ?? Math.Max(c.On1, c.On2)), what, size,
                                            past.Min(static c => c.PastWidth!.Value), sampled: past.Any(static c => !c.PastExact));
        return built with { Warnings = [.. built.Warnings.IsDefault ? [] : built.Warnings, warned] };
    }

    // Whether a face of another kind of surface (ChFi3d's approximation, where its ball runs on past both faces' ends) lies on the
    // cut's round, its own side, towards the edge: its vertices and a 5 x 5 grid of points inside it, each its radius from the round's
    // axis to the face's tolerance (as its own surface is held to the round by that) and on the edge's side of its centre. On a
    // chamfer, on the chamfer's plane, the same way
    private static bool OnRound(Face face, in Cutter cut)
    {
        if (cut.Rim is not null)
        {
            return false;
        }
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        var points = new List<Point3D>(face.AllVertices().Select(static v => Tool.Pnt(v)));
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        var surface = new FaceSurfaceAdaptor(face);
        for (int i = 0; i <= 4; i++)
        {
            for (int j = 0; j <= 4; j++)
            {
                Point2D uv = new(u1 + (u2 - u1) * i / 4, v1 + (v2 - v1) * j / 4);
                if (PointInFace(face, uv))
                {
                    points.Add(surface.Value(uv.X, uv.Y));
                }
            }
        }
        if (cut.Radius is not { } r)
        {
            Point3D c1 = cut.Contact1(cut.Corner.Start), c2 = cut.Contact2(cut.Corner.Start);
            Vector3D normal = new Vector3D(c1, c2).Cross(new Vector3D(cut.Corner.Along));
            normal *= 1 / normal.Magnitude;
            return points.All(p => Math.Abs(new Vector3D(c1, p).Dot(normal)) <= tolerance);
        }
        Point3D middle = cut.Centre(cut.Corner.Start);
        var axis = new Line3D(middle, cut.Corner.Along);
        Vector3D towardsEdge = new(middle, cut.Corner.Start);
        return points.All(p => Math.Abs(axis.DistanceTo(p) - r) <= tolerance && new Vector3D(middle, p).Dot(towardsEdge) >= -tolerance * towardsEdge.Magnitude);
    }

    /// <summary>The warning on a fillet or chamfer built past the ends of both faces beside its edge at the same place along it
    /// (decision 93504, placeholder): 3183's <c>fillet.past-face-end</c>, saying it runs past both.</summary>
    // sampled: as PastFaceEndWarning's
    public static Diagnostic PastBothWarning(Edge[] edges, double value, string what, string size, double limit, bool sampled)
    {
        Diagnostic warned = Diagnostic.Warning(FilletDiagnostics.PastFaceEnd,
            $"The {what} with a {size} of {value:G6} on {Edges(edges)} runs past the ends of BOTH faces beside the edge at the same place along it, "
            + (sampled ? $"the narrower {limit:G12} wide where it's narrowest of the eleven points checked along the edge (it may be narrower between them): "
                       : $"the narrower of which a {size} of {limit:G12} uses up: ")
            + $"it's the edge's {(what == "fillet" ? "round" : "chamfer")} as if both faces went on, cut where the part is, so there it touches neither face "
            + $"and meets the faces past their ends at edges, not tangent. "
            + (sampled ? $"A {size} less than the faces' least width keeps them both." : $"A {size} of {limit:G12} or less keeps them both."))
            .WithShapes(edges.Select(static e => (Shape)e));
        return sampled ? warned : warned.WithValue(DiagnosticValue.Limit, limit);
    }

    /// <summary>The failure where ChFi3d's fillet is off its round and the round's cut didn't check out.</summary>
    public static Diagnostic OffRoundFailure(EdgeFillet[] specs, string what = "fillet", string size = "radius") =>
        Diagnostic.Error(FilletDiagnostics.OffRound,
            $"The {what} with a {size} of {specs.Max(static s => s.Radius):G6} on {Edges([.. specs.Select(static s => s.Edge)])} runs into something beside the edge, "
            + "such as a hole, where the algorithm's surface leaves the edge's round, and the round couldn't be cut there in its place.")
            .WithShapes(specs.Select(static s => (Shape)s.Edge));

    /// <summary>The warning on a fillet or chamfer cut through a wall beside its edge.</summary>
    public static Diagnostic ThroughWallWarning(Edge[] edges, double value, string what, string size) =>
        Diagnostic.Warning(FilletDiagnostics.ThroughWall,
            $"The {what} with a {size} of {value:G6} on {Edges(edges)} is wider than a wall beside the edge and cuts through it, opening the part "
            + $"into the space behind: it's the edge's {(what == "fillet" ? "round" : "chamfer")}, cut as if that space came after it. A smaller {size} keeps the wall closed.")
            .WithShapes(edges.Select(static e => (Shape)e));

    // The cuts of convex whole circles between surfaces turned about their axis, no two sharing a face, each contact within its face:
    // short of a known width, or on a plane, inside its outer boundary at eight points round the circle (a hole in it allowed)
    private static Cutter[]? RimCuts(Shape shape, EdgeFillet[] specs)
    {
        if (specs.Length == 0 || shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var faces = new HashSet<Shape>(ShapeHasher.Instance);
        var cuts = new Cutter[specs.Length];
        for (int i = 0; i < specs.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            if (ReadRim(neighbours, specs[i].Edge) is not { IsConvex: true } corner || !faces.Add(corner.One.Face) || !faces.Add(corner.Two.Face))
            {
                return null;
            }
            Circle3D rim = new EdgeCurveAdaptor(specs[i].Edge).Circle();
            double on = specs[i].Radius * corner.ContactPerRadius;
            cuts[i] = new Cutter(corner, on, on, specs[i].Radius, rim);
            foreach ((Side side, bool first) in new[] { (corner.One, true), (corner.Two, false) })
            {
                if (side.Width is { } width ? on > width - side.Tolerance : neighbours.Normal(side.Face) is null || !RimContactWithin(cuts[i], first, rim))
                {
                    return null;
                }
            }
        }
        return cuts;
    }

    private static bool RimContactWithin(in Cutter cut, bool first, in Circle3D rim)
    {
        Face face = first ? cut.Corner.One.Face : cut.Corner.Two.Face;
        var outline = new Kerf.Engine.Construction.Api.MakeFace(new FaceSurfaceAdaptor(face).Plane());
        // The wire as the face's own TShape holds it, which is as the surface runs: a face used reversed (a bar's underside) holds
        // its wire reversed, and that wire on the surface bounds the plane outside it, so every contact would be out
        outline.Add(BrepTools.OuterWire(ShapeCasts.Face(face.Oriented(Orientation.Forward))));
        if (!outline.IsDone)
        {
            return false;
        }
        Face outer = outline.Face();
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        Point3D contact = first ? cut.Contact1(cut.Corner.Start) : cut.Contact2(cut.Corner.Start);
        Vector3D axis = new(rim.Axis.Direction), from = new(rim.Origin, contact);
        double height = from.Dot(axis);
        Vector3D radial = from - axis * height;
        Vector3D across = axis.Cross(radial);
        for (int k = 0; k < 8; k++)
        {
            double angle = k * Math.PI / 4;
            Point3D p = rim.Origin.Translated(axis * height + radial * Math.Cos(angle) + across * Math.Sin(angle));
            var classifier = new Kerf.Engine.Classification.FaceClassifier(outer, p, tolerance);
            if (classifier.State() is not (Containment.In or Containment.On))
            {
                return false;
            }
        }
        return true;
    }

    private static Cutter[]? StraightCuts(Shape shape, IEnumerable<(Edge Edge, (double A, double B) Sizes, double? Radius)> items, Face[]? referenceFaces,
                                          Blocked? blocked = null)
    {
        var parts = items.ToArray();
        if (parts.Length == 0 || shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }

        // Cheap tests first, as every fillet that ChFi3d builds asks: straight edges, apart (no vertex twice)
        var ends = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (var part in parts)
        {
            if (Tool.Degenerated(part.Edge) || new EdgeCurveAdaptor(part.Edge).GetType() != CurveKind.Line)
            {
                return null;
            }
            foreach (Vertex vertex in part.Edge.AllVertices())
            {
                if (!ends.Add(vertex))
                {
                    return null;
                }
            }
        }
        var neighbours = new Neighbours(shape);
        var cuts = new Cutter[parts.Length];
        bool pastBoth = false, failed = false;
        for (int i = 0; i < parts.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            if (Read(neighbours, parts[i].Edge) is not { IsConvex: true } corner)
            {
                failed = true;
                continue;
            }
            // Ends not square: not the cut's, but its sides are still asked, so an edge past both says so, not a lost feature (SCP
            // review 3's R3-3)
            bool square = EndsSquare(neighbours, corner);
            failed |= !square;
            double on1, on2;
            if (parts[i].Radius is { } r)
            {
                on1 = on2 = r * corner.ContactPerRadius;
            }
            else
            {
                bool referenceIsOne = referenceFaces is null || corner.One.Face.IsSame(referenceFaces[i]);
                on1 = referenceIsOne ? parts[i].Sizes.A : parts[i].Sizes.B;
                on2 = referenceIsOne ? parts[i].Sizes.B : parts[i].Sizes.A;
            }
            cuts[i] = new Cutter(corner, on1, on2, parts[i].Radius);
            var past1 = new PastEnd();
            var past2 = new PastEnd();
            // Both sides asked, so an edge past both is found whatever fails beside it
            bool within1 = ContactWithin(cuts[i], true, shape, blocked, past1), within2 = ContactWithin(cuts[i], false, shape, blocked, past2);
            if (past1.Width is not null && past2.Width is not null && past1.Overlaps(past2, Math.Max(corner.One.Tolerance, corner.Two.Tolerance)))
            {
                pastBoth = true;
            }
            if (!within1 || !within2 || !square)
            {
                failed = true;
                continue;
            }

            // Past a face's end: its least width where it's past is what fits. A face whose far edge is straight along the edge has
            // its width known (Judge's): that's what fits, a limit. Past both faces' ends, each on its own stretches of the edge, apart,
            // the cut is as past one at each place along it, the narrower face's width what fits (decision 93504, placeholder: FF
            // round 12's N3, refused before as past both)
            double? least = null;
            bool exact = true;
            foreach ((PastEnd p, Side side) in new[] { (past1, corner.One), (past2, corner.Two) })
            {
                if (p.Width is { } found)
                {
                    least = Math.Min(least ?? double.PositiveInfinity, side.Width ?? found);
                    exact &= side.Width is not null;
                }
            }
            if (least is { } width)
            {
                cuts[i] = cuts[i] with { PastWidth = width, PastExact = exact };
            }

            // Past both faces' ends at the same place: not cut (it touches neither face there, so the cut is only a cut across the
            // part), but kept for ChFi3d's own result to be held to (PastBothAccepted)
            if (past1.Width is not null && past2.Width is not null && past1.Overlaps(past2, Math.Max(corner.One.Tolerance, corner.Two.Tolerance)))
            {
                cuts[i] = cuts[i] with { PastBoth = true };
            }
        }

        // An edge the cut can't take leaves no cut known for the edges together, but one past both is said all the same, with no
        // cuts to hold ChFi3d to (so refused), whatever the edges' order: every edge is asked (SCP review 2's F3: a past-both edge
        // before a failing one was read as past both, after it as a lost feature; decision 93506, placeholder). A shelf is said
        // only with the cuts it shapes
        if (failed || pastBoth)
        {
            if (blocked is not null)
            {
                blocked.PastBoth = pastBoth;
                blocked.PastBothCuts = failed ? null : cuts;
                blocked.Shelf &= !failed;
            }
            return null;
        }
        return cuts;
    }

    // The cuts of edges a size runs past the end of a face beside (decision 3183): convex straight edges between
    // planes with square ends, or whole circles between surfaces turned about their axis, no two sharing a face or a vertex. Each
    // side is either within its face (its width known and not reached, or, on a straight edge, its contact line inside the face's
    // outer boundary), or past its width where the face ends at a convex edge, the next face turning away from it. Null if any
    // isn't, if one is at its limit (1847's and 1905's own constructions), if one runs past both its faces, or if none runs past
    private static Cutter[]? OverflowCuts(Shape shape, IEnumerable<(Edge Edge, (double A, double B) Sizes, double? Radius)> items, Face[]? referenceFaces)
    {
        var parts = items.ToArray();
        if (parts.Length == 0 || shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var cuts = new Cutter[parts.Length];
        var taken = new HashSet<Shape>(ShapeHasher.Instance);
        bool past = false;
        for (int i = 0; i < parts.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            Edge edge = parts[i].Edge;
            Corner corner;
            Circle3D? rim = null;
            if (Read(neighbours, edge) is { IsConvex: true } straight && EndsSquare(neighbours, straight))
            {
                corner = straight;
            }
            else if (ReadRim(neighbours, edge) is { IsConvex: true } round)
            {
                corner = round;
                rim = new EdgeCurveAdaptor(edge).Circle();
            }
            else
            {
                return null;
            }

            // Apart: the tools would meet over a face two of them share, where "as if the face went on" says nothing of which is cut
            if (!taken.Add(corner.One.Face) || !taken.Add(corner.Two.Face) || edge.AllVertices().Any(v => !taken.Add(v)))
            {
                return null;
            }
            double on1, on2;
            if (parts[i].Radius is { } r)
            {
                on1 = on2 = r * corner.ContactPerRadius;
            }
            else
            {
                bool referenceIsOne = referenceFaces is null || corner.One.Face.IsSame(referenceFaces[i]);
                on1 = referenceIsOne ? parts[i].Sizes.A : parts[i].Sizes.B;
                on2 = referenceIsOne ? parts[i].Sizes.B : parts[i].Sizes.A;
            }
            cuts[i] = new Cutter(corner, on1, on2, parts[i].Radius, rim);
            int over = 0;
            foreach ((Side side, bool first) in new[] { (corner.One, true), (corner.Two, false) })
            {
                double on = first ? on1 : on2;
                if (side.Width is { } width)
                {
                    if (on > width + side.Tolerance)
                    {
                        if (!TurnsAway(neighbours, corner, side, rim))
                        {
                            return null;
                        }
                        past = true;
                        over++;
                    }
                    else if (on >= width - side.Tolerance)
                    {
                        return null;
                    }
                }
                else if (rim is not null || !ContactWithin(cuts[i], first))
                {
                    return null;
                }
            }

            if (over > 0)
            {
                cuts[i] = cuts[i] with { Past = true };
            }

            // Past both faces' ends at one place the blend would touch neither face there: nothing of the edge's round is left beside
            // the part, only a cut across it, so that's refused with what fits, as 1898 says (a cube's edge above its side). But where
            // the faces are past their ends only on stretches of the edge (strips: an arm narrowed by a notch), apart, each place is
            // past one face at most, and that's cut as past one (decision 93504, placeholder: FF round 12's N3). A face of four sides
            // with its far edge along the edge is past along the whole edge. Asked only where this refused before
            if (over == 2)
            {
                if (rim is not null || !corner.One.Strip || !corner.Two.Strip)
                {
                    return null;
                }
                var past1 = new PastEnd();
                var past2 = new PastEnd();
                if (!ContactWithin(cuts[i], true, shape, null, past1) || !ContactWithin(cuts[i], false, shape, null, past2)
                    || past1.Width is null || past2.Width is null || past1.Overlaps(past2, Math.Max(corner.One.Tolerance, corner.Two.Tolerance)))
                {
                    return null;
                }
            }
        }
        return past ? cuts : null;
    }

    // Whether the face beside a corner ends, across its width, at a convex edge: the next face's outward normal has a part along
    // the way the face runs into itself from the corner, so the face carried on would run out of the part, not into it. On a rim,
    // in its section through the corner's point
    private static bool TurnsAway(Neighbours neighbours, in Corner corner, in Side side, Circle3D? rim)
    {
        if (side.Opposite.IsDefault)
        {
            return false;
        }
        Face face = side.Face;
        Face[] beyond = [.. neighbours.Faces(side.Opposite).Where(f => !f.IsSame(face))];
        if (beyond.Length != 1)
        {
            return false;
        }
        Direction3D? next;
        if (rim is not { } circle)
        {
            next = neighbours.Normal(beyond[0]);
        }
        else
        {
            var far = new EdgeCurveAdaptor(side.Opposite);
            if (far.GetType() != CurveKind.Circle)
            {
                return false;
            }
            Circle3D farCircle = far.Circle();
            Vector3D radial = new Vector3D(circle.Origin, corner.Start) * (1 / circle.Radius);
            next = RimNormal(neighbours, beyond[0], farCircle, farCircle.Origin.Translated(radial * farCircle.Radius));
        }
        return next is { } normal && normal.Dot(side.Inward) > 1e-9;
    }

    // Whether each contact line lies within its face's outer boundary, a hole in it or not, at eleven points along the edge, its ends just inside: where it
    // runs past the face's far edge onto the next face (one ChFi3d calls tangent, decision 1899), the ball touches that face and
    // ChFi3d's surface is right though it isn't the cylinder, and cutting the corner as if the face went on would be wrong
    // The same for one side: the first face's, or the second's. Given the shape, a contact off the face is taken where nothing of
    // the shape lies under it as deep as the corner's region reaches (review 2's S2): a hole breaking out through the face's
    // outline, a notch, as a hole within it is. The tangent next face of 1899 lies just under the contact, and a step down or up
    // within that depth does too, so those are still out (decision 3194). A contact the outline doesn't come back round
    // beyond, on the way on from the edge, is past the face's end, not over a notch, whatever the far edge's shape: with nothing
    // under it, it's taken, and the least width where it leaves is kept in past, for 3183's warning (decision 3197)
    private static bool ContactWithin(in Cutter cut, bool first, Shape? shape = null, Blocked? blocked = null, PastEnd? past = null)
    {
        Face face = first ? cut.Corner.One.Face : cut.Corner.Two.Face;
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() != SurfaceKind.Plane)
        {
            return false;
        }
        var outline = new Kerf.Engine.Construction.Api.MakeFace(surface.Plane());
        // The wire as the face's own TShape holds it, which is as the surface runs: a face used reversed (a bar's underside) holds
        // its wire reversed, and that wire on the surface bounds the plane outside it, so every contact would be out
        outline.Add(BrepTools.OuterWire(ShapeCasts.Face(face.Oriented(Orientation.Forward))));
        if (!outline.IsDone)
        {
            return false;
        }
        Face outer = outline.Face();
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        Neighbours? neighbours = null;
        double on = first ? cut.On1 : cut.On2;

        // Onto a face tangent to this one across an edge of its outline, within the corner's reach where the contact is off the face,
        // the face chain goes on and "as if the face went on" isn't the answer (3197), and a chamfer by an angle there is 3200's
        // refusal: out, by 3200's own test, so the cut never stands in where that refuses (review 6's B1). A hole's rounded rim, an
        // inner wire, is a hole within the face here, as 3194 has it
        if (shape is not null && OffFaceWidth(shape.Value, cut.Corner.Edge, face, on, ref neighbours, outerOnly: true) is not null)
        {
            return false;
        }

        // Where the contact line is off the outline, exactly (review 6's B1): the line, from just inside the edge's ends, against each
        // outline edge's curve on the plane; each piece between where it crosses is in or off as its middle is
        double inset = Math.Min(cut.Corner.Length / 20, Math.Max(10 * tolerance, cut.Corner.Length * 1e-6));
        // Each off piece is split further where what lies beyond it or under it can change (review 7's B2; design in 3197, round 10),
        // and each part decided at its middle, the void under it over its whole length
        var asked = new List<(double A, double B)>();
        List<double>? splits = null;
        foreach ((double a, double b) in ContactPieces(outer, surface.Plane(), cut, first, inset, tolerance))
        {
            Point3D middle = ContactAt(cut, first, (a + b) / 2);
            if (new Kerf.Engine.Classification.FaceClassifier(outer, middle, tolerance).State() is Containment.In or Containment.On)
            {
                continue;
            }
            splits ??= shape is null ? [] : Turnings(outer, cut.Corner.Start, cut.Corner.Along);
            double lo = a;
            foreach (double t in splits.Where(t => t > a + tolerance && t < b - tolerance).Order())
            {
                asked.Add((lo, t));
                lo = t;
            }
            asked.Add((lo, b));
        }
        // First what lies beyond each part (cheap), as far as the first part that would end the check without asking what's under
        // it; then what's under those parts, all in one Boolean (review 8's B2); then each part as before, in order
        if (asked.Count > 0 && shape is null)
        {
            return false;
        }
        Direction3D inward = first ? cut.Corner.One.Inward : cut.Corner.Two.Inward;
        var rays = asked.Count == 0 ? null : new Outline(outer, surface.Plane(), cut.Corner.Start, cut.Corner.Along);
        var notches = new bool[asked.Count];
        var exits = new List<Edge>();
        int reached = asked.Count;
        for (int k = 0; k < asked.Count; k++)
        {
            notches[k] = ReEnters(rays!, ContactAt(cut, first, (asked[k].A + asked[k].B) / 2), inward, tolerance);
            if (!notches[k] && past is null)
            {
                reached = k;
                break;
            }
        }
        bool[] voids = reached == 0 ? [] : VoidUnderPieces(shape!.Value, cut, first, asked.Take(reached).ToList(), Math.Max(cut.On1, cut.On2), tolerance);
        for (int k = 0; k < asked.Count; k++)
        {
            bool notch = notches[k];
            if (k == reached)
            {
                return false;
            }
            if (!voids[k])
            {
                if (!notch)
                {
                    // The next face of 1899, tangent, or a step within the corner's depth: out, as before
                    return false;
                }
                // Something of the part under a notch the contact crosses, within the corner's depth (a shelf, a blind notch's floor):
                // ChFi3d's patch there isn't the round (review 3's S1). The cut is the answer all the same where nothing of the part
                // stands proud of the two faces' planes over the corner (decision 93505, placeholder): the faces beside the edge are
                // planes along it, so the round of the edge as if they went on is one, and the part less the tools is that round of
                // the plain wedge less what the notch took from it, whatever lies under the contact (rounding and notching commute
                // there, as for a hole). So it's taken where the caller holds the cut to 3186's test (InsideCorners) and fails
                // off-round if that finds material proud (Blocked.Shelf); without a caller that does, out, as before
                if (blocked is null)
                {
                    return false;
                }
                blocked.Shelf = true;
                continue;
            }
            if (!notch)
            {
                // Where the way in leaves the face: across onto a face ChFi3d takes as tangent (1899), the face chain goes on, and a
                // chamfer's distance is measured along it (3199), not as if the face went on: out, as before. The width is the least
                // at the part's middle and just inside its ends: along a straight exit edge, which the part keeps (3197), the least
                // over it (review 8's N1)
                (double from, double to) = asked[k];
                double end = Math.Min((to - from) / 4, 10 * tolerance);
                double? least = null;
                foreach (double place in new[] { (from + to) / 2, from + end, to - end })
                {
                    Point3D along = cut.Corner.Start.Translated(new Vector3D(cut.Corner.Along) * place);
                    if (FirstCrossing(rays!, along, inward, tolerance, out Edge exit) is not { } width || exit.IsDefault)
                    {
                        return false;
                    }
                    if (!exits.Any(e => e.IsSame(exit)))
                    {
                        neighbours ??= new Neighbours(shape!.Value);
                        Face[] beyond = [.. neighbours.Faces(exit).Where(f => !f.IsSame(face))];
                        if (beyond.Length != 1 || Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(exit, face, beyond[0]))
                        {
                            return false;
                        }
                        exits.Add(exit);
                    }
                    least = Math.Min(least ?? double.PositiveInfinity, width);
                }
                past!.Width = Math.Min(past.Width ?? double.PositiveInfinity, least!.Value);
                past.Stretches.Add(asked[k]);
            }
        }
        return true;
    }

    // Where a contact runs past its face's end: the least width of the face, from the edge, where the contacts checked leave it, and
    // the stretches along the edge (from its start) where it's past (decision 93504, placeholder: past both faces is where these
    // overlap, not both somewhere along the edge)
    private sealed class PastEnd
    {
        public double? Width { get; set; }

        public List<(double From, double To)> Stretches { get; } = [];

        // Whether this side is past its face's end somewhere the other is too, by more than the tolerance along the edge: the two
        // sides' stretches are each split exactly where the contact line crosses its face's outline or what lies beyond it can change
        // (ContactPieces, Turnings), so this is one intersection of intervals
        public bool Overlaps(PastEnd other, double tolerance) =>
            Stretches.Any(a => other.Stretches.Any(b => Math.Min(a.To, b.To) - Math.Max(a.From, b.From) > tolerance));
    }

    // What stopped or shaped the cuts, for their callers
    private sealed class Blocked
    {
        // Set where a contact crosses a notch with something of the part under it within the corner's depth, taken by the cut
        // (decision 93505, placeholder): the cut is right only where nothing stands proud of the faces' planes, so a cut its
        // tools find something outside the corners for fails off-round there, not falling through to ChFi3d's patch (3186's way)
        public bool Shelf { get; set; }

        // Set where a size runs past both faces' ends at the same place along an edge (decision 93504, placeholder: built only where
        // ChFi3d's own result is proved the round as if both went on, else refused)
        public bool PastBoth { get; set; }

        // The cuts there, past both as well, for ChFi3d's result to be held to (PastBothAccepted)
        public Cutter[]? PastBothCuts { get; set; }
    }

    // The places along the edge (from its start) where a ray in the face's plane along the way in, moved along the edge, can begin or
    // stop meeting the outline: each outline vertex's place, and where a curved outline edge turns back along the edge (its tangent
    // along the way in). Conics exactly; other curves where the turning's sign changes between 64 points, then halved
    private static List<double> Turnings(Face outer, in Point3D start, Direction3D along)
    {
        var places = new List<double>();
        var a = new Vector3D(along);
        Point3D origin = start;
        double Place(in Point3D p) => new Vector3D(origin, p).Dot(a);
        foreach (Vertex vertex in outer.AllVertices())
        {
            places.Add(Place(Tool.Pnt(vertex)));
        }
        for (var edges = new Explorer(outer, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double t0 = curve.FirstParameter(), t1 = curve.LastParameter();
            switch (curve.GetType())
            {
                case CurveKind.Line:
                    break;
                case CurveKind.Circle or CurveKind.Ellipse:
                {
                    // The place is c + p cos θ + q sin θ; it turns at θ = atan2(q, p) and that plus π
                    (Vector3D x, Vector3D y) = curve.GetType() == CurveKind.Circle
                        ? (new Vector3D(curve.Circle().XAxis.Direction) * curve.Circle().Radius, new Vector3D(curve.Circle().YAxis.Direction) * curve.Circle().Radius)
                        : (new Vector3D(curve.Ellipse().XAxis.Direction) * curve.Ellipse().MajorRadius, new Vector3D(curve.Ellipse().YAxis.Direction) * curve.Ellipse().MinorRadius);
                    double phi = Math.Atan2(y.Dot(a), x.Dot(a));
                    foreach (double theta in new[] { phi, phi + Math.PI })
                    {
                        double turned = t0 + ((theta - t0) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
                        if (turned > t0 && turned < t1)
                        {
                            places.Add(Place(curve.Value(turned)));
                        }
                    }
                    break;
                }
                case CurveKind.BezierCurve or CurveKind.BSplineCurve when !curve.IsRational:
                {
                    // On each knot span the slope along the edge is a polynomial of the curve's degree less one: fitted exactly from as
                    // many points, its sign changes are isolated between the roots of its derivatives, and each halved on the slope itself
                    // (review 8's S1). A span the fit doesn't reproduce at its quarter points is sampled as other curves are
                    double Slope(double t) => curve.DN(t, 1).Dot(a);
                    int spans = Math.Max(1, curve.NbIntervals(Continuity.CN));
                    var knots = new Kerf.Engine.NCollection_Array1<double>(1, spans + 1);
                    curve.Intervals(knots, Continuity.CN);
                    int degree = Math.Max(0, curve.Degree() - 1);
                    // Every interior knot too: a turning exactly on one is at both its spans' ends, where neither may see it change
                    // (review 9's B1); a place that isn't a turning is only a harmless extra split
                    for (int span = 2; span <= spans; span++)
                    {
                        if (knots[span] > t0 && knots[span] < t1)
                        {
                            places.Add(Place(curve.Value(knots[span])));
                        }
                    }
                    for (int span = 1; span <= spans; span++)
                    {
                        double lo = Math.Max(t0, knots[span]), hi = Math.Min(t1, knots[span + 1]);
                        if (hi <= lo)
                        {
                            continue;
                        }
                        if (SlopePolynomial(Slope, lo, hi, degree) is { } polynomial)
                        {
                            foreach ((double from, double to) in SignChanges(polynomial))
                            {
                                double at = from == to ? lo + (hi - lo) * from : Halve(Slope, lo + (hi - lo) * from, lo + (hi - lo) * to);
                                places.Add(Place(curve.Value(at)));
                            }
                        }
                        else
                        {
                            SampledTurnings(Slope, lo, hi, 64, t => places.Add(Place(curve.Value(t))));
                        }
                    }
                    break;
                }
                default:
                {
                    // Sampled: a turning pair closer than 1/64 of the range can be missed (3197)
                    SampledTurnings(t => curve.DN(t, 1).Dot(a), t0, t1, 64, t => places.Add(Place(curve.Value(t))));
                    break;
                }
            }
        }
        return places;
    }

    // The slope's sign changes found by sampling it at so many intervals, each halved to the change; a sample where it's exactly
    // zero is taken as a turning (a NURBS circle's extreme on a knot is one: review 9's B1), and the sign carried across it
    private static void SampledTurnings(Func<double, double> slope, double t0, double t1, int count, Action<double> found)
    {
        double previous = slope(t0);
        for (int k = 1; k <= count; k++)
        {
            double lo = t0 + (t1 - t0) * (k - 1) / count, hi = t0 + (t1 - t0) * k / count, next = slope(hi);
            if (next == 0)
            {
                if (k < count)
                {
                    found(hi);
                }
                continue;
            }
            if (previous != 0 && Math.Sign(previous) != Math.Sign(next))
            {
                found(Halve(slope, lo, hi));
            }
            previous = next;
        }
    }

    // Where the slope changes sign between two parameters it has opposite signs at, halved sixty times
    private static double Halve(Func<double, double> slope, double lo, double hi)
    {
        int sign = Math.Sign(slope(lo));
        for (int n = 0; n < 60; n++)
        {
            double mid = (lo + hi) / 2;
            if (Math.Sign(slope(mid)) == sign)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        return (lo + hi) / 2;
    }

    // The slope on a span as a polynomial in s from 0 to 1 (its coefficients, lowest first), fitted at Chebyshev points, or null where
    // the fit misses the slope at the span's quarter points by more than a millionth of its size
    private static double[]? SlopePolynomial(Func<double, double> slope, double lo, double hi, int degree)
    {
        int n = degree + 1;
        var matrix = new double[n, n + 1];
        double size = 0;
        for (int i = 0; i < n; i++)
        {
            double s = n == 1 ? 0.5 : 0.5 - 0.5 * Math.Cos(Math.PI * (2 * i + 1) / (2 * n));
            double value = slope(lo + (hi - lo) * s);
            size = Math.Max(size, Math.Abs(value));
            for (int j = 0; j < n; j++)
            {
                matrix[i, j] = Math.Pow(s, j);
            }
            matrix[i, n] = value;
        }
        for (int c = 0; c < n; c++)
        {
            int pivot = c;
            for (int r = c + 1; r < n; r++)
            {
                if (Math.Abs(matrix[r, c]) > Math.Abs(matrix[pivot, c]))
                {
                    pivot = r;
                }
            }
            if (Math.Abs(matrix[pivot, c]) < 1e-300)
            {
                return null;
            }
            for (int j = 0; j <= n; j++)
            {
                (matrix[c, j], matrix[pivot, j]) = (matrix[pivot, j], matrix[c, j]);
            }
            for (int r = 0; r < n; r++)
            {
                if (r != c)
                {
                    double factor = matrix[r, c] / matrix[c, c];
                    for (int j = c; j <= n; j++)
                    {
                        matrix[r, j] -= factor * matrix[c, j];
                    }
                }
            }
        }
        var coefficients = new double[n];
        for (int i = 0; i < n; i++)
        {
            coefficients[i] = matrix[i, n] / matrix[i, i];
        }
        foreach (double s in new[] { 0.0, 0.25, 0.5, 0.75, 1.0 })
        {
            if (Math.Abs(Evaluate(coefficients, s) - slope(lo + (hi - lo) * s)) > 1e-6 * Math.Max(size, 1e-12))
            {
                return null;
            }
        }
        return coefficients;
    }

    private static double Evaluate(double[] coefficients, double s)
    {
        double value = 0;
        for (int i = coefficients.Length - 1; i >= 0; i--)
        {
            value = value * s + coefficients[i];
        }
        return value;
    }

    // The stretches of 0 to 1 over which a polynomial changes sign, each holding one change: between its derivative's roots it's
    // monotone, so it changes sign at most once in each. Where it's exactly zero at a break between them and the sign differs either
    // side (the last sign not zero carried across), the change is that point, given as a stretch from it to itself (review 9's B1)
    private static List<(double From, double To)> SignChanges(double[] coefficients)
    {
        var changes = new List<(double, double)>();
        var breaks = new List<double> { 0 };
        if (coefficients.Length > 2)
        {
            double[] derivative = [.. Enumerable.Range(1, coefficients.Length - 1).Select(i => i * coefficients[i])];
            foreach ((double from, double to) in SignChanges(derivative))
            {
                breaks.Add(from == to ? from : HalvePolynomial(derivative, from, to));
            }
        }
        breaks.Add(1);
        double carried = 0;
        double? zero = null;
        for (int k = 0; k < breaks.Count; k++)
        {
            double value = Evaluate(coefficients, breaks[k]);
            if (value == 0)
            {
                zero ??= breaks[k];
                continue;
            }
            if (carried != 0 && Math.Sign(carried) != Math.Sign(value))
            {
                changes.Add(zero is { } at ? (at, at) : (breaks[k - 1], breaks[k]));
            }
            carried = value;
            zero = null;
        }
        return changes;
    }

    private static double HalvePolynomial(double[] coefficients, double lo, double hi)
    {
        int sign = Math.Sign(Evaluate(coefficients, lo));
        for (int n = 0; n < 60; n++)
        {
            double mid = (lo + hi) / 2;
            if (Math.Sign(Evaluate(coefficients, mid)) == sign)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        return (lo + hi) / 2;
    }

    private static Point3D ContactAt(in Cutter cut, bool first, double place)
    {
        Point3D along = cut.Corner.Start.Translated(new Vector3D(cut.Corner.Along) * place);
        return first ? cut.Contact1(along) : cut.Contact2(along);
    }

    // The pieces of the contact line, from inset to the edge's length less it, between where it crosses the face's outline: exact,
    // in the plane's parameters, as 3197's ray
    private static List<(double A, double B)> ContactPieces(Face outer, in Plane3D plane, in Cutter cut, bool first, double inset, double tolerance)
    {
        double from = inset, to = cut.Corner.Length - inset;
        var places = new List<double> { from, to };
        if (to - from > tolerance)
        {
            ElSLib.Parameters(plane, ContactAt(cut, first, from), out double u, out double v);
            CoordinateSystem frame = plane.CoordinateSystem;
            var direction = new Direction2D(cut.Corner.Along.Dot(frame.XDirection), cut.Corner.Along.Dot(frame.YDirection));
            var line = new TrimmedCurve2D(new LineCurve2D(new Point2D(u, v), direction), 0, to - from);
            for (var edges = new Explorer(outer, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge edge = ShapeCasts.Edge(edges.Current());
                if (Tool.Degenerated(edge) || Tool.CurveOnSurface(edge, outer, out double f, out double l) is not { } curve)
                {
                    continue;
                }
                var meeting = new CurveCurveIntersection2D(line, new TrimmedCurve2D(curve, f, l), tolerance);
                for (int k = 1; k <= meeting.NbPoints(); k++)
                {
                    Point2D p = meeting.Point(k);
                    places.Add(from + (p.X - u) * direction.X + (p.Y - v) * direction.Y);
                }
                for (int k = 1; k <= meeting.NbSegments(); k++)
                {
                    meeting.Segment(k, out Curve2D onLine, out _);
                    places.Add(from + onLine.FirstParameter);
                    places.Add(from + onLine.LastParameter);
                }
            }
        }
        places = [.. places.Select(t => Math.Clamp(t, from, to)).Order()];
        var pieces = new List<(double, double)>();
        for (int k = 0; k + 1 < places.Count; k++)
        {
            if (places[k + 1] - places[k] > 1e-9 * Math.Max(1, cut.Corner.Length))
            {
                pieces.Add((places[k], places[k + 1]));
            }
        }
        if (pieces.Count == 0)
        {
            pieces.Add((from, to));
        }
        return pieces;
    }

    // Over a notch: the ray on from the contact along the way in meets the outline again (a far side)
    private static bool ReEnters(Outline outline, in Point3D contact, Direction3D inward, double tolerance) =>
        FirstCrossing(outline, contact, inward, tolerance, out _) is not null;

    // A face's outer wire for the rays of ReEnters and FirstCrossing, built once a check: its box, each edge's curve on the plane, and
    // each edge's reach along the corner's edge (from its box's corners: a range that holds the edge's, so filtering by it drops only
    // edges a ray square to the corner's edge can't meet; review 8's B2)
    private sealed class Outline
    {
        public Outline(Face outer, in Plane3D plane, in Point3D origin, Direction3D along)
        {
            Plane = plane;
            Origin = origin;
            Along = along;
            Bounds.Add(outer, ref _box, false);
            for (var edges = new Explorer(outer, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge edge = ShapeCasts.Edge(edges.Current());
                if (Tool.Degenerated(edge) || Tool.CurveOnSurface(edge, outer, out double f, out double l) is not { } curve)
                {
                    continue;
                }
                var edgeBox = new Box();
                Bounds.Add(edge, ref edgeBox, false);
                double low = double.NegativeInfinity, high = double.PositiveInfinity;
                if (!edgeBox.IsVoid)
                {
                    edgeBox.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
                    low = double.PositiveInfinity;
                    high = double.NegativeInfinity;
                    foreach (double x in new[] { x0, x1 })
                    {
                        foreach (double y in new[] { y0, y1 })
                        {
                            foreach (double z in new[] { z0, z1 })
                            {
                                double place = new Vector3D(origin, new Point3D(x, y, z)).Dot(new Vector3D(along));
                                low = Math.Min(low, place);
                                high = Math.Max(high, place);
                            }
                        }
                    }
                }
                Edges.Add((edge, new TrimmedCurve2D(curve, f, l), low, high));
            }
        }

        private Box _box;

        public Box Box => _box;

        public Plane3D Plane { get; }

        public Point3D Origin { get; }

        public Direction3D Along { get; }

        public List<(Edge Edge, TrimmedCurve2D Curve, double Low, double High)> Edges { get; } = [];
    }

    // Where a ray in the face's plane first meets the face's outline past the tolerance from its start, and the outline's edge
    // there; null if it never does. Exact, in the plane's parameters: the ray, as far as the outline's box reaches, against each
    // outline edge's curve on the plane that can reach it
    private static double? FirstCrossing(Outline outline, in Point3D from, Direction3D way, double tolerance, out Edge exit)
    {
        exit = default;
        Box box = outline.Box;
        if (box.IsVoid)
        {
            return null;
        }
        double reach = Math.Sqrt(box.SquareExtent()) + box.Distance(new Box(from, from)) + 1;
        Plane3D plane = outline.Plane;
        ElSLib.Parameters(plane, from, out double u, out double v);
        CoordinateSystem frame = plane.CoordinateSystem;
        var direction = new Direction2D(way.Dot(frame.XDirection), way.Dot(frame.YDirection));
        var start = new Point2D(u, v);
        var ray = new TrimmedCurve2D(new LineCurve2D(start, direction), 0, reach);
        // A ray square to the corner's edge stays at one place along it
        bool square = Math.Abs(way.Dot(outline.Along)) < 1e-12;
        double at = new Vector3D(outline.Origin, from).Dot(new Vector3D(outline.Along));
        double? nearest = null;
        foreach ((Edge edge, TrimmedCurve2D curve, double low, double high) in outline.Edges)
        {
            if (square && (at < low - 10 * tolerance || at > high + 10 * tolerance))
            {
                continue;
            }
            var meeting = new CurveCurveIntersection2D(ray, curve, tolerance);
            for (int k = 1; k <= meeting.NbPoints(); k++)
            {
                Point2D p = meeting.Point(k);
                Consider((p.X - start.X) * direction.X + (p.Y - start.Y) * direction.Y, edge, ref exit);
            }
            for (int k = 1; k <= meeting.NbSegments(); k++)
            {
                meeting.Segment(k, out Curve2D onRay, out _);
                Consider(onRay.FirstParameter, edge, ref exit);
                Consider(onRay.LastParameter, edge, ref exit);
            }
        }
        return nearest;

        void Consider(double t, Edge edge, ref Edge exit)
        {
            if (t > 10 * tolerance && (nearest is null || t < nearest))
            {
                nearest = t;
                exit = edge;
            }
        }
    }

    // The shape less each cut's region, checked (decision 3178): what's taken away is the shape within the tools,
    // found by a second Boolean, and it has to lie inside the corner each tool rounds (between its two faces' planes and its
    // edge's ends: a tool stands out past them, and must cut nothing there), in pieces that each meet an edge cut (3184: a piece
    // apart from them is another part of the shape the tool happened to reach); the result's volume and what's taken away make up
    // the shape's; and the result is valid. A tool that stands out past the faces cuts what lies against them outside the corner, as
    // a pin joined under a bar's face: there the tool flush with the faces is tried (decision 3186)
    private static EngineOutcome? CutThrough(Shape shape, Cutter[] cuts, bool flushToo, out bool opens, out bool outside)
    {
        EngineOutcome? cut = CutWith(shape, cuts, flush: false, out outside, out opens);
        if (cut is null && outside && flushToo)
        {
            cut = CutWith(shape, cuts, flush: true, out _, out opens);
        }
        return cut;
    }

    private static EngineOutcome? CutWith(Shape shape, Cutter[] cuts, bool flush, out bool outside, out bool opens)
    {
        outside = false;
        opens = false;
        Shape[] tools = [.. cuts.Select(c => c.Tool(flush))];
        Shape? result = Boolean(new EngineCut(), shape, tools, out History? made);
        if (result is null || result.Value.AllSolids().Length != 1)
        {
            return null;
        }
        Shape? taken = Boolean(new EngineCommon(), shape, tools, out _);
        if (taken is null)
        {
            return null;
        }
        double takenVolume = taken.Value.AllSolids().Length == 0 ? 0 : Integral.Volume(taken.Value);
        if (!InsideCorners(taken.Value, cuts))
        {
            outside = true;
            return null;
        }
        if (!EachMeetsAnEdge(taken.Value, cuts))
        {
            return null;
        }
        opens = Opens(shape, taken.Value, cuts);
        Shape solid = result.Value.AllSolids()[0];
        EngineOutcome? checkedCut = Checked(shape, solid, made ?? new History(), -takenVolume, null,
                                            [.. cuts.Select(static c => ((Shape)c.Corner.Edge, (Func<Face, bool>)(f => c.IsNewFace(f))))], ownSize: true);

        // Past a face's end (one or both), the cut mustn't take the part's section beside the corner at an end of the edge: refused,
        // saying so (SCP review 3's R3-1 and R3-2: a taper's tail cut off, warned only as past a face's end; decision 93506)
        if (checkedCut is { IsDone: true } ended && !KeepsEnds(ended.Shape(), cuts))
        {
            Diagnostic removes = RemovesEndFailure(cuts);
            return new EngineOutcome(false, static () => default, Failure: removes, MoreFailures: [removes]);
        }
        // Past a face's end whose far edge isn't straight along the edge (Judge's widths are those): 3183's warning, the least width
        // found along the edge as what fits (decision 3197)
        if (checkedCut is { IsDone: true } done && cuts.Where(static c => c.PastWidth is not null).ToArray() is { Length: > 0 } pastCuts)
        {
            bool round = pastCuts[0].Radius is not null;
            Func<Edge[], double, string, string, double, bool, Diagnostic> warning = pastCuts.Any(static c => c.PastBoth) ? PastBothWarning : PastFaceEndWarning;
            Diagnostic warned = warning([.. pastCuts.Select(static c => c.Corner.Edge)],
                                                   pastCuts.Max(static c => c.Radius ?? Math.Max(c.On1, c.On2)), round ? "fillet" : "chamfer",
                                                   round ? "radius" : "length", pastCuts.Min(static c => c.PastWidth!.Value),
                                                   pastCuts.Any(static c => !c.PastExact));
            return done with { Warnings = [.. done.Warnings.IsDefault ? [] : done.Warnings, warned] };
        }
        return checkedCut;
    }

    // Whether every solid of what's taken away has one of the cut edges on it, at a quarter, half or three quarters of its length (a
    // rim at its start and halfway round): a tool that reaches across a gap to another part of the shape takes a piece of it apart
    private static bool EachMeetsAnEdge(Shape taken, Cutter[] cuts)
    {
        Point3D[] points = [.. cuts.SelectMany(static c => c.Rim is { } rim
            ? new[] { c.Corner.Start, rim.Origin.Translated(new Vector3D(c.Corner.Start, rim.Origin)) }
            : [.. Enumerable.Range(1, 3).Select(k => c.Corner.Start.Translated(new Vector3D(c.Corner.Along) * (c.Corner.Length * k / 4)))])];
        foreach (Shape solid in taken.AllSolids())
        {
            Cancellation.ThrowIfRequested();
            var classifier = new Kerf.Engine.Classification.SolidClassifier(solid);
            bool meets = false;
            foreach (Point3D p in points)
            {
                classifier.Perform(p, Math.Max(Tolerance, 10 * Precision.Confusion()));
                if (classifier.State() != Containment.Out)
                {
                    meets = true;
                    break;
                }
            }
            if (!meets)
            {
                return false;
            }
        }
        return true;
    }

    // Whether what's taken away has a face on a surface other than a tool's own, a face beside an edge cut or at its ends, a face
    // past the end of one it runs past, or a face round a hole in a face beside it (a face sharing an edge of that face's inner
    // wires): the cut has broken through a wall into a space behind it (decision 3185). The input's faces are known by
    // their surfaces, as the Boolean's pieces of them keep them; a tool's, by its plane or its round
    private static bool Opens(Shape shape, Shape taken, Cutter[] cuts)
    {
        var neighbours = new Neighbours(shape);
        var known = new HashSet<Surface>(ReferenceEqualityComparer.Instance);
        var planes = new List<Plane3D>();
        void Know(Face face)
        {
            if (Tool.Surface(face, out _) is { } surface)
            {
                known.Add(surface);
            }
            if (neighbours.Normal(face) is not null)
            {
                planes.Add(new FaceSurfaceAdaptor(face).Plane());
            }
        }
        foreach (Cutter cut in cuts)
        {
            foreach (Side side in new[] { cut.Corner.One, cut.Corner.Two })
            {
                Know(side.Face);
                if (!side.Opposite.IsDefault && side.Width is { } width && cut.ContactOn(side.Face) > width + side.Tolerance)
                {
                    foreach (Face next in neighbours.Faces(side.Opposite))
                    {
                        Know(next);
                    }
                }
                Wire outer = BrepTools.OuterWire(side.Face);
                for (var wires = new Explorer(side.Face, ShapeKind.Wire); wires.More(); wires.Next())
                {
                    // The outline's own neighbours, other than past the far edge (above): the wall of a hole breaking out through it, as
                    // the cut takes where nothing lies under a contact off the face (decision 3194)
                    if (wires.Current().IsSame(outer))
                    {
                        for (var edges = new Explorer(wires.Current(), ShapeKind.Edge); edges.More(); edges.Next())
                        {
                            Edge rimEdge = ShapeCasts.Edge(edges.Current());
                            if (!side.Opposite.IsDefault && rimEdge.IsSame(side.Opposite))
                            {
                                continue;
                            }
                            foreach (Face next in neighbours.Faces(rimEdge))
                            {
                                Know(next);
                            }
                        }
                        continue;
                    }
                    for (var edges = new Explorer(wires.Current(), ShapeKind.Edge); edges.More(); edges.Next())
                    {
                        foreach (Face round in neighbours.Faces(ShapeCasts.Edge(edges.Current())))
                        {
                            Know(round);

                            // And the faces beside a hole's own, as a blind hole's floor: one step, as a through hole's far end joins
                            // the rest of the part
                            if (!round.IsSame(side.Face))
                            {
                                foreach (Edge edge in neighbours.Edges(round))
                                {
                                    foreach (Face next in neighbours.Faces(edge))
                                    {
                                        Know(next);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            foreach (Vertex end in cut.Corner.Edge.AllVertices())
            {
                foreach (Face face in neighbours.Faces(end))
                {
                    Know(face);
                }
            }
        }
        foreach (Face face in taken.AllFaces())
        {
            if (Tool.Surface(face, out _) is { } surface && known.Contains(surface))
            {
                continue;
            }
            if (cuts.Any(c => c.IsNewFace(face)) || OnPlane(face, planes))
            {
                continue;
            }
            return true;
        }
        return false;
    }

    // Whether a face lies in one of the planes, to the shape's tolerance
    private static bool OnPlane(Face face, List<Plane3D> planes)
    {
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() != SurfaceKind.Plane)
        {
            return false;
        }
        Plane3D plane = surface.Plane();
        Direction3D normal = plane.CoordinateSystem.ZDirection;
        return planes.Any(other => Math.Abs(Math.Abs(normal.Dot(other.CoordinateSystem.ZDirection)) - 1) <= 1e-9
                                   && other.DistanceTo(plane.CoordinateSystem.Origin) <= Tolerance);
    }

    // Every point of what's taken away, at its vertices and on a grid over each face, within one of the corners: on the inner side
    // of both its faces' planes and between its edge's ends, to the shape's tolerance
    private static bool InsideCorners(Shape taken, Cutter[] cuts)
    {
        double tolerance = Math.Max(Tolerance, 10 * Precision.Confusion());
        foreach (Vertex vertex in taken.AllVertices())
        {
            if (!Inside(Tool.Pnt(vertex), Math.Max(tolerance, 2 * Tool.Tolerance(vertex))))
            {
                return false;
            }
        }
        foreach (Face face in taken.AllFaces())
        {
            Cancellation.ThrowIfRequested();
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            var surface = new FaceSurfaceAdaptor(face);
            double faceTolerance = Math.Max(tolerance, 2 * Tool.Tolerance(face));
            for (int i = 0; i <= 4; i++)
            {
                for (int j = 0; j <= 4; j++)
                {
                    Point2D uv = new(u1 + (u2 - u1) * i / 4, v1 + (v2 - v1) * j / 4);
                    if (!PointInFace(face, uv))
                    {
                        continue;
                    }
                    if (!Inside(surface.Value(uv.X, uv.Y), faceTolerance))
                    {
                        return false;
                    }
                }
            }
        }
        return true;

        bool Inside(in Point3D p, double tol)
        {
            foreach (Cutter cut in cuts)
            {
                Corner c = cut.Corner;
                Point3D q = p;
                if (cut.Rim is { } rim)
                {
                    // Turned about the axis into the section through the corner's point, where its sides' normals are: a rim's corner
                    // is the same all the way round
                    Vector3D axis = new(rim.Axis.Direction), from = new(rim.Origin, p);
                    double height = from.Dot(axis);
                    double across = (from - axis * height).Magnitude;
                    q = rim.Origin.Translated(axis * height + new Vector3D(rim.Origin, c.Start) * (across / rim.Radius));
                }
                else
                {
                    double along = new Vector3D(c.Start, p).Dot(new Vector3D(c.Along));
                    if (along < -tol || along > c.Length + tol)
                    {
                        continue;
                    }
                }
                if (new Vector3D(c.Start, q).Dot(new Vector3D(c.One.Normal)) > tol || new Vector3D(c.Start, q).Dot(new Vector3D(c.Two.Normal)) > tol)
                {
                    continue;
                }
                return true;
            }
            return false;
        }
    }

    // Whether a point of the face's parameters is inside its boundary
    private static bool PointInFace(Face face, in Point2D uv)
    {
        var classifier = new Kerf.Engine.Classification.FaceClassifier(face, uv, Precision.PConfusion());
        return classifier.State() is Containment.In or Containment.On;
    }
}
