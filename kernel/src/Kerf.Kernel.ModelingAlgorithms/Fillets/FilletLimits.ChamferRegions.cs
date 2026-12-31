// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Fillets;

// Chamfers cut as the region they take (lane CRN; decisions 189601 to 189604): what ChFi3d and the constructions before this refuse where a
// chamfer uses up a face beside it, or meets others at a corner of sharp edges whose walls lean differently. Past a face's end it stays refused (189602).
//
// The region. A chamfer on a convex straight edge between two planes takes the wedge between them and its own plane, as far along as
// the edge goes: to the plane of the third face at each end, on the side of it the edge is on. Where two chamfered edges meet, the
// edge between their other faces says how they combine: convex, each takes its wedge as far as the other's far face, and the two
// overlap; concave, they also take, beyond both walls, what is past both their planes: a mitre. Where all three edges of a convex corner are
// chamfered, the triangle across it (CornerPlane) goes too. Every piece is a convex cell, a list of half-spaces. On an arc between a plane
// and a wall turned about its axis it is the same section turned from one end of the arc to the other; a chain of straight edges and arcs that
// run on smoothly is joined where they meet, square to the edges.
//
// The acceptance test is Accepted, all of it in one place.
internal static partial class FilletLimits
{
    // The least sine between an edge and the face it ends at
    private const double LeastEndSine = 1e-3;

    // How many lengths a refusal tries to find the most that fits
    private const int MostTries = 3;

    // On a part of more faces than this, one length is tried
    private const int ManyFaces = 40;

    // A chamfered edge, its lengths on its two faces, and its plane, facing away from the material
    private sealed record Bevel(Cutter Cut, HalfSpace Plane, double Turn = 0)
    {
        public Corner Corner => Cut.Corner;

        // An arc's chamfer: a cone, not a plane
        public bool IsArc => Cut.Rim is not null;

        // Whether a face lies on the chamfer, facing out of what's left
        public bool Holds(Face face, double tolerance) => IsArc ? Cut.IsNewFace(face) : Plane.Holds(face, tolerance);

        public Side Of(int side) => side == 0 ? Corner.One : Corner.Two;

        public double On(int side) => side == 0 ? Cut.On1 : Cut.On2;

        public Point3D ContactAt(int side, double place)
        {
            Point3D at = IsArc ? Corner.Start : Corner.Start.Translated(new Vector3D(Corner.Along) * place); // an arc's section at its start
            return side == 0 ? Cut.Contact1(at) : Cut.Contact2(at);
        }
    }

    // A convex piece of what's taken: the half-spaces it lies in, the chamfers it belongs to, and the convex corners it shares with other pieces
    // Solid: an arc's piece, which isn't a cell of half-spaces
    private sealed record TakenCell(HalfSpace[] Planes, int[] Bevels, List<Shape> SharedAt, Shape Solid = default);

    // The whole of what some chamfers take
    private sealed class TakenRegion
    {
        public required Bevel[] Bevels { get; init; }

        public required List<TakenCell> Cells { get; init; }

        // The pairs that run on smoothly into each other
        public required List<(int One, int Two)> Joints { get; init; }

        // The triangles across corners of three
        public required List<(HalfSpace Plane, Vertex At)> Triangles { get; init; }

        // The walls edges end at, facing the edge, and whose edges those are: a chamfer ended by one has that wall carried on beside it
        public required List<(HalfSpace Plane, int[] Bevels)> Walls { get; init; }

        // Ends at a wall that stops short of the chamfer's far side, where nothing else stands in its way: the wall's plane carried on ends it there. Not a wall square to the edge,
        // whose plane is where the edge ends (87808)
        public List<(Edge Edge, Vertex End, Face Wall, double Most)> CarriedOn { get; } = [];
    }

    /// <summary>The chamfer cut as its region, where the edges are convex and straight between planes, each end a corner of three planar
    /// faces, and the result passes <see cref="Accepted"/>; null otherwise. Only asked where the chamfer has been refused, or goes on past the end of
    /// a face as asked (goesOn, decision 89624).</summary>
    internal static EngineOutcome? ChamferByRegion(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options, bool goesOn = false)
    {
        if (options.Mode != ChamferMode.ByDistances)
        {
            return null;
        }
        if (shape.Type == ShapeKind.Solid)
        {
            return OfOneSolid(shape, specs, referenceFaces, goesOn);
        }

        // Several solids, or one in a compound: each that has a chamfered edge by itself, where they share nothing and nothing is loose beside them
        Solid[] solids = [.. shape.AllSolids()];
        if (shape.Type is not (ShapeKind.Compound or ShapeKind.CompositeSolid) || solids.Sum(static s => s.AllFaces().Length) != shape.AllFaces().Length
            || solids.Sum(static s => s.AllEdges().Length) != shape.AllEdges().Length || solids.Sum(static s => s.AllVertices().Length) != shape.AllVertices().Length)
        {
            return null;
        }
        var became = new Dictionary<Shape, Shape>(ShapeHasher.Instance);
        var history = new History();
        var warnings = new List<Diagnostic>();
        foreach (Solid solid in solids)
        {
            var edges = new HashSet<Shape>(solid.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
            int[] own = [.. Enumerable.Range(0, specs.Length).Where(i => edges.Contains(specs[i].Edge))];
            if (own.Length == 0)
            {
                continue;
            }
            if (OfOneSolid(solid, [.. own.Select(i => specs[i])], [.. own.Select(i => referenceFaces[i])], goesOn) is not { IsDone: true } made)
            {
                return null;
            }
            became[solid] = made.Shape();
            warnings.AddRange(made.Warnings.IsDefault ? [] : made.Warnings);
            history.Merge(made.History, keepsMakers: true);
        }
        if (became.Count == 0)
        {
            return null;
        }
        Shape whole = Rebuilt(shape, became);
        return new EngineOutcome(true, () => whole, history, Warnings: [.. warnings]);
    }

    // A compound, or a composite solid, with some of its solids others
    private static Shape Rebuilt(Shape shape, Dictionary<Shape, Shape> became)
    {
        if (became.TryGetValue(shape, out Shape other))
        {
            return other;
        }
        if (shape.Type is not (ShapeKind.Compound or ShapeKind.CompositeSolid))
        {
            return shape;
        }
        var children = new List<Shape>();
        for (var each = new Iterator(shape); each.More(); each.Next())
        {
            children.Add(Rebuilt(each.Value(), became));
        }
        return shape.Type == ShapeKind.CompositeSolid ? Builder.MakeCompSolid(children) : Builder.MakeCompound(children);
    }

    private static EngineOutcome? OfOneSolid(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, bool goesOn) =>
        Safely(() =>
        {
            if (WithChains(shape, specs, referenceFaces) is not { } chains)
            {
                return null;
            }
            (Shape part, EdgeChamfer[] own, Face[] faces) = (shape, chains.Specs, chains.Faces);

            // Walls that are flat but splines, as a loft makes them, read as planes (189603)
            var flat = FlatSplines.Read(shape, own.Select(static s => s.Edge));
            if (flat is { } read)
            {
                part = read.Shape;
                own = [.. own.Select(s => s with { Edge = ShapeCasts.Edge(read.Of(s.Edge)), ReferenceFace = s.ReferenceFace is { IsDefault: false } face ? ShapeCasts.Face(read.Of(face)) : s.ReferenceFace })];
                faces = [.. faces.Select(f => ShapeCasts.Face(read.Of(f)))];
            }
            if (ReadBevels(part, own, faces) is not { } bevels || TakenBy(bevels.Neighbours, bevels.Bevels) is not { } region
                || CutRegion(part, bevels.Neighbours, region, goesOn) is not { IsDone: true } made)
            {
                return null;
            }
            if (region.CarriedOn.Count > 0)
            {
                made = made with
                {
                    Warnings = [.. region.CarriedOn.Select(c => Diagnostic.Warning(FilletDiagnostics.PastEdgeEnd,
                        $"The chamfer is wider than the wall its edge ends at, at {At(Tool.Pnt(c.End))}: beyond the wall it stops in the wall's plane, carried on. "
                        + $"To end at what stands there it can take up to {c.Most:G4} of the face that stands on.")
                        .WithShapes(Given(c.Edge), Given(c.Wall)))],
                };
            }
            if (flat is { } first)
            {
                first.History.Merge(made.History, keepsMakers: true);
                return made with { History = first.History };
            }
            return made;

            // As the shape given has it, not as its flat splines were read
            Shape Given(Shape part) => flat is { } with && shape.AllFaces().Select(static f => (Shape)f).Concat(shape.AllEdges().Select(static e => (Shape)e)).Where(s => with.Of(s).IsSame(part)).ToArray() is [var own, ..]
                ? own : part;
        });

    /// <summary>What a chamfer comes to where its region doesn't build it, and null where the region isn't asked for. It's asked for where the chamfer was
    /// refused, but not for its work limit or an edge left out; where it was built with an edge shorter than the tolerance, the strip of a face used
    /// up but for a hair; where it runs on past its edge's end into a wall, which the region stops at (87801, 87802); and where it was built with a corner it takes away left standing, which is wrong, so that comes to a refusal (189605).</summary>
    internal static Result<ShapeWithHistory<Shape>>? RegionAsked(Shape shape, EdgeChamfer[] specs, Result<ShapeWithHistory<Shape>> chamfered)
    {
        if (chamfered.IsFailure)
        {
            return chamfered.Diagnostics.Any(static d => d.Code == FilletDiagnostics.WorkLimitReached || d.Code == FilletDiagnostics.NotRounded) ? default(Result<ShapeWithHistory<Shape>>?) : chamfered;
        }
        if (Corners() is { } wrong)
        {
            return Result<ShapeWithHistory<Shape>>.Failure([Diagnostic.Error(FilletDiagnostics.Failed, $"The chamfer couldn't be built: {wrong}.")]);
        }
        if (chamfered.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd))
        {
            return chamfered;
        }
        var known = new HashSet<Shape>(shape.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        return chamfered.Value.Shape.AllEdges().Any(e => !known.Contains(e) && ShortEdge(e, Tolerance)) ? chamfered : default(Result<ShapeWithHistory<Shape>>?);

        // Read outside the operation, so an inexact fit under it is watched here, and isn't the result's to warn of. A result whose corners can't be judged isn't given, as one with a
        // corner left isn't
        string? Corners()
        {
            using InexactFits.Scope fits = InexactFits.WatchIsolated();
            try
            {
                return LeavesCorner(shape, specs, chamfered.Value.Shape) ? "a corner of the part where its edges end was left standing" : null;
            }
            catch (Exception e) when (ExpectedFailures.Is(e))
            {
                return "the corners of the part where its edges end couldn't be checked";
            }
        }
    }

    private static bool ShortEdge(Edge edge, double length) =>
        !Tool.Degenerated(edge) && edge.AllVertices() is [var one, var two] && Tool.Pnt(one).DistanceTo(Tool.Pnt(two)) <= length;

    // Whether a corner of three planar faces that a chamfered edge ends at is still in the result. A corner whose edges are all convex goes with any of
    // them, whatever the size. At another one of the edge's two planes goes from it at least: where the edge runs into a wall, the point may stay on that
    // wall's edge
    private static bool LeavesCorner(Shape shape, EdgeChamfer[] specs, Shape made)
    {
        (Point3D At, Vertex Vertex)[] points = [.. made.AllVertices().Select(static v => (Tool.Pnt(v), v))];
        Neighbours? before = null, after = null;
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Vertex vertex in specs.SelectMany(static s => s.Edge.AllVertices()))
        {
            Point3D at = Tool.Pnt(vertex);
            Vertex[] there = seen.Add(vertex) ? [.. points.Where(p => p.At.DistanceTo(at) <= Tolerance).Select(static p => p.Vertex)] : [];
            if (there.Length == 0)
            {
                continue;
            }
            before ??= new Neighbours(shape);
            if (before.Faces(vertex) is not { Count: 3 } faces || faces.Any(f => before.Normal(f) is null) || before.Edges(vertex).Count(static e => !Tool.Degenerated(e)) != 3)
            {
                continue;
            }

            // Three planes that meet in a point: not where faces in one plane meet at a seam, as in a part fused without simplifying, which takes nothing away
            Vector3D[] normals = [.. faces.Select(f => new Vector3D(before.Normal(f)!.Value))];
            if (Math.Abs(normals[0].Cross(normals[1]).Dot(normals[2])) < 1e-9 || !specs.Any(s => s.Edge.AllVertices().Any(v => v.IsSame(vertex)) && Takes(before, s.Edge)))
            {
                continue;
            }
            after ??= new Neighbours(made);
            bool convex = before.Edges(vertex).All(e => Tool.Degenerated(e) || Read(before, e) is { IsConvex: true });

            // Another solid's corner may be at the same place, and is there as it was
            if (there.Any(v => !shape.AllVertices().Any(w => w.IsSame(v) && !w.IsSame(vertex))
                               && (convex || faces.All(f => after.Faces(v).Any(g => after.Normal(g) is { } normal && normal.Dot(before.Normal(f)!.Value) > 1 - 1e-9)))))
            {
                return true;
            }
        }
        return false;
    }

    // Whether a chamfer of an edge takes anything: not where its two flat faces run on into each other, which ChFi3d passes over
    private static bool Takes(Neighbours neighbours, Edge edge) =>
        neighbours.Faces(edge) is not { Count: 2 } sides || neighbours.Normal(sides[0]) is not { } one || neighbours.Normal(sides[1]) is not { } two
        || new Vector3D(one).Cross(new Vector3D(two)).Magnitude > Math.Sin(Kerf.Engine.Fillets.ChFi3d.SmoothAngle) || new Vector3D(one).Dot(new Vector3D(two)) < 0;

    private static HalfSpace Turned(in HalfSpace plane) => new(plane.Normal * -1, plane.On);

    // The edges asked and those that run on smoothly from them, which a chamfer follows: null where one it runs on to can't be given a length, the lengths
    // of its chain not being one
    private static (EdgeChamfer[] Specs, Face[] Faces)? WithChains(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces)
    {
        var maker = new MakeChamfer(shape);
        foreach (EdgeChamfer spec in specs)
        {
            maker.Add(1, spec.Edge);
        }
        List<EdgeChamfer> all = [.. specs];
        List<Face> faces = [.. referenceFaces];
        for (int contour = 1; contour <= maker.ContourCount; contour++)
        {
            Edge[] chain = [.. Enumerable.Range(1, maker.NbEdges(contour)).Select(k => maker.Edge(contour, k))];
            EdgeChamfer[] own = [.. specs.Where(s => chain.Any(e => e.IsSame(s.Edge)))];
            foreach (Edge edge in chain.Where(e => !specs.Any(s => s.Edge.IsSame(e))))
            {
                if (own.Length == 0 || own.Any(s => s.Angle is not null || (s.SecondDistance ?? s.Distance) != s.Distance || s.Distance != own[0].Distance))
                {
                    return null;
                }
                all.Add(EdgeChamfer.Symmetric(edge, own[0].Distance));
                faces.Add(shape.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge))));
            }
        }
        return ([.. all], [.. faces]);
    }

    private static (Neighbours Neighbours, Bevel[] Bevels)? ReadBevels(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces)
    {
        if (ChamferSizes(shape, specs) is not { } sizes)
        {
            return null;
        }
        Neighbours neighbours = new(shape);
        Neighbours? own = neighbours;
        var corners = new Corner[specs.Length];
        var on = new double[specs.Length, 2];
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        for (int i = 0; i < specs.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            if (!seen.Add(specs[i].Edge) || (Read(neighbours, specs[i].Edge) ?? ReadRim(neighbours, specs[i].Edge, arc: true)) is not { IsConvex: true } corner)
            {
                return null;
            }
            corners[i] = corner;
            if (corner.Length > 0 && (neighbours.Normal(corner.One.Face) is null || neighbours.Normal(corner.Two.Face) is null))
            {
                return null;
            }
            bool referenceIsOne = corner.One.Face.IsSame(referenceFaces[i]);
            (on[i, 0], on[i, 1]) = referenceIsOne ? (sizes[i].Sizes.A, sizes[i].Sizes.B) : (sizes[i].Sizes.B, sizes[i].Sizes.A);
            // Onto a face tangent to this one the faces go on as a chain, and "as if the face went on" isn't the answer (3197, 3200)
            if (OffFaceWidth(shape, corner.Edge, corner.One.Face, on[i, 0], ref own, outerOnly: true) is not null
                || OffFaceWidth(shape, corner.Edge, corner.Two.Face, on[i, 1], ref own, outerOnly: true) is not null)
            {
                return null;
            }
        }
        if (!Snapped(neighbours, corners, on))
        {
            return null;
        }
        var bevels = new Bevel[specs.Length];
        for (int i = 0; i < specs.Length; i++)
        {
            if (corners[i].Length == 0)
            {
                var curve = new EdgeCurveAdaptor(specs[i].Edge);
                Circle3D rim = curve.Circle();
                Vector3D out1 = new Vector3D(rim.Origin, corners[i].Start) * (1 / rim.Radius);
                // Neither contact may reach the axis, where the arc's chamfer closes up
                if (new[] { (corners[i].One, on[i, 0]), (corners[i].Two, on[i, 1]) }.Any(s => rim.Radius + (new Vector3D(s.Item1.Inward).Dot(out1) * s.Item2) <= TooNarrow * Tolerance))
                {
                    return null;
                }
                bevels[i] = new Bevel(new Cutter(corners[i], on[i, 0], on[i, 1], null, rim), default, curve.LastParameter() - curve.FirstParameter());
                continue;
            }
            var cut = new Cutter(corners[i], on[i, 0], on[i, 1], null);
            Point3D p1 = cut.Contact1(corners[i].Start), p2 = cut.Contact2(corners[i].Start);
            Vector3D normal = new Vector3D(corners[i].Along).Cross(new Vector3D(p1, p2));
            if (normal.Magnitude <= 1e-12)
            {
                return null;
            }
            normal *= 1 / normal.Magnitude;
            bevels[i] = new Bevel(cut, new HalfSpace(normal.Dot(new Vector3D(p1, corners[i].Start)) < 0 ? normal * -1 : normal, p1));
        }
        return (neighbours, bevels);
    }

    // How far the corners of a face beside an edge are from the edge, square to it: where a contact on the face can meet its end. Beside an arc, as
    // turned about its axis into the section through its start
    private static IEnumerable<double> Depths(Corner corner, Side side)
    {
        Circle3D? rim = corner.Length > 0 ? null : new EdgeCurveAdaptor(corner.Edge).Circle();
        foreach (Vertex vertex in side.Face.AllVertices())
        {
            Point3D point = Tool.Pnt(vertex);
            if (rim is { } circle)
            {
                Vector3D axis = new(circle.Axis.Direction), from = new(circle.Origin, point);
                double height = from.Dot(axis), across = (from - (axis * height)).Magnitude;
                point = circle.Origin.Translated((axis * height) + (new Vector3D(circle.Origin, corner.Start) * (across / circle.Radius)));
            }
            yield return new Vector3D(corner.Start, point).Dot(new Vector3D(side.Inward));
        }
    }

    /// <summary>The error for one length that was refused past what fits: the most that does, where a contact meets the end of its face or another
    /// chamfer's, which is built here to be sure of it (built), and a thousandth more isn't. Null where that isn't found, or the failure says it already, and
    /// where a try is dear, as a figure isn't worth many times the refusal's own work: several edges aren't looked at, and a part of many faces gets one try. Counted,
    /// not timed, so every machine says the same.</summary>
    internal static Diagnostic? MostByRegion(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options, Result<ShapeWithHistory<Shape>> refused, out EngineOutcome? built)
    {
        built = null;
        double length = specs[0].Distance;
        if (options.Mode != ChamferMode.ByDistances || specs.Any(s => s.Angle is not null || s.Distance != length || (s.SecondDistance ?? length) != length)
            || refused.Diagnostics.Any(static d => d.Code == FilletDiagnostics.TooLarge || d.Code == FilletDiagnostics.ReachesFeature || d.Code == FilletDiagnostics.WorkLimitReached || d.Code == FilletDiagnostics.NotRounded))
        {
            return null;
        }
        EngineOutcome? fits = null;
        Fit? found = Unsaid(() =>
        {
            if (WithChains(shape, specs, referenceFaces) is not { Specs.Length: 1 } chains)
            {
                return null;
            }
            (Shape part, Edge[] edges) = FlatSplines.Read(shape, chains.Specs.Select(static s => s.Edge)) is { } flat
                ? (flat.Shape, [.. chains.Specs.Select(s => ShapeCasts.Edge(flat.Of(s.Edge)))]) : (shape, (Edge[])[.. chains.Specs.Select(static s => s.Edge)]);
            var neighbours = new Neighbours(part);
            Corner[] corners = [.. edges.Select(e => Read(neighbours, e) ?? ReadRim(neighbours, e, arc: true)).OfType<Corner>()];
            double[] meets = [.. corners.SelectMany(c => Depths(c, c.One).Concat(Depths(c, c.Two))).SelectMany(static d => new[] { d, d / 2 })
                                        .Where(d => d > TooNarrow * Tolerance && d < length - Tolerance).OrderDescending()];
            double last = double.PositiveInfinity;
            int tries = 0, allowed = shape.AllFaces().Length > ManyFaces ? 1 : MostTries;
            foreach (double most in meets) // not rounded: a hair past where it meets a corner, ChFi3d may build an arc's chamfer wrong
            {
                Cancellation.ThrowIfRequested();
                if (last - most <= TooNarrow * Tolerance)
                {
                    continue;
                }
                last = most;
                if (Built(most) is { } made)
                {
                    fits = made;
                    return Built(most * 1.001) is not null ? null : new Fit(most, true, false, [.. specs.Select(static s => s.Edge)], Tolerance);
                }
                if (++tries == allowed)
                {
                    return null;
                }
            }
            return null;
        });
        built = found is null ? null : fits;
        return found is { } fit ? TooLarge(fit, specs) : null;

        EngineOutcome? Built(double size) => ChamferByRegion(shape, [.. specs.Select(s => s with { Distance = size, SecondDistance = null })], referenceFaces, options) is { IsDone: true } done ? done : null;
    }

    // Nothing found where the search fails, an expected failure too: it runs outside the operation, and the refusal it adds to stands (decision 3010)
    private static Fit? Unsaid(Func<Fit?> find)
    {
        try
        {
            return find();
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null;
        }
    }

    // A contact within the shape's tolerance of a corner of its face, or of an opposite chamfer's contact, is on it (decisions 1898 and
    // 2523), so that nothing narrower than the tolerance is left or taken. False where one is nearer than TooNarrow tolerances and not
    // on it: too fine for a Boolean to be relied on
    private static bool Snapped(Neighbours neighbours, Corner[] corners, double[,] on)
    {
        for (int i = 0; i < corners.Length; i++)
        {
            for (int side = 0; side < 2; side++)
            {
                Side own = side == 0 ? corners[i].One : corners[i].Two;
                double tolerance = Math.Max(own.Tolerance, Tool.Tolerance(own.Face));
                double? nearest = null;
                foreach (double depth in Depths(corners[i], own))
                {
                    if (nearest is not { } known || Math.Abs(depth - on[i, side]) < Math.Abs(known - on[i, side]))
                    {
                        nearest = depth;
                    }
                }
                if (nearest is not { } at || Math.Abs(at - on[i, side]) > TooNarrow * tolerance)
                {
                    continue;
                }
                if (Math.Abs(at - on[i, side]) > tolerance)
                {
                    return false;
                }
                on[i, side] = at;
            }
        }
        for (int i = 0; i < corners.Length; i++)
        {
            for (int j = i + 1; j < corners.Length; j++)
            {
                for (int a = 0; a < 2; a++)
                {
                    for (int b = 0; b < 2; b++)
                    {
                        Side one = a == 0 ? corners[i].One : corners[i].Two, two = b == 0 ? corners[j].One : corners[j].Two;
                        if (corners[i].Length == 0 || corners[j].Length == 0 || !one.Face.IsSame(two.Face) || one.Inward.Dot(two.Inward) > -1 + 1e-12)
                        {
                            continue;
                        }
                        double width = new Vector3D(corners[i].Start, corners[j].Start).Dot(new Vector3D(one.Inward)), demand = on[i, a] + on[j, b];
                        double tolerance = Math.Max(one.Tolerance, two.Tolerance);
                        if (width <= 0 || Math.Abs(demand - width) > TooNarrow * tolerance)
                        {
                            continue;
                        }
                        if (Math.Abs(demand - width) > tolerance)
                        {
                            return false;
                        }
                        on[i, a] *= width / demand;
                        on[j, b] = width - on[i, a];
                    }
                }
            }
        }
        return true;
    }

    // What the chamfers take, as convex cells; null where a corner isn't one this knows
    private static TakenRegion? TakenBy(Neighbours neighbours, Bevel[] bevels)
    {
        var ends = new List<HalfSpace>[bevels.Length];
        var shared = new List<Shape>[bevels.Length];
        var at = new Dictionary<Shape, List<int>>(ShapeHasher.Instance);
        for (int i = 0; i < bevels.Length; i++)
        {
            (ends[i], shared[i]) = ([], []);
            foreach (Vertex vertex in bevels[i].Corner.Edge.AllVertices())
            {
                (at.TryGetValue(vertex, out List<int>? own) ? own : at[vertex] = []).Add(i);
            }
        }
        var region = new TakenRegion { Bevels = bevels, Cells = [], Joints = [], Triangles = [], Walls = [] };
        foreach ((Shape key, List<int> here) in at)
        {
            Cancellation.ThrowIfRequested();
            Vertex vertex = ShapeCasts.Vertex(key);
            Point3D point = Tool.Pnt(vertex);
            IReadOnlyList<Face> faces = neighbours.Faces(vertex);
            IReadOnlyList<Edge> edges = neighbours.Edges(vertex);
            if (faces.Count != 3 || edges.Count(static e => !Tool.Degenerated(e)) != 3)
            {
                return null;
            }

            // Two that run on smoothly into each other, on one face of both: each ends square to the edges there, and they join
            var away = new Vector3D[here.Count];
            for (int k = 0; k < here.Count; k++)
            {
                away[k] = Leaving(bevels[here[k]].Corner.Edge, vertex);
            }
            if (here.Count == 2 && away[0].Dot(away[1]) < 0 && away[0].Cross(away[1]).Magnitude <= 1e-9)
            {
                ends[here[0]].Add(new HalfSpace(away[0] * -1, point));
                ends[here[1]].Add(new HalfSpace(away[1] * -1, point));
                region.Joints.Add((here[0], here[1]));
                continue;
            }
            if (faces.Any(f => neighbours.Normal(f) is null) && !(here.Count == 1 && bevels[here[0]].IsArc))
            {
                return null;
            }

            // Each edge's own end: the plane of the face there it isn't on, on the side the edge comes from
            var other = new HalfSpace[here.Count];
            var sine = new double[here.Count];
            for (int k = 0; k < here.Count; k++)
            {
                Corner corner = bevels[here[k]].Corner;
                Face[] third = [.. faces.Where(f => !f.IsSame(corner.One.Face) && !f.IsSame(corner.Two.Face))];
                if (third.Length != 1)
                {
                    return null;
                }
                if (neighbours.Normal(third[0]) is not { } normal)
                {
                    return null;
                }
                other[k] = new HalfSpace(new Vector3D(normal), point);
                sine[k] = other[k].Normal.Dot(away[k]);
                if (Math.Abs(sine[k]) < LeastEndSine && !bevels[here[k]].IsArc)
                {
                    return null;
                }
            }
            if (here.Count == 1)
            {
                // The end face's own way out, or a wall the edge runs into (87801): the chamfer stops at its plane either way. An arc's wall has to
                // be square to it; an end that leans away under it is reached by turning on (ArcPiece)
                bool wall = sine[0] > LeastEndSine;
                if (bevels[here[0]].IsArc && wall && Math.Abs(sine[0]) < 1 - 1e-9)
                {
                    return null;
                }
                ends[here[0]].Add(wall ? Turned(other[0]) : other[0]);
                if (wall)
                {
                    region.Walls.Add((other[0], [here[0]]));

                    // A wall narrower than the chamfer is wide: on to the next side of what stands there, or to the face's own end beyond, isn't built here
                    // (87808). Asked of each face: a wall that ends the chamfer's line on one may be passed on the other. Not of an arc, whose wall is square to it and ends it
                    Bevel bevel = bevels[here[0]];
                    double? most = null;
                    bool square = Math.Abs(sine[0]) >= 1 - 1e-9; // square to the edge, its plane is where the edge ends
                    for (int side = 0; side < 2 && !bevel.IsArc; side++)
                    {
                        (int? reached, double passes) = SideReached(neighbours, bevel.Corner.Edge, vertex, bevel.Of(side).Face, Beyond(bevel, side), Tolerance, square);
                        if (reached > 0)
                        {
                            return null;
                        }
                        most = reached is null ? Math.Min(most ?? double.PositiveInfinity, bevel.On(side) - passes) : most;
                    }
                    if (!square && most is { } fits)
                    {
                        region.CarriedOn.Add((bevel.Corner.Edge, vertex, faces.First(f => !f.IsSame(bevel.Corner.One.Face) && !f.IsSame(bevel.Corner.Two.Face)), fits));
                    }
                }
                continue;
            }

            if (here.Any(i => bevels[i].IsArc))
            {
                return null; // a mitre of cones, or of a cone and a plane
            }
            Edge[] free = [.. edges.Where(e => !here.Any(i => bevels[i].Corner.Edge.IsSame(e)))];
            if (here.Count == 2)
            {
                if (free.Length != 1 || Read(neighbours, free[0]) is not { } between)
                {
                    return null;
                }
                for (int k = 0; k < 2; k++)
                {
                    // Convex: the material is behind the other chamfer's far face, and so is the edge; concave: before it
                    if (sine[k] < 0 != between.IsConvex)
                    {
                        return null;
                    }
                    ends[here[k]].Add(between.IsConvex ? other[k] : Turned(other[k]));
                }
                if (between.IsConvex)
                {
                    shared[here[0]].Add(vertex);
                    shared[here[1]].Add(vertex);
                }
                else
                {
                    // The mitre: behind all three faces, beyond both chamfers' planes
                    region.Cells.Add(new TakenCell([.. faces.Select(f => new HalfSpace(new Vector3D(neighbours.Normal(f)!.Value), point)),
                                                    Turned(bevels[here[0]].Plane), Turned(bevels[here[1]].Plane)], [.. here], []));

                    // Where the walls lean differently one chamfer reaches further down than the other, and stops at the other's wall, carried on
                    region.Walls.AddRange(other.Select(w => (w, here.ToArray())));
                }
                continue;
            }

            // All three edges, convex, of one length: with the triangle across the corner
            double length = bevels[here[0]].On(0);
            if (here.Count != 3 || sine.Any(static s => s > 0) || here.Any(i => bevels[i].On(0) != length || bevels[i].On(1) != length)
                || CornerPlane(neighbours, vertex, length) is not { } across)
            {
                return null;
            }
            for (int k = 0; k < 3; k++)
            {
                ends[here[k]].Add(other[k]);
                shared[here[k]].Add(vertex);
            }
            region.Triangles.Add((across, vertex));
            region.Cells.Add(new TakenCell([.. other, Turned(across)], [.. here], [vertex]));
        }
        for (int i = 0; i < bevels.Length; i++)
        {
            Corner corner = bevels[i].Corner;
            if (bevels[i].IsArc)
            {
                if (ArcPiece(bevels[i], ends[i]) is not { } piece)
                {
                    return null;
                }
                region.Cells.Add(new TakenCell([.. ends[i]], [i], shared[i], piece));
                continue;
            }
            region.Cells.Add(new TakenCell([new HalfSpace(new Vector3D(corner.One.Normal), corner.Start), new HalfSpace(new Vector3D(corner.Two.Normal), corner.Start),
                                            Turned(bevels[i].Plane), .. ends[i]], [i], shared[i]));
        }
        return region;
    }

    // How far a point on a face beside a chamfer is past its contact there, from the edge
    private static Func<Point3D, double> Beyond(Bevel bevel, int side)
    {
        Point3D contact = bevel.ContactAt(side, 0);
        Vector3D inward = new(bevel.Of(side).Inward);
        if (bevel.Cut.Rim is not { } rim)
        {
            return p => new Vector3D(contact, p).Dot(inward);
        }
        Vector3D axis = new(rim.Axis.Direction), start = new(rim.Origin, bevel.Corner.Start);
        return p =>
        {
            // Turned about the arc's axis into the section through its start
            Vector3D from = new(rim.Origin, p);
            double height = from.Dot(axis);
            Point3D turned = rim.Origin.Translated((axis * height) + (start * ((from - (axis * height)).Magnitude / start.Magnitude)));
            return new Vector3D(contact, turned).Dot(inward);
        };
    }

    // The unit direction an edge leaves one of its ends by
    private static Vector3D Leaving(Edge edge, Vertex from)
    {
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        bool atFirst = curve.Value(first).DistanceTo(Tool.Pnt(from)) <= curve.Value(last).DistanceTo(Tool.Pnt(from));
        curve.D1(atFirst ? first : last, out _, out Vector3D tangent);
        return tangent * ((atFirst ? 1 : -1) / tangent.Magnitude);
    }

    // The section of an arc's chamfer, the triangle of the edge and its two contacts, turned from one end of the arc to the other, and on from an end
    // whose face leans away under the chamfer till it's past that face's plane, where what is beyond the plane is cut off again; null where the chamfer
    // runs beside the plane and never leaves by it, or the whole goes round to where it began
    private static Shape? ArcPiece(Bevel bevel, List<HalfSpace> ends)
    {
        const double step = Math.PI / 180;
        Point3D at = bevel.Corner.Start;
        Circle3D rim = bevel.Cut.Rim!.Value;
        Point3D[] section = [at, bevel.Cut.Contact1(at), bevel.Cut.Contact2(at)];
        Point3D[] By(double angle) => [.. section.Select(p => p.Rotated(rim.Axis, Angle.FromRadians(angle)))];
        Vector3D Along(double angle) // the way round, at an angle from the arc's start
        {
            Vector3D along = new Vector3D(rim.Axis.Direction).Cross(new Vector3D(rim.Origin, at.Rotated(rim.Axis, Angle.FromRadians(angle))));
            return along * (1 / along.Magnitude);
        }
        double size = rim.Radius + bevel.On(0) + bevel.On(1);
        Vector3D reach = new(3 * size, 3 * size, 3 * size);
        double from = 0, to = bevel.Turn;
        var beyond = new List<Shape>();
        foreach (bool last in new[] { false, true })
        {
            double place = last ? bevel.Turn : 0;
            int way = last ? 1 : -1;
            Point3D[] there = By(place);
            foreach (HalfSpace end in ends.Where(e => Math.Abs(e.Height(there[0])) <= 10 * Tolerance && there.Any(p => e.Height(p) < -Tolerance)).DistinctBy(static e => e.Normal))
            {
                int past = Enumerable.Range(1, 90).FirstOrDefault(k => By(place + (way * k * step)).All(p => end.Height(p) > TooNarrow * Tolerance));

                // Between where the section is all this side of the plane and where it's all past it: across a slot there may be more of the part
                int before = Enumerable.Range(0, 80).FirstOrDefault(k => By(place - (way * k * step)).All(p => end.Height(p) < -TooNarrow * Tolerance));
                if (past == 0 || Polytope.Solid([Turned(end), new HalfSpace(Along(place - (way * before * step)) * -way, rim.Origin), new HalfSpace(Along(place + (way * (past + 0.5) * step)) * way, rim.Origin)],
                                                rim.Origin.Translated(reach * -1), rim.Origin.Translated(reach)) is not { } off)
                {
                    return null;
                }
                beyond.Add(off);
                (from, to) = last ? (from, Math.Max(to, place + (past * step))) : (Math.Min(from, -past * step), to);
            }
        }
        if (to - from >= (2 * Math.PI) - 1e-3 && beyond.Count > 0)
        {
            return null;
        }
        Shape piece = Turning(By(from), rim.Axis, to - from);
        return beyond.Count == 0 ? piece : Boolean(new EngineCut(), piece, beyond, out _) is { } left && left.AllSolids() is [var one] ? one : null;
    }

    private static Shape Turning(Point3D[] section, Axis3D axis, double turn)
    {
        var wire = new MakeWire();
        for (int k = 0; k < 3; k++)
        {
            wire.Add(new MakeEdge(section[(k + 1) % 3], section[(k + 2) % 3]).Edge());
        }
        Direction3D normal = new(new Vector3D(axis.Direction).Cross(new Vector3D(axis.Origin, section[0])));
        return new ApiMakeRevol(new MakeFace(new Plane3D(section[0], normal), wire.Wire()).Face(), axis, turn).Shape();
    }

    // Where a line along a chamfer's edge is in a cell, as places along the edge, or null. The slack is for planes the line runs beside: where it
    // crosses one is exact, as otherwise a plane it meets at a slant would hide more of it than the slack (189602)
    private static (double From, double To)? Along(TakenCell cell, Bevel bevel, int side, double slack)
    {
        Point3D origin = bevel.ContactAt(side, 0);
        Vector3D along = new(bevel.Corner.Along), face = new(bevel.Of(side).Normal);
        double from = double.NegativeInfinity, to = double.PositiveInfinity;
        foreach (HalfSpace plane in cell.Planes)
        {
            double rate = plane.Normal.Dot(along);
            bool beside = Math.Abs(rate) * bevel.Corner.Length < 1e-9;
            double height = plane.Height(origin) - (beside ? slack : 0);
            if (beside)
            {
                // The face's own plane holds the line, whichever way the slack goes
                if (height > 0 && !(plane.Normal.Dot(face) > 1 - 1e-9 && Math.Abs(plane.Height(origin)) <= Math.Abs(slack)))
                {
                    return null;
                }
                continue;
            }
            double place = -height / rate;
            (from, to) = rate > 0 ? (from, Math.Min(to, place)) : (Math.Max(from, place), to);
        }
        return to > from && double.IsFinite(from) && double.IsFinite(to) ? (from, to) : null;
    }

    // The stretches of these less those
    private static List<(double From, double To)> Without(IEnumerable<(double From, double To)> these, IEnumerable<(double From, double To)> those)
    {
        List<(double From, double To)> left = [.. these];
        foreach ((double from, double to) in those)
        {
            left = [.. left.SelectMany(s => new[] { (s.From, To: Math.Min(s.To, from)), (From: Math.Max(s.From, to), s.To) }).Where(static s => s.To > s.From)];
        }
        return left;
    }

    // Where a chamfer should meet one of its faces, or the face's plane past its end: its own cells' reach along its contact line, less what the
    // others take of it
    private static List<(double From, double To)> Contact(TakenRegion region, int bevel, int side, double tolerance)
    {
        var own = new List<(double From, double To)>();
        Face face = region.Bevels[bevel].Of(side).Face;
        foreach (TakenCell cell in region.Cells.Where(c => c.Bevels.Contains(bevel)))
        {
            // A mitre is on the face its two chamfers share, behind the other's wall
            if (cell.Bevels.Length == 2 && cell.Bevels.Any(b => !region.Bevels[b].Corner.One.Face.IsSame(face) && !region.Bevels[b].Corner.Two.Face.IsSame(face)))
            {
                continue;
            }
            if (Along(cell, region.Bevels[bevel], side, tolerance) is { } stretch)
            {
                own = [.. Without(own, [stretch]), stretch];
            }
        }
        return Without(own, region.Cells.Where(c => c.Solid.IsDefault && (!c.Bevels.Contains(bevel) || c.Bevels.Length == 3)).Select(c => Along(c, region.Bevels[bevel], side, -tolerance))
                                        .OfType<(double, double)>());
    }

    // The region's cells as tools, those that touch at corners joined, their faces whole
    private static Shape[]? Tools(TakenRegion region, in Point3D low, in Point3D high)
    {
        int[] group = [.. Enumerable.Range(0, region.Bevels.Length)];
        int Root(int i) => group[i] == i ? i : group[i] = Root(group[i]);
        foreach (TakenCell cell in region.Cells)
        {
            foreach (int i in cell.Bevels)
            {
                group[Root(i)] = Root(cell.Bevels[0]);
            }
        }
        foreach ((int one, int two) in region.Joints)
        {
            group[Root(one)] = Root(two);
        }
        foreach (Shape corner in region.Cells.SelectMany(static c => c.SharedAt))
        {
            int[] there = [.. region.Cells.Where(c => c.SharedAt.Any(v => v.IsSame(corner))).Select(static c => c.Bevels[0])];
            foreach (int i in there)
            {
                group[Root(i)] = Root(there[0]);
            }
        }
        var tools = new List<Shape>();
        foreach (IGrouping<int, TakenCell> together in region.Cells.GroupBy(c => Root(c.Bevels[0])))
        {
            var cells = new List<Shape>();
            foreach (TakenCell cell in together)
            {
                if ((cell.Solid.IsDefault ? Polytope.Solid(cell.Planes, low, high) : cell.Solid) is not { } solid)
                {
                    return null;
                }
                cells.Add(solid);
            }
            if (cells.Count == 1)
            {
                tools.Add(cells[0]);
                continue;
            }
            Shape? joined = Boolean(new EngineFuse(), cells[0], cells.Skip(1), out _, simplify: true);
            if (joined is null || joined.Value.AllSolids().Length == 0)
            {
                return null;
            }
            tools.AddRange(joined.Value.AllSolids().Select(static s => (Shape)s));
        }
        return [.. tools];
    }

    private static EngineOutcome? CutRegion(Shape shape, Neighbours neighbours, TakenRegion region, bool goesOn)
    {
        // Asked before anything is cut: Booleans of pieces that run past the faces are what is slow
        double tolerance = LoosestOf(region);
        if (!goesOn && Enumerable.Range(0, region.Bevels.Length).Any(i => !FitsFaces(region, i, tolerance)))
        {
            return null;
        }

        // Room for every cell: they reach past the shape by no more than the chamfers' own size over their corners' angles
        Point3D[] points = [.. shape.AllVertices().Select(static v => Tool.Pnt(v))];
        Point3D low = new(points.Min(static p => p.X), points.Min(static p => p.Y), points.Min(static p => p.Z));
        Point3D high = new(points.Max(static p => p.X), points.Max(static p => p.Y), points.Max(static p => p.Z));
        double reach = low.DistanceTo(high) + 4 * region.Bevels.Max(static b => Math.Max(b.On(0), b.On(1)));
        (low, high) = (low.Translated(new Vector3D(-reach, -reach, -reach)), high.Translated(new Vector3D(reach, reach, reach)));

        // Two pieces that overlap other than at a corner of their own: chamfers that meet over a face between them, where nothing says which is
        // cut (as 3183). Where they go on past a face's end each takes its own, and what both take is taken once
        (Vector3D Low, Vector3D High)?[] spans = [.. region.Cells.Select(c => Span(c, low, high))];
        for (int i = 0; i < region.Cells.Count && !goesOn; i++)
        {
            Cancellation.ThrowIfRequested();
            for (int j = i + 1; j < region.Cells.Count; j++)
            {
                if (spans[i] is { } a && spans[j] is { } b && (a.Low.X > b.High.X || b.Low.X > a.High.X || a.Low.Y > b.High.Y || b.Low.Y > a.High.Y || a.Low.Z > b.High.Z || b.Low.Z > a.High.Z))
                {
                    continue;
                }
                Cancellation.ThrowIfRequested();
                TakenCell one = region.Cells[i], two = region.Cells[j];
                if (!one.Solid.IsDefault || !two.Solid.IsDefault)
                {
                    if (!one.Solid.IsDefault && !two.Solid.IsDefault && SectionsOverlap(region.Bevels[one.Bevels[0]], region.Bevels[two.Bevels[0]]) is { } sections)
                    {
                        if (sections)
                        {
                            return null;
                        }
                        continue;
                    }
                    if (Overlap(one, two, low, high))
                    {
                        return null;
                    }
                    continue;
                }
                if (!one.SharedAt.Any(v => two.SharedAt.Any(w => w.IsSame(v))) && Polytope.Of([.. one.Planes, .. two.Planes], low, high) is { } both
                    && both.Volume > 2 * Tolerance * both.Area)
                {
                    return null;
                }
            }
        }
        if (Tools(region, low, high) is not { } tools || Boolean(new EngineCut(), shape, tools, out History? made) is not { } cut || cut.AllSolids().Length != 1
            || Boolean(new EngineCommon(), shape, tools, out History? kept) is not { } taken || taken.AllSolids().Length == 0)
        {
            return null;
        }
        return Accepted(shape, neighbours, region, cut.AllSolids()[0], made ?? new History(), taken, kept ?? new History(), goesOn);
    }

    // The box round a cell of half-spaces, from the middle of all; null for an arc's piece
    private static (Vector3D Low, Vector3D High)? Span(TakenCell cell, in Point3D low, in Point3D high)
    {
        if (!cell.Solid.IsDefault || Polytope.Clip(cell.Planes, low, high) is not { Count: > 0 } polygons)
        {
            return null;
        }
        Vector3D[] points = [.. polygons.SelectMany(static p => p.Polygon)];
        return (new Vector3D(points.Min(static p => p.X), points.Min(static p => p.Y), points.Min(static p => p.Z)), new Vector3D(points.Max(static p => p.X), points.Max(static p => p.Y), points.Max(static p => p.Z)));
    }

    // Whether the sections of two arcs' chamfers on one axis overlap, somewhere that both arcs go: told from the triangles, without a Boolean. Null where they
    // aren't on one axis, or overlap but not where the arcs are seen to run beside each other
    private static bool? SectionsOverlap(Bevel one, Bevel two)
    {
        Circle3D rim = one.Cut.Rim!.Value, other = two.Cut.Rim!.Value;
        Vector3D axis = new(rim.Axis.Direction);
        if (axis.Cross(new Vector3D(other.Axis.Direction)).Magnitude > 1e-9 || new Line3D(rim.Axis).DistanceTo(other.Origin) > Tolerance)
        {
            return null;
        }
        (double R, double H)[] Section(Bevel bevel) => [.. new[] { bevel.Corner.Start, bevel.ContactAt(0, 0), bevel.ContactAt(1, 0) }.Select(p =>
        {
            Vector3D from = new(rim.Origin, p);
            double height = from.Dot(axis);
            return ((from - (axis * height)).Magnitude, height);
        })];
        (double R, double H)[] a = Section(one), b = Section(two);
        foreach ((double R, double H)[] sides in new[] { a, b })
        {
            for (int k = 0; k < 3; k++)
            {
                (double R, double H) from = sides[k], to = sides[(k + 1) % 3];
                double length = Math.Sqrt(((to.R - from.R) * (to.R - from.R)) + ((to.H - from.H) * (to.H - from.H)));
                double Off((double R, double H) p) => (((p.R - from.R) * (to.H - from.H)) - ((p.H - from.H) * (to.R - from.R))) / length;
                if (Math.Max(a.Min(Off), b.Min(Off)) > Math.Min(a.Max(Off), b.Max(Off)) - (2 * Tolerance))
                {
                    return false; // a line between them
                }
            }
        }
        return Beside(one, two) || Beside(two, one) ? true : null;

        // Whether the middle of any eighth of an arc is where the other one goes too
        static bool Beside(Bevel arc, Bevel beside)
        {
            Circle3D own = beside.Cut.Rim!.Value;
            Vector3D up = new(own.Axis.Direction), start = new(own.Origin, beside.Corner.Start);
            return Enumerable.Range(0, 8).Any(k =>
            {
                Vector3D at = new(own.Origin, arc.Corner.Start.Rotated(arc.Cut.Rim!.Value.Axis, Angle.FromRadians(arc.Turn * (k + 0.5) / 8)));
                double angle = Math.Atan2(start.Cross(at).Dot(up), start.Dot(at));
                return (angle < 0 ? angle + (2 * Math.PI) : angle) < beside.Turn;
            });
        }
    }

    // Whether two pieces, one or both an arc's, share more than their faces: a Boolean that fails counts as an overlap
    private static bool Overlap(TakenCell one, TakenCell two, in Point3D low, in Point3D high)
    {
        if ((one.Solid.IsDefault ? Polytope.Solid(one.Planes, low, high) : one.Solid) is not { } a || (two.Solid.IsDefault ? Polytope.Solid(two.Planes, low, high) : two.Solid) is not { } b)
        {
            return true;
        }
        var boxes = new Kerf.Engine.Geometry.Bounds.Box[2];
        Kerf.Engine.Measurement.Bounds.Add(a, ref boxes[0]);
        Kerf.Engine.Measurement.Bounds.Add(b, ref boxes[1]);
        if (boxes[0].Distance(boxes[1]) > Tolerance)
        {
            return false;
        }
        return Boolean(new EngineCommon(), a, [b], out _) is not { } common || (common.AllSolids().Length > 0 && Integral.Volume(common) > 2 * Tolerance * Integral.Area(common));
    }

    /// <summary>
    /// The one test of the cut, on the result and not on how it was made; null where any part of it fails:
    /// <list type="number">
    /// <item>Every face the cut made lies on a chamfer's plane, a corner's triangle or a wall its edge ends at, facing out of the material that is
    /// left. A face on the plane of a face beside the edge facing the other way is material the chamfer has cut under: something standing on
    /// the face, or whatever the face runs down to where it ends at a concave edge.</item>
    /// <item>Every chamfer meets both its faces all along its contacts, which haven't closed up. A contact may lie on a face's far edge, but not
    /// past it by more than the tolerance, measured in the face, however the face beyond slants: the half-spaces would build that as if the face
    /// went on, and past what 3183 covers that isn't decided (189602). No chamfer has an edge under ten tolerances long.</item>
    /// <item>Every piece taken away meets a chamfered edge.</item>
    /// <item>The chamfers open no space behind a wall: the faces they border are known by themselves, not by their planes (OpensBehind).</item>
    /// <item>The volume left and the volume taken, by a second Boolean, make up the shape's, and the result is valid (Checked).</item>
    /// </list>
    /// </summary>
    private static EngineOutcome? Accepted(Shape shape, Neighbours neighbours, TakenRegion region, Shape solid, History history, Shape taken, History takenFrom, bool goesOn)
    {
        double tolerance = LoosestOf(region);

        // 1. The faces made
        var kept = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Face face in shape.AllFaces())
        {
            kept.Add(face);
            kept.UnionWith(history.Modified(face));
        }
        var chamfers = new List<Face>[region.Bevels.Length];
        for (int i = 0; i < chamfers.Length; i++)
        {
            chamfers[i] = [];
        }
        var walls = new List<Face>();
        var across = new List<Face>(); // to be triangles across corners
        foreach (Face face in solid.AllFaces())
        {
            if (kept.Contains(face))
            {
                continue;
            }
            bool known = false;
            for (int i = 0; i < chamfers.Length; i++)
            {
                if (Owns(region, i, face, 10 * tolerance))
                {
                    chamfers[i].Add(face);
                    known = true;
                }
            }
            if (!known && region.Walls.Any(w => w.Plane.Holds(face, 10 * tolerance)))
            {
                walls.Add(face);
                known = true;
            }
            if (!known)
            {
                across.Add(face);
            }
        }

        // A triangle is beside its corner's chamfers
        bool Beside(Face face, int i) => chamfers[i].SelectMany(static c => c.AllEdges()).Any(e => face.AllEdges().Any(f => f.IsSame(e)));
        if (across.Any(face => !Enumerable.Range(0, region.Triangles.Count).Any(t => IsAcross(region, t, face, 10 * tolerance)
                                                     && Enumerable.Range(0, region.Bevels.Length).Any(i => region.Bevels[i].Corner.Edge.AllVertices().Any(v => v.IsSame(region.Triangles[t].At)) && Beside(face, i)))))
        {
            return null;
        }

        // A wall carried on is beside a chamfer that ends at it, not one that runs past its own end into the same plane
        if (walls.Any(face => !region.Walls.Any(w => w.Plane.Holds(face, 10 * tolerance)
                                                     && w.Bevels.Any(i => Beside(face, i)))))
        {
            return null;
        }

        // 2. The contacts
        for (int i = 0; i < chamfers.Length; i++)
        {
            if (goesOn ? chamfers[i].Count == 0 : !MeetsFaces(region, i, chamfers, neighbours, tolerance))
            {
                return null;
            }
        }

        if (chamfers.SelectMany(static c => c).SelectMany(static f => f.AllEdges()).Any(static e => ShortEdge(e, TooNarrow * Tolerance)))
        {
            return null;
        }

        // Going on past a face's end, no chamfer may take the whole of a face its edge ends at: that would make the part shorter (3609)
        if (goesOn)
        {
            var left = new HashSet<Shape>(solid.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
            var beside = new HashSet<Shape>(region.Bevels.SelectMany(static b => new Shape[] { b.Corner.One.Face, b.Corner.Two.Face }), ShapeHasher.Instance);
            if (region.Bevels.SelectMany(static b => b.Corner.Edge.AllVertices()).SelectMany(neighbours.Faces).Any(f => !beside.Contains(f) && !left.Contains(f) && !history.Modified(f).Any(left.Contains)))
            {
                return null;
            }
        }

        // 3. The pieces taken
        if (!EachMeets(taken, region.Bevels))
        {
            return null;
        }

        // 4. No way into a space behind a wall (3185 builds that on straight chamfers with square ends, and only there)
        if (OpensBehind(shape, neighbours, region, solid, history, taken, takenFrom, goesOn))
        {
            return null;
        }

        // 5. The volume, once a wall carried on is one face with the wall
        if (walls.Count > 0)
        {
            (solid, History joined) = WithWalls(solid, walls);
            history.Merge(joined, keepsMakers: true);
        }
        var sources = new List<(Shape Source, Func<Face, bool> IsNew)>();
        for (int i = 0; i < region.Bevels.Length; i++)
        {
            int bevel = i;
            sources.Add((region.Bevels[i].Corner.Edge, f => Owns(region, bevel, f, 10 * tolerance)));
        }
        for (int t = 0; t < region.Triangles.Count; t++)
        {
            int triangle = t;
            sources.Add((region.Triangles[t].At, f => IsAcross(region, triangle, f, 10 * tolerance)));
        }
        return Checked(shape, solid, history, -Integral.Volume(taken), null, [.. sources], ownSize: true) is { IsDone: true } done ? done : null;
    }

    // Whether the chamfers break through a wall into a void, a duct or a pocket. The boundary they come in by is the faces beside the edges, those round them and in them, and
    // those at the edges' ends, each known as itself and never by its plane, which another feature may share. Two things are asked:
    //   - in the result, every edge of a face the cut made is shared with another it made or with what's left of a known face: a space whose wall lies on the
    //     chamfer's own plane, or within the tolerance of it, loses nothing to the chamfer but shows here;
    //   - in each solid taken, the part's own faces are known, and one skin with a face beside an edge
    // Going on past a face's end, the chamfer is asked to run over what lies there: a face reached from one beside an edge over an edge that bounds it, where that's in what is
    // taken, counts as beside the edge too, and so on from it, with the holes in it. A void has no such edge, and neither has a face that only an end's hole leads to
    private static bool OpensBehind(Shape shape, Neighbours neighbours, TakenRegion region, Shape solid, History solidFrom, Shape taken, History takenFrom, bool goesOn)
    {
        var sides = new HashSet<Shape>(ShapeHasher.Instance);
        var known = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Corner corner in region.Bevels.Select(static b => b.Corner))
        {
            foreach (Face side in new[] { corner.One.Face, corner.Two.Face })
            {
                if (!sides.Add(side))
                {
                    continue;
                }
                known.Add(side);
                Wire outer = BrepTools.OuterWire(side);
                foreach (Wire wire in side.AllWires())
                {
                    foreach (Face round in wire.AllEdges().SelectMany(Across).Where(f => !f.IsSame(side)))
                    {
                        known.Add(round);
                        if (!wire.IsSame(outer))
                        {
                            // A hole's floor too, one step from its walls (3194), but not what opens out of a wall
                            known.UnionWith(BrepTools.OuterWire(round).AllEdges().SelectMany(Across).Select(static f => (Shape)f));
                        }
                    }
                }
            }
            foreach (Vertex end in corner.Edge.AllVertices())
            {
                // Round the vertex from the two faces, edge by edge: a space may touch it with a corner of its own
                List<Face> there = [corner.One.Face, corner.Two.Face];
                for (int k = 0; k < there.Count; k++)
                {
                    there.AddRange(there[k].AllEdges().Where(e => e.AllVertices().Any(v => v.IsSame(end))).SelectMany(Across).Distinct().Where(f => !there.Exists(g => g.IsSame(f))).ToArray());
                }
                known.UnionWith(there.Select(static f => (Shape)f));
            }
        }
        if (goesOn)
        {
            RunOver();
        }

        Dictionary<Shape, List<Shape>> left = Pieces(solidFrom), from = Pieces(takenFrom);
        var cut = new HashSet<Shape>(solid.AllFaces().Where(f => !left.ContainsKey(f)).SelectMany(static f => f.AllEdges()).Select(static e => (Shape)e), ShapeHasher.Instance);
        if (solid.AllFaces().Any(f => left.TryGetValue(f, out List<Shape>? of) && !of.Any(known.Contains) && f.AllEdges().Any(e => cut.Contains(e))))
        {
            return true;
        }
        foreach (Solid piece in taken.AllSolids())
        {
            List<Face> skin = [.. piece.AllFaces().Where(f => from.ContainsKey(f))];
            if (skin.Any(f => !from[f].Any(known.Contains)))
            {
                return true;
            }
            var reached = new HashSet<Shape>(skin.Where(f => from[f].Any(sides.Contains)).SelectMany(static f => f.AllEdges()).Select(static e => (Shape)e), ShapeHasher.Instance);
            skin.RemoveAll(f => from[f].Any(sides.Contains));
            while (skin.Find(f => f.AllEdges().Any(e => reached.Contains(e))) is { IsDefault: false } next)
            {
                reached.UnionWith(next.AllEdges().Select(static e => (Shape)e));
                skin.Remove(next);
            }
            if (skin.Count > 0)
            {
                return true;
            }
        }
        return false;

        void RunOver()
        {
            var within = new HashSet<Shape>(taken.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
            bool IsTaken(Edge edge) => within.Contains(edge) || takenFrom.Modified(edge).Any(within.Contains);
            var ends = new HashSet<Shape>(region.Bevels.SelectMany(static b => b.Corner.Edge.AllVertices()).SelectMany(v => neighbours.Faces(v)).Select(static f => (Shape)f), ShapeHasher.Instance);
            var next = new Queue<Shape>(sides);
            while (next.TryDequeue(out Shape side))
            {
                Face from = ShapeCasts.Face(side);
                foreach (Edge edge in BrepTools.OuterWire(from).AllEdges().Where(IsTaken))
                {
                    foreach (Face over in Across(edge).Where(f => !ends.Contains(f)))
                    {
                        if (!sides.Add(over))
                        {
                            continue;
                        }
                        known.Add(over);
                        next.Enqueue(over);
                        Wire outer = BrepTools.OuterWire(over);
                        foreach (Edge mouth in over.AllWires().Where(w => !w.IsSame(outer)).SelectMany(static w => w.AllEdges()))
                        {
                            foreach (Face wall in new FaceEdge(neighbours, over, mouth) is { Turn: Over.Convex } ? Across(mouth).Where(f => !f.IsSame(over)) : [])
                            {
                                known.Add(wall);
                                known.UnionWith(BrepTools.OuterWire(wall).AllEdges().SelectMany(Across).Select(static f => (Shape)f));
                            }
                        }
                    }
                }
            }
        }

        // The faces on an edge, but none where more than two share it: a space that touches a face there with an edge of its own isn't what's round it
        IEnumerable<Face> Across(Edge edge) => neighbours.Faces(edge) is { Count: <= 2 } faces ? faces : [];

        // The part's faces that each piece of its boundary comes from
        Dictionary<Shape, List<Shape>> Pieces(History history)
        {
            var pieces = new Dictionary<Shape, List<Shape>>(ShapeHasher.Instance);
            foreach (Face face in shape.AllFaces())
            {
                foreach (Shape piece in history.Modified(face).Append(face))
                {
                    (pieces.TryGetValue(piece, out List<Shape>? of) ? of : pieces[piece] = []).Add(face);
                }
            }
            return pieces;
        }
    }

    // Whether a face is the triangle across one corner: on its plane, and not nearer to another corner whose triangle is in the same plane
    private static bool IsAcross(TakenRegion region, int triangle, Face face, double tolerance)
    {
        (HalfSpace plane, Vertex at) = region.Triangles[triangle];
        if (!plane.Holds(face, tolerance))
        {
            return false;
        }
        Point3D place = Tool.Pnt(face.AllVertices()[0]);
        double near = place.DistanceTo(Tool.Pnt(at));
        return !region.Triangles.Where((t, k) => k != triangle && t.Plane.Holds(face, tolerance)).Any(t => place.DistanceTo(Tool.Pnt(t.At)) < near);
    }

    // Whether a face is a chamfer's: on its plane, and with an edge along one of its contacts, where its own pieces go. Another chamfer, or a step one leaves, may lie in the same
    // plane. Arcs chamfered alike share a cone, as two of one circle do, or one above the other: there the middle of the arc's own
    // section has to be on the face, at some place along its contacts
    private static bool Owns(TakenRegion region, int bevel, Face face, double tolerance)
    {
        Bevel own = region.Bevels[bevel];
        if (own.Holds(face, tolerance) && !own.IsArc)
        {
            // Beside its own edge, or past the end of it where no other chamfer in the plane is beside its own
            bool Beside(Bevel at) => Enumerable.Range(0, 2).Any(side => Met([face], at, side, tolerance).Any(m => Math.Min(m.To, at.Corner.Length) - Math.Max(m.From, 0) > Tolerance));
            return Beside(own) || (Enumerable.Range(0, 2).Any(side =>
            {
                (double From, double To)[] places = [.. region.Cells.Where(c => c.Bevels.Contains(bevel)).Select(c => Along(c, own, side, tolerance)).OfType<(double, double)>()];
                return Met([face], own, side, tolerance).Any(m => places.Any(p => Math.Min(m.To, p.To) - Math.Max(m.From, p.From) > Tolerance));
            }) && !region.Bevels.Where((other, i) => i != bevel && !other.IsArc && other.Holds(face, tolerance)).Any(Beside));
        }
        if (!own.Holds(face, tolerance) || !region.Bevels.Where((other, i) => i != bevel && other.IsArc && other.Holds(face, tolerance)).Any())
        {
            return own.Holds(face, tolerance);
        }
        Circle3D rim = own.Cut.Rim!.Value;
        Vector3D axis = new(rim.Axis.Direction), middle = (new Vector3D(rim.Origin, own.ContactAt(0, 0)) + new Vector3D(rim.Origin, own.ContactAt(1, 0))) * 0.5;
        double height = middle.Dot(axis), radius = (middle - (axis * height)).Magnitude;
        var piece = new SolidClassifier(region.Cells.First(c => !c.Solid.IsDefault && c.Bevels[0] == bevel).Solid);
        var on = new FaceClassifier();
        foreach (Edge edge in face.AllEdges().Where(static e => !Tool.Degenerated(e)))
        {
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), length = curve.LastParameter() - first;
            Point3D[] points = [.. Enumerable.Range(1, 7).Select(k => curve.Value(first + (length * k / 8)))];
            if (!points.All(p => OnContact(own, 0, p, tolerance)) && !points.All(p => OnContact(own, 1, p, tolerance)))
            {
                continue;
            }
            foreach (Point3D point in points)
            {
                Vector3D way = new Vector3D(rim.Origin, point) - (axis * new Vector3D(rim.Origin, point).Dot(axis));
                Point3D there = rim.Origin.Translated((axis * height) + (way * (radius / way.Magnitude)));
                piece.Perform(there, tolerance);
                if (piece.State() == Containment.Out)
                {
                    continue;
                }
                on.Perform(face, there, tolerance);
                if (on.State() != Containment.Out)
                {
                    return true;
                }
            }
        }
        return false;
    }

    // Whether a point is on the circle an arc's chamfer meets one of its faces along
    private static bool OnContact(Bevel arc, int side, in Point3D point, double tolerance)
    {
        Circle3D rim = arc.Cut.Rim!.Value;
        var axis = new Line3D(rim.Axis);
        Point3D contact = arc.ContactAt(side, 0);
        return Math.Abs(axis.DistanceTo(point) - axis.DistanceTo(contact)) <= tolerance && Math.Abs(new Vector3D(contact, point).Dot(new Vector3D(rim.Axis.Direction))) <= tolerance;
    }

    // The loosest tolerance of the faces beside the chamfers' edges
    private static double LoosestOf(TakenRegion region) => region.Bevels.Max(static b => Math.Max(Tolerance, Math.Max(b.Corner.One.Tolerance, b.Corner.Two.Tolerance)));

    // Whether a chamfer's contacts, as they are to be, lie on its faces as they were, to within the tolerance. This is the one place that decides what is done
    // past the end of a face: it refuses. The region itself would build that, as if the face went on; an option to do
    // so is ruled but not built (189602), and would be switched here
    private static bool FitsFaces(TakenRegion region, int i, double tolerance)
    {
        Bevel bevel = region.Bevels[i];
        if (!bevel.IsArc)
        {
            return Enumerable.Range(0, 2).All(side => Contact(region, i, side, tolerance).All(s => OnFace(bevel, side, s, tolerance)));
        }

        // An arc's, at places along it this side of the faces it ends at
        HalfSpace[] ends = region.Cells.First(c => !c.Solid.IsDefault && c.Bevels[0] == i).Planes;
        Axis3D axis = bevel.Cut.Rim!.Value.Axis;
        var classifier = new FaceClassifier();
        for (int side = 0; side < 2; side++)
        {
            for (int k = 0; k <= 16; k++)
            {
                Point3D at = bevel.ContactAt(side, 0).Rotated(axis, Angle.FromRadians(bevel.Turn * k / 16));
                if (ends.Any(e => e.Height(at) > -TooNarrow * tolerance))
                {
                    continue;
                }
                classifier.Perform(bevel.Of(side).Face, at, TooNarrow * tolerance);
                if (classifier.State() == Containment.Out)
                {
                    return false;
                }
            }
        }
        return true;
    }

    // Whether the chamfer made meets both its faces all along its contacts
    private static bool MeetsFaces(TakenRegion region, int i, List<Face>[] chamfers, Neighbours neighbours, double tolerance)
    {
        Bevel bevel = region.Bevels[i];
        if (bevel.IsArc)
        {
            // Arcs that run on into each other may come out as one face
            Edge[] arcs = [.. region.Bevels.Where((b, j) => b.IsArc && chamfers[j].Any(f => chamfers[i].Any(g => g.IsSame(f)))).Select(static b => b.Corner.Edge)];
            return OnContacts(chamfers[i], bevel, arcs, neighbours, 10 * tolerance);
        }
        for (int side = 0; side < 2; side++)
        {
            List<(double From, double To)> asked = Contact(region, i, side, tolerance);
            if (asked.Sum(static s => s.To - s.From) <= TooNarrow * tolerance
                || Without(asked, Met(chamfers[i], bevel, side, 2 * tolerance)).Any(s => s.To - s.From > 2 * tolerance))
            {
                return false;
            }
        }
        return true;
    }

    // Whether a stretch of a contact is on the face it's meant to meet, as it was, to within the tolerance
    private static bool OnFace(Bevel bevel, int side, (double From, double To) stretch, double tolerance)
    {
        var classifier = new FaceClassifier();
        for (int k = 0; k <= 8; k++)
        {
            double inset = Math.Min(tolerance, (stretch.To - stretch.From) / 4);
            classifier.Perform(bevel.Of(side).Face, bevel.ContactAt(side, stretch.From + inset + ((stretch.To - stretch.From - (2 * inset)) * k / 8)), tolerance);
            if (classifier.State() == Containment.Out)
            {
                return false;
            }
        }
        return true;
    }

    // Whether every solid taken has a chamfered edge on it, at a quarter, half or three quarters of its length
    private static bool EachMeets(Shape taken, Bevel[] bevels)
    {
        Point3D[] points = [.. bevels.SelectMany(static b =>
        {
            var curve = new EdgeCurveAdaptor(b.Corner.Edge);
            double first = curve.FirstParameter(), length = curve.LastParameter() - first;
            return Enumerable.Range(1, 3).Select(k => curve.Value(first + (length * k / 4)));
        })];
        foreach (Shape solid in taken.AllSolids())
        {
            Cancellation.ThrowIfRequested();
            var classifier = new SolidClassifier(solid);
            var box = new Kerf.Engine.Geometry.Bounds.Box();
            Kerf.Engine.Measurement.Bounds.Add(solid, ref box);
            if (!points.Any(p =>
                {
                    if (box.IsOut(p))
                    {
                        return false;
                    }
                    classifier.Perform(p, 10 * Tolerance);
                    return classifier.State() != Containment.Out;
                }))
            {
                return false;
            }
        }
        return true;
    }

    // Whether an arc's chamfer is bounded only by its contacts and its ends, with something of each contact: no hole, nothing standing on its
    // faces and no face's end is in it, as past those an arc isn't cut
    private static bool OnContacts(List<Face> chamfer, Bevel bevel, Edge[] arcs, Neighbours neighbours, double tolerance)
    {
        var met = new bool[2];
        Plane3D[] ends = [.. arcs.SelectMany(static a => a.AllVertices()).SelectMany(v => neighbours.Faces(v)).Where(f => !f.IsSame(bevel.Corner.One.Face) && !f.IsSame(bevel.Corner.Two.Face))
                                  .Where(f => neighbours.Normal(f) is not null).Select(static f => new FaceSurfaceAdaptor(f).Plane()),
                              .. arcs.SelectMany(static a => a.AllVertices().Select(v => new Plane3D(Tool.Pnt(v), new Direction3D(Leaving(a, v)))))];
        foreach (Edge edge in chamfer.SelectMany(static f => f.AllEdges()).Where(static e => !Tool.Degenerated(e)))
        {
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), length = curve.LastParameter() - first;
            Point3D[] points = [.. Enumerable.Range(0, 9).Select(k => curve.Value(first + (length * k / 8)))];
            bool on = false;
            for (int side = 0; side < 2; side++)
            {
                if (points.All(p => OnContact(bevel, side, p, tolerance)))
                {
                    met[side] = on = true;
                }
            }
            if (!on && !ends.Any(plane => points.All(p => plane.DistanceTo(p) <= tolerance)))
            {
                return false;
            }
        }
        return met[0] && met[1];
    }

    // The stretches of a chamfer's contact line on one side that its faces have an edge along
    private static List<(double From, double To)> Met(List<Face> chamfer, Bevel bevel, int side, double tolerance)
    {
        var line = new Line3D(bevel.ContactAt(side, 0), bevel.Corner.Along);
        var met = new List<(double From, double To)>();
        foreach (Edge edge in chamfer.SelectMany(static f => f.AllEdges()))
        {
            Point3D[] ends = [.. edge.AllVertices().Select(static v => Tool.Pnt(v))];
            if (ends.Length != 2 || ends.Any(p => line.DistanceTo(p) > tolerance) || new EdgeCurveAdaptor(edge).GetType() != CurveKind.Line)
            {
                continue;
            }
            double a = new Vector3D(line.Origin, ends[0]).Dot(new Vector3D(line.Direction)), b = new Vector3D(line.Origin, ends[1]).Dot(new Vector3D(line.Direction));
            met.Add((Math.Min(a, b), Math.Max(a, b)));
        }
        return met;
    }

    // Each wall carried on beside a chamfer made one face with the wall it carries on, and the edges along it that then run straight on made one;
    // nothing else of the shape is joined
    private static (Shape Solid, History Joined) WithWalls(Shape solid, List<Face> walls)
    {
        var own = new HashSet<Shape>(walls.SelectMany(static w => w.AllEdges()).Select(static e => (Shape)e), ShapeHasher.Instance);
        var corners = new HashSet<Shape>(walls.SelectMany(static w => w.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
        var neighbours = new Neighbours(solid);
        var join = new UnifySameDomain(solid, true, true, false);
        join.SetSafeInputMode(true);
        join.AllowInternalEdges(false);
        foreach (Edge edge in solid.AllEdges())
        {
            // An edge that runs on from one of a wall's may be made one with it, so it isn't kept, unless its faces are in one plane and would join
            if (!own.Contains(edge) && !(edge.AllVertices().Any(v => corners.Contains(v)) && !InOnePlane(neighbours, edge)))
            {
                join.KeepShape(edge);
            }
        }
        foreach (Vertex vertex in solid.AllVertices())
        {
            if (!corners.Contains(vertex))
            {
                join.KeepShape(vertex);
            }
        }
        join.Build();
        return (join.InternalShape(), join.InternalHistory()!);
    }

    private static bool InOnePlane(Neighbours neighbours, Edge edge) =>
        neighbours.Faces(edge) is not [var one, var two] || neighbours.Normal(one) is not { } a || neighbours.Normal(two) is not { } b || Math.Abs(a.Dot(b)) > 1 - 1e-9;
}
