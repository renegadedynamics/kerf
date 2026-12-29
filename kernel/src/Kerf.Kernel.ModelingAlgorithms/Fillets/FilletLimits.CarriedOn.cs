// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Fillets;

// Rounds that need more of the part than there is (lane RCF; decisions 88714 and 88715). The part is changed only where it is short, the same edges are
// rounded on that by the public operation with its own checks, and what that round added or took, and nothing else, is applied to the part
// as it was. Two ways of being short: a face beside the edge that ends before the round's contact, carried on past its far edge (decision
// 3183's round, on edges its own cut can't take); and an inside edge that ends at the rim of a rounded opening, with no face there to end on.
internal static partial class FilletLimits
{
    // Counted for the tests: results built each way
    internal static long s_carriedOnBuilt, s_openingsBuilt;

    // Set while the changed part is being rounded, which mustn't be changed again
    private static readonly AsyncLocal<bool> Continuing = new();

    // Each reach is taken this much longer than the round's contact, so that the contact is inside the face and not on its edge
    private const double PastReach = 0.1;

    private static Result<ShapeWithHistory<Shape>>? Carrying(Shape shape, EdgeFillet[] specs, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build)
    {
        Continuing.Value = true;
        try
        {
            // What it warns of is of a shape the caller hasn't got: not built then
            return build(shape, specs) is { IsSuccess: true } done && done.Diagnostics.All(static d => d.Severity == Severity.Info) ? done : default(Result<ShapeWithHistory<Shape>>?);
        }
        finally
        {
            Continuing.Value = false;
        }
    }

    private static bool CanCarry(Shape shape, EdgeFillet[] specs, FilletOptions options) =>
        !Continuing.Value && options.SurfaceForm == FilletSurfaceForm.Rational && !specs.Any(static s => s.Varies)
        && shape.AllSolids().Length == 1 && shape.Type is ShapeKind.Solid or ShapeKind.Compound;

    /// <summary>The round of convex edges past the end of a face beside them, on the part with that face carried on (decision 88714). Null where
    /// it isn't such, or can't be proved.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="specs">What was asked.</param>
    /// <param name="options">How.</param>
    /// <param name="chain">Every edge rounded: those asked for and those that run on smoothly from them.</param>
    /// <param name="build">The public operation.</param>
    public static EngineOutcome? CarriedOn(Shape shape, EdgeFillet[] specs, FilletOptions options, IReadOnlyList<Edge> chain,
                                           Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build) =>
        CanCarry(shape, specs, options) && specs.All(s => s.Radius == specs[0].Radius) ? Safely(() => BuildCarriedOn(shape, specs, chain, build)) : null;

    private static EngineOutcome? BuildCarriedOn(Shape shape, EdgeFillet[] specs, IReadOnlyList<Edge> chain, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build)
    {
        var neighbours = new Neighbours(shape);
        double radius = specs[0].Radius;
        var beyond = new Dictionary<Shape, (Vector3D Way, double Length)>(ShapeHasher.Instance);
        double least = double.PositiveInfinity, longest = 0;
        bool past = false, level = true;
        foreach (Edge edge in chain)
        {
            Cancellation.ThrowIfRequested();
            if ((Read(neighbours, edge) ?? ReadRim(neighbours, edge, arc: true) ?? ReadRim(neighbours, edge) ?? ReadFlat(neighbours, edge)) is not { IsConvex: true } corner)
            {
                return null;
            }
            bool straight = corner.Length > 0;
            double contact = radius * corner.ContactPerRadius;
            longest = Math.Max(longest, contact);
            Vertex[] ends = [.. edge.AllVertices()];
            foreach (Side side in new[] { corner.One, corner.Two })
            {
                foreach (Edge far in neighbours.Edges(side.Face))
                {
                    if (chain.Any(c => c.IsSame(far)) || Tool.Degenerated(far) || far.AllVertices().Any(v => ends.Any(e => e.IsSame(v)))
                        || Nearest(corner, side, far, contact, straight, out bool even) is not { } width)
                    {
                        continue;
                    }

                    // The face carried on square to the edge, as the next face moved that way: a flat one anywhere, a round wall along its axis. A far
                    // edge that runs that way itself, as a notch's side, is left behind by the one across it
                    if (neighbours.Faces(far) is not { Count: 2 } two || two.FirstOrDefault(f => !f.IsSame(side.Face)) is not { IsDefault: false } next)
                    {
                        return null;
                    }
                    Vector3D way = new(side.Inward);
                    if (Facing(next, way) is not { } facing || (!straight && new FaceSurfaceAdaptor(side.Face).GetType() != SurfaceKind.Cylinder))
                    {
                        return null;
                    }
                    if (!facing)
                    {
                        continue;
                    }
                    if (neighbours.Edges(next).Any(e => chain.Any(c => c.IsSame(e))) || !EndsRunOn(neighbours, ends, side.Face, next, way))
                    {
                        return null;
                    }
                    past |= width < contact - side.Tolerance;
                    level &= even;
                    least = Math.Min(least, width / corner.ContactPerRadius);
                    double length = contact - width + PastReach * contact;
                    if (beyond.TryGetValue(next, out var known))
                    {
                        if (known.Way.Cross(way).Magnitude > 1e-9 || known.Way.Dot(way) < 0)
                        {
                            return null;
                        }
                        length = Math.Max(length, known.Length);
                    }
                    beyond[next] = (way, length);
                }
            }
        }
        if (beyond.Count == 0)
        {
            return null;
        }

        // Each next face moved on over nothing of the part, and as far again; it may lie against the faces that stand on its own edges
        var pieces = new List<Shape>();
        double against = 0, area = Integral.Area(shape), volume = Integral.Volume(shape);
        foreach ((Shape next, (Vector3D way, double length)) in beyond)
        {
            Shape further = new ApiMakePrism(next, way * (length + PastReach * longest)).Shape(), piece = new ApiMakePrism(next, way * length).Shape();
            if (Boolean(new EngineCommon(), shape, [further], out _) is not { } met || (met.AllSolids().Length > 0 && Integral.Volume(met) > Allowed(volume, ownSize: true))
                || TouchesOther(shape, ShapeCasts.Face(next), piece, neighbours))
            {
                return null;
            }
            pieces.Add(piece);
            against += Math.Abs(Integral.Volume(piece));
        }
        if (Joined(shape, pieces, out History? history) is not { } fused || fused.AllSolids().Length != 1)
        {
            return null;
        }
        if (Math.Abs(Integral.Volume(fused) - volume - against) > Allowed(volume + against, ownSize: true) + Tolerance * area
            || Images(fused, specs, history!) is not { } there || Carrying(fused, there, build) is not { } rounded)
        {
            return null;
        }

        // What it took, all from the edges asked for, taken from the part: the volume says it's all that went
        Shape round = rounded.Value.Shape;
        if (Boolean(new EngineCut(), fused, [round], out _) is not { } taken || Boolean(new EngineCut(), round, [fused], out _) is not { } gained
            || (gained.AllSolids().Length > 0 && Integral.Volume(gained) > 1e-6 * Integral.Volume(taken) + Tolerance * Integral.Area(taken))
            || Boolean(new EngineCommon(), shape, [.. taken.AllSolids()], out _) is not { } gone || gone.AllSolids() is not { Length: > 0 } parts
            || !parts.All(p => chain.Any(e => MeasureOperations.Distance(p, e).TryGetValue(out var off) && off.Value <= 10 * Tolerance))
            || Boolean(new EngineCut(), shape, [.. taken.AllSolids()], out History? made) is not { } result || result.AllSolids().Length != 1)
        {
            return null;
        }

        // What was taken is of the part or of what was added to it: a common part that misses some of it shows here, on the round's own size
        double whole = Integral.Volume(taken), close = 1e-6 * whole + Tolerance * Integral.Area(taken);
        if (Boolean(new EngineCommon(), taken, pieces, out _) is not { } over
            || Math.Abs(whole - Integral.Volume(gone) - (over.AllSolids().Length > 0 ? Integral.Volume(over) : 0)) > close)
        {
            return null;
        }

        // Neither the faces at the edges' ends nor the ones past the faces' ends used up; those beside the edges may be
        var beside = new HashSet<Shape>(chain.SelectMany(e => neighbours.Faces(e)).Select(static f => (Shape)f), ShapeHasher.Instance);
        Shape[] ending = [.. chain.SelectMany(e => e.AllVertices()).SelectMany(v => neighbours.Faces(v)).Select(static f => (Shape)f).Where(f => !beside.Contains(f)), .. beyond.Keys];
        if (ending.Any(f => made!.IsRemoved(f) && made.Modified(f).Count == 0)
            || Checked(shape, result.AllSolids()[0], made!, -Integral.Volume(gone), null, NewFaces(shape, specs, there, rounded.Value), ownSize: true) is not { } proved)
        {
            return null;
        }
        Interlocked.Increment(ref s_carriedOnBuilt);
        return past ? proved with { Warnings = [PastFaceEndWarning([.. specs.Select(static s => s.Edge)], radius, "fillet", "radius", Math.Round(least, 9), sampled: !level)] } : proved;
    }

    // How far from the edge a far edge of the face comes, over the edge's length, where that's within the contact; and whether it's the same all along
    private static double? Nearest(in Corner corner, in Side side, Edge far, double contact, bool straight, out bool even)
    {
        var curve = new EdgeCurveAdaptor(far);
        double a = curve.FirstParameter(), b = curve.LastParameter(), least = double.PositiveInfinity, most = double.NegativeInfinity;
        const int points = 64;
        Circle3D? round = straight ? null : new EdgeCurveAdaptor(corner.Edge).Circle();
        for (int i = 0; i <= points; i++)
        {
            Point3D at = curve.Value(a + (b - a) * i / points);
            Vector3D from = new(corner.Start, at);
            double off = from.Dot(new Vector3D(side.Inward));
            if (round is { } circle)
            {
                // Beside an arc, on a flat face, along the radius
                Vector3D axis = new(circle.Axis.Direction), out1 = new(circle.Origin, corner.Start), out2 = new(circle.Origin, at);
                out2 -= axis * out2.Dot(axis);
                if (Math.Abs(axis.Dot(side.Inward)) < 0.5)
                {
                    off = (out2.Magnitude - circle.Radius) * Math.Sign(out1.Dot(new Vector3D(side.Inward)));
                }
            }
            else if (from.Dot(new Vector3D(corner.Along)) is var along && (along < -Tolerance || along > corner.Length + Tolerance))
            {
                continue;
            }
            least = Math.Min(least, off);
            most = Math.Max(most, off);
        }
        even = most - least <= Tolerance;
        return least > Tolerance && least <= contact + side.Tolerance ? least : null;
    }

    // A straight edge between faces that are flat though their surfaces aren't planes, as a loft's walls: the corner, its faces' widths not known
    private static Corner? ReadFlat(Neighbours neighbours, Edge edge)
    {
        if (Tool.Degenerated(edge) || neighbours.Faces(edge) is not { Count: 2 } faces || edge.AllVertices().Length != 2)
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        Point3D start = curve.Value(first), end = curve.Value(last);
        if (start.DistanceTo(end) <= Tolerance)
        {
            return null;
        }
        var line = new Line3D(start, new Direction3D(new Vector3D(start, end)));
        if (curve.GetType() != CurveKind.Line && Enumerable.Range(1, 15).Any(i => line.DistanceTo(curve.Value(first + (last - first) * i / 16)) > Tolerance))
        {
            return null;
        }
        Direction3D along = line.Direction;
        var sides = new Side[2];
        for (int i = 0; i < 2; i++)
        {
            if (FlatNormal(neighbours, faces[i], edge) is not { } normal)
            {
                return null;
            }
            bool reversed = neighbours.Oriented(faces[i], edge).Orientation == Orientation.Reversed;
            sides[i] = new Side(faces[i], normal, normal.Cross(reversed ? along.Reversed() : along), null, default, Math.Max(Tolerance, Tool.Tolerance(faces[i])));
        }
        double angle = sides[0].Inward.AngleRadiansTo(sides[1].Inward);
        return angle < 1e-6 || angle > Math.PI - 1e-6 ? null : new Corner(edge, start, end, sides[0], sides[1]);
    }

    // The outward normal of a face that is flat, whatever its surface: the same all over, and every edge in its plane
    private static Direction3D? FlatNormal(Neighbours neighbours, Face face, Edge edge)
    {
        if (neighbours.Normal(face) is { } known)
        {
            return known;
        }
        Tool.Range(edge, out double first, out double last);
        Vector3D normal = OutwardAt(face, edge, (first + last) / 2);
        if (normal.Magnitude < 1e-12)
        {
            return null;
        }
        normal *= 1 / normal.Magnitude;
        Point3D on = new EdgeCurveAdaptor(edge).Value((first + last) / 2);
        double off = Math.Max(Tolerance, Tool.Tolerance(face));
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        var surface = new FaceSurfaceAdaptor(face);
        for (int i = 0; i <= 8; i++)
        {
            for (int j = 0; j <= 8; j++)
            {
                if (Math.Abs(new Vector3D(on, surface.Value(u1 + (u2 - u1) * i / 8, v1 + (v2 - v1) * j / 8)).Dot(normal)) > off)
                {
                    return null;
                }
            }
        }
        return new Direction3D(normal);
    }

    // Whether a face looks the way given all over, by more than a hair, so that moved that way it stands clear of where it was (true), or runs
    // along it all over (false); null for anything between
    private static bool? Facing(Face face, in Vector3D way)
    {
        double least = double.PositiveInfinity, most = 0;
        void Ask(in Vector3D normal, in Vector3D way)
        {
            double cosine = normal.Magnitude < 1e-12 ? -1 : normal.Dot(way) / normal.Magnitude;
            least = Math.Min(least, cosine);
            most = Math.Max(most, Math.Abs(cosine));
        }
        foreach (Edge edge in face.AllEdges())
        {
            Tool.Range(edge, out double a, out double b);
            for (int i = 0; i <= 8; i++)
            {
                Ask(OutwardAt(face, edge, a + (b - a) * i / 8), way);
            }
        }
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        var surface = new FaceSurfaceAdaptor(face);
        for (int i = 1; i < 8; i++)
        {
            for (int j = 1; j < 8; j++)
            {
                surface.D1(u1 + (u2 - u1) * i / 8, v1 + (v2 - v1) * j / 8, out _, out Vector3D du, out Vector3D dv);
                Ask(du.Cross(dv) * (face.Orientation == Orientation.Reversed ? -1 : 1), way);
            }
        }
        return least >= 0.05 ? true : most <= 1e-9 ? false : null;
    }

    // Whether the faces the edge ends on, where the next face runs up to them, go on the same way as the face beside it: planes along that way
    private static bool EndsRunOn(Neighbours neighbours, Vertex[] ends, Face beside, Face next, Vector3D way)
    {
        var walls = new HashSet<Shape>(neighbours.Edges(next).SelectMany(e => neighbours.Faces(e)).Select(static f => (Shape)f), ShapeHasher.Instance);
        return ends.SelectMany(v => neighbours.Faces(v)).Where(f => !f.IsSame(beside) && walls.Contains(f))
            .All(f => neighbours.Normal(f) is { } normal && Math.Abs(new Vector3D(normal).Dot(way)) <= 1e-9 * way.Magnitude);
    }

    // Whether what was added lies against a face of the part that doesn't stand on the edges of the face it was made from
    private static bool TouchesOther(Shape shape, Face next, Shape piece, Neighbours neighbours)
    {
        var own = new HashSet<Shape>(next.AllVertices().SelectMany(v => neighbours.Faces(v)).Select(static f => (Shape)f), ShapeHasher.Instance);
        return shape.AllFaces().Any(f => !own.Contains(f) && !(MeasureOperations.Distance(piece, f).TryGetValue(out var off) && off.Value > 10 * Tolerance));
    }

    // The part and what was added to it as one, their faces and edges made one again where they join; or their faces alone where the edges can't be
    private static Shape? Joined(Shape shape, List<Shape> pieces, out History? history)
    {
        try
        {
            return Boolean(new EngineFuse(), shape, pieces, out history, simplify: true);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            var fuse = new EngineFuse();
            if (Boolean(fuse, shape, pieces, out history) is null)
            {
                return null;
            }
            fuse.SimplifyResult(unifyEdges: false);
            history = fuse.History() is { } made ? new History(made) : new History();
            return fuse.Shape();
        }
    }

    // The same specs on a later shape; null where an edge isn't one edge there
    private static EdgeFillet[]? Images(Shape later, EdgeFillet[] specs, History history)
    {
        var own = new HashSet<Shape>(later.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        var moved = new EdgeFillet[specs.Length];
        for (int i = 0; i < specs.Length; i++)
        {
            IReadOnlyList<Shape> images = history.Modified(specs[i].Edge);
            Shape image = images.Count == 1 ? images[0] : images.Count == 0 && !history.IsRemoved(specs[i].Edge) ? specs[i].Edge : default;
            if (image.IsDefault || image.Type != ShapeKind.Edge || !own.Contains(image))
            {
                return null;
            }
            moved[i] = specs[i] with { Edge = ShapeCasts.Edge(image) };
        }
        return moved;
    }

    // Which faces of the answer each edge made: those with a point on a face the edge's image made
    private static (Shape Source, Func<Face, bool> IsNew)[] NewFaces(Shape shape, EdgeFillet[] specs, EdgeFillet[] images, ShapeWithHistory<Shape> rounded)
    {
        var had = new HashSet<Shape>(shape.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        History made = rounded.History.ToEngine();
        var known = new Dictionary<(Shape, Shape), bool>();
        return [.. specs.Select((s, i) =>
        {
            Face[] own = [.. made.Generated(images[i].Edge).Where(static f => f.Type == ShapeKind.Face).Select(static f => ShapeCasts.Face(f))];
            return ((Shape)s.Edge, new Func<Face, bool>(face => !had.Contains(face) && own.Any(o => SharesPoint(face, o))));
        })];
    }

    private static bool SharesPoint(Face face, Face other)
    {
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() != new FaceSurfaceAdaptor(other).GetType())
        {
            return false;
        }
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        for (int i = 1; i < 6; i++)
        {
            for (int j = 1; j < 6; j++)
            {
                Point2D uv = new(u1 + (u2 - u1) * i / 6, v1 + (v2 - v1) * j / 6);
                if (PointInFace(face, uv) && MeasureOperations.Distance(other, new MakeVertex(surface.Value(uv.X, uv.Y)).Vertex()).TryGetValue(out var off)
                    && off.Value <= 10 * Tolerance)
                {
                    return true;
                }
            }
        }
        return false;
    }

    /// <summary>The round of inside edges that end at the rim of a rounded opening, flat where the opening is (decision 88715): the opening cut
    /// back a little, square to the edges, the round built up to there, and carried on to the rim. Null where it isn't such, or can't be proved.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="specs">What was asked.</param>
    /// <param name="options">How.</param>
    /// <param name="chain">Every edge rounded.</param>
    /// <param name="build">The public operation.</param>
    public static EngineOutcome? AtOpenings(Shape shape, EdgeFillet[] specs, FilletOptions options, IReadOnlyList<Edge> chain,
                                            Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build) =>
        CanCarry(shape, specs, options) ? Safely(() => BuildAtOpenings(shape, specs, chain, build)) : null;

    // An end at a rounded opening: its cutter, the way out of the part there, and its point
    private readonly record struct Mouth(Cutter Cut, Direction3D Out, Point3D At);

    private static EngineOutcome? BuildAtOpenings(Shape shape, EdgeFillet[] specs, IReadOnlyList<Edge> chain, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build)
    {
        var neighbours = new Neighbours(shape);
        var planes = new List<List<Mouth>>();
        foreach (Edge edge in chain)
        {
            Cancellation.ThrowIfRequested();
            if (!IsConcave(neighbours, edge))
            {
                return null;
            }
            if (Read(neighbours, edge) is not { } corner)
            {
                continue;
            }
            foreach (Vertex vertex in edge.AllVertices())
            {
                Point3D at = Tool.Pnt(vertex);
                Direction3D way = at.DistanceTo(corner.Start) < at.DistanceTo(corner.End) ? corner.Along.Reversed() : corner.Along;
                if (!IsMouth(neighbours, edge, vertex, way))
                {
                    continue;
                }
                double r = specs.Where(s => s.Edge.IsSame(edge)).Select(static s => s.Radius).DefaultIfEmpty(specs[0].Radius).First();
                double on = r * corner.ContactPerRadius;
                var mouth = new Mouth(new Cutter(corner, on, on, r), way, at);
                List<Mouth>? same = planes.FirstOrDefault(p => p[0].Out.Dot(way) >= 1 - 1e-12 && Math.Abs(new Vector3D(p[0].At, at).Dot(new Vector3D(way))) <= Tolerance);
                if (same is null)
                {
                    planes.Add(same = []);
                }
                same.Add(mouth);
            }
        }
        if (planes.Count == 0)
        {
            return null;
        }

        // Each opening cut back by a part of the round's own size, over all the ends in its plane
        double back = PastReach * planes.Min(static p => p.Min(static m => Math.Min(m.Cut.On1, m.Cut.Corner.Length)));
        var blocks = new List<Shape>();
        foreach (List<Mouth> mouths in planes)
        {
            double reach = (1 + PastReach) * mouths.Max(static m => m.Cut.On1);
            var frame = new Frame3D(mouths[0].At, mouths[0].Out);
            Vector3D x = new(frame.XDirection), y = new(frame.YDirection), z = new(frame.ZDirection);
            double[] across = [.. mouths.Select(m => new Vector3D(mouths[0].At, m.At).Dot(x))], up = [.. mouths.Select(m => new Vector3D(mouths[0].At, m.At).Dot(y))];
            Point3D from = mouths[0].At.Translated(x * (across.Min() - reach) + y * (up.Min() - reach) - z * back);
            blocks.Add(new MakeBox(new Frame3D(from, frame.ZDirection, frame.XDirection), across.Max() - across.Min() + 2 * reach, up.Max() - up.Min() + 2 * reach, 2 * back).Shape());
        }
        if (Boolean(new EngineCut(), shape, blocks, out History? history) is not { } shorter || shorter.AllSolids().Length != 1
            || Images(shorter, specs, history!) is not { } there || Carrying(shorter, there, build) is not { } rounded)
        {
            return null;
        }
        Shape round = rounded.Value.Shape;
        double volume = Integral.Volume(shape);
        if (Boolean(new EngineCut(), round, [shorter], out _) is not { } gained || gained.AllSolids() is not { Length: > 0 } added
            || Boolean(new EngineCut(), shorter, [round], out _) is not { } lost || (lost.AllSolids().Length > 0 && Integral.Volume(lost) > Allowed(volume, ownSize: true)))
        {
            return null;
        }

        // Each end's section where the opening was cut back, carried on to the opening: the round's own there, and as many as there are ends
        double more = added.Sum(static s => Integral.Volume(s)), area = Integral.Area(round) - Integral.Area(shorter);
        var tools = new List<Shape>(added.Select(static s => (Shape)s));
        foreach (Mouth mouth in planes.SelectMany(static p => p))
        {
            Vector3D way = new(mouth.Out);
            Point3D at = mouth.At.Translated(way * -back);
            Vertex point = new MakeVertex(at).Vertex();
            Face[] sections = [.. added.SelectMany(static s => s.AllFaces()).Where(f => new FaceSurfaceAdaptor(f) is var s && s.GetType() == SurfaceKind.Plane
                && s.Plane().DistanceTo(at) <= Tolerance && Math.Abs(s.Plane().CoordinateSystem.ZDirection.Dot(mouth.Out)) >= 1 - 1e-9
                && MeasureOperations.Distance(f, point).TryGetValue(out var off) && off.Value <= 10 * Tolerance)];
            if (sections.Length != 1 || Math.Abs(Integral.Area(sections[0]) - mouth.Cut.Section) > 1e-6 * mouth.Cut.Section + 10 * Tolerance * mouth.Cut.On1)
            {
                return null;
            }
            tools.Add(new ApiMakePrism(sections[0], way * back).Shape());
            more += mouth.Cut.Section * back;
            area += (mouth.Cut.NewWidth - mouth.Cut.On1 - mouth.Cut.On2) * back;
        }
        if (Boolean(new EngineFuse(), tools[0], tools.Skip(1), out _, simplify: true) is not { } fill || Boolean(new EngineFuse(), shape, [.. fill.AllSolids()], out History? made) is not { } result
            || result.AllSolids().Length != 1
            || Checked(shape, result.AllSolids()[0], made!, more, area, NewFaces(shape, specs, there, rounded.Value), ownSize: true) is not { } proved)
        {
            return null;
        }
        Interlocked.Increment(ref s_openingsBuilt);
        return proved;
    }

    // A face's outward normal at a point of its edge, at a sphere's pole too, where its surface's derivatives vanish
    private static Vector3D OutwardAtPoint(Face face, Edge edge, double t, in Point3D at)
    {
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() != SurfaceKind.Sphere)
        {
            return OutwardAt(face, edge, t);
        }
        Tool.Range(edge, out double a, out double b);
        Point3D centre = surface.Sphere().Origin;
        Vector3D outward = new(centre, at), middle = new(centre, new EdgeCurveAdaptor(edge).Value((a + b) / 2));
        return OutwardAt(face, edge, (a + b) / 2).Dot(middle) < 0 ? outward.Reversed() : outward;
    }

    // Whether an edge ends where no face ends it but every other face leaves the end square to the edge, as at the rim of a rounded opening
    private static bool IsMouth(Neighbours neighbours, Edge edge, Vertex vertex, Direction3D way)
    {
        IReadOnlyList<Face> beside = neighbours.Faces(edge);
        Point3D at = Tool.Pnt(vertex);
        bool any = false;
        foreach (Face face in neighbours.Faces(vertex))
        {
            if (beside.Any(b => b.IsSame(face)))
            {
                continue;
            }
            Edge on = neighbours.Edges(face).FirstOrDefault(e => !Tool.Degenerated(e) && e.AllVertices().Any(v => v.IsSame(vertex)));
            if (on.IsDefault || new FaceSurfaceAdaptor(face).GetType() == SurfaceKind.Plane)
            {
                return false;
            }
            Tool.Range(on, out double a, out double b);
            double t = new EdgeCurveAdaptor(on).Value(a).DistanceTo(at) <= new EdgeCurveAdaptor(on).Value(b).DistanceTo(at) ? a : b;
            Vector3D normal = OutwardAtPoint(face, on, t, at);
            if (normal.Magnitude < 1e-12 || normal.Dot(new Vector3D(way)) < (1 - 1e-9) * normal.Magnitude)
            {
                return false;
            }
            any = true;
        }
        return any;
    }
}
