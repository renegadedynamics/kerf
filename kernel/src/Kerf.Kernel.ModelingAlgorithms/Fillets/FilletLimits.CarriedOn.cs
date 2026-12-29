// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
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

    // Runs of edges rounded apart, at most: each is a fillet of the whole part
    private const int MostRuns = 8;

    // Set while the changed part is being rounded, which mustn't be changed again
    private static readonly AsyncLocal<bool> Continuing = new();

    // Each reach is taken this much longer than the round's contact, so that the contact is inside the face and not on its edge
    private const double PastReach = 0.1;

    // Past both faces, what must be left across the corner, of the narrower face's width: less is a sliver
    private const double LeastLeft = 0.01;

    private static Result<ShapeWithHistory<Shape>>? Carrying(Shape shape, EdgeFillet[] specs, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build)
    {
        // What it warns of is of a shape the caller hasn't got: not built then. But for where it runs on, which is said again of the caller's own (95006)
        return NotCarried(() => build(shape, specs)) is { IsSuccess: true } done && done.Diagnostics.All(static d => d.Severity == Severity.Info || d.Code == FilletDiagnostics.RunsOn) ? done : default(Result<ShapeWithHistory<Shape>>?);
    }

    /// <summary>Rounds without either of these, as for edges rounded one kind after the other: where a convex edge and a concave one meet, a round
    /// past a face's end isn't settled yet (lane MXC).</summary>
    /// <typeparam name="T">What is made.</typeparam>
    /// <param name="round">Makes it.</param>
    public static T NotCarried<T>(Func<T> round)
    {
        bool was = Continuing.Value;
        Continuing.Value = true;
        try
        {
            return round();
        }
        finally
        {
            Continuing.Value = was;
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
    /// <param name="chain">Finds every edge rounded: those asked for and those that run on smoothly from them. Where it can't, it is null here.</param>
    /// <param name="build">The public operation.</param>
    public static EngineOutcome? CarriedOn(Shape shape, EdgeFillet[] specs, FilletOptions options, Func<IReadOnlyList<Edge>> chain,
                                           Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build) =>
        CanCarry(shape, specs, options) && specs.All(s => s.Radius == specs[0].Radius) ? Safely(() => BuildCarriedOn(shape, specs, chain(), build)) : null;

    private static EngineOutcome? BuildCarriedOn(Shape shape, EdgeFillet[] specs, IReadOnlyList<Edge> chain, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build)
    {
        var neighbours = new Neighbours(shape);
        double radius = specs[0].Radius;
        var beyond = new Dictionary<Shape, (Vector3D Way, double Length)>(ShapeHasher.Instance);
        var shortOf = new Dictionary<Shape, List<Edge>>(ShapeHasher.Instance);
        var strips = new List<(Edge Edge, Corner Corner, double Contact)>();
        double least = double.PositiveInfinity, longest = 0;
        bool level = true;
        HashSet<Shape> past = new(ShapeHasher.Instance), both = new(ShapeHasher.Instance);
        foreach (Edge edge in chain)
        {
            Cancellation.ThrowIfRequested();
            if ((Read(neighbours, edge) ?? ReadRim(neighbours, edge, arc: true) ?? ReadRim(neighbours, edge) ?? ReadFlat(neighbours, edge)) is not { IsConvex: true } corner)
            {
                return null;
            }
            double contact = radius * corner.ContactPerRadius;
            longest = Math.Max(longest, contact);
            strips.Add((edge, corner, contact));
        }
        int[] run = Runs(strips);
        if (run.Distinct().Count() > MostRuns && StripsMeet(strips, run))
        {
            return null;
        }
        foreach ((Edge edge, Corner corner, double contact) in strips)
        {
            Cancellation.ThrowIfRequested();
            bool straight = corner.Length > 0;
            Vertex[] ends = [.. edge.AllVertices()];
            var overOne = new List<(double From, double To, double Width, Face Next)>();
            foreach (Side side in new[] { corner.One, corner.Two })
            {
                foreach (Edge far in neighbours.Edges(side.Face))
                {
                    if (chain.Any(c => c.IsSame(far)) || Tool.Degenerated(far) || far.AllVertices().Any(v => ends.Any(e => e.IsSame(v)))
                        || Nearest(corner, side, far, contact, straight, out bool even, out (double From, double To) stretch) is not { } width)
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
                    if (WayFaces(next, way) is not { } facing || (!straight && new FaceSurfaceAdaptor(side.Face).GetType() != SurfaceKind.Cylinder))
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
                    if (width < contact - Tolerance)
                    {
                        past.Add(edge);
                        if (side.Face.IsSame(corner.One.Face))
                        {
                            overOne.Add((stretch.From, stretch.To, width, next));
                        }
                        else
                        {
                            foreach (var o in overOne.Where(o => Math.Min(o.To, stretch.To) - Math.Max(o.From, stretch.From) > Tolerance))
                            {
                                // Past both there, with nothing or a sliver left across the corner: refused, as too large
                                if (LeftAcross(corner, radius, o.Width, neighbours.Normal(o.Next), width, neighbours.Normal(next)) < LeastLeft * Math.Min(o.Width, width))
                                {
                                    return null;
                                }
                                both.Add(edge);
                            }
                        }
                    }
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
                    (shortOf.TryGetValue(next, out List<Edge>? of) ? of : shortOf[next] = []).Add(edge);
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
            if (Boolean(new EngineCommon(), shape, [further], out _) is not { } met || (met.AllSolids().Length > 0 && Integral.Volume(met) > 1e-6 * Math.Abs(Integral.Volume(piece)) + Tolerance * Integral.Area(piece))
                || TouchesOther(shape, ShapeCasts.Face(next), piece, neighbours))
            {
                return null;
            }

            // Another edge's round would run onto it, or the edge into it, as the round beside a wall ends where that wall was: each run of
            // edges by itself then, on the part as it was
            if (strips.Any(s => !shortOf[next].Any(e => e.IsSame(s.Edge)) && !Apart(piece, s.Edge, s.Contact + Tolerance)))
            {
                return EachRun(shape, specs, strips, run, build);
            }
            pieces.Add(piece);
            against += Math.Abs(Integral.Volume(piece));
        }
        if (Joined(shape, pieces, out History? history) is not { } fused || fused.AllSolids().Length != 1)
        {
            return null;
        }
        if (Math.Abs(Integral.Volume(fused) - volume - against) > Allowed(volume + against, ownSize: true) + Tolerance * area
            || Images(fused, specs, chain, history!, null) is not { } there || Carrying(fused, there, build) is not { } rounded)
        {
            return null;
        }

        // What it took, all from the edges asked for, taken from the part: the volume says it's all that went
        Shape round = rounded.Value.Shape;
        if (Boolean(new EngineCut(), fused, [round], out _) is not { } taken || Boolean(new EngineCut(), round, [fused], out _) is not { } gained
            || (gained.AllSolids().Length > 0 && Integral.Volume(gained) > 1e-6 * Integral.Volume(taken) + Tolerance * Integral.Area(taken))
            || Boolean(new EngineCommon(), shape, [.. taken.AllSolids()], out _) is not { } gone || gone.AllSolids() is not { Length: > 0 } parts
            || !Beside(parts, chain)
            || Boolean(new EngineCut(), shape, [.. taken.AllSolids()], out History? made, simplify: true, keepSplits: true) is not { } result || result.AllSolids().Length != 1)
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
        if (ending.Any(f => made!.IsRemoved(f) && made.Modified(f).Count == 0) || TakesFurther(shape, neighbours, strips, result, made!)
            || !ByItsOwnSize(shape, result, -Integral.Volume(gone), null, Integral.Area(taken))
            || Checked(shape, result.AllSolids()[0], made!, -Integral.Volume(gone), null, NewFaces(shape, specs, there, rounded.Value), ownSize: true) is not { } proved)
        {
            return null;
        }
        Interlocked.Increment(ref s_carriedOnBuilt);
        if (past.Count == 0)
        {
            return proved;
        }

        // The edges asked for that run past; where one that runs on from them does, those joined to it. Past both faces at one place says so (3607)
        Edge[] Asked(HashSet<Shape> which)
        {
            int[] joined = [.. strips.Select((s, i) => (s.Edge, i)).Where(s => which.Contains(s.Edge) && !specs.Any(e => e.Edge.IsSame(s.Edge))).Select(s => run[s.i]).Distinct()];
            return [.. specs.Select(static s => s.Edge).Where(e => which.Contains(e) || joined.Contains(run[strips.FindIndex(s => s.Edge.IsSame(e))]))];
        }
        Edge[] pastBoth = Asked(both), pastOne = [.. Asked(past).Where(e => !pastBoth.Any(b => b.IsSame(e)))];
        var warnings = new List<Diagnostic>();
        if (pastBoth.Length > 0)
        {
            warnings.Add(PastBothWarning(pastBoth, radius, "fillet", "radius", Math.Round(least, 9), sampled: !level));
        }
        if (pastOne.Length > 0)
        {
            warnings.Add(PastFaceEndWarning(pastOne, radius, "fillet", "radius", Math.Round(least, 9), sampled: !level));
        }
        return proved with { Warnings = [.. warnings] };
    }

    // Every run of edges rounded by itself on the part, which loses what any of them takes, as it does one after the other. Null for more runs than a few, each a fillet of the whole part, and where any gives more or less than a round
    private static EngineOutcome? EachRun(Shape shape, EdgeFillet[] specs, List<(Edge Edge, Corner Corner, double Contact)> strips, int[] run, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> build)
    {
        int[] runs = [.. run.Distinct()];
        if (runs.Length is < 2 or > MostRuns)
        {
            return null;
        }
        var tools = new List<Shape>();
        var made = new List<(Shape, Func<Face, bool>)>();
        var warnings = new List<Diagnostic>();
        foreach (int one in runs)
        {
            Cancellation.ThrowIfRequested();
            Edge[] own = [.. strips.Where((_, i) => run[i] == one).Select(static s => s.Edge)];
            EdgeFillet[] some = [.. specs.Where(s => own.Any(e => e.IsSame(s.Edge)))];
            if (some.Length == 0 || build(shape, some) is not { IsSuccess: true } rounded
                || rounded.Diagnostics.Any(static d => d.Severity != Severity.Info && d.Code != FilletDiagnostics.PastFaceEnd && d.Code != FilletDiagnostics.RunsOn))
            {
                return null;
            }
            Shape round = rounded.Value.Shape;
            if (Boolean(new EngineCut(), shape, [round], out _) is not { } taken || taken.AllSolids() is not { Length: > 0 } parts
                || Boolean(new EngineCut(), round, [shape], out _) is not { } gained
                || (gained.AllSolids().Length > 0 && Integral.Volume(gained) > 1e-6 * Integral.Volume(taken) + Tolerance * Integral.Area(taken))
                || !ByItsOwnSize(shape, round, -Integral.Volume(taken), null, Integral.Area(taken))
                || !Beside(parts, own))
            {
                return null;
            }
            tools.AddRange(parts.Select(static p => (Shape)p));
            made.AddRange(NewFaces(shape, some, some, rounded.Value));
            warnings.AddRange(rounded.Diagnostics.Where(static d => d.Severity != Severity.Info));
        }
        if (Boolean(new EngineFuse(), tools[0], tools.Skip(1), out _) is not { } all || Boolean(new EngineCut(), shape, tools, out History? history, simplify: true, keepSplits: true) is not { } result
            || result.AllSolids().Length != 1 || !ByItsOwnSize(shape, result, -Integral.Volume(all), null, Integral.Area(all))
            || TakesFurther(shape, new Neighbours(shape), strips, result, history!)
            || Checked(shape, result.AllSolids()[0], history!, -Integral.Volume(all), null, [.. made], ownSize: true) is not { } proved)
        {
            return null;
        }
        Interlocked.Increment(ref s_carriedOnBuilt);
        return proved with { Warnings = [.. warnings] };
    }

    // Whether each part of what was taken is at one of the edges rounded
    private static bool Beside(IEnumerable<Solid> parts, IEnumerable<Edge> edges)
    {
        (Edge Edge, Box Box)[] boxed = [.. edges.Select(static e => (e, BoxOf(e)))];
        return parts.All(p => BoxOf(p) is var box && boxed.Any(e => box.Distance(e.Box) <= 10 * Tolerance
                                                                 && MeasureOperations.Distance(p, e.Edge).TryGetValue(out var off) && off.Value <= 10 * Tolerance));
    }

    private static Box BoxOf(Shape shape)
    {
        Box box = new();
        Bounds.Add(shape, ref box, false);
        return box;
    }

    // Whether the round went on past the end of its edge, as over a notch, and took of an edge there that nobody asked for. The edges of the
    // faces an edge ends on are taken as those faces are cut
    private static bool TakesFurther(Shape shape, Neighbours neighbours, List<(Edge Edge, Corner Corner, double Contact)> strips, Shape result, History made)
    {
        var known = new HashSet<Shape>(strips.Select(static s => (Shape)s.Edge), ShapeHasher.Instance);
        var beside = new HashSet<Shape>(strips.SelectMany(s => neighbours.Faces(s.Edge)).Select(static f => (Shape)f), ShapeHasher.Instance);
        known.UnionWith(strips.SelectMany(static s => s.Edge.AllVertices()).SelectMany(v => neighbours.Faces(v)).Where(f => !beside.Contains(f))
                            .SelectMany(f => neighbours.Edges(f)).Select(static e => (Shape)e));
        Func<Point3D, bool>[] ends = [.. strips.Select(static s => PastEnds(s.Edge, s.Corner))];
        foreach (Edge edge in shape.AllEdges())
        {
            if (known.Contains(edge) || Tool.Degenerated(edge) || (!made.IsRemoved(edge) && made.Modified(edge).Count == 0))
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            for (int i = 1; i < 16; i++)
            {
                Point3D at = curve.Value(a + (b - a) * i / 16);
                if (ends.All(e => e(at)) && !(MeasureOperations.Distance(result, new MakeVertex(at).Vertex()).TryGetValue(out var off) && off.Value <= 10 * Tolerance))
                {
                    return true;
                }
            }
        }
        return false;
    }

    // Whether a point is past either end of an edge: along a straight one, round an arc's axis; nothing is past the end of a whole circle
    private static Func<Point3D, bool> PastEnds(Edge edge, Corner corner)
    {
        if (corner.Length > 0)
        {
            return p => new Vector3D(corner.Start, p).Dot(new Vector3D(corner.Along)) is var along && (along < -Tolerance || along > corner.Length + Tolerance);
        }
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), half = (curve.LastParameter() - first) / 2;
        if (curve.GetType() != CurveKind.Circle || half >= Math.PI - 1e-9)
        {
            return static _ => false;
        }
        Circle3D circle = curve.Circle();
        Vector3D axis = new(circle.Axis.Direction), middle = new(circle.Origin, curve.Value(first + half));
        return p =>
        {
            Vector3D from = new(circle.Origin, p);
            from -= axis * from.Dot(axis);
            return from.Magnitude > Tolerance && Math.Acos(Math.Clamp(from.Dot(middle) / (from.Magnitude * middle.Magnitude), -1, 1)) > half + Tolerance / from.Magnitude;
        };
    }

    // What a round past both faces leaves across the corner, from its surface to where the next faces meet: under 0 where it takes that too
    private static double LeftAcross(in Corner corner, double radius, double one, Direction3D? nextOne, double two, Direction3D? nextTwo)
    {
        Vector3D along1 = new(corner.One.Inward), along2 = new(corner.Two.Inward), middle = along1 + along2;
        double a = one, b = two;
        if (nextOne is { } n1 && nextTwo is { } n2)
        {
            Vector3D m1 = new(n1), m2 = new(n2);
            double a1 = along1.Dot(m1), b1 = along2.Dot(m1), a2 = along1.Dot(m2), b2 = along2.Dot(m2), whole = a1 * b2 - b1 * a2;
            if (Math.Abs(whole) > 1e-6)
            {
                (a, b) = ((one * a1 * b2 - b1 * two * b2) / whole, (a1 * two * b2 - one * a1 * a2) / whole);
            }
        }
        return radius - (along1 * a + along2 * b - middle * (radius / (Math.Sin(corner.Angle / 2) * middle.Magnitude))).Magnitude;
    }

    // How far from the edge a far edge of the face comes, over the edge's length, where that's within the contact; whether it's the same all
    // along; and from where to where along the edge (round an arc's axis, from its start) it is nearer than the contact
    private static double? Nearest(in Corner corner, in Side side, Edge far, double contact, bool straight, out bool even, out (double From, double To) over)
    {
        over = (double.PositiveInfinity, double.NegativeInfinity);
        var curve = new EdgeCurveAdaptor(far);
        double a = curve.FirstParameter(), b = curve.LastParameter(), least = double.PositiveInfinity, most = double.NegativeInfinity;
        const int points = 64;
        Circle3D? round = straight ? null : new EdgeCurveAdaptor(corner.Edge).Circle();
        for (int i = 0; i <= points; i++)
        {
            Point3D at = curve.Value(a + (b - a) * i / points);
            Vector3D from = new(corner.Start, at);
            double off = from.Dot(new Vector3D(side.Inward)), place = 0;
            if (round is { } circle)
            {
                // Beside an arc, on a flat face, along the radius
                Vector3D axis = new(circle.Axis.Direction), out1 = new(circle.Origin, corner.Start), out2 = new(circle.Origin, at);
                out2 -= axis * out2.Dot(axis);
                place = Math.Atan2(axis.Dot(out1.Cross(out2)), out1.Dot(out2)) * circle.Radius;
                if (Math.Abs(axis.Dot(side.Inward)) < 0.5)
                {
                    off = (out2.Magnitude - circle.Radius) * Math.Sign(out1.Dot(new Vector3D(side.Inward)));
                }
            }
            else if ((place = from.Dot(new Vector3D(corner.Along))) < -Tolerance || place > corner.Length + Tolerance)
            {
                continue;
            }
            least = Math.Min(least, off);
            most = Math.Max(most, off);
            if (off < contact - Tolerance)
            {
                over = (Math.Min(over.From, place), Math.Max(over.To, place));
            }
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
    private static bool? WayFaces(Face face, in Vector3D way)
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
        return shape.AllFaces().Any(f => !own.Contains(f) && !Apart(piece, f, 10 * Tolerance));
    }

    // Whether two shapes are further apart than a distance: by their boxes first, as most are
    private static bool Apart(Shape one, Shape two, double far)
    {
        Box a = new(), b = new();
        Bounds.Add(one, ref a, false);
        Bounds.Add(two, ref b, false);
        return a.Distance(b) > far || (MeasureOperations.Distance(one, two).TryGetValue(out var off) && off.Value > far);
    }

    // Which edges are joined to one another by edges rounded: a number for each run of them
    private static int[] Runs(List<(Edge Edge, Corner Corner, double Contact)> strips)
    {
        var run = new int[strips.Count];
        var at = new Dictionary<Shape, int>(ShapeHasher.Instance);
        int Root(int i) => run[i] == i ? i : run[i] = Root(run[i]);
        for (int i = 0; i < run.Length; i++)
        {
            run[i] = i;
            foreach (Vertex vertex in strips[i].Edge.AllVertices())
            {
                if (!at.TryAdd(vertex, i))
                {
                    run[Root(i)] = Root(at[vertex]);
                }
            }
        }
        return [.. run.Select((_, i) => Root(i))];
    }

    // Whether the rounds of two edges, neither joined to the other by edges rounded, overlap on a face beside both: of many edges, never built
    // together, so not tried
    private static bool StripsMeet(List<(Edge Edge, Corner Corner, double Contact)> strips, int[] run)
    {
        for (int i = 0; i < run.Length; i++)
        {
            foreach (Face face in new[] { strips[i].Corner.One.Face, strips[i].Corner.Two.Face })
            {
                for (int j = i + 1; j < run.Length; j++)
                {
                    if (run[i] != run[j] && (strips[j].Corner.One.Face.IsSame(face) || strips[j].Corner.Two.Face.IsSame(face))
                        && !Apart(strips[i].Edge, strips[j].Edge, strips[i].Contact + strips[j].Contact - Tolerance))
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // Whether a result's volume and area are the shape's and what was added or taken, to what is right for that part alone: a hole closed or a
    // sliver left over can't hide in the size of the rest
    private static bool ByItsOwnSize(Shape shape, Shape result, double volume, double? area, double over, double close = 1e-6, double closeArea = 1e-6)
    {
        double before = Integral.Volume(shape), had = Integral.Area(shape);
        return Math.Abs(Integral.Volume(result) - before - volume) <= close * Math.Abs(volume) + Tolerance * over + 1e-10 * before
            && (area is not { } more || Math.Abs(Integral.Area(result) - had - more) <= closeArea * over + 10 * Tolerance * Math.Sqrt(over) + 1e-10 * had);
    }

    // The part and what was added to it as one, their faces and edges made one again where they join, and those the caller split too, as only what
    // a round takes from it is used; or their faces alone where the edges can't be
    private static Shape? Joined(Shape shape, List<Shape> pieces, out History? history)
    {
        try
        {
            return Boolean(new EngineFuse(), shape, pieces, out history, simplify: true);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return Boolean(new EngineFuse(), shape, pieces, out history, simplify: true, simplifyEdges: false);
        }
    }

    // The same specs on a later shape; null where an edge isn't one edge there, or any edge rounded doesn't end where it did, but at the points given
    private static EdgeFillet[]? Images(Shape later, EdgeFillet[] specs, IReadOnlyList<Edge> chain, History history, IReadOnlyList<Point3D>? moving)
    {
        foreach (Edge edge in chain)
        {
            Shape[] now = history.Modified(edge) is { Count: > 0 } changed ? [.. changed] : history.IsRemoved(edge) ? [] : [edge];
            if (now.Length != 1 || now[0].Type != ShapeKind.Edge)
            {
                return null;
            }
            Vertex[] ends = [.. ShapeCasts.Edge(now[0]).AllVertices()];
            if (edge.AllVertices().Select(static v => Tool.Pnt(v)).Any(p => !(moving?.Any(m => m.DistanceTo(p) <= Tolerance) ?? false)
                                                                              && !ends.Any(v => Tool.Pnt(v).DistanceTo(p) <= 10 * Tolerance)))
            {
                return null;
            }
        }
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
        return [.. specs.Select((s, i) =>
        {
            (Face Face, Box Box)[] own = [.. made.Generated(images[i].Edge).Where(static f => f.Type == ShapeKind.Face).Select(static f => (ShapeCasts.Face(f), BoxOf(f)))];
            return ((Shape)s.Edge, new Func<Face, bool>(face => !had.Contains(face) && BoxOf(face) is var box
                && own.Any(o => box.Distance(o.Box) <= 10 * Tolerance && SharesPoint(face, o.Face))));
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

        // The opening is level as far as each round reaches, and is cut back there by a part of the round's own size. No other edge rounded comes
        // within its own reach of a cut, where it would end short
        double back = PastReach * planes.Min(static p => p.Min(static m => Math.Min(m.Cut.On1, m.Cut.Corner.Length)));
        var blocks = new List<Shape>();
        Mouth[] all = [.. planes.SelectMany(static p => p)];
        foreach (Mouth mouth in all)
        {
            if (!IsLevel(neighbours, mouth, mouth.Cut.Corner.One) || !IsLevel(neighbours, mouth, mouth.Cut.Corner.Two))
            {
                return null;
            }
            double reach = (1 + PastReach) * mouth.Cut.On1;
            var frame = new Frame3D(mouth.At, mouth.Out);
            Point3D from = mouth.At.Translated(new Vector3D(frame.XDirection) * -reach + new Vector3D(frame.YDirection) * -reach - new Vector3D(mouth.Out) * back);
            Shape block = new MakeBox(new Frame3D(from, frame.ZDirection, frame.XDirection), 2 * reach, 2 * reach, 2 * back).Shape();
            if (chain.Any(e => !e.IsSame(mouth.Cut.Corner.Edge) && !Apart(block, e, all.Any(m => m.Cut.Corner.Edge.IsSame(e)) ? Tolerance : mouth.Cut.On1 + Tolerance)))
            {
                return null;
            }
            blocks.Add(block);
        }
        if (Boolean(new EngineCut(), shape, blocks, out History? history) is not { } shorter || shorter.AllSolids().Length != 1
            || Images(shorter, specs, chain, history!, [.. all.Select(static m => m.At)]) is not { } there || Carrying(shorter, there, build) is not { } rounded)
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
        foreach (Mouth mouth in all)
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
            // Nothing of the part comes to it but what stands at the edge's end: a hole there is in the piece cut away, where the round didn't meet it
            Shape rest = new ApiMakePrism(sections[0], way * back).Shape();
            var own = new HashSet<Shape>(neighbours.Faces(mouth.Cut.Corner.Edge).Select(static f => (Shape)f), ShapeHasher.Instance);
            if (shape.AllFaces().Any(f => !own.Contains(f) && !Apart(rest, f, 10 * Tolerance) && !OnlyAtOpening(rest, f, mouth)))
            {
                return null;
            }
            tools.Add(rest);
            more += mouth.Cut.Section * back;
            area += (mouth.Cut.NewWidth - mouth.Cut.On1 - mouth.Cut.On2) * back;
        }
        if (Boolean(new EngineFuse(), tools[0], tools.Skip(1), out _, simplify: true) is not { } fill || Boolean(new EngineFuse(), shape, [.. fill.AllSolids()], out History? made, simplify: true, keepSplits: true) is not { } result
            || result.AllSolids().Length != 1 || !ByItsOwnSize(shape, result, more, area, Integral.Area(fill))
            || Checked(shape, result.AllSolids()[0], made!, more, area, NewFaces(shape, specs, there, rounded.Value), ownSize: true) is not { } proved)
        {
            return null;
        }
        Interlocked.Increment(ref s_openingsBuilt);
        return proved;
    }

    // Whether the wall beside an edge ends level with the opening as far as the round reaches on it
    private static bool IsLevel(Neighbours neighbours, in Mouth mouth, in Side side)
    {
        Edge[] edges = [.. neighbours.Edges(side.Face).Where(e => !Tool.Degenerated(e))];
        for (int i = 1; i <= 8; i++)
        {
            Vertex point = new MakeVertex(mouth.At.Translated(new Vector3D(side.Inward) * (mouth.Cut.On1 * i / 8))).Vertex();
            if (!edges.Any(e => MeasureOperations.Distance(e, point).TryGetValue(out var off) && off.Value <= 10 * Tolerance))
            {
                return false;
            }
        }
        return true;
    }

    // Whether a face comes to the piece added at an opening at the opening itself alone, as the rounding there does
    private static bool OnlyAtOpening(Shape piece, Face face, Mouth mouth)
    {
        if (Boolean(new EngineCommon(), face, [piece], out _) is not { } met || met.AllFaces().Length > 0)
        {
            return false;
        }
        foreach (Edge edge in face.AllEdges().Where(static e => !Tool.Degenerated(e)))
        {
            if (Boolean(new EngineCommon(), edge, [piece], out _) is not { } inside
                || inside.AllVertices().Any(v => new Vector3D(mouth.At, Tool.Pnt(v)).Dot(new Vector3D(mouth.Out)) < -10 * Tolerance))
            {
                return false;
            }
        }
        return true;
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
