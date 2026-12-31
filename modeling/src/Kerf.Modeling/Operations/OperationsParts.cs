using System.Globalization;

namespace Kerf.Modeling;

// A solid's corners cut off, and pipes (lane PFA, decisions 4030 and 4031)
public static partial class Operations
{
    /// <summary>
    /// <paramref name="target"/>, a part, with the corners at the vertices cut off flat, <paramref name="distance"/> from each along the edges
    /// that meet there. (<see cref="Chamfer(IShape, IEnumerable{Edge}, double, Kerf.Fillets.ChamferOptions?)"/> chamfers edges.)
    /// </summary>
    /// <remarks>
    /// The corner must stick out, and be made of straight edges and flat faces: three, or more where the points at the distance along them lie in
    /// one plane. The distance is up to the shortest edge's length; along an edge both of whose ends are cut, up to half of it. A cut that
    /// would leave the part in more pieces, as under a pin that stands on the corner, is refused. The corners
    /// are cut by one Boolean, so <see cref="Select.New"/> gives the new edges.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="distance"/> isn't finite and more than zero.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.ChamferFailed"/> for a corner that isn't as above, with the vertex, and where the distance
    /// is too long the most that fits as its <see cref="DiagnosticValue.Limit"/>; <see cref="ModelingDiagnostics.ForeignSelection"/> when a vertex
    /// isn't the target's own.
    /// </returns>
    public static Result<Part> Chamfer(Part target, IEnumerable<Vertex> vertices, double distance)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        var list = Selection(vertices, nameof(vertices), "vertex", "to chamfer");
        ChamferSizes(distance, null, null);
        return Failures.Try(() => CornersCut(target, [.. list.Select(v => (Vertex)v)], distance));
    }

    private static Part CornersCut(Part target, IReadOnlyList<Vertex> vertices, double distance)
    {
        if (Failures.Foreign(target.Shape.Vertices().Select(v => (Shape)v), [.. vertices], "vertex", "to chamfer") is { } foreign)
            throw foreign;
        var distinct = new List<Vertex>();
        foreach (var vertex in vertices)
            if (!distinct.Any(v => v.IsSame(vertex)))
                distinct.Add(vertex);
        var (tools, removed) = InFrame.Run(CornerToolsNear, WarningLog.OpenIn, target.Shape, (IReadOnlyList<Vertex>)distinct, distance);
        var cut = Failures.Get(target.Subtract(tools), () => "chamfer the corners");
        // No more than the corners themselves (less where a hole runs into one)
        var gone = target.Volume - cut.Volume;
        if (cut.IsEmpty || !(gone > 0) || gone > removed * (1 + 1e-6) + 1e-9 * target.Volume)
            throw Failures.Expected(ModelingDiagnostics.ChamferFailed, string.Create(CultureInfo.InvariantCulture,
                $"The corners cut off came out wrong: {gone:G6} was removed, where the corners hold {removed:G6}."), shapes: [.. distinct.Select(v => (Shape)v)]);
        // What stood on a corner mustn't be left loose beside the part (decision 4189)
        if (cut.Solids().Count > target.Solids().Count)
            throw Failures.Expected(ModelingDiagnostics.ChamferFailed, string.Create(CultureInfo.InvariantCulture,
                $"Cutting {(distinct.Count == 1 ? "the corner" : "the corners")} {distance:G6} along the edges would leave the part in {cut.Solids().Count} pieces, where it was in {target.Solids().Count}: "
                + $"something that stands there would lose its foot, or the part would come apart. Cut less, or cut the corner before adding what stands on it."), shapes: [.. distinct.Select(v => (Shape)v)]);
        return cut;
    }

    // What is cut away at each corner, and its volume in all
    [NearOrigin]
    private static (ShapeList<Shape> Tools, double Removed) CornerToolsNear(Shape target, IReadOnlyList<Vertex> distinct, double distance)
    {
        var (edges, faces) = (target.Edges(), target.Faces());
        var tools = new List<Shape>();
        double removed = 0;
        // An edge cut at both ends has half its length for each
        (Edge Edge, bool Shared, double Room) Room(Edge edge)
        {
            var shared = distinct.Count(o => edge.Vertices().Any(w => w.IsSame(o))) > 1;
            return (edge, shared, edge.Length / (shared ? 2 : 1));
        }
        foreach (var vertex in distinct)
        {
            var v = vertex.Point;
            ModelingException Refused(string why) => Failures.Expected(ModelingDiagnostics.ChamferFailed, $"The corner at {Formatting.Point(v)} can't be cut off: {why}", shapes: vertex);
            var meeting = edges.Where(e => e.Vertices().Any(w => w.IsSame(vertex))).ToList();
            var sides = faces.Where(f => f.Vertices().Any(w => w.IsSame(vertex))).ToList();
            if (meeting.Any(e => e.GeometryKind != GeometryKind.Line) || sides.Any(f => !f.TryGetPlane(out _)))
                throw Refused("a curved edge or face meets there, and only straight edges between flat faces have a flat cut at a distance along each.");
            if (meeting.Count < 3 || sides.Count != meeting.Count)
                throw Refused($"{meeting.Count} edges and {sides.Count} faces meet there, which is no one corner of a solid.");
            if (meeting.Select(e => Room(e)).MinBy(m => m.Room) is var least && distance > least.Room * (1 + 1e-12) + 1e-12)
            {
                // The most that fits is the least over all the corners given, so that asking for it is no second refusal (decision 4189)
                var most = distinct.SelectMany(o => edges.Where(e => e.GeometryKind == GeometryKind.Line && e.Vertices().Any(w => w.IsSame(o)))).Min(e => Room(e).Room);
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.ChamferFailed, string.Create(CultureInfo.InvariantCulture,
                    $"The corner at {Formatting.Point(v)} can't be cut {distance:G6} along its edges: one of them is {least.Edge.Length:G6} long{(least.Shared ? ", and is cut at both ends" : "")}. "
                    + $"The most that fits {(most < least.Room ? "all the corners" : "it")} is {Formatting.Number(most)}.")).WithShapes([vertex, least.Edge]).WithValue(DiagnosticValue.Limit, most)]);
            }
            var ways = meeting.Select(e => (Edge: e, Way: (e.PositionAt(0).DistanceTo(v) < e.PositionAt(1).DistanceTo(v) ? e.PositionAt(1) : e.PositionAt(0)) - v))
                              .Select(e => (e.Edge, Way: e.Way.Normalized())).ToList();
            if (sides.Any(f => ways.Any(w => f.NormalAt().Dot(w.Way) > 1e-9)))
                throw Refused("it doesn't stick out: an edge there runs outside one of its faces, so a flat cut would fill rather than remove.");
            // The points round the corner, each beside the next on a face between their edges
            var ring = new List<Point3D>();
            var (at, from) = (0, sides[0]);
            var used = new HashSet<int>();
            while (used.Add(at))
            {
                ring.Add(v + ways[at].Way * distance);
                var along = sides.Where(f => f.Edges().Any(e => e.IsSame(ways[at].Edge))).ToList();
                if (along.Count != 2)
                    throw Refused("an edge there isn't between two of its faces.");
                var face = along[0].IsSame(from) ? along[1] : along[0];
                at = ways.FindIndex(w => !w.Edge.IsSame(ways[at].Edge) && face.Edges().Any(e => e.IsSame(w.Edge)));
                from = face;
                if (at < 0)
                    throw Refused("its faces don't go round it.");
            }
            if (ring.Count != meeting.Count)
                throw Refused("more than one corner of the solid meets there.");
            var across = (ring[1] - ring[0]).Cross(ring[2] - ring[0]);
            if (ring.Skip(3).Any(p => Math.Abs((p - ring[0]).Dot(across.Normalized())) > 1e-9 * distance + 1e-10))
                throw Refused($"{ring.Count} edges meet there, and the points {distance.ToString("G6", CultureInfo.InvariantCulture)} along them aren't in one plane.");
            var bounding = new List<Shape> { FaceExtensions.MakeFromWires(ShapeBuilders.PolygonWire([.. ring, ring[0]]), null, null) };
            for (int i = 0; i < ring.Count; i++)
                bounding.Add(FaceExtensions.MakeFromWires(ShapeBuilders.PolygonWire([v, ring[i], ring[(i + 1) % ring.Count], v]), null, null));
            var tool = SolidOf(bounding);
            tools.Add(tool);
            for (int i = 1; i + 1 < ring.Count; i++)
                removed += Math.Abs((ring[0] - v).Dot((ring[i] - v).Cross(ring[i + 1] - v))) / 6;
        }
        return (new(tools), removed);
    }

    // A solid of flat faces that close
    private static Solid SolidOf(List<Shape> faces)
    {
        var shell = TopoUtil.SewFaces(faces, 1e-9).Shells().Single();
        var solid = SolidExtensions.MakeSolid(shell);
        return solid.Volume < 0 ? (Solid)((Shape)solid).Reversed() : solid;
    }

    /// <summary>
    /// A round pipe or rod along a path: <paramref name="radius"/> outside, and <paramref name="wall"/> thick with the bore open at its ends, or solid if that is
    /// null. It is <see cref="Sweep(Sketch, IShape1D, ModelSweepOptions?)"/> of its section, square to the path where it starts.
    /// </summary>
    /// <param name="path">The middle of the pipe: an edge, or a wire or other joined curve, open or closed.</param>
    /// <param name="radius">The outside radius.</param>
    /// <param name="wall">The wall's thickness, inwards from the radius; null for a solid rod.</param>
    /// <param name="options">The sweep's settings (what to do at corners, which are refused by default); null for the defaults.</param>
    /// <returns>
    /// The pipe with the sweep's report, or a failure: <see cref="ModelingDiagnostics.PipeFailed"/> where the wall leaves no bore, with the radius as its
    /// <see cref="DiagnosticValue.Limit"/>; and as the sweep fails, <see cref="ModelingDiagnostics.SweepTooTight"/> where the path bends tighter than
    /// the pipe is wide, and <see cref="ModelingDiagnostics.SweepCorner"/> at a corner.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="path"/> is null.</exception>
    /// <exception cref="ArgumentException">The path is empty.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius or the wall isn't finite and more than zero.</exception>
    public static Result<Swept<Part>> Pipe(IShape1D path, double radius, double? wall = null, ModelSweepOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(path);
        if (!(double.IsFinite(radius) && radius > 0))
            throw new LayerArgumentOutOfRangeException(nameof(radius), radius, "A pipe's radius must be finite and more than zero.");
        if (wall is { } given && !(double.IsFinite(given) && given > 0))
            throw new LayerArgumentOutOfRangeException(nameof(wall), wall, "A pipe's wall must be finite and more than zero; leave it out for a solid rod.");
        if (path.AsShape().Edges().All(e => e.IsEmpty))
            throw new LayerArgumentException("The path of the pipe is empty.", nameof(path));
        if (wall >= radius)
            return Result<Swept<Part>>.Failure(Diagnostic.Error(ModelingDiagnostics.PipeFailed, string.Create(CultureInfo.InvariantCulture,
                $"A wall {wall:G6} thick leaves no bore in a pipe of radius {radius:G6}: make it less than the radius, or leave it out for a solid rod."))
                .WithShapes(path.AsShape()).WithValue(DiagnosticValue.Limit, radius));
        return Failures.Try(() =>
        {
            options ??= ModelSweepOptions.Default;
            var line = TopoUtil.AsWire(path);
            var frame = Frame3D.At(line.PositionAt(0), zDirection: line.TangentAt(0.0));
            var face = FaceExtensions.MakeFromWires(ShapeBuilders.CircleWire(radius, frame),
                                                    wall is { } w ? [ShapeBuilders.CircleWire(radius - w, frame)] : null, null);
            var swept = SweepOrThrow([face], path, options).As<Part>();
            // Along lines and arcs without a corner a circle sweeps out cylinders and tori, exactly; along anything else its
            // walls are fitted, to the tolerance the sweep was given, which says how close they were asked to be, not how close they are
            Assured.Inputs([path]);
            if (SweepChecks.Exact(line, face.Edges(), options) && swept.Report.Corners.IsEmpty)
                Assured.Exact("a pipe along lines and arcs: cylinders and tori, exact by representation");
            else
            {
                Assured.Figure(new Figure(swept.Report.AppliedTolerance.Value, FigureBasis.Estimate));
                Assured.Tolerance(swept.Report.AppliedTolerance);
            }
            return swept;
        });
    }
}
