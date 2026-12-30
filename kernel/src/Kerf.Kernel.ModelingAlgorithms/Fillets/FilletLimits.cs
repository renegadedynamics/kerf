// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Fillets;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Geometry;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Fillets;

/// <summary>
/// Fillets and chamfers on straight edges between planes where a face just disappears (decision 1847; docs/fillet-design.md):
/// ChFi3d's analytic case refuses a contact line that lies exactly on a face's boundary, and it has no way to remove a face,
/// though the answer is exact. Its result is checked against the volume and area the geometry gives, and if they differ,
/// it isn't used.
/// </summary>
/// <remarks>Also whole circles between surfaces turned about one axis, by a turned tool and Pappus, once ChFi3d has failed (decision 1905).
/// And the arithmetic of how large such a fillet can be (<see cref="Fit"/>), which is asked before ChFi3d: a size
/// within tolerance of the limit is the limit, and one past it is refused at once (decision 1898).</remarks>
internal static partial class FilletLimits
{
    private const double Tolerance = Tolerances.Linear;

    // How many of the shape's tolerances wide a strip of a face has to be for a tool to leave it
    private const double TooNarrow = 10;

    // The most a radius is moved for that, in the model's units, whatever the shape's tolerance (the owner, decision 1912)
    private const double LargestMove = 1e-6;

    // The cosine of 0.2 radians, twice the angle ChFi3d's test of tangency allows
    private const double WellApart = 0.98;

    /// <summary>Which faces and edges meet where, so that a large shape's edges aren't each a search of the whole shape. Every fillet
    /// asks this now, so only which faces an edge is on is found for the whole shape, and the rest when a case at a limit needs it.</summary>
    internal sealed class Neighbours
    {
        private readonly Shape _shape;
        private readonly Dictionary<Shape, List<Face>> _facesOfEdge = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, Dictionary<Shape, Edge>> _edgesOfFace = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, Direction3D?> _normals = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, int> _turns = new(ShapeHasher.Instance);
        private Dictionary<Shape, List<Face>>? _facesOfVertex;
        private Dictionary<Shape, List<Edge>>? _edgesOfVertex;

        public Neighbours(Shape shape)
        {
            _shape = shape;
            foreach (Face face in shape.AllFaces())
            {
                foreach (Edge edge in face.AllEdges())
                {
                    Add(_facesOfEdge, edge, face);
                }
            }
        }

        private Dictionary<Shape, Edge> OwnEdges(Face face)
        {
            if (!_edgesOfFace.TryGetValue(face, out Dictionary<Shape, Edge>? own))
            {
                own = new Dictionary<Shape, Edge>(ShapeHasher.Instance);
                foreach (Edge edge in face.AllEdges())
                {
                    own.TryAdd(edge, edge);
                }
                _edgesOfFace[face] = own;
            }
            return own;
        }

        private void FindVertices()
        {
            _facesOfVertex = new(ShapeHasher.Instance);
            _edgesOfVertex = new(ShapeHasher.Instance);
            foreach (Face face in _shape.AllFaces())
            {
                foreach (Vertex vertex in face.AllVertices())
                {
                    Add(_facesOfVertex, vertex, face);
                }
            }
            foreach (Edge edge in _shape.AllEdges())
            {
                foreach (Vertex vertex in edge.AllVertices())
                {
                    Add(_edgesOfVertex, vertex, edge);
                }
            }
        }

        /// <summary>The outward normal of a planar face, or null for any other. Asked once a face, as a surface's adaptor
        /// on a face of many edges isn't cheap.</summary>
        public Direction3D? Normal(Face face)
        {
            if (!_normals.TryGetValue(face, out Direction3D? normal))
            {
                var surface = new FaceSurfaceAdaptor(face);
                normal = surface.GetType() == SurfaceKind.Plane ? OutwardNormal(face, surface.Plane()) : null;
                _normals[face] = normal;
            }
            return normal;
        }

        /// <summary>The face's edges, each as the face holds it.</summary>
        public IReadOnlyCollection<Edge> Edges(Face face) => OwnEdges(face).Values;

        /// <summary>The edge as the face holds it, with its orientation there.</summary>
        public Edge Oriented(Face face, Edge edge) => OwnEdges(face)[edge];

        /// <summary>Which way the edge bends (<see cref="FilletLimits.Turn"/>), worked out once.</summary>
        public int Turn(Edge edge)
        {
            if (!_turns.TryGetValue(edge, out int turn))
            {
                _turns[edge] = turn = TurnOf(this, edge);
            }
            return turn;
        }

        public IReadOnlyList<Face> Faces(Edge edge) => _facesOfEdge.TryGetValue(edge, out List<Face>? faces) ? faces : [];

        public IReadOnlyList<Face> Faces(Vertex vertex)
        {
            if (_facesOfVertex is null)
            {
                FindVertices();
            }
            return _facesOfVertex!.TryGetValue(vertex, out List<Face>? faces) ? faces : [];
        }

        public IReadOnlyList<Edge> Edges(Vertex vertex)
        {
            if (_edgesOfVertex is null)
            {
                FindVertices();
            }
            return _edgesOfVertex!.TryGetValue(vertex, out List<Edge>? edges) ? edges : [];
        }

        private static void Add<T>(Dictionary<Shape, List<T>> map, Shape key, T value)
            where T : struct, IShape<T>
        {
            if (!map.TryGetValue(key, out List<T>? list))
            {
                map[key] = list = [];
            }
            if (!list.Any(v => v.AsShape().IsSame(value.AsShape())))
            {
                list.Add(value);
            }
        }
    }

    /// <summary>One face beside a straight edge.</summary>
    /// <param name="Face">The face.</param>
    /// <param name="Normal">Its outward normal.</param>
    /// <param name="Inward">The direction in the face, square to the edge, pointing into it.</param>
    /// <param name="Width">The distance to the opposite edge of a rectangular face that a tangent contact can't pass, or null when
    /// the face isn't like that, as nothing is then known.</param>
    /// <param name="Opposite">That opposite edge, which a second fillet may share the width with.</param>
    /// <param name="Tolerance">How closely the shape knows that width: see <see cref="WidthTolerance"/>.</param>
    /// <param name="Strip">The width is a strip's of a face that isn't four-sided, as an L's arm (unit 18E): at it, ChFi3d isn't trusted.</param>
    private readonly record struct Side(Face Face, Direction3D Normal, Direction3D Inward, double? Width, Edge Opposite, double Tolerance, bool Strip = false);

    /// <summary>A straight edge between two planes.</summary>
    private readonly record struct Corner(Edge Edge, Point3D Start, Point3D End, Side One, Side Two)
    {
        public Direction3D Along => new(new Vector3D(Start, End));

        public double Length => Start.DistanceTo(End);

        /// <summary>The angle between the faces, on the side away from the material when the corner is convex.</summary>
        public double Angle => One.Inward.AngleRadiansTo(Two.Inward);

        /// <summary>The material is the wedge between the faces: a fillet here cuts, rather than adds.</summary>
        public bool IsConvex => One.Normal.Dot(Two.Inward) < 0;

        /// <summary>How far along each face a fillet's contact lies, for each unit of radius.</summary>
        public double ContactPerRadius => 1 / Math.Tan(Angle / 2);
    }

    /// <summary>How one size stands against the faces beside some edges.</summary>
    /// <param name="Limit">The most that fits: above it, a contact line would lie off its face.</param>
    /// <param name="Above">Past the limit by more than the shape's tolerance: proved not to fit.</param>
    /// <param name="AtLimit">Within the shape's tolerance of the limit, either way: it is the limit.</param>
    /// <param name="Over">The edges that don't fit, when it's above.</param>
    /// <param name="Band">How near the limit a size is taken as the limit, in the size's own units: the tolerance of the face that
    /// sets it, over the contact's distance for each unit of size.</param>
    /// <param name="Inset">The limit is where an edge's contact on a convex face closes to a point (unit 18C), not a face's width.</param>
    /// <param name="Strip">The limit is an arm of a face that turns back into itself, a strip between parallel edges (unit 18E).</param>
    /// <param name="At">The edges whose size is at their limit, within tolerance: those an error at the limit names, not every edge
    /// given (Swarf's request 14: a diagnostic's shapes are only those it knows to be concerned).</param>
    public readonly record struct Fit(double Limit, bool Above, bool AtLimit, IReadOnlyList<Edge> Over, double Band, bool Inset = false, bool Strip = false,
                                      IReadOnlyList<Edge>? At = null);

    /// <summary>The upper limit on one radius for all these edges, from the straight ones between planes beside a rectangular
    /// face or a convex polygon: no tangent fillet fits above it. Null if none of the edges gives a limit.</summary>
    public static SizeBound? LargestRadius(Shape shape, IEnumerable<Edge> edges) =>
        Quietly(() => JudgeFillet(shape, [.. edges], 0)) is { } fit ? new SizeBound(fit.Limit, fit.Band) : null;

    /// <summary>As <see cref="LargestRadius"/>, for one chamfer length on both faces, which has the same limit as a contact's distance.</summary>
    public static SizeBound? LargestChamfer(Shape shape, IEnumerable<Edge> edges) =>
        Quietly(() => JudgeChamfer(shape, [.. edges], 0)) is { } fit ? new SizeBound(fit.Limit, fit.Band) : null;

    /// <summary>How one radius on all these edges stands, or null if the specs don't give one radius or the edges give no limit.</summary>
    public static Fit? Judge(Shape shape, EdgeFillet[] specs) =>
        specs.Any(s => s.Varies) || specs.Any(s => s.Radius != specs[0].Radius)
            ? null
            : Quietly(() => JudgeFillet(shape, [.. specs.Select(s => s.Edge)], specs[0].Radius));

    /// <summary>As for a fillet, for a chamfer of one length on both faces, measured from the edge: a chamfer's length has the same
    /// limit as a contact's distance.</summary>
    public static Fit? Judge(Shape shape, EdgeChamfer[] specs, ChamferOptions options) =>
        options.Mode != ChamferMode.ByDistances || specs.Any(s => s.Angle?.Radians is not null || (s.SecondDistance is { } d2 && d2 != s.Distance) || s.Distance != specs[0].Distance)
            ? null
            : Quietly(() => JudgeChamfer(shape, [.. specs.Select(s => s.Edge)], specs[0].Distance));

    // A chamfer's length against the widths of four-sided faces, the insets of planar ones (unit 18C) and, where an inset says nothing,
    // what a convex polygon's contact lines leave of it (unit 18D), with one map of the shape
    private static Fit? JudgeChamfer(Shape shape, Edge[] edges, double size)
    {
        var neighbours = new Neighbours(shape);
        Dictionary<Shape, Corner> corners = Corners(neighbours, edges);
        var judged = new HashSet<Shape>(ShapeHasher.Instance);
        return Merged(Merged(Judge(corners, size, static _ => 1), Insets(neighbours, edges, size, judged: judged)), Polygons(neighbours, corners, size, static _ => 1, judged));
    }

    // A radius against the widths of four-sided faces, the arms of faces that turn back into themselves, and the insets of convex planar
    // faces (unit 18E), and where an inset says nothing, what a convex polygon's contact lines leave of it (unit 18D), with one map of the
    // shape: each edge's contact for each unit of radius is its corner's own
    private static Fit? JudgeFillet(Shape shape, Edge[] edges, double size)
    {
        var neighbours = new Neighbours(shape);
        Dictionary<Shape, Corner> corners = Corners(neighbours, edges);
        Func<Edge, double?> perSize = e => corners.TryGetValue(e, out Corner c) && c.Length > 0 ? c.ContactPerRadius : null; // a rim's isn't straight
        var judged = new HashSet<Shape>(ShapeHasher.Instance);
        return Merged(Merged(Judge(corners, size, static corner => corner.ContactPerRadius), Insets(neighbours, edges, size, perSize, judged)),
                      Polygons(neighbours, corners, size, static corner => corner.ContactPerRadius, judged));
    }

    // A shape this can't read has no limit it knows of: the algorithm's turn, which this mustn't stop
    private static Fit? Quietly(Func<Fit?> judge)
    {
        try
        {
            return judge();
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null;
        }
    }

    private static Fit? Judge(Dictionary<Shape, Corner> corners, double size, Func<Corner, double> contactPerSize)
    {
        double? largest = null;
        double band = 0;
        bool atLimit = false, strip = false;
        var over = new List<Edge>();
        var at = new List<Edge>();
        foreach ((Corner corner, Side side) in Sides(corners.Values))
        {
            if (side.Width is { } width)
            {
                double demand = contactPerSize(corner) + (!side.Opposite.IsDefault && corners.TryGetValue(side.Opposite, out Corner opposite) ? contactPerSize(opposite) : 0);
                if (width / demand < (largest ?? double.MaxValue))
                {
                    largest = width / demand;
                    band = side.Tolerance / demand;
                }
                double past = size * demand - width;
                if (past > side.Tolerance && !over.Any(e => e.IsSame(corner.Edge)))
                {
                    over.Add(corner.Edge);
                }
                bool here = Math.Abs(past) <= side.Tolerance;
                if (here && !at.Any(e => e.IsSame(corner.Edge)))
                {
                    at.Add(corner.Edge);
                }
                atLimit |= here;
                strip |= here && side.Strip;
            }
        }

        if (largest is not { } limit)
        {
            return null;
        }

        // Without the last bits of the tangent's rounding: well within the tolerance, and 10 reads as 10
        double rounded = Math.Round(limit, 9);
        return new Fit(rounded > 0 ? rounded : limit, over.Count > 0, atLimit && over.Count == 0, over, band, Strip: strip && atLimit && over.Count == 0, At: at);
    }

    /// <summary>The error for a size that doesn't fit, or that only just does and couldn't be built; null for one below the limit.</summary>
    public static Diagnostic? TooLarge(Fit fit, EdgeFillet[] specs) =>
        Message([.. specs.Select(s => s.Edge)], "fillet", "radius", specs[0].Radius, fit);

    /// <inheritdoc cref="TooLarge(Fit, EdgeFillet[])"/>
    public static Diagnostic? TooLarge(Fit fit, EdgeChamfer[] specs) =>
        Message([.. specs.Select(s => s.Edge)], "chamfer", "length", specs[0].Distance, fit);

    /// <summary>The error for a chamfer of two lengths on one edge that doesn't fit, or null.</summary>
    public static Diagnostic? TooLarge(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options)
    {
        if (options.Mode == ChamferMode.ByDistances && specs.Length == 1 && specs[0].Angle?.Radians is null && specs[0].SecondDistance is { } second && second != specs[0].Distance)
        {
            var neighbours = new Neighbours(shape);
            return (Read(neighbours, specs[0].Edge) ?? ReadRim(neighbours, specs[0].Edge)) is { } corner ? TwoLengths(corner, specs[0].Distance, second, referenceFaces[0]) : null;
        }
        return null;
    }

    private static Diagnostic? TwoLengths(in Corner corner, double onReference, double onOther, Face reference)
    {
        bool oneIsReference = corner.One.Face.IsSame(reference);
        double on1 = oneIsReference ? onReference : onOther, on2 = oneIsReference ? onOther : onReference;
        foreach ((Side side, double length) in new[] { (corner.One, on1), (corner.Two, on2) })
        {
            if (side.Width is { } width && length > width + side.Tolerance)
            {
                Edge edge = corner.Edge;
                return Diagnostic.Error(FilletDiagnostics.TooLarge,
                    $"The chamfer with a length of {length:G6} is too large for {Edges([edge])}: the face it's measured on is {width:G6} wide.").WithShapes([edge])
                    .WithValue(DiagnosticValue.Limit, width);
            }
        }
        return null;
    }

    private static Diagnostic? Message(Edge[] edges, string what, string size, double value, Fit fit)
    {
        if (fit.Above)
        {
            // To twelve figures: given back as the size, what this says fits is within tolerance of the limit, at any size of shape.
            // The size asked for gets as many as it takes to differ from that
            string most = fit.Limit.ToString("G12", CultureInfo.CurrentCulture);
            string asked = value.ToString("G6", CultureInfo.CurrentCulture);
            asked = asked == fit.Limit.ToString("G6", CultureInfo.CurrentCulture) ? value.ToString("G15", CultureInfo.CurrentCulture) : asked;
            string where = fit.Inset ? "its edge on a face beside them closes to a point" : "it uses up the whole width of a face beside the edge";
            return Diagnostic.Error(FilletDiagnostics.TooLarge,
                $"The {what} with a {size} of {asked} is too large for {Edges(edges)}: the most that fits is {most}, where {where}.")
                .WithShapes(fit.Over.Select(e => (Shape)e))
                .WithValue(DiagnosticValue.Limit, fit.Limit);
        }
        if (fit.AtLimit)
        {
            string does = fit.Inset ? $"closes its edge on a face beside {Edges(edges)} to a point" : $"uses up the whole width of a face beside {Edges(edges)}";
            return Diagnostic.Error(FilletDiagnostics.TooLarge,
                $"The {what} with a {size} of {fit.Limit:G6} {does}, and this case can't be built yet: try a slightly smaller {size}.")
                .WithShapes((fit.At ?? []).Select(e => (Shape)e))
                .WithValue(DiagnosticValue.Limit, fit.Limit);
        }
        return null;
    }

    // A coordinate in a message, its noise left out
    private static string Tidy(double c) => (Math.Round(c, 6) + 0.0).ToString("G6", CultureInfo.InvariantCulture); // no minus nought

    private static string Edges(Edge[] edges)
    {
        if (edges.Length != 1)
        {
            return $"these {edges.Length} edges";
        }
        Vertex[] ends = [.. edges[0].AllVertices()];
        if (ends.Length != 2)
        {
            var curve = new EdgeCurveAdaptor(edges[0]);
            if (curve.GetType() == CurveKind.Circle)
            {
                Circle3D circle = curve.Circle();
                return $"the circular edge of radius {circle.Radius:G6} at {LocalFrame.Said(circle.Origin, Tidy)}";
            }
            return "this edge";
        }
        if (new EdgeCurveAdaptor(edges[0]) is var bent && bent.GetType() != CurveKind.Line) // the middle of its ends is off the edge
        {
            return $"the edge at {LocalFrame.Said(bent.Value((bent.FirstParameter() + bent.LastParameter()) / 2), Tidy)}";
        }
        Point3D a = Tool.Pnt(ends[0]), b = Tool.Pnt(ends[1]);
        return $"the edge at {LocalFrame.Said(new Point3D((a.X + b.X) / 2, (a.Y + b.Y) / 2, (a.Z + b.Z) / 2), Tidy)}";
    }

    /// <summary>The fillet, if each edge is a straight one between planes, the edges share no vertex, and a face just disappears.</summary>
    public static EngineOutcome? Fillet(Shape shape, EdgeFillet[] specs, FilletOptions options)
    {
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(s => s.Varies))
        {
            return null;
        }
        return Safely(() => Build(shape, specs.Select(s => (s.Edge, (s.Radius, s.Radius), (double?)s.Radius))));
    }

    /// <summary>What's built once ChFi3d has failed: the fillet, if the edges are whole circles between surfaces turned about their axes, or straight between planes, meeting or not.</summary>
    public static EngineOutcome? AfterAlgorithm(Shape shape, EdgeFillet[] specs, FilletOptions options)
    {
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(s => s.Varies))
        {
            return null;
        }
        return Safely(() => BuildRims(shape, specs) ?? BuildCorners(shape, specs) ?? BuildCornersOnUnified(shape, specs) ?? BuildBlends(shape, specs)
                                  ?? BuildSpheres(shape, specs) ?? BuildConvexFirst(shape, specs, options) ?? BuildReseamed(shape, specs, options));
    }

    /// <summary>The chamfer, under the same conditions as <see cref="Fillet"/>; a chamfer by an angle isn't handled.</summary>
    public static EngineOutcome? Chamfer(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options)
    {
        if (options.Mode != ChamferMode.ByDistances || specs.Any(s => s.Angle?.Radians is not null))
        {
            return null;
        }
        return Safely(() => Build(shape, specs.Select(s => (s.Edge, (s.Distance, s.SecondDistance ?? s.Distance), (double?)null)), referenceFaces)
                            ?? BuildChamferRims(shape, specs, referenceFaces)
                            ?? (Judge(shape, specs, options) is { Above: true } || specs.Any(s => (s.SecondDistance is { } d2 && d2 != s.Distance) || s.Distance != specs[0].Distance)
                                ? null : ConvexChamfer(shape, [.. specs.Select(static s => s.Edge)], specs[0].Distance, meeting: false)));
    }

    // Nothing here may mask ChFi3d's failure, which has already happened
    // An expected failure (a measure unconfirmed, a point undecided, a fit unwatched; ExpectedFailures.Is) proves nothing either: no construction, so the
    // caller refuses or falls back as for any other failure here, never building on it (lane SCP; the full run's
    // ExpectedFailureGuardTests found one escaping through the end check's classifier)
    private static EngineOutcome? Safely(Func<EngineOutcome?> build)
    {
        try
        {
            return build();
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null;
        }
    }

    // sizes: a chamfer's distances on the reference face and the other; a fillet's radius twice, and also as radius
    private static EngineOutcome? Build(Shape shape, IEnumerable<(Edge Edge, (double A, double B) Sizes, double? Radius)> items, Face[]? referenceFaces = null)
    {
        var parts = items.ToArray();
        if (shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var cuts = new Cutter[parts.Length];
        for (int i = 0; i < parts.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            if (Read(neighbours, parts[i].Edge) is not { } corner || !EndsSquare(neighbours, corner))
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
            cuts[i] = new Cutter(corner, on1, on2, parts[i].Radius);
        }

        // The edges have to be apart: convex and concave ones are each one Boolean, the concave first (unit 18E)
        for (int i = 0; i < cuts.Length; i++)
        {
            Cancellation.ThrowIfRequested(); // pairs of edges: millions, for thousands
            for (int j = i + 1; j < cuts.Length; j++)
            {
                if (cuts[i].Corner.Edge.IsSame(cuts[j].Corner.Edge) || cuts[i].Corner.Edge.AllVertices().Any(v => cuts[j].Corner.Edge.AllVertices().Any(w => w.IsSame(v))))
                {
                    return null;
                }
            }
        }

        // Only at a limit: a face used up. A hair past one (or short of it) is the limit; further past, nothing fits.
        bool atLimit = false;
        foreach (Cutter cut in cuts)
        {
            Cancellation.ThrowIfRequested(); // every cut's demand on each side: quadratic too
            foreach (Side side in new[] { cut.Corner.One, cut.Corner.Two })
            {
                if (side.Width is { } width)
                {
                    double demand = cuts.Sum(c => c.ContactOn(side.Face));
                    if (demand > width + side.Tolerance)
                    {
                        return null;
                    }
                    if (demand >= width - side.Tolerance)
                    {
                        atLimit = true;
                        double scale = width / demand;
                        for (int k = 0; k < cuts.Length; k++)
                        {
                            if (cuts[k].ContactOn(side.Face) > 0)
                            {
                                cuts[k] = cuts[k].ScaledOn(side.Face, scale);
                            }
                        }
                    }
                }
            }
        }
        if (!atLimit)
        {
            return null;
        }

        return Finish(shape, cuts);
    }

    // One Boolean with all the tools, the check against the geometry, and the history. Where concave edges are mixed with convex ones,
    // what's added goes first, then what's cut (unit 18E): apart, as their edges are, neither reaches the other's, so the order doesn't
    // change the answer, and the check is of both together
    private static EngineOutcome? Finish(Shape shape, Cutter[] cuts)
    {
        if (cuts.Any(static c => c.Corner.IsConvex) && cuts.Any(static c => !c.Corner.IsConvex))
        {
            return FinishMixed(shape, cuts);
        }
        bool convex = cuts[0].Corner.IsConvex;
        Shape? result = Boolean(convex ? new EngineCut() : new EngineFuse(), shape, [.. cuts.Select(static c => c.Tool())], out History? made, simplify: !convex, keepSplits: true);
        if (result is null || result.Value.AllSolids().Length != 1)
        {
            return null;
        }
        return Checked(shape, result.Value.AllSolids()[0], made ?? new History(), cuts);
    }

    // The arguments, less or with the tools; null if it fails. Serial unless asked: this runs inside one operation, on its thread.
    // A parallel Boolean gives the serial one's result, bit for bit (decision 580), and its loops carry the cancellation in force
    // simplify: join the faces and edges the operation leaves split. keepSplits: but not those the shape itself came with, as the caller
    // split them (decision 88717)
    private static Shape? Boolean(BooleanOperation operation, in Shape shape, IEnumerable<Shape> tools, out History? history, bool simplify = false,
                                  bool parallel = false, bool keepSplits = false, bool simplifyEdges = true)
    {
        history = null;
        var toolList = new NCollection_List<Shape>();
        foreach (Shape tool in tools)
        {
            toolList.Append(tool);
        }
        var arguments = new NCollection_List<Shape>();
        arguments.Append(shape);
        operation.SetArguments(arguments);
        operation.SetTools(toolList);
        operation.SetNonDestructive(true);
        operation.SetToFillHistory(true);
        operation.SetRunParallel(parallel);
        operation.Build(default);
        if (!operation.IsDone || operation.HasErrors)
        {
            return null;
        }
        if (simplify)
        {
            operation.SimplifyResult(simplifyEdges, true, Precision.Angular(), keepSplits ? Splits(shape, operation.History()) : null);
        }
        history = operation.History() is { } made ? new History(made) : new History();
        return operation.Shape();
    }

    // What stands now for the edges between faces of the shape that lie on one surface, and the vertices between edges on one curve: those that
    // joining the shape's own faces and edges alone makes one of. Null where there are none, as on most
    private static HashSet<Shape>? Splits(in Shape shape, History? later)
    {
        var alone = new Kerf.Engine.Healing.Upgrade.UnifySameDomain(shape, true, true, true);
        alone.Build();
        if (alone.InternalHistory() is not { } joined)
        {
            return null;
        }
        HashSet<Shape>? kept = null;
        Between(shape, ShapeKind.Edge, ShapeKind.Face);
        Between(shape, ShapeKind.Vertex, ShapeKind.Edge);
        return kept;

        void Between(in Shape shape, ShapeKind kind, ShapeKind of)
        {
            var at = new Dictionary<Shape, List<Shape>>(ShapeHasher.Instance);
            var all = new Kerf.Engine.Collections.IndexedSet<Shape>(ShapeHasher.Instance);
            Exploration.MapShapes(shape, of, all);
            foreach (Shape one in all)
            {
                // Only what has been changed can have been joined
                IReadOnlyList<Shape> images = joined.Modified(one);
                if (images.Count == 0)
                {
                    continue;
                }
                var bounds = new Kerf.Engine.Collections.IndexedSet<Shape>(ShapeHasher.Instance);
                Exploration.MapShapes(one, kind, bounds);
                foreach (Shape bound in bounds)
                {
                    List<Shape> known = at.TryGetValue(bound, out List<Shape>? had) ? had : at[bound] = [];
                    if (images.Any(i => known.Any(k => k.IsSame(i))))
                    {
                        kept ??= new HashSet<Shape>(ShapeHasher.Instance);
                        if (later?.Modified(bound) is { Count: > 0 } now)
                        {
                            kept.UnionWith(now);
                        }
                        else
                        {
                            kept.Add(bound);
                        }
                    }
                    known.AddRange(images);
                }
            }
        }
    }

    // Whether nothing of the shape lies under each stretch of a contact line, from just under it to this depth along the face's
    // inward normal, over the stretch's whole length (review 7's B2): the shape in common with that rectangle, in the plane through
    // the contact line and the normal, kept a little inside the stretch's ends (where the contact line crosses the face's outline,
    // its wall), has no area. A wall the rectangle only touches meets it in a line, of no area; material anywhere in it, a pocket's
    // floor or a boss below the face, has. All the stretches' rectangles are the tools of one Boolean (review 8's B2), apart from
    // one another, so each face of what's in common lies in one of them and is charged to it by where its vertices lie along the
    // edge (a face whose vertices span two is charged to both, to "not void"). A Boolean that fails counts as material for every
    // stretch: out of the cut, or failed, never built
    private static bool[] VoidUnderPieces(Shape shape, Cutter cut, bool first, IReadOnlyList<(double From, double To)> pieces, double depth,
                                          double tolerance)
    {
        var empty = new bool[pieces.Count];
        double top = Math.Max(10 * tolerance, depth * 1e-4);
        Vector3D normal = new(first ? cut.Corner.One.Normal : cut.Corner.Two.Normal);
        Vector3D across = new(first ? cut.Corner.One.Inward : cut.Corner.Two.Inward);
        Vector3D along = new(cut.Corner.Along);
        Point3D start = cut.Corner.Start;
        Point3D At(double place, double down) =>
            (first ? cut.Contact1(start.Translated(along * place)) : cut.Contact2(start.Translated(along * place))).Translated(normal * -down);
        var sheets = new List<Shape>();
        var bounds = new (double From, double To, double Whole)[pieces.Count];
        for (int k = 0; k < pieces.Count; k++)
        {
            (double from, double to) = pieces[k];
            double shrink = Math.Min((to - from) / 4, 10 * tolerance);
            Point3D p1 = At(from + shrink, top), p2 = At(to - shrink, top), p3 = At(to - shrink, depth), p4 = At(from + shrink, depth);
            var wire = new MakeWire();
            wire.Add(new MakeEdge(p1, p2).Edge());
            wire.Add(new MakeEdge(p2, p3).Edge());
            wire.Add(new MakeEdge(p3, p4).Edge());
            wire.Add(new MakeEdge(p4, p1).Edge());
            var face = new MakeFace(new Plane3D(p1, new Direction3D(across)), wire.Wire());
            if (!face.IsDone)
            {
                return empty;
            }
            sheets.Add(face.Face());
            bounds[k] = (from + shrink, to - shrink, p2.DistanceTo(p1) * p3.DistanceTo(p2));
        }
        Shape? common = sheets.Count == 0 ? null : Boolean(new Common(), shape, sheets, out _);
        if (common is null)
        {
            return empty;
        }
        var area = new double[pieces.Count];
        foreach (Face piece in common.Value.AllFaces())
        {
            double low = double.PositiveInfinity, high = double.NegativeInfinity;
            foreach (Vertex vertex in piece.AllVertices())
            {
                double place = new Vector3D(start, Tool.Pnt(vertex)).Dot(along);
                low = Math.Min(low, place);
                high = Math.Max(high, place);
            }
            double faceArea = Integral.Area(piece);
            for (int k = 0; k < pieces.Count; k++)
            {
                if (low > high || (low <= bounds[k].To + tolerance && high >= bounds[k].From - tolerance))
                {
                    area[k] += faceArea;
                }
            }
        }
        for (int k = 0; k < pieces.Count; k++)
        {
            empty[k] = area[k] <= 1e-9 * bounds[k].Whole;
        }
        return empty;
    }

    // Each cut's change by its own convexity: cut where convex, added where concave (unit 18E), the same figures as one sign for all
    private static EngineOutcome? Checked(Shape shape, Shape solid, History history, Cutter[] cuts)
    {
        return Checked(shape, solid, history, cuts.Sum(static c => c.Sign * c.SweptVolume), cuts.Sum(static c => c.AreaChange(c.Sign)),
                       [.. cuts.Select(static c => ((Shape)c.Corner.Edge, (Func<Face, bool>)(f => c.IsNewFace(f))))], cuts[0].Rim is not null);
    }

    // The answer against the geometry, then what it's coded with and where it came from. To one part in a million: of the whole on a
    // straight edge at a limit, as it was; of the shape's own size elsewhere, as a small shape's figures are small, with what the shape's
    // tolerance can move a face by over its area, which is the larger part only at the smallest sizes. Where it's known which faces the
    // answer kept, the shape's figures are those faces' and the ones it lost, and the answer's those kept and the new: the faces kept
    // are integrated once, not twice, and each face adds the same as in the whole (unit 13B). finely: the volume's change measured to a
    // tolerance, for where the fixed points are too rough to tell, as on a cone's face cut across (decision 95502)
    private static EngineOutcome? Checked(Shape shape, Shape solid, History history, double volumeChange, double? areaChange, (Shape Source, Func<Face, bool> IsNew)[] made, bool ownSize,
                                          FacesChanged? changed = null, Func<double>? finely = null)
    {
        double before, after, areaBefore, areaAfter;
        Edge[] edges = [.. made.Select(static m => m.Source).Where(static m => m.Type == ShapeKind.Edge).Select(static m => ShapeCasts.Edge(m))];
        if (changed is { } lists)
        {
            Shape kept = Faces(lists.Kept), gone = Faces(lists.Gone), added = Faces(lists.Added);
            double keptVolume = Integral.Volume(kept, shape), keptArea = Integral.AreaOfFaces(kept);
            (before, areaBefore) = (keptVolume + Integral.Volume(gone, shape), keptArea + Integral.AreaOfFaces(gone));
            (after, areaAfter) = (keptVolume + Integral.Volume(added, shape), keptArea + Integral.AreaOfFaces(added));
        }
        else
        {
            (before, areaBefore) = (Integral.Volume(shape), Integral.Area(shape));
            (after, areaAfter) = (Integral.Volume(solid), Integral.Area(solid));
        }
        double volume = before + volumeChange;
        // No area change (lane FF's cut through, decision 3178): what the cut takes away isn't known apart from the cut, so only
        // the volume is held to it, by the shape's area before and after
        double area = areaBefore + (areaChange ?? 0);
        double slack = ownSize ? Tolerance * (areaChange is null ? Math.Max(area, areaAfter) : area) : 0;
        double perimeter = ownSize ? 10 * Tolerance * Math.Sqrt(area) : 0;
        if (finely is not null && Math.Abs(after - volume) > Allowed(volume, ownSize) + slack)
        {
            (volume, after) = (Integral.FineVolume(shape) + finely(), Integral.FineVolume(solid));
        }
        if (Math.Abs(after - volume) > Allowed(volume, ownSize) + slack || (areaChange is not null && Math.Abs(areaAfter - area) > Allowed(area, ownSize) + perimeter)
            || Validity.Problem(solid, "The fillet") is not null || KeptTwice(shape, solid, edges) is not null
            || (areaChange is null && (volumeChange == 0 || LeftSharp(shape, solid, made.Where(static m => m.Source.Type == ShapeKind.Edge)
                .Select(static m => (ShapeCasts.Edge(m.Source), double.PositiveInfinity, (Func<Face, bool>?)m.IsNew))) is not null)))
        {
            // What the check of the volume can't see: rounds that overlap, each kept whole, add up to just what it asks (decision 87102). And where
            // the change is what a Boolean says was taken, not a formula's, one that misses it twice agrees with itself (decision 95851)
            return null;
        }

        // A fillet's edges are coded tangent, as ChFi3d's are (decision 1719): a draft reads that
        Shape[] newEdges = [.. solid.AllFaces().Where(f => made.Any(m => m.IsNew(f))).SelectMany(f => f.AllEdges()).Select(e => (Shape)e)];
        solid = BrepLibrary.RegularityEncoded(solid, newEdges, out History coded);

        // The new faces, and the edges they came from; the Boolean knows the rest
        history.Merge(coded, keepsMakers: true);
        var sources = new Dictionary<Shape, List<Shape>>(ShapeHasher.Instance);
        var had = new HashSet<Shape>(shape.AllFaces().SelectMany(f => history.Modified(f).Append(f)), ShapeHasher.Instance);
        foreach ((Shape source, Func<Face, bool> isNew) in made)
        {
            Face[] faces = [.. solid.AllFaces().Where(isNew)];
            if (faces.Length == 0)
            {
                return null;
            }
            foreach (Face face in OwnOf(source, faces, had))
            {
                (sources.TryGetValue(face, out List<Shape>? of) ? of : sources[face] = []).Add(source);
            }
        }
        foreach ((Shape face, List<Shape> of) in sources)
        {
            foreach (Shape source in Beside(ShapeCasts.Face(face), of))
            {
                history.AddGenerated(source, face);
            }
        }
        foreach ((Shape source, _) in made)
        {
            history.Remove(source);
        }
        // Checked valid above: the operation needn't check it again, as the coding of its edges doesn't change that
        Shape built = solid;
        return new EngineOutcome(true, () => built, history, Valid: true);
    }

    // Of the faces on the surface of a source's round, those it made (decision 77012): one the shape already had is an earlier round of
    // another edge in one line with it, unless it is as near to the edge as any, when the new round was merged into it
    private static IEnumerable<Face> OwnOf(Shape source, Face[] faces, HashSet<Shape> had)
    {
        if (source.Type != ShapeKind.Edge || faces.Length < 2 || !faces.Any(f => had.Contains(f)))
        {
            return faces;
        }
        double[] off = [.. faces.Select(f => Off(f, ShapeCasts.Edge(source)))];
        double least = off.Min();
        return faces.Where((f, i) => !had.Contains(f) || off[i] <= least + Math.Max(Tolerance, 1e-3 * least));
    }

    // Which of the sources a new face is on the surface of made it: edges in one line, or on one circle, have rounds on one
    // surface, so the surface alone gives each the other's too (decision 77006). Those the face is beside, as near to a point of
    // the edge as to any point of them all: a round is the same way off its own edge everywhere
    private static IEnumerable<Shape> Beside(Face face, List<Shape> sources)
    {
        if (sources.Count < 2 || sources.Any(static s => s.Type != ShapeKind.Edge))
        {
            return sources;
        }
        double[] off = [.. sources.Select(s => Off(face, ShapeCasts.Edge(s)))];
        double least = off.Min();
        return double.IsFinite(least) ? sources.Where((_, i) => off[i] <= least + Math.Max(Tolerance, 1e-3 * least)) : sources;
    }

    // How near a face comes to 16 points along an edge
    private static double Off(Face face, Edge edge)
    {
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        const int points = 16;
        double least = double.PositiveInfinity;
        for (int i = 0; i < points; i++)
        {
            Point3D p = curve.Value(first + (i + 0.5) / points * (last - first));
            if (Kerf.Measurement.MeasureOperations.Distance(face, new MakeVertex(p).Vertex()).TryGetValue(out var d))
            {
                least = Math.Min(least, d.Value);
            }
        }
        return least;
    }

    /// <summary>The faces an answer kept from the shape as they were, those the shape lost, and those the answer added.</summary>
    private sealed record FacesChanged(List<Face> Kept, List<Face> Gone, List<Face> Added);

    private static Compound Faces(List<Face> faces)
    {
        var builder = new BrepBuilder();
        var compound = new Compound();
        builder.MakeCompound(ref compound);
        foreach (Face face in faces)
        {
            builder.Add(compound, face);
        }
        return compound;
    }

    private static double Allowed(double expected, bool ownSize) => 1e-6 * (ownSize ? Math.Abs(expected) : Math.Max(1, expected));

    /// <summary>The fillet on whole circles between surfaces turned about their axes, each straight in section: a tool made by turning
    /// the section of what's cut or added, as for a straight edge, and checked by Pappus. It's asked only once ChFi3d has failed.</summary>
    private static EngineOutcome? BuildRims(Shape shape, EdgeFillet[] specs)
    {
        if (shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var cuts = new Cutter[specs.Length];
        for (int i = 0; i < specs.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            if (ReadRim(neighbours, specs[i].Edge) is not { } corner)
            {
                return null;
            }
            double on = specs[i].Radius * corner.ContactPerRadius;
            cuts[i] = new Cutter(corner, on, on, specs[i].Radius, new EdgeCurveAdaptor(specs[i].Edge).Circle());
        }
        return RimsToLimit(cuts) ? Ball(shape, cuts) ?? Finish(shape, cuts) : null;
    }

    // What Judge has already asked for one size, for those it doesn't judge: a contact line off its face has no answer here, so false;
    // and a size that leaves a strip too narrow to keep is the limit, the cuts scaled to it in place
    private static bool RimsToLimit(Cutter[] cuts)
    {
        foreach (Cutter cut in cuts)
        {
            Cancellation.ThrowIfRequested(); // every cut's demand on each side: quadratic too
            foreach (Side side in new[] { cut.Corner.One, cut.Corner.Two })
            {
                if (side.Width is { } width)
                {
                    double demand = cuts.Sum(c => c.ContactOn(side.Face));
                    if (demand > width + side.Tolerance)
                    {
                        return false;
                    }
                    // ChFi3d has failed, and what's left of the face is too narrow for the Boolean to tell its two sides apart: the limit
                    if (TooNarrowToLeave(demand, width, side.Tolerance, cuts.Max(c => c.ContactOn(side.Face) > 0 ? c.Radius ?? c.ContactOn(side.Face) : 0)))
                    {
                        double scale = width / demand;
                        for (int k = 0; k < cuts.Length; k++)
                        {
                            if (cuts[k].ContactOn(side.Face) > 0)
                            {
                                cuts[k] = cuts[k].ScaledOn(side.Face, scale);
                            }
                        }
                    }
                }
            }
        }
        return true;
    }

    // Whether a radius using this much of a width is taken as the limit: within the tolerance it is (decision 1898), and in a strip too
    // narrow for a tool to leave only if that moves it by no more than the owner allows. Past that, it's tried as asked, and may fail
    internal static bool TooNarrowToLeave(double used, double width, double tolerance, double radius) =>
        used >= width - tolerance || (used >= width - TooNarrow * tolerance && radius * (width - used) / used <= LargestMove);

    // When the fillets leave only a ball, that's the answer, as one face: no face of the shape survives, so two tools have nothing to
    // be right about but where they meet. The check that follows is as for any other: it's right only if the shape was what it seemed
    private static EngineOutcome? Ball(Shape shape, Cutter[] cuts)
    {
        if (cuts[0].Radius is not { } r || cuts.Any(static c => !c.Corner.IsConvex))
        {
            return null;
        }
        Point3D centre = cuts[0].BallCentre;
        if (cuts.Any(c => c.Radius != r || c.BallCentre.DistanceTo(centre) > Tolerance))
        {
            return null;
        }

        // Every face beside these edges has to be used up, or there's more to the shape than a ball
        foreach (Cutter cut in cuts)
        {
            foreach (Side side in new[] { cut.Corner.One, cut.Corner.Two })
            {
                if (side.Width is not { } width || cuts.Sum(c => c.ContactOn(side.Face)) < width - side.Tolerance)
                {
                    return null;
                }
            }
        }
        Shape ball = new MakeSphere(centre, r).Shape().AllSolids()[0];
        var history = new History();
        foreach (Face face in shape.AllFaces())
        {
            history.Remove(face);
        }
        foreach (Edge edge in shape.AllEdges())
        {
            history.Remove(edge);
        }
        DropAbsent(history, shape, ball);
        return Checked(shape, ball, history, cuts);
    }

    /// <summary>
    /// Says of each edge and vertex of <paramref name="shape"/> that is neither in <paramref name="result"/> nor modified that it was
    /// removed: for a result built here by replacing whole faces, which keeps everything it doesn't name, so that what isn't in it
    /// went with a face that was replaced. Nothing said so before, and the record called every such edge removed by its silence
    /// (decision 74001).
    /// </summary>
    private static void DropAbsent(History history, Shape shape, Shape result)
    {
        var present = new HashSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(result, present);
        foreach (Shape s in shape.AllEdges().Select(static e => (Shape)e).Concat(shape.AllVertices().Select(static v => (Shape)v)))
        {
            if (!present.Contains(s) && !history.IsRemoved(s) && history.Modified(s).Count == 0)
            {
                history.Remove(s);
            }
        }
    }

    /// <summary>What's cut from one corner, and how.</summary>
    private readonly partial record struct Cutter(Corner Corner, double On1, double On2, double? Radius, Circle3D? Rim = null)
    {
        /// <summary>Where a contact runs past the end of its face (a far edge of any shape, the outline not coming back round beyond
        /// it; decision 3197), the least width of that face found along the edge: the cut is then given with 3183's warning.</summary>
        public double? PastWidth { get; init; }

        /// <summary>Whether <see cref="PastWidth"/> is the face's own width, what fits, not the least found at the points asked.</summary>
        public bool PastExact { get; init; }

        /// <summary>Whether both contacts run past their faces' ends at the same place along the edge (decision 3607):
        /// <see cref="PastWidth"/> is then the narrower face's least width there.</summary>
        public bool PastBoth { get; init; }

        /// <summary>Whether a contact runs past its face's end somewhere along the edge (3183's cut, whichever finds it), for the
        /// check that the part's section beside the corner survives at the edge's ends (decision 3609).</summary>
        public bool Past { get; init; }

        /// <summary>What the cut does to the volume: takes away where the corner is convex, adds where it's concave.</summary>
        public double Sign => Corner.IsConvex ? -1 : 1;

        /// <summary>The centre of the fillet's section.</summary>
        public Point3D BallCentre => Centre(Corner.Start);

        /// <summary>The volume taken away, or added.</summary>
        public double SweptVolume => Rim is { } rim ? 2 * Math.PI * (Radius is null ? ChamferMoment(rim) : SectionMoment(rim)) : Corner.Length * Section;

        /// <summary>What the whole shape's area changes by: the new face, less the strips of the two faces it stands on, and on a
        /// straight edge the section at each end, which <paramref name="sign"/> says is gained or lost.</summary>
        public double AreaChange(double sign)
        {
            if (Rim is not { } rim)
            {
                return Corner.Length * (NewWidth - On1 - On2) + sign * 2 * Section;
            }
            if (Radius is null)
            {
                return ChamferAreaChange(rim);
            }
            double r = Radius.Value;
            double halfTurn = (Math.PI - Corner.Angle) / 2;
            Point3D centre = Centre(Corner.Start);
            double arcMean = Across(rim, centre) + Bisector(rim) * r * Math.Sin(halfTurn) / halfTurn;
            double edge = rim.Radius;
            double strip1 = On1 * (edge + Across(rim, Contact1(Corner.Start))) / 2, strip2 = On2 * (edge + Across(rim, Contact2(Corner.Start))) / 2;
            return 2 * Math.PI * (2 * halfTurn * r * arcMean - strip1 - strip2);
        }

        // How far from the axis, along the section
        private double Across(in Circle3D rim, in Point3D point) => new Vector3D(rim.Origin, point).Dot(new Vector3D(rim.Origin, Corner.Start)) / rim.Radius;

        // The radial part of the unit vector from the fillet's centre towards the edge
        private double Bisector(in Circle3D rim)
        {
            Direction3D outward = new(new Vector3D(Centre(Corner.Start), Corner.Start));
            return new Vector3D(outward).Dot(new Vector3D(rim.Origin, Corner.Start)) / rim.Radius;
        }

        // The first moment about the axis of the section: the kite of edge, contacts and centre, less the sector
        private double SectionMoment(in Circle3D rim)
        {
            double r = Radius!.Value;
            double halfTurn = (Math.PI - Corner.Angle) / 2;
            Point3D centre = Centre(Corner.Start);
            double e = rim.Radius, c = Across(rim, centre), c1 = Across(rim, Contact1(Corner.Start)), c2 = Across(rim, Contact2(Corner.Start));
            double triangle = r * On1 / 2; // each of two: base On, height r
            double kite = triangle * (e + c1 + c) / 3 + triangle * (e + c2 + c) / 3;
            double sector = r * r * halfTurn * (c + Bisector(rim) * 2 * r * Math.Sin(halfTurn) / (3 * halfTurn));
            return kite - sector;
        }


        public double ContactOn(Face face) =>
            (Corner.One.Face.IsSame(face) ? On1 : 0) + (Corner.Two.Face.IsSame(face) ? On2 : 0);

        public Cutter ScaledOn(Face face, double scale)
        {
            if (Radius is { } r)
            {
                return this with { On1 = On1 * scale, On2 = On2 * scale, Radius = r * scale };
            }
            return this with { On1 = Corner.One.Face.IsSame(face) ? On1 * scale : On1, On2 = Corner.Two.Face.IsSame(face) ? On2 * scale : On2 };
        }

        /// <summary>The area of the section taken away, or added.</summary>
        public double Section
        {
            get
            {
                if (Radius is { } r)
                {
                    return r * On1 - r * r * (Math.PI - Corner.Angle) / 2;
                }
                return On1 * On2 * Math.Sin(Corner.Angle) / 2;
            }
        }

        /// <summary>The width round the new face: its arc, or a chamfer's straight line.</summary>
        public double NewWidth => Radius is { } r
            ? r * (Math.PI - Corner.Angle)
            : Contact1(Corner.Start).DistanceTo(Contact2(Corner.Start));

        internal Point3D Contact1(in Point3D at) => at.Translated(new Vector3D(Corner.One.Inward) * On1);

        internal Point3D Contact2(in Point3D at) => at.Translated(new Vector3D(Corner.Two.Inward) * On2);

        internal Point3D Centre(in Point3D at)
        {
            Direction3D middle = new(new Vector3D(Corner.One.Inward) + new Vector3D(Corner.Two.Inward));
            return at.Translated(new Vector3D(middle) * (Radius!.Value / Math.Sin(Corner.Angle / 2)));
        }

        /// <summary>The solid to cut or add. One to cut stands out past the faces and the edge's ends, so that it shares no face
        /// with the shape; one to add has to be flush with both. <paramref name="flush"/>: one to cut flush with the faces too, still
        /// past the ends, so that it cuts nothing that lies against the faces outside the corner (decision 3186).</summary>
        public Shape Tool(bool flush = false)
        {
            if (Rim is { } rim)
            {
                return RimTool(rim, flush);
            }
            double margin = Corner.IsConvex ? Math.Max(1, Math.Max(Corner.Length, Math.Max(On1, On2))) : 0;
            return PrismTool(-margin, Corner.Length + margin, margin, flush);
        }

        /// <summary>The section, running from one place along the edge to another, and standing out past the faces by a margin
        /// unless <paramref name="flush"/>.</summary>
        public Shape PrismTool(double from, double to, double margin, bool flush = false)
        {
            Direction3D along = Corner.Along;
            Point3D at = Corner.Start.Translated(new Vector3D(along) * from);
            Point3D p1 = Contact1(at), p2 = Contact2(at);
            var wire = new MakeWire();
            wire.Add(Curved(at, p1, p2));
            if (Corner.IsConvex && !flush)
            {
                Vector3D n1 = new(Corner.One.Normal), n2 = new(Corner.Two.Normal);
                Point3D a = p2.Translated(n2 * margin);
                Point3D corner = at.Translated((n1 + n2) * (margin / (1 + Corner.One.Normal.Dot(Corner.Two.Normal))));
                Point3D b = p1.Translated(n1 * margin);
                wire.Add(new MakeEdge(p2, a).Edge());
                wire.Add(new MakeEdge(a, corner).Edge());
                wire.Add(new MakeEdge(corner, b).Edge());
                wire.Add(new MakeEdge(b, p1).Edge());
            }
            else
            {
                wire.Add(new MakeEdge(p2, at).Edge());
                wire.Add(new MakeEdge(at, p1).Edge());
            }
            Direction3D normal = along;
            Face section = new MakeFace(new Plane3D(at, normal), wire.Wire()).Face();
            return new ApiMakePrism(section, new Vector3D(along) * (to - from)).Shape();
        }

        // The section turned about the axis. One to cut stands out past both faces by as much as it can without reaching the axis
        private Shape RimTool(Circle3D rim, bool flush)
        {
            Point3D at = Corner.Start;
            Line3D axisLine = new(rim.Axis);
            Vector3D outward = new Vector3D(rim.Origin, at) * (1 / rim.Radius);
            Point3D OnAxisIfNear(in Point3D point)
            {
                double across = new Vector3D(rim.Origin, point).Dot(outward);
                return Math.Abs(across) <= 1e-9 * Math.Max(1, rim.Radius) ? point.Translated(outward * -across) : point;
            }
            Point3D p1 = OnAxisIfNear(Contact1(at)), p2 = OnAxisIfNear(Contact2(at));
            var wire = new MakeWire();
            wire.Add(Curved(at, p1, p2));
            if (Corner.IsConvex && !flush)
            {
                Vector3D n1 = new(Corner.One.Normal), n2 = new(Corner.Two.Normal);
                double margin = Math.Max(1, Math.Max(rim.Radius, Math.Max(On1, On2)));
                foreach ((Point3D from, Vector3D n) in new[] { (p1, n1), (p2, n2), (at, n1 + n2) })
                {
                    double towardsAxis = -n.Dot(outward);
                    double across = new Vector3D(rim.Origin, from).Dot(outward);
                    if (towardsAxis > 1e-12)
                    {
                        double scale = from == at ? 1 + Corner.One.Normal.Dot(Corner.Two.Normal) : 1;
                        margin = Math.Min(margin, 0.5 * across * scale / towardsAxis);
                    }
                }
                Point3D a = OnAxisIfNear(p2.Translated(n2 * margin));
                Point3D corner = OnAxisIfNear(at.Translated((n1 + n2) * (margin / (1 + Corner.One.Normal.Dot(Corner.Two.Normal)))));
                Point3D b = OnAxisIfNear(p1.Translated(n1 * margin));
                wire.Add(new MakeEdge(p2, a).Edge());
                wire.Add(new MakeEdge(a, corner).Edge());
                wire.Add(new MakeEdge(corner, b).Edge());
                wire.Add(new MakeEdge(b, p1).Edge());
            }
            else
            {
                wire.Add(new MakeEdge(p2, at).Edge());
                wire.Add(new MakeEdge(at, p1).Edge());
            }
            Direction3D normal = new(new Vector3D(rim.Axis.Direction).Cross(outward));
            Face section = new MakeFace(new Plane3D(at, normal), wire.Wire()).Face();
            Shape turned = new ApiMakeRevol(section, rim.Axis, 2 * Math.PI).Shape();
            return Radius is null ? turned : OnTorus(turned, rim);
        }

        private Shape OnTorus(in Shape tool, in Circle3D rim)
        {
            Point3D centre = Centre(Corner.Start);
            Vector3D outward = new Vector3D(rim.Origin, Corner.Start) * (1 / rim.Radius);
            double major = new Vector3D(rim.Origin, centre).Dot(outward);
            return PutOnTorus(tool, centre.Translated(outward * -major), rim.Axis.Direction, new Direction3D(outward), major, Radius!.Value);
        }

        private Edge Curved(in Point3D at, in Point3D p1, in Point3D p2)
        {
            if (Radius is not { } r)
            {
                return new MakeEdge(p1, p2).Edge();
            }
            Point3D centre = Centre(at);
            if (Rim is { } rim)
            {
                return ArcOnTorusFrame(centre, new Direction3D(new Vector3D(rim.Origin, Corner.Start)), rim.Axis.Direction, r, p1, p2);
            }
            Direction3D axis = new(new Vector3D(centre, p1).Cross(new Vector3D(centre, p2)));
            var circle = new Circle3D(new Frame3D(centre, axis, new Direction3D(new Vector3D(centre, p1))), r);
            return new MakeEdge(circle, p1, p2).Edge();
        }

        // Whether it's the turned arc: a torus, or a sphere where the centre is on the axis
        private bool IsOnRimTool(FaceSurfaceAdaptor surface, in Circle3D rim)
        {
            double r = Radius!.Value;
            Point3D centre = Centre(Corner.Start);
            double fromAxis = new Line3D(rim.Axis).DistanceTo(centre);
            switch (surface.GetType())
            {
                case SurfaceKind.Torus:
                    Torus3D torus = surface.Torus();
                    return Math.Abs(torus.MinorRadius - r) <= Tolerance && Math.Abs(torus.MajorRadius - fromAxis) <= Tolerance
                           && new Line3D(rim.Axis).DistanceTo(torus.Origin) <= Tolerance && Math.Abs(torus.Axis.Direction.Dot(rim.Axis.Direction)) >= 1 - 1e-9;
                case SurfaceKind.Sphere:
                    Sphere3D sphere = surface.Sphere();
                    return Math.Abs(sphere.Radius - r) <= Tolerance && sphere.Origin.DistanceTo(centre) <= Tolerance;
                default:
                    return false;
            }
        }

        /// <summary>Whether a point lies in what a straight edge's cut takes away, to a tolerance: between the edge's ends, inside both
        /// faces' planes, short of both contact lines, and outside the round (or on the edge's side of the chamfer's plane). False on a
        /// rim (decision 3189).</summary>
        public bool Removes(in Point3D p, double tolerance)
        {
            if (Rim is not null)
            {
                return false;
            }
            Vector3D from = new(Corner.Start, p);
            double along = from.Dot(new Vector3D(Corner.Along));
            if (along < -tolerance || along > Corner.Length + tolerance
                || from.Dot(new Vector3D(Corner.One.Normal)) > tolerance || from.Dot(new Vector3D(Corner.Two.Normal)) > tolerance)
            {
                return false;
            }
            Point3D c1 = Contact1(Corner.Start), c2 = Contact2(Corner.Start);
            if (new Vector3D(c1, p).Dot(new Vector3D(Corner.One.Inward)) > tolerance || new Vector3D(c2, p).Dot(new Vector3D(Corner.Two.Inward)) > tolerance)
            {
                return false;
            }
            if (Radius is { } r)
            {
                Vector3D off = new(Centre(Corner.Start), p);
                off -= new Vector3D(Corner.Along) * off.Dot(new Vector3D(Corner.Along));
                return off.Magnitude >= r - tolerance;
            }
            Vector3D normal = new Vector3D(c1, c2).Cross(new Vector3D(Corner.Along));
            double side = normal.Dot(new Vector3D(c1, p)), edge = normal.Dot(new Vector3D(c1, Corner.Start));
            return side * Math.Sign(edge) >= -tolerance * normal.Magnitude;
        }

        // Whether a point behind both faces is in the section the cut takes, wherever along the edge: on the edge's side of the line between the contacts, and outside the round
        public bool InSection(in Point3D p, double tolerance)
        {
            Point3D c1 = Contact1(Corner.Start), c2 = Contact2(Corner.Start), middle = Radius is null ? c1 : Centre(Corner.Start);
            Direction3D across = new(new Vector3D(c1, c2));
            // A rim has no way along, and its points are given in the one section
            Vector3D along = Rim is null ? new(Corner.Along) : default;
            Vector3D In(in Vector3D v) => v - along * v.Dot(along);
            Vector3D towards = In(new Vector3D(c1, Corner.Start));
            towards -= new Vector3D(across) * towards.Dot(new Vector3D(across));
            return In(new Vector3D(c1, p)).Dot(towards) >= -tolerance * towards.Magnitude && (Radius is not { } r || In(new Vector3D(middle, p)).Magnitude >= r - tolerance);
        }

        /// <summary>Whether a face of the result lies on the fillet's cylinder, or the chamfer's plane.</summary>
        public bool IsNewFace(Face face)
        {
            var surface = new FaceSurfaceAdaptor(face);
            if (Rim is { } rim)
            {
                return Radius is null ? IsOnRimChamfer(surface, rim) : IsOnRimTool(surface, rim);
            }
            if (Radius is { } r)
            {
                if (surface.GetType() != SurfaceKind.Cylinder)
                {
                    return false;
                }
                Cylinder3D c = surface.Cylinder();
                if (Math.Abs(c.Radius - r) > Tolerance || Math.Abs(c.Axis.Direction.Dot(Corner.Along)) < 1 - 1e-9
                    || new Line3D(c.Axis).DistanceTo(Centre(Corner.Start)) > Tolerance)
                {
                    return false;
                }

                // Its own side of the cylinder, which fillets meeting across a face can share: towards the edge
                Point3D middle = Centre(Corner.Start);
                Vector3D towardsEdge = new(middle, Corner.Start);
                return face.AllVertices().All(v => new Vector3D(middle, Kerf.Engine.Topology.Brep.Tool.Pnt(v)).Dot(towardsEdge) >= -Tolerance * towardsEdge.Magnitude);
            }
            if (surface.GetType() != SurfaceKind.Plane)
            {
                return false;
            }
            Plane3D plane = surface.Plane();
            return plane.DistanceTo(Contact1(Corner.Start)) <= Tolerance && plane.DistanceTo(Contact2(Corner.Start)) <= Tolerance
                   && plane.DistanceTo(Contact1(Corner.End)) <= Tolerance;
        }
    }

    // An arc, the short way, on a circle that starts outwards and turns towards the axis's direction, as a torus about that axis is framed
    private static Edge ArcOnTorusFrame(in Point3D centre, in Direction3D outward, in Direction3D axis, double r, in Point3D p1, in Point3D p2)
    {
        var round = new Circle3D(new Frame3D(centre, new Direction3D(new Vector3D(outward).Cross(new Vector3D(axis))), outward), r);
        double from = ElCLib.Parameter(round, p1), to = ElCLib.Parameter(round, p2);
        double sweep = to - from;
        sweep -= 2 * Math.PI * Math.Floor(sweep / (2 * Math.PI));
        return sweep < Math.PI ? new MakeEdge(round, p1, p2).Edge() : new MakeEdge(round, p2, p1).Edge();
    }

    // A tube as wide as the torus or wider stays a general surface of revolution when turned, though it's a torus: put it on one. Its
    // arc is framed as above, so a torus framed the same way has the same parameters, and each edge's curve on the surface moves across as it is
    private static Shape PutOnTorus(in Shape tool, in Point3D onAxis, in Direction3D axis, in Direction3D outward, double major, double minor)
    {
        var surfaces = new Dictionary<Shape, Surface>(ShapeHasher.Instance);
        foreach (Face face in tool.AllFaces())
        {
            if (Tool.Surface(face, out _) is RevolutionSurface)
            {
                surfaces[face] = new ToroidalSurface(new Torus3D(new CoordinateSystem(onAxis, axis, outward), major, minor));
            }
        }
        if (surfaces.Count == 0)
        {
            return tool;
        }
        var modifier = new Modifier(tool);
        modifier.Perform(new NewSurfaceModification(surfaces));
        return modifier.IsDone ? modifier.InternalModifiedShape(tool) : tool;
    }

    // The corners among the edges
    private static Dictionary<Shape, Corner> Corners(Neighbours neighbours, IEnumerable<Edge> edges)
    {
        var corners = new Dictionary<Shape, Corner>(ShapeHasher.Instance);
        foreach (Edge edge in edges)
        {
            // Every fillet and chamfer reads all its edges before the algorithm starts: thousands, on a large shape
            Cancellation.ThrowIfRequested();
            if ((Read(neighbours, edge) ?? ReadRim(neighbours, edge)) is { } corner)
            {
                corners[edge] = corner;
            }
        }
        return corners;
    }

    private static IEnumerable<(Corner Corner, Side Side)> Sides(IEnumerable<Corner> corners)
    {
        foreach (Corner corner in corners)
        {
            yield return (corner, corner.One);
            yield return (corner, corner.Two);
        }
    }

    private static Corner? Read(Neighbours neighbours, Edge edge)
    {
        if (Tool.Degenerated(edge))
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        if (curve.GetType() != CurveKind.Line)
        {
            return null;
        }
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (faces.Count != 2)
        {
            return null;
        }
        Vertex[] ends = [.. edge.AllVertices().Where(static v => !v.IsDefault)];
        if (ends.Length != 2)
        {
            return null;
        }
        Point3D start = curve.Value(curve.FirstParameter()), end = curve.Value(curve.LastParameter());
        if (ReadSide(neighbours, faces[0], edge, start, end) is not { } one || ReadSide(neighbours, faces[1], edge, start, end) is not { } two)
        {
            return null;
        }

        // Two faces in one plane aren't a corner
        double angle = one.Inward.AngleRadiansTo(two.Inward);
        if (angle < 1e-6 || angle > Math.PI - 1e-6)
        {
            return null;
        }
        return new Corner(edge, start, end, one, two);
    }

    /// <summary>A whole circle between two surfaces turned about its axis, each straight in section: plane, cylinder or cone. In the
    /// section through the axis it's a corner of two lines, so the arithmetic is a straight edge's; it starts and ends at one point
    /// of the circle, where its sides are read.</summary>
    // An arc, for stage 4b (unit 15T2), is read as its whole circle would be: the tool is turned all the way round
    private static Corner? ReadRim(Neighbours neighbours, Edge edge, bool arc = false)
    {
        if (Tool.Degenerated(edge))
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        if (arc ? curve.GetType() != CurveKind.Circle || edge.AllVertices().Length != 2 : !WholeCircle(edge, curve))
        {
            return null;
        }
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (faces.Count != 2)
        {
            return null;
        }
        Circle3D circle = curve.Circle();
        Point3D at = curve.Value(curve.FirstParameter());

        // The way the edge runs: the circle's own, as a whole circle's parameters aren't reversed on an edge held forwards
        Direction3D tangent = new(new Vector3D(circle.Axis.Direction).Cross(new Vector3D(circle.Origin, at)));
        if (ReadRimSide(neighbours, faces[0], edge, circle, at, tangent) is not { } one || ReadRimSide(neighbours, faces[1], edge, circle, at, tangent) is not { } two)
        {
            return null;
        }
        double angle = one.Inward.AngleRadiansTo(two.Inward);
        return angle < 1e-6 || angle > Math.PI - 1e-6 ? null : new Corner(edge, at, at, one, two);
    }

    private static bool WholeCircle(in Edge edge, EdgeCurveAdaptor curve) =>
        curve.GetType() == CurveKind.Circle && edge.AllVertices().Length == 1 && Math.Abs(curve.LastParameter() - curve.FirstParameter() - 2 * Math.PI) <= 1e-9;

    private static Side? ReadRimSide(Neighbours neighbours, Face face, Edge edge, in Circle3D circle, in Point3D at, Direction3D tangent)
    {
        if (RimNormal(neighbours, face, circle, at) is not { } normal)
        {
            return null;
        }
        Edge oriented = neighbours.Oriented(face, edge);
        Direction3D inward = normal.Cross(oriented.Orientation == Orientation.Reversed ? tangent.Reversed() : tangent);
        double? width = RimWidth(neighbours, face, edge, circle, at, inward, out Edge opposite, out double tolerance);
        return new Side(face, normal, inward, width, opposite, tolerance);
    }

    // The face's outward normal at a point of the circle, if the surface is a plane square to it, or a cylinder or cone about its axis
    private static Direction3D? RimNormal(Neighbours neighbours, Face face, in Circle3D circle, in Point3D at)
    {
        if (neighbours.Normal(face) is { } planar)
        {
            return Math.Abs(planar.Dot(circle.Axis.Direction)) >= 1 - 1e-9 ? planar : null;
        }
        var surface = new FaceSurfaceAdaptor(face);
        CoordinateSystem position;
        double semiAngle = 0;
        switch (surface.GetType())
        {
            case SurfaceKind.Cylinder:
                position = surface.Cylinder().CoordinateSystem;
                break;
            case SurfaceKind.Cone:
                position = surface.Cone().CoordinateSystem;
                semiAngle = surface.Cone().SemiAngle.Radians;
                break;
            default:
                return null;
        }
        Direction3D axis = position.ZDirection;
        if (Math.Abs(axis.Dot(circle.Axis.Direction)) < 1 - 1e-9 || new Line3D(position.Axis).DistanceTo(circle.Origin) > Tolerance)
        {
            return null;
        }

        // Du x Dv of the surface, which faces away from the axis on a direct one
        Vector3D radial = new(new Direction3D(new Vector3D(circle.Origin, at)));
        Vector3D normal = radial * Math.Cos(semiAngle) - new Vector3D(axis) * Math.Sin(semiAngle);
        if (position.IsRightHanded == (face.Orientation == Orientation.Reversed))
        {
            normal *= -1;
        }
        return new Direction3D(normal);
    }

    // How far the face runs from the circle, along its section, where it ends all the way round at the same distance: at the centre of
    // a plane, at a coaxial circle, or at a cone's apex. Anything else on the face, such as a hole beside the rim or the side of a plate,
    // leaves the rest of the contact on the face, so it proves nothing
    private static double? RimWidth(Neighbours neighbours, Face face, Edge edge, in Circle3D circle, in Point3D at, Direction3D inward, out Edge opposite, out double tolerance)
    {
        opposite = default;
        tolerance = Tolerance;
        var others = new List<Edge>();
        bool planar = neighbours.Normal(face) is not null;
        Edge apex = default;
        foreach (Edge other in neighbours.Edges(face))
        {
            if (other.IsSame(edge))
            {
                continue;
            }
            if (Tool.Degenerated(other))
            {
                apex = other;
            }
            else if (planar || !Tool.IsClosed(other, face))
            {
                others.Add(other);

                // Two are as good as hundreds: no width either way, and the top of a plate of many holes holds them all
                if (others.Count > 1)
                {
                    return null;
                }
            }
        }
        Vector3D toCentre = new(at, circle.Origin);
        if (others.Count == 0)
        {
            // A disc, to its centre, or a cone, to its apex
            if (planar)
            {
                double centre = toCentre.Dot(new Vector3D(inward));
                tolerance = WidthTolerance(face, edge, edge);
                return centre > tolerance ? centre : null;
            }
            if (apex.IsDefault || new FaceSurfaceAdaptor(face).GetType() != SurfaceKind.Cone)
            {
                return null;
            }
            tolerance = WidthTolerance(face, edge, apex);
            double slant = new Vector3D(at, new FaceSurfaceAdaptor(face).Cone().Apex).Dot(new Vector3D(inward));
            return slant > tolerance ? slant : null;
        }
        if (others.Count != 1 || !apex.IsDefault)
        {
            return null;
        }
        Edge far = others[0];
        var farCurve = new EdgeCurveAdaptor(far);
        if (!WholeCircle(far, farCurve))
        {
            return null;
        }
        Circle3D farCircle = farCurve.Circle();
        tolerance = WidthTolerance(face, edge, far);
        if (Math.Abs(farCircle.Axis.Direction.Dot(circle.Axis.Direction)) < 1 - 1e-9 || new Line3D(circle.Axis).DistanceTo(farCircle.Origin) > tolerance)
        {
            return null;
        }

        // On the section, where the far circle lies: the same point of it as of this one
        Vector3D radial = toCentre * (-1 / circle.Radius);
        Point3D farAt = farCircle.Origin.Translated(radial * farCircle.Radius);
        double width = new Vector3D(at, farAt).Dot(new Vector3D(inward));
        if (width <= tolerance)
        {
            return null;
        }

        // A next face the algorithm calls tangent is no limit, as for a straight edge (decision 1899)
        Face[] beyond = [.. neighbours.Faces(far).Where(f => !f.IsSame(face))];
        if (beyond.Length != 1)
        {
            return null;
        }

        // Its test samples the edge on both faces, and finds the bounds of each in its parameters first, which on a plate's top of
        // hundreds of holes is hundreds of projections for every hole: a face beside it turned about the axis meets this one at the
        // same angle all the way round, so faces well apart there, not coded tangent, are what that test would find, without it
        bool wellApart = RimNormal(neighbours, beyond[0], farCircle, farAt) is { } next && RimNormal(neighbours, face, farCircle, farAt) is { } here
                         && Math.Abs(next.Dot(here)) < WellApart && Tool.Continuity(far, face, beyond[0]) == Continuity.C0;
        if (!wellApart && Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(far, face, beyond[0]))
        {
            return null;
        }
        opposite = far;
        return width;
    }

    private static Side? ReadSide(Neighbours neighbours, Face face, Edge edge, in Point3D start, in Point3D end)
    {
        if (neighbours.Normal(face) is not { } normal)
        {
            return null;
        }

        // The face lies to the left of its oriented edge, seen from outside; the edge's first as the edge runs
        Edge oriented = neighbours.Oriented(face, edge);
        Direction3D tangent = new(new Vector3D(start, end));
        if (oriented.Orientation == Orientation.Reversed)
        {
            tangent = tangent.Reversed();
        }
        Direction3D inward = normal.Cross(tangent);
        double? width = Width(neighbours, face, edge, normal, inward, start, out Edge opposite, out double tolerance);
        if (width is null && neighbours.Edges(face).Count > 4)
        {
            width = StripWidth(neighbours, face, edge, normal, inward, start, end, out opposite, out tolerance);
            return new Side(face, normal, inward, width, opposite, tolerance, Strip: width is not null);
        }
        return new Side(face, normal, inward, width, opposite, tolerance);
    }

    private static Direction3D OutwardNormal(Face face, in Plane3D plane)
    {
        Direction3D normal = plane.CoordinateSystem.XDirection.Cross(plane.CoordinateSystem.YDirection);
        return face.Orientation == Orientation.Reversed ? normal.Reversed() : normal;
    }

    // The face's width from the edge, if it's a four-sided face of straight edges whose far side is parallel to the edge and
    // ends the plane: past it the next face turns away, by more than the fillet's algorithm calls tangent, so a contact line can't
    // carry on along it
    private static double? Width(Neighbours neighbours, Face face, Edge edge, Direction3D normal, Direction3D inward, in Point3D start, out Edge opposite, out double tolerance)
    {
        opposite = default;
        tolerance = Tolerance;
        IReadOnlyCollection<Edge> edges = neighbours.Edges(face);
        if (edges.Count != 4 || edges.Any(e => new EdgeCurveAdaptor(e).GetType() != CurveKind.Line))
        {
            return null;
        }
        Vertex[] ends = [.. edge.AllVertices()];
        Vertex[] far = [.. face.AllVertices().Where(v => !ends.Any(w => w.IsSame(v)))];
        if (far.Length != 2)
        {
            return null;
        }
        Point3D from = start;
        Vector3D toFirst = new(from, Tool.Pnt(far[0])), toSecond = new(from, Tool.Pnt(far[1]));
        double w1 = toFirst.Dot(new Vector3D(inward)), w2 = toSecond.Dot(new Vector3D(inward));
        Edge[] across = [.. edges.Where(e => far.All(v => e.AllVertices().Any(w => w.IsSame(v))))];
        if (across.Length != 1)
        {
            return null;
        }
        Edge farEdge = across[0];
        tolerance = WidthTolerance(face, edge, farEdge);
        if (w1 <= tolerance || Math.Abs(w1 - w2) > tolerance)
        {
            return null;
        }
        Face[] beyond = [.. neighbours.Faces(farEdge).Where(f => !f.IsSame(face))];
        if (beyond.Length != 1)
        {
            return null;
        }
        if (neighbours.Normal(beyond[0]) is not { } next || next.Dot(normal) >= 1 - 1e-9)
        {
            return null;
        }

        // An edge ChFi3d takes as tangent, as up to 0.1 radians between planes, is no limit: the fillet goes on over it, and it's
        // right, a ball touching the next face instead (decision 1899; docs/fillet-design.md)
        // It samples the edge, which every fillet would pay for: planes well apart, not coded tangent, don't need that
        bool wellApart = next.Dot(normal) < WellApart && Tool.Continuity(farEdge, face, beyond[0]) == Continuity.C0;
        if (!wellApart && Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(farEdge, face, beyond[0]))
        {
            return null;
        }
        opposite = farEdge;
        return w1;
    }

    // How closely the shape knows a width: the largest tolerance of the face and of the two edges it's measured between, with
    // their vertices. It's in length, whatever the shape's size: a contact line this near the far edge is on it, as the shape can't
    // tell them apart, and a face left narrower than this has no width. Past it, the contact line is off the face whichever way the
    // tolerances lie, which is what makes refusing a proof.
    private static double WidthTolerance(in Face face, in Edge edge, in Edge far)
    {
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        foreach (Edge e in new[] { edge, far })
        {
            tolerance = Math.Max(tolerance, Tool.Tolerance(e));
            foreach (Vertex vertex in e.AllVertices())
            {
                tolerance = Math.Max(tolerance, Tool.Tolerance(vertex));
            }
        }
        return tolerance;
    }

    // Each end of the edge is a corner of three faces, the third square to the edge: so a section is cut all along it
    private static bool EndsSquare(Neighbours neighbours, in Corner corner)
    {
        Edge edge = corner.Edge;
        Face one = corner.One.Face, two = corner.Two.Face;
        Direction3D along = corner.Along;
        foreach (Vertex end in edge.AllVertices())
        {
            int edgesAtEnd = neighbours.Edges(end).Count(e => !e.IsSame(edge));
            Face[] third = [.. neighbours.Faces(end).Where(f => !f.IsSame(one) && !f.IsSame(two))];
            if (edgesAtEnd != 2 || third.Length != 1)
            {
                return false;
            }
            if (neighbours.Normal(third[0]) is not { } normal || Math.Abs(normal.Dot(along)) < 1 - 1e-9)
            {
                return false;
            }
        }
        return true;
    }

    // Kept apart so that the file reads as the geometry
    private static class Integral
    {
        // Fixed points: planes and cylinders are exact by them, and these are held to one part in a million (decision 1879)
        private static readonly Kerf.Measurement.MassOptions Fixed = new() { Tolerance = 0 };

        private static readonly Kerf.Measurement.MassOptions Fine = new() { Tolerance = 1e-7 };

        public static double Volume(in Shape shape) => Kerf.Measurement.MeasureOperations.IntegrateVolumeOrThrow(shape, Fixed);

        public static double FineVolume(in Shape shape) => Kerf.Measurement.MeasureOperations.IntegrateVolumeOrThrow(shape, Fine);

        // What some of a solid's faces add to its volume, about the point the whole solid's is taken about, and their area: planar
        // faces of lines and circles in closed form, which the fixed points are exact on too but slower (unit 13B)
        public static double Volume(in Shape faces, in Shape solid) => Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeOfFaces(faces, solid);

        public static double AreaOfFaces(in Shape faces) => Kerf.Engine.Measurement.MassPropertiesBuilder.AreaOfFaces(faces);

        public static double Area(in Shape shape) => Kerf.Measurement.MeasureOperations.IntegrateAreaOrThrow(shape, Fixed);
    }
}
