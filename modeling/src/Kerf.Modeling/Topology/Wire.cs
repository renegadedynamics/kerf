using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// A sequence of connected edges forming a continuous path: the boundary of a face, or a path to sweep along.
/// </summary>
public static partial class WireExtensions
{
    extension(Wire self)
    {

        internal Wire TopoWire => (Wire)self;

        // ---- Edges ----

        /// <summary>
        /// The edges in the order they connect (as <c>BRepTools_WireExplorer</c> walks them), then any edges at branches of a
        /// non-manifold wire, which the explorer skips.
        /// </summary>
        internal ShapeList<Edge> OrderedEdgeList(IShape origin)
        {
            if (self.IsEmpty)
                return new ShapeList<Edge>([], origin);
            var edges = new List<Edge>();
            var explored = new HashSet<Shape>(ShapeComparer.Same);
            foreach (var edge in self.OrderedEdges().ValueOrFailure())
            {
                explored.Add(edge);
                edges.Add((Edge)edge);
            }
            foreach (var edge in self.SubShapes<Edge>())
            {
                if (explored.Add(edge))
                    edges.Add((Edge)edge);
            }
            return new ShapeList<Edge>(edges, origin);
        }

        /// <summary>The edges sorted along the wire, each turned to run the way the wire does.</summary>
        public ShapeList<Edge> OrderEdges()
        {
            // Sorting by a reversed wire runs against the orientation of its edges
            var sorted = (self.IsForward ? self.Edges().OrderBy(self) : self.Edges().OrderByDescending(self));
            var ordered = new List<Edge> { sorted[0] };
            foreach (var edge in sorted.Skip(1))
                ordered.Add((ordered[^1].PositionAt(1) - edge.PositionAt(0)).Magnitude < Constants.Tolerance ? edge : edge.Reversed());
            return new ShapeList<Edge>(ordered);
        }

        // ---- Curve parameters ----

        /// <summary>The kernel's curve of the wire (OCCT's <c>BRepAdaptor_CompCurve</c>), its edges joined end to end.</summary>
        public WireCurve AsCurve()
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't get geom adaptor of empty wire");
            return self.ToCurve().ValueOrFailure();
        }

        internal ShapeCurve CurveOfWire() => new(self.AsCurve());

        /// <summary>The parameter of the wire's <c>BRepAdaptor_CompCurve</c> at a position (not an edge parameter).</summary>
        internal double ParamAtOfWire(double position)
        {
            var curve = self.AsCurve();
            var target = self.PositionAt(position);
            var pnt = target;
            // The extrema of the distance, nearest first
            var extrema = curve.Project(pnt);
            if (extrema.IsEmpty)
                throw new InvalidOperationException("Failed to find point on curve");
            var closest = extrema[0].Point;
            if ((closest - target).Magnitude > Constants.Tolerance)
                throw new InvalidOperationException("Failed to find point on curve");
            return extrema[0].Parameter;
        }

        /// <inheritdoc/>
        /// <exception cref="ArgumentException">The point isn't on the wire.</exception>
        internal double ParamAtPointOfWire(Point3D point, bool normalize = true)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't find point on empty wire");
            var vertex = Vertex.Make(point);
            var separation = self.DistanceTo(point);
            if (!TopologyUtils.IsCloseB(separation, 0, absTol: Constants.Tolerance))
                throw new ArgumentException($"point ({point.Describe()}) is {separation} from wire");
            var distance = MeasureOperations.Distance(vertex, self);
            if (!distance.TryGetValue(out var extrema) || extrema.Solutions.IsEmpty)
                throw new ArgumentException("point is not on Wire");

            Edge closestEdge;
            double closestParam;
            var nearest = extrema.Solutions[0];
            switch (nearest.FeatureKindB)
            {
                case ClosestFeatureKind.Edge:
                    closestEdge = (Edge)nearest.FeatureB;
                    closestParam = nearest.ParametersB.X;
                    break;
                case ClosestFeatureKind.Vertex:
                {
                    var hit = (Vertex)nearest.FeatureB;
                    var edges = ShapeGraph.Of(self).Ancestors(hit, ShapeKind.Edge);
                    closestEdge = (Edge)edges.First();
                    closestParam = closestEdge.ParameterOf(hit);
                    break;
                }
                default:
                    throw new ArgumentException("point is not on Wire");
            }

            double distanceAlongWire;
            {
                var adaptor = closestEdge.ToCurve();
                var (paramMin, paramMax) = closestEdge.Range;
                if (adaptor.IsPeriodic)
                    closestParam = Numerics.FloorMod(closestParam - paramMin, adaptor.Period) + paramMin;
                distanceAlongWire = closestEdge.Orientation == Orientation.Forward
                    ? adaptor.LengthBetween(paramMin, closestParam)
                    : adaptor.LengthBetween(closestParam, paramMax);
            }
            // The lengths of the edges before the closest one
            foreach (var edge in self.OrderedEdges().ValueOrFailure())
            {
                if (edge.IsDegenerate)
                    continue;
                if (edge.IsSameAndOriented(closestEdge))
                    break;
                distanceAlongWire += edge.ToCurve().Length;
            }
            // The explorer follows the wire's orientation while positions measure a reversed wire from its other end
            var u = distanceAlongWire / self.Length;
            var normalized = self.IsForward ? u : 1 - u;
            return normalize ? normalized : self.ParameterAt(normalized);
        }

        internal (EdgeCurve Curve, double Param, bool Forward) OcctParamAtOfWire(double position, PositionMode mode = PositionMode.Parameter)
        {
            // The absolute distance along the wire
            double distance;
            if (mode == PositionMode.Parameter)
                distance = (self.IsForward ? position : 1.0 - position) * self.Length;
            else
                distance = self.IsForward ? position : self.Length - position;

            var edges = self.Edges();
            var lengths = edges.Select(e => e.Length).ToList();
            var cumulative = new List<double>();
            double total = 0.0;
            foreach (var l in lengths)
                cumulative.Add(total += l);

            int index;
            double local;
            if (distance <= 0.0)
                (index, local) = (0, 0.0);
            else if (distance >= total)
                (index, local) = (edges.Count - 1, lengths[^1]);
            else
            {
                // bisect_right
                index = cumulative.FindIndex(c => c > distance);
                if (index < 0)
                    index = cumulative.Count;
                local = distance - (index > 0 ? cumulative[index - 1] : 0.0);
            }
            var target = edges[index];
            var fraction = target.Length == 0 ? 0.0 : local / target.Length;
            // The fraction is measured the way the edge is traversed, which ParamAt honours for a reversed edge
            var param = target.ParameterAt(fraction);
            return (target.AsCurve(), param, target.IsForward);
        }

        // ---- Edits ----

        /// <summary>This wire if closed, else this wire closed with a line from its end to its start.</summary>
        public Wire Close()
        {
            if (self.IsClosed)
                return self;
            return Wire.Combine([self, Edge.MakeLine(self.EndPoint(), self.StartPoint())])[0];
        }

        /// <summary>
        /// This planar wire with the given corners chamfered: <paramref name="distance"/> along the first edge at each corner
        /// (along <paramref name="edge"/> if given) and <paramref name="secondDistance"/> along the other.
        /// </summary>
        public Wire Chamfer2D(double distance, double secondDistance, IEnumerable<Vertex> vertices, Edge? edge = null)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't chamfer empty wire");
            var unchamfered = TopoUtil.MakeFaceFromWires(self, checkResult: false);
            var graph = ShapeGraph.Of(unchamfered);
            var corners = new List<(Edge, Edge)>();
            foreach (var v in vertices)
            {
                if (v.IsEmpty)
                    continue;
                var list = graph.Ancestors(v, ShapeKind.Edge);
                var pair = ((Edge)list.First(), (Edge)list.Last());
                var (edge1, edge2) = Wire.OrderChamferEdges(edge, pair);
                if (!edge1.IsEmpty && !edge2.IsEmpty)
                    corners.Add((edge1, edge2));
            }
            var built = Failures.Get(unchamfered.Chamfer2D(corners, distance, secondDistance, checkResult: false), () => "2D chamfer");
            var chamfered = built.Shape;
            // The chamfered face shares the wire's other edges, which ShapeFix leaves untouched (it edits in a working
            // overlay)
            var fixedShape = TopoUtil.Downcast(TopoUtil.Fix(chamfered));
            if (!fixedShape.IsFace())
                throw new InvalidOperationException("An internal error occured creating the chamfer");
            var result = ((Face)fixedShape).OuterWire().ValueOrFailure();
            // The edges the chamfers trimmed are modified (OCCT's DescendantEdge); the builder answers nothing as generated
            return (Wire)result.MadeBy(ModelHistory.FromAlgorithm(s => built.History.Modified(s), _ => [], [self], result));
        }

        /// <summary>This wire with its very short edges (below <paramref name="tolerance"/>) and gaps fixed.</summary>
        public Wire FixDegenerateEdges(double tolerance)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't fix an empty edge");
            // ShapeFix_Wireframe fixes in a working overlay, the wire untouched
            var options = new WireframeFixOptions { MaxTolerance = 1e-6, SmallEdgesFirst = true };
            var fixedShape = Failures.Get(self.FixWireframe(tolerance, options), () => "fix degenerate edges").Shape;
            return (Wire)TopoUtil.Downcast(fixedShape);
        }

        /// <summary>
        /// This wire joined to another: this wire's edges, then the other's, each added in turn, so each must meet the wire
        /// so far (the kernel's <c>Wire.FromEdges</c>). For edges in any order, use <c>Wire.Make</c>.
        /// </summary>
        /// <exception cref="ModelingException">An edge doesn't meet the wire so far: the kernel's
        /// <c>construction.wire-not-connected</c>, naming the edge by its index in the two wires' edges together.</exception>
        public Wire Stitch(Wire other)
        {
            if (self.IsEmpty || other.IsEmpty)
                throw new InvalidOperationException("Can't stitch empty wires");
            // BRepBuilderAPI_MakeWire given each wire in turn: their edges added one by one
            var made = Wire.FromEdges([.. self.Children.Select(e => (Edge)e),
                                                             .. other.Children.Select(e => (Edge)e)]);
            // The kernel's advice names its own calls: said in this layer's
            const string kernelAdvice = " Wire.FromEdges takes the edges in the order given, each meeting the wire so far; "
                                        + "Wire.FromEdgesInAnyOrder takes them in any order.";
            if (made.Error is { Code.Value: "construction.wire-not-connected" } error && error.Message.EndsWith(kernelAdvice, StringComparison.Ordinal))
                made = Result<Wire>.Failure(made.Diagnostics.Replace(error, error with
                {
                    Message = error.Message[..^kernelAdvice.Length]
                              + " Stitch adds this wire's edges, then the other's, each meeting the wire so far; Wire.Make takes edges in any order.",
                }));
            return (Wire)(Failures.Get(made, () => "stitch"));
        }

        /// <summary>
        /// This wire as one B-spline edge, its edges concatenated in order. The junctions become knots rather than vertices,
        /// which can surprise later operations: for internal use.
        /// </summary>
        internal Edge ToBSpline()
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't convert an empty wire");
            var curves = new List<BoundedCurve3D>();
            foreach (var edge in self.OrderedEdges().ValueOrFailure())
            {
                if (edge.IsDegenerate)
                    continue;
                edge.TryGetCurve(out var curve, out var range);
                curves.Add(new TrimmedCurve3D(curve!, range.Minimum, range.Maximum));
            }
            if (!BSplineCurve3D.Join(curves, Constants.Tolerance).TryGetValue(out var spline)
                || !Edge.FromCurve(spline).TryGetValue(out var made))
                throw new InvalidOperationException("Failed to build bspline.");
            return made;
        }

        /// <summary>A new wire of the section between two positions (normalised parameters or points on the wire).</summary>
        public Wire Trim(CurvePosition start, CurvePosition end)
        {
            var startU = start.ToParam(self);
            var endU = end.ToParam(self);
            (startU, endU) = (Math.Min(startU, endU), Math.Max(startU, endU));
            var ordered = self.Edges().OrderBy(self);
            if (!self.IsForward)
                // The edges of a reversed wire run against its positions, so turn each around
                ordered = new ShapeList<Edge>(ordered.Select(e => e.Reversed()));
            if (ordered.Count == 1)
                return Wire.Make([ordered[0].Trim(startU, endU)]);

            var total = self.Length;
            var startLen = startU * total;
            var endLen = endU * total;
            var trimmed = new List<Edge>();
            double current = 0.0;
            foreach (var edge in ordered)
            {
                var edgeLen = edge.Length;
                var edgeStart = current;
                var edgeEnd = current + edgeLen;
                current = edgeEnd;
                if (edgeEnd <= startLen || edgeStart >= endLen)
                    continue;
                if (edgeStart >= startLen && edgeEnd <= endLen)
                    trimmed.Add(edge);   // the whole edge
                else
                {
                    var u0 = (Math.Max(startLen, edgeStart) - edgeStart) / edgeLen;
                    var u1 = (Math.Min(endLen, edgeEnd) - edgeStart) / edgeLen;
                    // A piece is left out only where it is shorter than the tolerance, so the wire still ends within it
                    // of where it was asked to: by position along the edge, a piece of a long edge left out was up to
                    // the tolerance times its length (decision 2859)
                    if (Math.Abs(u1 - u0) * edgeLen > Constants.Tolerance)
                        trimmed.Add(edge.Trim(u0, u1));
                }
            }
            return Wire.Make(trimmed);
        }

        /// <summary>
        /// Whether two wires have the same geometry, comparing their edges in order: two wires made independently along the
        /// same curves are equal.
        /// </summary>
        public bool IsGeometricallyEqual(Wire other, double tolerance = 1e-6, int interpolationPointCount = 5)
        {
            var edges1 = self.OrderEdges();
            var edges2 = other.OrderEdges();
            return edges1.Count == edges2.Count
                   && edges1.Zip(edges2).All(p => p.First.IsGeometricallyEqual(p.Second, tolerance, interpolationPointCount));
        }

        /// <summary>
        /// The wire projected onto a shape along <paramref name="direction"/>, or from a <paramref name="center"/>; one of the two
        /// must be given. The projected wires run the same way as this one, nearest first.
        /// </summary>
        public ShapeList<Wire> ProjectToShape(Shape targetObject, Vector3D? direction = null, Point3D? center = null)
        {
            if (self.IsEmpty || targetObject.IsEmpty)
                throw new InvalidOperationException("Can't project empty Wires or to empty Shapes");
            Vector3D? directionVector;
            Point3D centerPoint;
            if (direction is { } d && center is null)
                (directionVector, centerPoint) = (d.Normalized(), new Point3D(0, 0, 0));
            else if (center is { } c && direction is null)
                (directionVector, centerPoint) = (null, c);
            else
                throw new ArgumentException("Provide exactly one of direction or center");

            var projection = directionVector is { } dv
                ? ShapeProjections.Project(self, targetObject, dv.ToDirection())
                : ShapeProjections.Project(self, targetObject, centerPoint);
            var output = new List<Wire>();
            {
                var orientation = self.Orientation;
                // A projection that meets nothing is no wires
                foreach (var projected in projection.TryGetValue(out var wires) ? wires : [])
                {
                    output.Add(orientation == projected.Orientation
                        ? projected
                        : (Wire)projected.Reversed());
                }
            }
            // BRepProj_Projection is inconsistent in the order it returns the wires: sort them by distance from this wire
            if (output.Count > 1)
            {
                var planarCenter = self.Center();
                var withDistance = new List<(Wire Wire, double Distance)>();
                foreach (var w in output)
                {
                    var wireCenter = w.Center();
                    if (directionVector is { } dv2)
                    {
                        if ((wireCenter - planarCenter).Normalized().Dot(dv2) >= 0)
                            withDistance.Add((w, (wireCenter - planarCenter).Magnitude));
                    }
                    else
                        withDistance.Add((w, (wireCenter - centerPoint).Magnitude));
                }
                output = withDistance.OrderBy(x => x.Distance).Select(x => x.Wire).ToList();
            }
            // Clean the wires: projection can split edges artificially
            return new ShapeList<Wire>(output.Select(w => w.Clean()));
        }
    }

    extension(Wire)
    {

        // ---- Factories ----

        /// <summary>The wires made by connecting the edges of the given wires and edges.</summary>
        public static ShapeList<Wire> Combine(IEnumerable<Edge> edges, double tolerance = 1e-9) => Wire.Combine(edges.Select(e => (IShape1D)e), tolerance);

        /// <inheritdoc cref="Combine(IEnumerable{IShape1D}, double)"/>
        public static ShapeList<Wire> Combine(IEnumerable<IShape1D> wires, double tolerance = 1e-9) =>
            OneD.EdgesToWires(wires.SelectMany(w => w.Edges()), tolerance);

        /// <summary>A circle centred on the plane's origin (default XY).</summary>
        public static Wire MakeCircle(double radius, Frame3D? plane = null) => Wire.Make([Edge.MakeCircle(radius, plane)]);

        /// <summary>An ellipse centred on the plane's origin (default XY); an arc is closed with a line unless <paramref name="closed"/> is false.</summary>
        /// <remarks>Left null, <paramref name="startAngle"/> 360° (2π radians), <paramref name="endAngle"/> 360° (2π radians).</remarks>
        public static Wire MakeEllipse(double xRadius, double yRadius, Frame3D? plane = null, Angle? startAngle = null, Angle? endAngle = null,
                                       AngularDirection angularDirection = AngularDirection.Counterclockwise, bool closed = true)
        {
            var ellipse = Edge.MakeEllipse(xRadius, yRadius, plane, Angle.FromDegrees((startAngle?.Degrees ?? 360.0)), Angle.FromDegrees((endAngle?.Degrees ?? 360.0)), angularDirection);
            if ((startAngle?.Degrees ?? 360.0) != (endAngle?.Degrees ?? 360.0) && closed)
                return Wire.Make([ellipse, Edge.MakeLine(ellipse.EndPoint(), ellipse.StartPoint())]);
            return Wire.Make([ellipse]);
        }

        /// <summary>A polygon through points, closed unless <paramref name="close"/> is false.</summary>
        public static Wire MakePolygon(IEnumerable<Point3D> vertices, bool close = true)
        {
            var vectors = vertices.ToList();
            var gap = (vectors[0] - vectors[^1]).Magnitude;
            if (gap > Constants.Tolerance && close)
                vectors.Add(vectors[0]);
            else if (gap > 0 && close && vectors.Count > 2)
                vectors[^1] = vectors[0];   // ends within tolerance close at the first point, not left open (decision 1994)
            var points = vectors.Select(v => v).ToArray();
            return Failures.Get(Wire.Polygon(points), () => "polygon");
        }

        /// <summary>A rectangle centred on the plane's origin (default XY).</summary>
        public static Wire MakeRect(double width, double height, Frame3D? plane = null)
        {
            Frame3D planeFrame = plane ?? Frame3D.XY;
            (double, double)[] corners = [(width / 2, height / 2), (width / 2, height / -2), (width / -2, height / -2), (width / -2, height / 2)];
            return Wire.MakePolygon(corners.Select(c => planeFrame.FromLocalCoordinates(new Point3D(c.Item1, c.Item2, 0))), close: true);
        }

        /// <summary>
        /// The shortest wire enclosing the edges (which mustn't overlap), in the XY plane: their convex hull, built of
        /// trimmed pieces of the edges and lines joining them.
        /// </summary>
        /// <remarks>
        /// A line adds its two ends; any other edge is sampled so that the polygon through its samples is within
        /// <paramref name="tolerance"/> times its length of it, so the hull of the samples is within that of the edges'
        /// hull. Each joining line is then moved to touch the curves it joins (Newton's method on the tangency, to
        /// 1e-12 of the parameter), and bumps the samples missed are added, so the hull is exact where it converges;
        /// where it doesn't, the samples' hull, within the bound, is kept (decision 1997).
        /// </remarks>
        /// <param name="edges">The edges to enclose.</param>
        /// <param name="tolerance">The allowable error, as a fraction of each edge's length.</param>
        public static Wire MakeConvexHull(IEnumerable<Edge> edges, double tolerance = 1e-3) => ConvexHullOfEdges.Make(edges, tolerance);

        /// <summary>A wire extruded: not possible.</summary>
        public static Wire Extrude(Shape shape, Vector3D direction) => throw new ArgumentException("Wires can't be created by extrusion");

        /// <summary>The two edges at a chamfered corner, the reference edge first if there is one.</summary>
        public static (Edge, Edge) OrderChamferEdges(Edge? referenceEdge, (Edge, Edge) edges)
        {
            if (referenceEdge is null)
                return edges;
            var (edge1, edge2) = edges;
            if (referenceEdge is { } r1 && edge1.IsSame(r1))
                return (edge1, edge2);
            if (referenceEdge is { } r2 && edge2.IsSame(r2))
                return (edge2, edge1);
            throw new ArgumentException("reference edge not in edges");
        }
    }





    extension(Wire)
    {
        /// <summary>A wire of one edge.</summary>
        public static Wire Make(Edge edge) => WireExtensions.MakeWire([edge]);
    }


    extension(Wire)
    {
        /// <summary>A wire of a curve's edges.</summary>
        public static Wire Make(BaseEdgeObject curve) => Wire.Make(curve.Edge);

        /// <inheritdoc cref="Make(Edge)"/>
        public static Wire Make(BaseWireObject curve) => curve.Wire;

        /// <inheritdoc cref="Make(Edge)"/>
        public static Wire Make(Curve curve) => WireExtensions.MakeWire(curve.Edges());
    }


    extension(Wire)
    {
        /// <summary>
        /// A wire of edges. With <paramref name="sequenced"/> the edges are first put in order, the end of each at the start
        /// of the next (which is slow).
        /// </summary>
        /// <exception cref="ModelingException">The edges don't join end to end (<see cref="ModelingDiagnostics.PathNotJoined"/>,
        /// carrying them).</exception>
        public static Wire Make(IEnumerable<Edge> edges, bool sequenced = false) => WireExtensions.MakeWireOrNull(edges, sequenced) ?? default;
    }


    private static Wire? MakeWireOrNull(IEnumerable<Edge> edges, bool sequenced)
    {
        var list = edges.ToList();
        return list.Count == 0 ? null : WireExtensions.MakeWire(list, sequenced);
    }

    /// <summary>An OCCT wire of edges, put in order first with <paramref name="sequenced"/>.</summary>
    /// <exception cref="ModelingException">The edges don't join end to end (<see cref="ModelingDiagnostics.PathNotJoined"/>).</exception>
    /// <exception cref="InvalidOperationException">The wire is empty.</exception>
    internal static Wire MakeWire(IEnumerable<Edge> edges, bool sequenced = false)
    {
        var list = edges.ToList();
        if (sequenced && list.Count > 0)
        {
            var placed = new List<Edge> { list[0] };
            var unplaced = list.Skip(1).ToList();
            while (unplaced.Count > 0)
            {
                var target = Wire.Make(placed).PositionAt(1);
                var next = unplaced.OrderBy(e => Math.Min((target - e.PositionAt(0)).Magnitude, (target - e.PositionAt(1)).Magnitude)).First();
                unplaced.Remove(next);
                placed.Add(next);
            }
            list = placed;
        }
        // The edges in any order, connected where they meet (BRepBuilderAPI_MakeWire given the list)
        var made = Wire.FromEdgesInAnyOrder(list.Where(e => !e.IsEmpty).Select(e => e));
        if (!made.TryGetValue(out var wire))
        {
            switch (made.Error!.Code.Value)
            {
                case "construction.non-manifold-wire":
                    Warnings.Note(made.Error! with { Severity = Severity.Warning, Message = "Wire is non manifold (e.g. branching, self intersecting)" });
                    break;
                case "construction.empty-wire":
                    throw new InvalidOperationException("Wire is empty");
                case "construction.wire-not-connected":
                    // Edges a caller drew that don't meet: the geometry's failure, said once here for every operation that
                    // joins edges (a sweep's path, a curve's offset, Wire.Make itself)
                    throw Failures.Expected(ModelingDiagnostics.PathNotJoined, "The edges don't join end to end into one wire.",
                                            made.Diagnostics, shapes: [.. list.Select(e => (Shape)e)]);
            }
            Failures.Get(made, () => "wire");
        }
        return wire;
    }
}

/// <summary>Computes the edges of a 2D convex hull, as <c>scipy.spatial.ConvexHull(points).simplices</c> does.</summary>
internal static class ConvexHull2D
{
    /// <summary>
    /// The hull's edges as pairs of point indices (Andrew's monotone chain). Collinear points are left out, and of points
    /// closer than Qhull's precision only the first counts, as with Qhull.
    /// </summary>
    internal static List<(int, int)> Simplices(IReadOnlyList<(double X, double Y)> points)
    {
        var scale = points.Count == 0 ? 1 : points.Max(p => Math.Max(Math.Abs(p.X), Math.Abs(p.Y)));
        var merge = 1e-13 * Math.Max(1, scale);
        var kept = new List<int>();
        var cells = new Dictionary<(long, long), List<int>>();
        for (int i = 0; i < points.Count; i++)
        {
            var key = ((long)Math.Floor(points[i].X / merge), (long)Math.Floor(points[i].Y / merge));
            bool duplicate = false;
            for (long dx = -1; dx <= 1 && !duplicate; dx++)
                for (long dy = -1; dy <= 1 && !duplicate; dy++)
                    if (cells.TryGetValue((key.Item1 + dx, key.Item2 + dy), out var near))
                        duplicate = near.Any(j => Math.Abs(points[j].X - points[i].X) <= merge && Math.Abs(points[j].Y - points[i].Y) <= merge);
            if (duplicate)
                continue;
            if (!cells.TryGetValue(key, out var cell))
                cells[key] = cell = [];
            cell.Add(i);
            kept.Add(i);
        }
        var order = kept.OrderBy(i => points[i].X).ThenBy(i => points[i].Y).ToList();
        double Cross(int o, int a, int b) =>
            (points[a].X - points[o].X) * (points[b].Y - points[o].Y) - (points[a].Y - points[o].Y) * (points[b].X - points[o].X);
        var hull = new List<int>();
        foreach (var pass in new[] { order, Enumerable.Reverse(order).ToList() })
        {
            int start = hull.Count;
            foreach (var i in pass)
            {
                while (hull.Count >= start + 2 && Cross(hull[^2], hull[^1], i) <= 0)
                    hull.RemoveAt(hull.Count - 1);
                hull.Add(i);
            }
            hull.RemoveAt(hull.Count - 1);
        }
        var simplices = new List<(int, int)>();
        for (int i = 0; i < hull.Count; i++)
            simplices.Add((hull[i], hull[(i + 1) % hull.Count]));
        return simplices;
    }
}
