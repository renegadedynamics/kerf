using Kerf.Construction;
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
            // Positions along a wire follow its orientation, as its edges do, reversed or not (decision 3418)
            // (sorted by the place of each edge's centre, the two passes of a seam came in either order: decision 73001)
            var sorted = self.Edges();
            var ordered = new List<Edge> { sorted[0] };
            foreach (var edge in sorted.Skip(1))
                // (a degenerate edge, a cone's tip, has no curve to say where its ends are, and runs as it is)
                ordered.Add(edge.IsDegenerate || ordered[^1].IsDegenerate
                            || (ordered[^1].PositionAt(1) - edge.PositionAt(0)).Magnitude < Constants.Tolerance ? edge : edge.Reversed());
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
        /// <remarks>
        /// The position's edge, and the parameter on it, say where on the wire's curve it is, whatever else passes the same
        /// point (decision 73001): on the outline of a face that closes on itself the wire runs along the seam twice, and the
        /// point alone was found on either pass. The projection of the point is kept only as the same place's last digits, so
        /// that every wire it was right on gives what it gave.
        /// </remarks>
        internal double ParamAtOfWire(double position)
        {
            var curve = self.AsCurve();
            var (edges, index, param) = self.WalkTo(position);
            var edgeCurve = edges[index].AsCurve();
            var target = edgeCurve.Evaluate(param);
            var range = curve.Range;

            // Each edge but the degenerate ones is a unit of the wire curve's parameter, run as the edge is oriented
            var ends = edges[index].Range;
            double share = Math.Clamp((param - ends.Minimum) / (ends.Maximum - ends.Minimum), 0, 1);
            int before = edges.Take(index).Count(e => !e.IsDegenerate);
            double known = before + (edges[index].IsForward ? share : 1 - share);
            // An edge at a branch, which the curve leaves out, or a wire whose edges aren't oriented one after another
            if (!(known <= range.Maximum) || (curve.Evaluate(known) - target).Magnitude > Constants.Tolerance)
                known = double.NaN;

            // The extrema of the distance, nearest first
            var extrema = curve.Project(target);
            double found = extrema.IsEmpty || (extrema[0].Point - target).Magnitude > Constants.Tolerance
                ? ParamAtByLengthOfWire(curve, position, target) : extrema[0].Parameter;
            // A closed wire's start and end are one point, which the projection gives as the start: the end of the wire is
            // the last parameter, so a frame there has the tangent the wire ends with (decision 3418)
            if (curve.IsClosed && position > 0.5 && Math.Abs(found - range.Minimum) <= Tolerances.Parametric)
                found = range.Maximum;
            if (double.IsNaN(known))
                return double.IsNaN(found) ? throw new InvalidOperationException(
                    $"Failed to find point on curve: the point at position {position} ({target.Describe()}) could be found on the wire's " +
                    "curve neither by projection nor by arc length") : found;

            // The same place: a rounding apart, or on the same edge with no way along it between them
            bool same = Math.Abs(found - known) <= Tolerances.Parametric
                        || (Math.Min(Math.Floor(found), range.Maximum - 1) == Math.Min(Math.Floor(known), range.Maximum - 1)
                            && curve.LengthBetween(found, known) <= 2 * Constants.Tolerance);
            // The start of a flat wire that closes smoothly was sometimes found as its end, whose frame is the same to the last
            // digit; kept, as a flat outline's placements are to stay as they were. Out of a plane the frame there is turned
            same = same || (curve.IsClosed && known <= Tolerances.Parametric && range.Maximum - found <= Tolerances.Parametric
                            && (curve.Derivative(range.Minimum, 1).Normalized() - curve.Derivative(range.Maximum, 1).Normalized()).Magnitude <= Constants.AngularTolerance.Radians
                            && self.TryFindSurface(-1, out var surface, planarOnly: true) && surface is PlaneSurface);
            return same ? found : known;
        }

        /// <summary>
        /// The wire curve's parameter at a position, by its own arc length, where the projection of the position's point
        /// missed (decision 3202): the projection seeds from samples evenly spread in the parameter, and on knots crowded
        /// at one place (k⁸ toward 0, or toward 0.5) most of the curve lies between two samples, so the search never reaches
        /// it. The parameter is kept only where it gives the point within tolerance, and is NaN where it doesn't.
        /// </summary>
        private static double ParamAtByLengthOfWire(WireCurve curve, double position, Point3D target)
        {
            var range = curve.Range;
            double param = position <= 0 ? range.Minimum : position >= 1 ? range.Maximum : double.NaN;
            if (double.IsNaN(param) && curve.ParameterAtLength(position * Failures.Measured(() => curve.Length), range.Minimum).TryKeep(out var found))
                param = found;
            return double.IsFinite(param) && (curve.Evaluate(param) - target).Magnitude <= Constants.Tolerance ? param : double.NaN;
        }

        /// <inheritdoc/>
        /// <exception cref="ArgumentException">The point isn't on the wire.</exception>
        internal double ParamAtPointOfWire(Point3D point, bool normalize = true)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't find point on empty wire");
            var vertex = Vertex.VertexAt(point);
            var separation = self.DistanceTo(point);
            if (!TopologyUtils.IsCloseB(separation, 0, absTol: Constants.Tolerance))
                throw new LayerArgumentException($"point ({point.Describe()}) is {separation} from wire");
            var distance = MeasureOperations.Distance(vertex, self);
            if (!distance.TryKeep(out var extrema) || extrema.Solutions.IsEmpty)
                throw new LayerArgumentException("point is not on Wire");

            var ordered = self.OrderedEdges().ValueOrFailure();
            if (self.MayPassTwice(ordered, extrema) && CurvePlaces.Several(ordered, self.IsClosed, point, self.EdgesAt(extrema).Contains) is { } places)
                return normalize ? places[0].Position : self.ParameterAt(places[0].Position);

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
                    closestEdge = edges.Select(e => (Edge)e).First(e => !e.IsDegenerate);
                    closestParam = closestEdge.ParameterOf(hit);
                    break;
                }
                default:
                    throw new LayerArgumentException("point is not on Wire");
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
            foreach (var edge in ordered)
            {
                if (edge.IsDegenerate)
                    continue;
                if (edge.IsSameAndOriented(closestEdge))
                    break;
                distanceAlongWire += edge.ToCurve().Length;
            }
            // The explorer follows the wire's orientation, as positions do (decision 3418)
            var length = self.Length;
            // A closed wire's start is its end too: given as 0, whichever end of the edge the point was found at
            if (self.IsClosed && Math.Abs(length - distanceAlongWire) <= Constants.Tolerance)
                distanceAlongWire = 0;
            var normalized = distanceAlongWire / length;
            return normalize ? normalized : self.ParameterAt(normalized);
        }

        /// <summary>The edges at the nearest places to a point (each once, whichever way it runs).</summary>
        private HashSet<Edge> EdgesAt(DistanceResult distance)
        {
            var near = new HashSet<Edge>(EqualityComparer<Edge>.Create((a, b) => a.IsSame(b), e => ShapeComparer.Same.GetHashCode(e)));
            foreach (var solution in distance.Solutions)
            {
                if (solution.FeatureKindB == ClosestFeatureKind.Edge)
                    near.Add((Edge)solution.FeatureB);
                else if (solution.FeatureKindB == ClosestFeatureKind.Vertex)
                    foreach (var edge in ShapeGraph.Of(self).Ancestors(solution.FeatureB, ShapeKind.Edge))
                        near.Add((Edge)edge);
            }
            return near;
        }

        /// <summary>
        /// Whether the wire may pass the nearest place to a point more than once: there are several, or it is on an edge the wire
        /// runs along twice or that can cross itself, or at a vertex more than two ends of edges meet at.
        /// </summary>
        private bool MayPassTwice(IReadOnlyList<Edge> ordered, DistanceResult distance)
        {
            if (distance.Solutions.Length > 1)
                return true;
            var on = distance.Solutions[0];
            if (on.FeatureKindB == ClosestFeatureKind.Edge)
                return CurvePlaces.MayPassTwice((Edge)on.FeatureB) || ordered.Count(e => e.IsSame(on.FeatureB)) > 1;
            return on.FeatureKindB == ClosestFeatureKind.Vertex
                   && ordered.Where(e => !e.IsDegenerate).Sum(e => (e.FirstVertex.IsSame(on.FeatureB) ? 1 : 0) + (e.LastVertex.IsSame(on.FeatureB) ? 1 : 0)) > 2;
        }

        internal (EdgeCurve Curve, double Param, bool Forward) OcctParamAtOfWire(double position, PositionMode mode = PositionMode.Parameter)
        {
            var (edges, index, param) = self.WalkTo(position, mode);
            return (edges[index].AsCurve(), param, edges[index].IsForward);
        }

        /// <summary>The edge a position falls on, by its index in <c>Edges()</c>, and the parameter of its curve there.</summary>
        private (ShapeList<Edge> Edges, int Index, double Param) WalkTo(double position, PositionMode mode = PositionMode.Parameter)
        {
            // The absolute distance along the wire, walking its edges as Edges() gives them, each the way it runs in the
            // wire: a reversed wire's edges come in the other order, each reversed, so it is walked from its other end
            // (decision 3418)
            double distance = mode == PositionMode.Parameter ? position * self.Length : position;

            var edges = self.Edges();
            // A degenerate edge's length is 0, though it may measure a last digit off it (decision 3729)
            var lengths = edges.Select(e => e.IsDegenerate ? 0.0 : e.Length).ToList();
            var cumulative = new List<double>();
            double total = 0.0;
            foreach (var l in lengths)
                cumulative.Add(total += l);

            int index;
            double local;
            // The ends are those of the first and last edges with a length: a degenerate edge there (a cone's apex) has no
            // curve to evaluate, and gave NaN or a zero tangent at 0 or 1
            if (distance <= 0.0)
                (index, local) = (Math.Max(0, lengths.FindIndex(l => l > 0)), 0.0);
            else if (distance >= total)
            {
                index = lengths.FindLastIndex(l => l > 0);
                index = index < 0 ? edges.Count - 1 : index;
                local = lengths[index];
            }
            else
            {
                // bisect_right
                index = cumulative.FindIndex(c => c > distance);
                if (index < 0)
                    index = cumulative.Count;
                local = distance - (index > 0 ? cumulative[index - 1] : 0.0);
            }
            var target = edges[index];
            var fraction = lengths[index] == 0 ? 0.0 : local / lengths[index];
            // The fraction is measured the way the edge is traversed, which ParamAt honours for a reversed edge
            var param = target.ParameterAt(fraction);
            return (edges, index, param);
        }

        // ---- Edits ----

        /// <summary>This wire if closed, else this wire closed with a line from its end to its start.</summary>
        public Wire Close()
        {
            if (self.IsClosed)
                return self;
            return OneD.EdgesToWires(((IEnumerable<IShape1D>)[self, ShapeBuilders.LineEdge(self.EndPoint(), self.StartPoint())]).SelectMany(w => w.Edges()), 1e-9)[0];
        }

        /// <summary>
        /// This planar wire with the given corners chamfered: <paramref name="distance"/> along the first edge at each corner
        /// (along <paramref name="edge"/> if given) and <paramref name="secondDistance"/> along the other.
        /// </summary>
        internal Wire Chamfer2DOrThrow(double distance, double secondDistance, IEnumerable<Vertex> vertices, Edge? edge = null, Angle? angle = null) =>
            Failures.Uncarried(() =>
            {
                if (self.IsEmpty)
                    throw new InvalidOperationException("Can't chamfer empty wire");
                var given = vertices.Where(v => !v.IsEmpty).ToList();
                var corners = Chamfers2D.Found(self, given, edge);
                // Smooth seams alone
                if (corners.Count == 0 && given.Count > 0)
                    return (Wire)self.MadeBy(new ModelHistory([self]));
                var unchamfered = TopoUtil.MakeFaceFromWires(self, checkResult: false);
                var built = Chamfers2D.Corners(unchamfered, corners, distance, secondDistance, angle);
                var chamfered = built.Shape;
                // The chamfered face shares the wire's other edges, which ShapeFix leaves untouched (it edits in a working
                // overlay)
                var fixedShape = TopoUtil.Downcast(TopoUtil.Fix(chamfered));
                if (!fixedShape.IsFace())
                    throw new InvalidOperationException("An internal error occured creating the chamfer");
                var result = ((Face)fixedShape).OuterWire().ValueOrFailure();
                // The edges the chamfers trimmed are modified (OCCT's DescendantEdge); the builder answers nothing as generated
                return (Wire)result.MadeBy(ModelHistory.FromAlgorithm(built.Modified, _ => [], [self], result));
            });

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
        /// so far (the kernel's <c>Wire.FromEdges</c>). For edges in any order, use the kernel's <c>Wire.FromEdgesInAnyOrder</c>.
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
                              + " Stitch adds this wire's edges, then the other's, each meeting the wire so far; Wire.FromEdgesInAnyOrder takes edges in any order.",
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
            if (!BSplineCurve3D.Join(curves, Constants.Tolerance).TryKeep(out var spline)
                || !Edge.FromCurve(spline).TryKeep(out var made))
                throw new InvalidOperationException("Failed to build bspline.");
            return made;
        }

        /// <summary>
        /// A new wire of the section between two positions: shares of the wire's length from its start, 0 to 1 (as
        /// <c>PositionAt</c> takes, not its curves' own parameters), or points on the wire.
        /// </summary>
        /// <exception cref="ModelingException">A point is given that the wire passes more than once, as it does the seam of a face
        /// that closes on itself (<see cref="ModelingDiagnostics.NotMeasurable"/>): give the position.</exception>
        public Wire Trim(CurvePosition start, CurvePosition end)
        {
            var startU = start.ToParam(self);
            var endU = end.ToParam(self);
            (startU, endU) = (Math.Min(startU, endU), Math.Max(startU, endU));
            // The edges run the way the wire's positions do, a reversed wire's too (decision 3418), a seam twice; a degenerate
            // one has no length to trim (decision 73001)
            var ordered = self.Edges().Where(e => !e.IsDegenerate).ToList();
            if (ordered.Count == 1)
                return WireExtensions.MakeWireOrEmpty([ordered[0].Trim(startU, endU)]);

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
            // A wire that passes a vertex or an edge more than once can be put together in more than one way: in this wire's
            // order then
            bool Again(Func<Edge, Shape> of) => ordered.Select(of).ToHashSet(ShapeComparer.Same).Count < ordered.Count;
            return (Again(e => e) || Again(e => e.FirstVertex)) && trimmed.Count > 1 ? WireExtensions.MakeWireInOrder(trimmed) : WireExtensions.MakeWireOrEmpty(trimmed);
        }

        /// <summary>
        /// Whether two wires have the same geometry, comparing their edges in order: two wires made independently along the
        /// same curves are equal. A null <paramref name="tolerance"/>, the default, is the query rule's for both wires
        /// (<see cref="ModelingTolerances.Query"/>, decision 3706: 1e-6 under 1 m).
        /// </summary>
        public bool IsGeometricallyEqual(Wire other, double? tolerance = null, int interpolationPointCount = 5)
        {
            var edges1 = self.OrderEdges();
            var edges2 = other.OrderEdges();
            double reach = tolerance ?? ToleranceSizes.Query((Shape)self, (Shape)other);
            return edges1.Count == edges2.Count
                   && edges1.Zip(edges2).All(p => p.First.IsGeometricallyEqual(p.Second, reach, interpolationPointCount));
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
                throw new LayerArgumentException("Provide exactly one of direction or center");

            var projection = directionVector is { } dv
                ? ShapeProjections.Project(self, targetObject, dv.ToDirection())
                : ShapeProjections.Project(self, targetObject, centerPoint);
            var output = new List<Wire>();
            {
                var orientation = self.Orientation;
                // A projection that meets nothing is no wires
                foreach (var projected in projection.TryKeep(out var wires) ? wires : [])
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

    /// <summary>The wire of the edges (<see cref="MakeWire"/>), or an empty wire where there are none.</summary>
    internal static Wire MakeWireOrEmpty(IEnumerable<Edge> edges, bool sequenced = false)
    {
        var list = edges.ToList();
        return list.Count == 0 ? default : WireExtensions.MakeWire(list, sequenced);
    }

    /// <summary>
    /// The wire of edges that run one after another as given, though it passes a vertex more than once (decision 73001), where
    /// joining them in any order could turn one round or walk them in another order.
    /// </summary>
    /// <exception cref="ModelingException">The edges don't join, or the wire can't be walked in their order.</exception>
    private static Wire MakeWireInOrder(IReadOnlyList<Edge> edges)
    {
        var wire = Failures.Get(Wire.FromEdges(edges), () => "wire");
        var walked = wire.Edges();
        bool Near(Point3D a, Point3D b) => a.DistanceTo(b) <= 2 * Constants.Tolerance;
        if (walked.Count != edges.Count || !walked.Zip(edges).All(p => Near(p.First.StartPoint(), p.Second.StartPoint())
                && Near(p.First.EndPoint(), p.Second.EndPoint()) && Near(p.First.PositionAt(0.3), p.Second.PositionAt(0.3))))
            throw Failures.Expected(ModelingDiagnostics.PathNotJoined,
                "The edges pass a vertex more than once, and the wire of them can't be walked in the order they run.", shapes: [.. edges.Select(e => (Shape)e)]);
        return wire;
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
                var target = WireExtensions.MakeWireOrEmpty(placed).PositionAt(1);
                var next = unplaced.OrderBy(e => Math.Min((target - e.PositionAt(0)).Magnitude, (target - e.PositionAt(1)).Magnitude)).First();
                unplaced.Remove(next);
                placed.Add(next);
            }
            list = placed;
        }
        // The edges in any order, connected where they meet (BRepBuilderAPI_MakeWire given the list)
        var made = Wire.FromEdgesInAnyOrder(list.Where(e => !e.IsEmpty).Select(e => e));
        if (!made.TryKeep(out var wire))
        {
            switch (made.Error!.Code.Value)
            {
                case "construction.non-manifold-wire":
                    WarningLog.Raise(made.Error! with { Severity = Severity.Warning, Message = "Wire is non manifold (e.g. branching, self intersecting)" });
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
