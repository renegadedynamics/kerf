using Kerf.Construction;
using Kerf.Healing;
using Kerf.Offsets;

namespace Kerf.Modeling;

/// <summary>What edges and wires share internally, from build123d's topology/one_d.py; what a user calls is on <see cref="Edge"/> and <see cref="Wire"/>.</summary>
internal static class OneD
{
    /// <summary>The wires made by connecting edges end to end within <paramref name="tolerance"/>.</summary>
    internal static ShapeList<Wire> EdgesToWires(IEnumerable<Edge> edges, double tolerance = 1e-6)
    {
        var wiresOut = HealingOperations.ConnectEdges(edges.Where(e => !e.IsEmpty).Select(e => e), tolerance, edgesShareVertices: false).ValueOrFailure();
        return new ShapeList<Wire>(wiresOut.Select(w => w));
    }

    internal static Shape Add1D(Shape self, IEnumerable<Shape> other)
    {
        var topoSummands = other.OfType<Shape>().Where(o => !o.IsEmpty)
                                .SelectMany(o => TopoUtil.TopLevelShapes(o)).ToList();
        if (topoSummands.Count == 0)
            return self;
        if (topoSummands.Any(s => TopoUtil.Dim(s) != 1))
            throw new LayerArgumentException("Only shapes with the same dimension can be added");
        var summands = topoSummands;
        var summandEdges = summands.SelectMany(s => s.Edges()).ToList();
        var brought = summands;

        Shape sum;
        if (self.IsEmpty)
        {
            if (summands.Count == 1)
                sum = summands[0];
            else
            {
                try
                {
                    sum = JoinedWire(summandEdges, [], brought);
                }
                catch (Exception e) when (e is ArgumentException or InvalidOperationException || Failures.IsFailure(e))
                {
                    sum = summands[0].Fuse(summands.Skip(1));
                    if (sum.History is { } record)
                        sum = sum.MadeBy(record.WithInputs([], brought));
                }
            }
        }
        else
        {
            try
            {
                sum = JoinedWire([.. self.Edges(), .. summandEdges], [self], brought);
            }
            catch (Exception e) when (e is ArgumentException or InvalidOperationException || Failures.IsFailure(e))
            {
                sum = self.Fuse(summands);
            }
        }
        sum = sum.Clean();
        // A single edge is returned as an Edge, with the record of how it was made
        return sum.Edges().Count == 1 ? (Shape)sum.SingleEdge().MadeBy(sum.History) : sum;
    }

    /// <summary>A face offset by <paramref name="amount"/> (<c>BRepOffset_MakeOffset</c>).</summary>
    internal static Shape OffsetFace(Face face, double amount)
    {
        // BRepOffset_MakeOffset's defaults: skin, arcs, no intersections
        return Failures.Get(face.Offset(amount, new OffsetOptions { Tolerance = Constants.Tolerance }), () => "offset").Shape;
    }

    /// <summary>See <c>Edge.ConnectedEdges</c>.</summary>
    internal static ShapeList<Edge> ConnectedEdges(Edge edge, Shape parent, Continuity continuity = Continuity.C0)
    {
        ContinuityLevels.Checked(continuity, nameof(continuity));
        if (parent.IsEmpty)
            throw new LayerArgumentException("edge has no valid parent");
        if (edge.IsEmpty)
            throw new LayerArgumentException("edge is empty");
        var topoEdges = parent.Edges().Where(e => !e.IsEmpty).Select(e => (Shape)e).ToList();
        // Work with the parent's own copy of the edge so vertices match
        var parentEdge = TopoUtil.FindSame(edge, topoEdges);
        if (parentEdge is null)
            return [];
        var given = (Edge)parentEdge.Value;
        var relocation = TopoUtil.RelocationBetween(given, edge);
        var connected = new List<Shape>();
        foreach (var other in topoEdges)
        {
            if (given.IsSame(other))
                continue;
            var otherEdge = (Edge)other;
            var common = given.FindCommonVertex(otherEdge) ?? default;
            if (common.IsEmpty)
                continue;
            var level = Continuity.C0;
            if (continuity > Continuity.C0 && MeetsSmoothly(given, otherEdge))
            {
                // The kernel grades continuity only of edges that run on one into the other (one ends where the next starts),
                // so two smooth edges that both end at the vertex read as a corner (Swarf's request 20): graded both ways,
                // the better is the one that runs on, as the smoothness was decided without the edges' directions
                var u1 = given.ParameterOf(common);
                var u2 = otherEdge.ParameterOf(common);
                var actual = (Continuity)Math.Max(
                    (int)given.ToCurve().ContinuityWith(otherEdge.ToCurve(), u1, u2, Constants.Tolerance, Angle.FromRadians(Constants.Tolerance)),
                    (int)given.ToCurve().ContinuityWith(((Edge)otherEdge.Reversed()).ToCurve(), u1, u2, Constants.Tolerance, Angle.FromRadians(Constants.Tolerance)));
                level = actual switch
                {
                    Continuity.C0 or Continuity.G1 or Continuity.C1 => Continuity.C1,
                    _ => Continuity.C2,
                };
            }
            if (level >= continuity && !connected.Any(c => c.IsSame(other)))
                connected.Add(other);
        }
        return relocation.IsIdentity
            ? new ShapeList<Edge>(connected.Select(e => (Edge)e))
            : new ShapeList<Edge>(connected.Select(e => (Edge)e.Moved(relocation)));
    }

    /// <summary>
    /// Whether two edges meet smoothly: at each end they share they leave it in opposite directions, within
    /// <see cref="Constants.Tolerance"/> radians; false if they share none. Judged by the directions leaving the vertex, so
    /// which way each edge runs doesn't count.
    /// </summary>
    internal static bool MeetsSmoothly(Edge a, Edge b)
    {
        if (a.IsEmpty || b.IsEmpty)
            throw new LayerArgumentException("An edge is empty: there is nothing to meet.");
        if (a.IsSame(b))
            throw new LayerArgumentException("The two edges are the same edge.");
        bool shared = false;
        foreach (var va in a.SubShapes<Vertex>())
        {
            if (!b.SubShapes<Vertex>().Any(vb => vb.IsSame(va)))
                continue;
            shared = true;
            var point = va.Point;
            var leavingA = Leaving(a, point);
            var leavingB = Leaving(b, point);
            // Smooth here if some way off along one is straight back along the other
            if (!leavingA.Any(la => leavingB.Any(lb => la.AngleTo(-lb).Radians <= Constants.Tolerance)))
                return false;
        }
        return shared;

        // The directions an edge leaves a point at its ends: one, or two for a closed edge's seam
        static List<Vector3D> Leaving(Edge edge, Point3D at)
        {
            // The nearer end is the vertex's; a closed edge's ends are both
            var (start, end) = (edge.StartPoint(), edge.EndPoint());
            bool closed = (start - end).Magnitude <= Constants.Tolerance;
            bool atStart = closed || (start - at).Magnitude <= (end - at).Magnitude;
            bool atEnd = closed || !atStart;
            var directions = new List<Vector3D>(2);
            if (atStart)
                directions.Add(edge.TangentAt(0));
            if (atEnd)
                directions.Add(-edge.TangentAt(1));
            return directions;
        }
    }

    internal static List<Face> ConnectedFaces(Edge edge, Shape parent) => ConnectedFaces((IShape1D)edge, parent);

    internal static List<Face> ConnectedFaces(IShape1D edge, Shape parent)
    {
        if (edge.IsEmpty)
            throw new LayerArgumentException("Can't explore from an empty edge");
        if (parent.IsEmpty)
            throw new InvalidOperationException("edge has no valid parent");
        var graph = ShapeGraph.Of(parent);
        // The graph keys on TShape and Placement, so a moved edge isn't found by Contains
        var parentEdge = TopoUtil.FindSame(edge.AsShape(), graph.OfType(ShapeKind.Edge));
        if (parentEdge is null)
            return [];
        var relocation = TopoUtil.RelocationBetween(parentEdge.Value, edge.AsShape());
        // Each face once, in the order exploration first meets it
        var faces = graph.Ancestors(parentEdge.Value, ShapeKind.Face);
        return [.. faces.Select(f => (Face)f.Moved(relocation))];
    }

    /// <summary>Whether the face meets itself along the edge, as a cylinder does at its seam.</summary>
    internal static bool IsSeamOf(Edge edge, Face face)
    {
        int count = 0;
        foreach (var current in face.SubShapes<Edge>())
            if (current.IsSame(edge))
                count++;
        return count > 1;
    }

    /// <summary>The edge with the orientation it has in the face's boundary.</summary>
    private static Edge AsBoundedBy(Face face, Edge edge)
    {
        foreach (var current in face.SubShapes<Edge>())
            if (current.IsSame(edge))
                return current;
        throw new LayerArgumentException("edge is not on the face");
    }

    /// <summary>
    /// Classifies the crease between two faces along their shared edge. At each sample the faces' outward normals and the
    /// edge tangent (the way the second face's boundary runs) give the direction from the edge into the second face,
    /// which dips behind the first face's tangent plane at a convex crease and rises above it at a concave one. Normals
    /// that agree within <paramref name="sinTolerance"/> are a smooth join; degenerate samples are skipped.
    /// </summary>
    internal static Convexity DihedralConvexity(Edge edge, Face face1, Face face2,
                                                int samples = 7, double sinTolerance = 1e-4)
    {
        var curve = edge.ToCurve();
        double first = curve.Range.Minimum, last = curve.Range.Maximum;
        Curve2D? pcurve1 = edge.CurveOnFace(face1).ValueOrFailure()?.Curve;
        Curve2D? pcurve2 = edge.CurveOnFace(face2).ValueOrFailure()?.Curve;
        bool reversedInFace2 = AsBoundedBy(face2, edge).Orientation == Orientation.Reversed;
        var kinds = new HashSet<Convexity>();
        for (int i = 0; i < samples; i++)
        {
            var param = first + (last - first) * (i + 0.5) / samples;
            var tangent = curve.Derivatives(param, 1).FirstDerivative;
            var uv1 = pcurve1!.Evaluate(param);
            var uv2 = pcurve2!.Evaluate(param);
            var normal1 = TopoUtil.FaceNormalVector(face1, uv1.X, uv1.Y);
            var normal2 = TopoUtil.FaceNormalVector(face2, uv2.X, uv2.Y);
            if (Math.Min(tangent.Magnitude, Math.Min(normal1.Magnitude, normal2.Magnitude)) < 1e-12)
                continue;
            tangent = tangent.Normalized();
            normal1 = normal1.Normalized();
            normal2 = normal2.Normalized();
            var cross = normal1.Cross(normal2);
            if (cross.Magnitude < sinTolerance)
            {
                kinds.Add(Convexity.Smooth);
                continue;
            }
            if (reversedInFace2)
                tangent = tangent.Reversed();
            var intoFace2 = normal2.Cross(tangent);
            kinds.Add(intoFace2.Dot(normal1) < 0 ? Convexity.Convex : Convexity.Concave);
        }
        if (kinds.Count == 0)
            throw new InvalidOperationException("the faces are degenerate along this edge");
        kinds.Remove(Convexity.Smooth);
        return kinds.Count switch
        {
            0 => Convexity.Smooth,
            1 => kinds.Single(),
            _ => Convexity.Saddle,
        };
    }

    /// <summary>
    /// A wire from connected edges, with the record of what became of each: <c>BRepBuilderAPI_MakeWire</c> copies every
    /// edge so neighbours share vertices, so each input edge is recorded as modified into the result edge with the same
    /// geometry, and its vertices into those at the same points.
    /// </summary>
    internal static Wire JoinedWire(IReadOnlyList<Edge> edges, IEnumerable<Shape> before, IEnumerable<Shape> brought)
    {
        var wire = WireExtensions.MakeWireOrEmpty(edges);
        var history = new List<ShapeHistoryEntry>();
        var placed = wire.Edges();
        var midpoints = placed.Select(e => e.PositionAt(0.5)).ToList();
        foreach (var source in edges)
        {
            var midpoint = source.PositionAt(0.5);
            var distances = midpoints.Select(m => (m - midpoint).Magnitude).ToList();
            var min = distances.Min();
            if (min > Constants.Tolerance)
                continue;   // MakeWire keeps every edge it is given
            var match = placed[distances.IndexOf(min)];
            if (!match.IsSame(source))
                history.Add(new(source, ShapeHistoryKind.Modified, [match]));
            RecordMatchingVertices(history, source, match);
        }
        return (Wire)wire.MadeBy(ModelHistory.FromHistory(ShapeHistory.Create(history), before, brought));
    }

    /// <summary>Records the vertices of a rebuilt edge as modified from those at the same points.</summary>
    internal static void RecordMatchingVertices(List<ShapeHistoryEntry> history, Shape source, Shape placed)
    {
        var placedVertices = ModelHistory.TrackedSubshapes([placed]).Where(v => v.Type == ShapeKind.Vertex).ToList();
        foreach (var old in ModelHistory.TrackedSubshapes([source]))
        {
            if (old.Type != ShapeKind.Vertex)
                continue;
            var oldPoint = ((Vertex)old).Point;
            foreach (var @new in placedVertices)
            {
                if (@new.IsSame(old))
                    break;
                var newPoint = ((Vertex)@new).Point;
                if (newPoint.DistanceTo(oldPoint) < Constants.Tolerance)
                {
                    history.Add(new(old, ShapeHistoryKind.Modified, [@new]));
                    break;
                }
            }
        }
    }

    private const string PiecesKey = "Kerf.Modeling.OffsetPieces";

    /// <summary>
    /// The failure of a closed curve's offset that left <paramref name="pieces"/>, none or several, not one: holding the
    /// pieces (as the failure's shapes, and for <see cref="PiecesOf"/>).
    /// </summary>
    internal static InvalidOperationException Pieces(ShapeList<Wire> pieces, double distance)
    {
        // Nothing from an outward offset isn't a curve closing up but the kernel failing (the tangent join at a sharp
        // corner): a plain failure, which a face's offset doesn't take for its face closing up
        if (pieces.Count == 0 && distance > 0)
            return Failures.Expected(ModelingDiagnostics.OffsetFailed, $"The offset by {Formatting.Number(distance)} in the plane failed: it made nothing.");
        string message = pieces.Count == 0
            ? $"The offset by {Formatting.Number(distance)} in the plane leaves nothing: the curve closes up at that distance."
            : $"The offset by {Formatting.Number(distance)} in the plane splits the curve into {pieces.Count} pieces; offset a face to keep them all.";
        var failure = Failures.Expected(ModelingDiagnostics.OffsetFailed, message, shapes: [.. pieces.Select(w => (Shape)w)]);
        failure.Data[PiecesKey] = pieces.ToList();
        return failure;
    }

    // Whether a closed wire of straight edges bounds no area
    private static bool IsThereAndBack(Wire wire)
    {
        var edges = wire.Edges();
        if (edges.Any(e => e.GeometryKind != GeometryKind.Line))
            return false;
        var origin = edges[0].PositionAt(0);
        var twiceArea = new Vector3D(0, 0, 0);
        double length = 0;
        foreach (var edge in edges)
        {
            twiceArea += (edge.PositionAt(0) - origin).Cross(edge.PositionAt(1) - origin);
            length += edge.Length;
        }
        return twiceArea.Magnitude <= Tolerances.Linear * length;
    }

    /// <summary>The pieces a closed curve's offset left (none when it closed up), if <paramref name="e"/> is that failure.</summary>
    internal static List<Wire>? PiecesOf(Exception e) => e.Data[PiecesKey] as List<Wire>;

    /// <summary>
    /// <see cref="Shape1DExtensions"/>' <c>Offset2D</c>, with the kernel's warnings handed to <paramref name="warn"/>: the public
    /// method raises them, and a taper, which offsets each wire many times to measure its loft, keeps the worst.
    /// </summary>
    internal static IShape1D Offset2D(IShape1D self, double distance, JoinKind kind, Side side, bool closed, Frame3D? plane, bool asBSpline,
                                      Action<Diagnostic> warn)
    {
        var join = kind switch
        {
            JoinKind.Arc => JoinKind.Arc,
            JoinKind.Intersection => JoinKind.Intersection,
            _ => throw new LayerArgumentOutOfRangeException(nameof(kind), kind, "An offset's kind is JoinKind.Arc or JoinKind.Intersection."),
        };
        var line = TopoUtil.AsWire(self);
        var lineEdges = line.Edges();
        var start = line.PositionAt(0);
        var tangent = line.TangentAt(0);
        var startAxis = Axis3D.Through(start, tangent);
        bool isStraight = lineEdges.All(e => e.GeometryKind == GeometryKind.Line
                                             && Axis3D.Through(e.PositionAt(0), e.TangentAt(0)).IsCoaxial(startAxis, Constants.AngularTolerance, 1e-5));

        // The normal of the plane of the offset: the curve fixes the plane but not which way its normal points (and a
        // straight one doesn't fix the plane), so both are settled by the curve's placement, or failing that Frame3D.XY
        Vector3D[] references = [Axis3D.Through(self.Placement.Frame.Origin, self.Placement.Frame.ZDirection).Direction, Axis3D.Through(lineEdges[0].Placement.Frame.Origin, lineEdges[0].Placement.Frame.ZDirection).Direction, new Vector3D(0, 0, 1)];
        Vector3D? normal = null;
        if (plane is not null)
            normal = plane.Value.ZDirection;
        else if (isStraight)
        {
            foreach (var r in references)
                if (Math.Abs(r.Dot(tangent)) < Constants.Tolerance)
                {
                    normal = r;
                    break;
                }
        }
        else if (line.CommonPlane() is { } own)
        {
            normal = own.ZDirection;
            foreach (var r in references)
                if (Math.Abs(own.ZDirection.Dot(r)) > 1 - Constants.Tolerance)
                {
                    normal = r;
                    break;
                }
        }

        var signedDistance = distance;
        if (side != Side.Both && line.IsClosed && normal is { } n)
        {
            // OCCT offsets a closed wire outwards for a positive distance; which side is outside depends on the winding
            int steps = Math.Max(16, 8 * lineEdges.Count);
            var points = Enumerable.Range(0, steps).Select(i => line.PositionAt(i / (double)steps)).ToList();
            double twiceArea = 0;
            for (int i = 1; i < steps - 1; i++)
                twiceArea += (points[i] - points[0]).Cross(points[i + 1] - points[0]).Dot(n);
            bool leftIsOutside = twiceArea < 0;
            bool outwards = leftIsOutside == (side == Side.Left);
            signedDistance = outwards ? Math.Abs(distance) : -Math.Abs(distance);
        }

        // Avoiding a bug when the wire contains a single edge
        Wire topoWire = lineEdges.Count == 1
            ? WireExtensions.MakeWireOrEmpty([lineEdges[0].Trim(0.0, 0.5), lineEdges[0].Trim(0.5, 1.0)])
            : line;
        var options = new Offset2DOptions { Join = join };
        // A straight line has no plane of its own to offset within
        var offsetted = isStraight && normal is { } sn
            ? topoWire.Offset2D(signedDistance, ShapeExtensions.MakePlaneFace(Frame3D.At(start, zDirection: sn)), options)
            : topoWire.Offset2D(signedDistance, options);
        // Failed at the very distance where the curve closes up (a rectangle at half its smaller side), which a hair more says
        if (offsetted.IsFailure && line.IsClosed && signedDistance < 0
            && topoWire.Offset2D(signedDistance * (1 + 1e-6), options) is var further && further.TryGetValue(out var none) && none.Shape.Wires().Count == 0)
            throw OneD.Pieces([], distance);
        if (!offsetted.TryGetValue(out var built))
            throw Failures.Expected(ModelingDiagnostics.OffsetFailed, $"The offset by {Formatting.Number(distance)} in the plane failed.",
                                    offsetted.Diagnostics);
        // The kernel's warnings: an offset near its distance, not exact, where a polyline stood in for a tight bend
        foreach (var diagnostic in offsetted.Diagnostics)
            if (!diagnostic.IsError)
                warn(diagnostic);
        // A closed curve offset inwards far enough leaves nothing, or splits into several (a waist pinched off): a failure
        // either way for one curve, which a face's offset reads to drop the face or keep each piece (unit 12S)
        var pieces = built.Shape.Wires();
        if (pieces.Count != 1)
            throw OneD.Pieces(pieces, distance);
        var offsetWire = pieces[0];
        // At the distance where a closed curve closes up, the kernel can give an open wire flagged as closed (a spline
        // blob at -9, unit 12T): not an offset of the curve, so a failure, not a success or a face that can't be made
        if (line.IsClosed && !offsetWire.IsClosed)
            throw Failures.Expected(ModelingDiagnostics.OffsetFailed,
                                    $"The offset by {Formatting.Number(distance)} in the plane failed: the offset of a closed curve came out open.",
                                    offsetted.Diagnostics);
        // At exactly that distance a curve of straight sides (a rectangle at half its width) is a line there and back,
        // closed and valid but bounding nothing: it has closed up
        if (line.IsClosed && signedDistance < 0 && OneD.IsThereAndBack(offsetWire))
            throw OneD.Pieces([], distance);
        if (asBSpline)
            offsetWire = OneD.OffsetCurvesToBSplines(offsetWire);

        if (side != Side.Both && !line.IsClosed)
        {
            // Remove the end arcs
            Point3D[] endpoints = [line.PositionAt(0), line.PositionAt(1)];
            var offsetEdges = offsetWire.Edges().Where(
                e => !(e.GeometryKind == GeometryKind.Circle && endpoints.Any(pt => (e.ArcCenter!.Value - pt).Magnitude < Constants.Tolerance))).ToShapeList();
            var wires = OneD.EdgesToWires(offsetEdges);
            if (normal is null)
            {
                var angles = wires.Select(w => line.TangentAt(0).SignedAngleTo(w.PositionAt(0.5) - line.PositionAt(0), new Vector3D(0, 0, -1)).Degrees).ToList();
                offsetWire = side == Side.Left ? wires[angles[0] > angles[1] ? 1 : 0] : wires[angles[0] <= angles[1] ? 1 : 0];
            }
            else
            {
                // Each side starts beside the start of the line; a side can be missing, as when an arc is offset inwards
                // by more than its radius
                var toTheLeft = normal.Value.Cross(tangent);
                var onSide = wires.Where(w =>
                {
                    var besideStart = new[] { w.PositionAt(0), w.PositionAt(1) }.MinBy(e => (e - start).Magnitude);
                    return (besideStart - start).Dot(toTheLeft) > 0 == (side == Side.Left);
                }).ToList();
                if (onSide.Count == 0)
                    throw new LayerArgumentException(
                        $"Nothing is left of an offset of {distance} on the {side.ToString().ToUpperInvariant()} side - "
                        + "reduce the distance or use the other side");
                offsetWire = onSide[0];
            }
            if (closed)
            {
                var self0 = line.PositionAt(0);
                var self1 = line.PositionAt(1);
                var end0 = offsetWire.PositionAt(0);
                var end1 = offsetWire.PositionAt(1);
                Edge edge0, edge1;
                if ((self0 - end0).Magnitude - Math.Abs(distance) <= Constants.Tolerance)
                    (edge0, edge1) = (ShapeBuilders.LineEdge(self0, end0), ShapeBuilders.LineEdge(self1, end1));
                else
                    (edge0, edge1) = (ShapeBuilders.LineEdge(self0, end1), ShapeBuilders.LineEdge(self1, end0));
                offsetWire = WireExtensions.MakeWireOrEmpty([.. line.Edges(), .. offsetWire.Edges(), edge0, edge1]);
            }
        }
        var result = offsetWire.Edges();
        return result.Count == 1 ? result[0] : offsetWire;
    }

    /// <summary>
    /// The wire with its offset curves (which STEP export, among others, can't handle) replaced by B-splines within a
    /// tenth of the tolerance; a wire without offset curves is returned as it is.
    /// </summary>
    internal static Wire OffsetCurvesToBSplines(Wire wire)
    {
        var edges = wire.Edges();
        if (edges.All(e => e.GeometryKind != GeometryKind.Offset))
            return wire;
        var fitted = new List<Edge>();
        foreach (var edge in edges)
        {
            if (edge.GeometryKind != GeometryKind.Offset)
            {
                fitted.Add(edge);
                continue;
            }
            var adaptor = edge.AsCurve();
            // Fit only the part of the offset curve the edge uses, as it lies before the edge's placement
            edge.TryGetLocalCurve(out var curve, out _, out var placement);
            var trimmed = new TrimmedCurve3D(curve!, adaptor.Range.Minimum, adaptor.Range.Maximum);
            // GeomConvert_ApproxCurve within a tenth of the tolerance
            var options = new ConversionOptions
            {
                Tolerance = Constants.Tolerance / 10,
                Continuity = Continuity.C2,
                MaxSegments = 100,
                MaxDegree = 9,
                ForceApproximation = true,
            };
            // An offset the kernel can't approximate within the tolerance fails with its code
            // (geometry.conversion-inexact), rather than replacing it with a curve further off
            var spline = Failures.Get(trimmed.ToBSpline(options), () => "offset curve as a B-spline");
            var made = Failures.Get(Edge.FromCurve(spline), () => "edge");
            // The curve is stored without the placement or direction of its edge
            var placed = made.Located(placement);
            fitted.Add(placed.Oriented(edge.Orientation));
        }
        // The edges came from the wire with its direction applied, so the new wire winds the same way
        return WireExtensions.MakeWireOrEmpty(fitted);
    }
}

public static partial class Shape1DExtensions
{
    extension<TSelf>(TSelf self) where TSelf : IShape1D
    {
        /// <summary>
        /// This planar edge or wire offset within its plane.
        /// </summary>
        /// <remarks>
        /// Left and right are those of someone travelling along the curve from its start, the plane's normal pointing up. The
        /// plane is <paramref name="frame"/> if given, else the one the curve lies in, with its normal taken from the curve's
        /// placement or from Frame3D.XY where one of them matches; a straight curve lies in many planes, and that of its placement
        /// is used if the line is in it, then Frame3D.XY. The offset of a line is a line and of a circle a circle; other curves
        /// offset into offset curves, which are replaced by B-splines unless <paramref name="asBSpline"/> is false.
        /// </remarks>
        /// <param name="distance">How far to offset.</param>
        /// <param name="kind">The transition at corners.</param>
        /// <param name="side">Which side to offset to.</param>
        /// <param name="closed">For one side of an open curve, close the offset back to the curve.</param>
        /// <param name="frame">The plane of the offset.</param>
        /// <param name="asBSpline">Replace offset curves by B-splines.</param>
        /// <returns>An edge, or a wire.</returns>
        public IShape1D Offset2D(double distance, JoinKind kind = JoinKind.Arc, Side side = Side.Both, bool closed = true, Frame3D? frame = null,
                                bool asBSpline = true)
        {
            return OneD.Offset2D(self, distance, kind, side, closed, frame, asBSpline, WarningLog.Raise);
        }
    }

}

/// <summary>
/// The continuity levels the modeling layer takes, C0, C1 and C2, of the kernel's <see cref="Continuity"/> (before 0.11,
/// Kerf.Modeling's own <c>ContinuityLevel</c>, whose numbers differed: C1 was 1, now 2). G1, G2, C3 and CN are refused.
/// </summary>
internal static class ContinuityLevels
{
    /// <exception cref="ArgumentOutOfRangeException">Not C0, C1 or C2.</exception>
    internal static Continuity Checked(Continuity continuity, string name) =>
        continuity is Continuity.C0 or Continuity.C1 or Continuity.C2
            ? continuity
            : throw new LayerArgumentOutOfRangeException(name, continuity, "The modeling layer takes C0, C1 or C2 here.");
}
