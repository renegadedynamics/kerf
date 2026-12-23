// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;
using BrepTool = Kerf.Engine.Topology.Brep.Tool;

namespace Kerf.Construction;

/// <summary>
/// Shapes from geometry (docs/api/construction.md; OCCT's <c>BRepBuilderAPI_MakeVertex</c>, <c>MakeEdge</c>,
/// <c>MakeWire</c>, <c>MakePolygon</c>, <c>MakeFace</c>, <c>MakeShell</c>, <c>MakeSolid</c> and <c>BRepLib_FindSurface</c>),
/// as static extension members of the shape types: <c>Edge.Line(p, q)</c>, <c>Wire.FromEdges(edges)</c>,
/// <c>Face.FromWire(wire)</c>. Unlike Topology's raw <c>Create</c>, they check and connect: a wire's edges must meet, a
/// face's wire must lie on its surface. A failure is the builder's status as a diagnostic (docs/api/diagnostics.md).
/// </summary>
public static class ShapeFactory
{
    extension(Vertex)
    {
        /// <summary>A vertex at <paramref name="point"/>.</summary>
        public static Vertex VertexAt(Point3D point) => new MakeVertex(point).Vertex();
    }

    extension(Edge)
    {
        /// <summary>The straight edge from <paramref name="start"/> to <paramref name="end"/>.</summary>
        public static Result<Edge> Line(Point3D start, Point3D end) => BuildEdge(() => new MakeEdge(start, end));

        /// <summary>An edge on <paramref name="curve"/>, over its whole range or <paramref name="range"/>.</summary>
        public static Result<Edge> FromCurve(Curve3D curve, Interval? range = null)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            return range is { } r ? BuildEdge(() => new MakeEdge(curve, r.Minimum, r.Maximum)) : BuildEdge(() => new MakeEdge(curve));
        }

        /// <summary>An edge on <paramref name="surface"/> along the 2D curve <paramref name="curve"/> of its parameters,
        /// with its 3D curve computed (OCCT's defaults), or, with <paramref name="computeCurve3D"/> false, without one, for
        /// <c>WithCurves3D</c> to compute with other settings.</summary>
        public static Result<Edge> FromCurve(Curve2D curve, Surface surface, Interval? range = null, bool computeCurve3D = true)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            KernelArgumentNullException.ThrowIfNull(surface);
            return BuildEdge(() => range is { } r ? new MakeEdge(curve, surface, r.Minimum, r.Maximum) : new MakeEdge(curve, surface),
                             buildCurve: computeCurve3D);
        }

        /// <summary>
        /// An edge along <paramref name="curve"/> over <paramref name="range"/>, from <paramref name="start"/> to
        /// <paramref name="end"/>, carrying its curve on each of <paramref name="onSurfaces"/> in that surface's parameters,
        /// over the same range (OCCT's <c>BRep_Builder::UpdateEdge</c>): the edge that faces made on those surfaces share
        /// as it is, so a shell of them needs no sewing. A surface given twice is a seam of a face on it, the first curve
        /// being the edge's as it runs forward there. Each curve on a surface is checked against
        /// <paramref name="curve"/>, at the same parameter, at points along the range; where one strays further than
        /// <paramref name="tolerance"/>, which is the edge's, the edge fails with <see cref="ConstructionDiagnostics.CurvesApart"/>.
        /// </summary>
        /// <exception cref="ArgumentException">A null curve, surface or vertex, a range that isn't finite and increasing,
        /// or a tolerance that isn't positive.</exception>
        public static Result<Edge> FromCurves(Curve3D curve, Interval range, Vertex start, Vertex end,
                                              IEnumerable<(Curve2D Curve, Surface Surface)> onSurfaces, double tolerance = Tolerances.Linear)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            KernelArgumentNullException.ThrowIfNull(onSurfaces);
            MakerOutcome.NotNull(start, nameof(start));
            MakerOutcome.NotNull(end, nameof(end));
            if (!double.IsFinite(range.Minimum) || !double.IsFinite(range.Maximum) || range.Maximum <= range.Minimum)
            {
                throw new KernelArgumentException("An edge's range must be finite and increasing.", nameof(range));
            }
            if (!(tolerance > 0) || !double.IsFinite(tolerance))
            {
                throw new KernelArgumentException("An edge's tolerance must be a positive distance.", nameof(tolerance));
            }
            (Curve2D Curve, Surface Surface)[] pieces = [.. onSurfaces];
            foreach (var (c, s) in pieces)
            {
                KernelArgumentNullException.ThrowIfNull(c, nameof(onSurfaces));
                KernelArgumentNullException.ThrowIfNull(s, nameof(onSurfaces));
            }
            return Guarded(() =>
            {
                // Each curve on a surface must be the edge's curve there: the worst of 33 points along the range
                foreach (var (c, s) in pieces)
                {
                    double largest = 0;
                    for (int k = 0; k <= 32; k++)
                    {
                        double t = range.Minimum + (range.Maximum - range.Minimum) * k / 32;
                        Point2D uv = c.Evaluate(t);
                        largest = Math.Max(largest, s.Evaluate(uv.X, uv.Y).DistanceTo(curve.Evaluate(t)));
                    }
                    if (largest > tolerance)
                    {
                        return Result<Edge>.Failure(Diagnostic.Error(ConstructionDiagnostics.CurvesApart, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                            $"The edge's curve on a surface strays {largest:G3} from its curve, past its tolerance of {tolerance:G3}.")).WithValue("largest", largest));
                    }
                }
                var maker = new MakeEdge(curve, start, end, range.Minimum, range.Maximum);
                if (!maker.IsDone)
                {
                    return Result<Edge>.Failure(StatusDiagnostics.ToDiagnostic(maker.Error()) ?? Failed("edge"));
                }
                Edge edge = ShapeCasts.Edge(maker.InternalShape());
                var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
                var placement = new Placement();
                foreach (var group in pieces.GroupBy(p => p.Surface))
                {
                    var onIt = group.ToArray();
                    if (onIt.Length > 2)
                    {
                        throw new KernelArgumentException("A surface can carry at most two curves of an edge, a seam's.", nameof(onSurfaces));
                    }
                    if (onIt.Length == 2)
                    {
                        builder.UpdateEdge(edge, onIt[0].Curve, onIt[1].Curve, group.Key, placement, tolerance);
                    }
                    else
                    {
                        builder.UpdateEdge(edge, onIt[0].Curve, group.Key, placement, tolerance);
                    }
                }
                builder.Range(edge, range.Minimum, range.Maximum);
                builder.SameRange(edge, true);
                builder.SameParameter(edge, true);
                builder.UpdateEdge(edge, tolerance);
                edge.TShape()?.FreezeGraph();
                return edge;
            });
        }

        /// <summary>
        /// A degenerate edge: a point of space that is a line in a surface's parameters, as a cone's apex is, or a sphere's
        /// pole, over <paramref name="range"/> of <paramref name="curve"/> on <paramref name="surface"/>, starting and
        /// ending at <paramref name="vertex"/> (OCCT's <c>BRep_Builder::Degenerated</c>). It has no 3D curve; a face on the
        /// surface whose boundary passes through such a point needs it to close its boundary in the surface's parameters.
        /// The curve must map to the vertex's point all along the range: where a point of it strays further than
        /// <paramref name="tolerance"/>, the edge's, it fails with <see cref="ConstructionDiagnostics.CurvesApart"/>.
        /// </summary>
        /// <exception cref="ArgumentException">A null curve, surface or vertex, a range that isn't finite and increasing,
        /// or a tolerance that isn't positive.</exception>
        public static Result<Edge> Degenerate(Vertex vertex, Curve2D curve, Surface surface, Interval range, double tolerance = Tolerances.Linear)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            KernelArgumentNullException.ThrowIfNull(surface);
            MakerOutcome.NotNull(vertex, nameof(vertex));
            if (!double.IsFinite(range.Minimum) || !double.IsFinite(range.Maximum) || range.Maximum <= range.Minimum)
            {
                throw new KernelArgumentException("An edge's range must be finite and increasing.", nameof(range));
            }
            if (!(tolerance > 0) || !double.IsFinite(tolerance))
            {
                throw new KernelArgumentException("An edge's tolerance must be a positive distance.", nameof(tolerance));
            }
            return Guarded(() =>
            {
                // The curve must be the point all along: the worst of 33 points along the range
                Point3D at = vertex.Point;
                double largest = 0;
                for (int k = 0; k <= 32; k++)
                {
                    Point2D uv = curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * k / 32);
                    largest = Math.Max(largest, surface.Evaluate(uv.X, uv.Y).DistanceTo(at));
                }
                if (largest > tolerance)
                {
                    return Result<Edge>.Failure(Diagnostic.Error(ConstructionDiagnostics.CurvesApart, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                        $"The degenerate edge's curve on its surface strays {largest:G3} from its point, past its tolerance of {tolerance:G3}.")).WithValue("largest", largest));
                }
                var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
                Edge edge = new();
                builder.MakeEdge(ref edge);
                builder.UpdateEdge(edge, curve, surface, new Placement(), tolerance);
                builder.Degenerated(edge, true);
                Vertex first = vertex, last = vertex;
                first.Orient(Orientation.Forward);
                last.Orient(Orientation.Reversed);
                builder.Add(edge, first);
                builder.Add(edge, last);
                builder.Range(edge, range.Minimum, range.Maximum);
                builder.UpdateEdge(edge, tolerance);
                edge.TShape()?.FreezeGraph();
                return edge;
            });
        }

        /// <summary>The closed edge of a whole circle.</summary>
        public static Result<Edge> Circle(in Circle3D circle)
        {
            Circle3D c = circle;
            return BuildEdge(() => new MakeEdge(c));
        }

        /// <summary>
        /// The edge of an arc of <paramref name="circle"/> between two angles, measured about its axis from its X direction:
        /// the edge of <see cref="GeometryOperations"/>' <c>TrimmedCurve3D.Arc</c> with the same arguments, so
        /// <paramref name="counterclockwise"/> means what it means there (decision 3045). Counter-clockwise, the arc from
        /// <paramref name="startAngle"/> round to <paramref name="endAngle"/>; with <paramref name="counterclockwise"/> false,
        /// that same arc reversed, running from <paramref name="endAngle"/> back to <paramref name="startAngle"/>. A clockwise
        /// arc from a to b is <c>Arc(circle, b, a, counterclockwise: false)</c>.
        /// </summary>
        public static Result<Edge> Arc(in Circle3D circle, Angle startAngle, Angle endAngle, bool counterclockwise = true)
            => counterclockwise ? Arc(circle, startAngle.Radians, endAngle.Radians) : EdgeOf(TrimmedCurve3D.Arc(circle, startAngle, endAngle, false));

        /// <summary>
        /// The edge of an arc of <paramref name="ellipse"/> between two values of its parameter (angles from its major axis):
        /// the edge of <c>TrimmedCurve3D.Arc</c> with the same arguments, <paramref name="counterclockwise"/> meaning what it
        /// means there, as for a circle's (decision 3045). An ellipse whose radius along a frame's Y is the larger is
        /// <see cref="Ellipse3D.FromRadii"/>'s.
        /// </summary>
        public static Result<Edge> Arc(in Ellipse3D ellipse, Angle startAngle, Angle endAngle, bool counterclockwise = true)
            => EdgeOf(TrimmedCurve3D.Arc(ellipse, startAngle, endAngle, counterclockwise));

        /// <summary>
        /// The edge of an arc of <paramref name="hyperbola"/> between two values of its parameter (u, the point
        /// (major·cosh u, minor·sinh u) in its frame): the edge of <c>TrimmedCurve3D.Arc</c> with the same arguments, so
        /// <paramref name="counterclockwise"/> false is that arc reversed (decision 3045).
        /// </summary>
        public static Result<Edge> Arc(in Hyperbola3D hyperbola, double start, double end, bool counterclockwise = true)
            => EdgeOf(TrimmedCurve3D.Arc(hyperbola, start, end, counterclockwise));

        /// <summary>
        /// The edge of an arc of <paramref name="parabola"/> between two values of its parameter (u, the point
        /// (u²/(4·focal), u) in its frame): the edge of <c>TrimmedCurve3D.Arc</c> with the same arguments, so
        /// <paramref name="counterclockwise"/> false is that arc reversed (decision 3045).
        /// </summary>
        public static Result<Edge> Arc(in Parabola3D parabola, double start, double end, bool counterclockwise = true)
            => EdgeOf(TrimmedCurve3D.Arc(parabola, start, end, counterclockwise));

        // The edge of a curve-level arc, or its failure
        private static Result<Edge> EdgeOf(Result<TrimmedCurve3D> arc) =>
            arc.TryGetValue(out TrimmedCurve3D? curve) ? FromCurve(curve) : Result<Edge>.Failure(arc.Diagnostics);

        /// <summary>The edge of an arc of <paramref name="circle"/>, between two angles (radians).</summary>
        internal static Result<Edge> Arc(in Circle3D circle, double startAngle, double endAngle)
        {
            Circle3D c = circle;
            return BuildEdge(() => new MakeEdge(c, startAngle, endAngle));
        }
    }

    extension(Wire)
    {
        /// <summary>
        /// A wire of <paramref name="edges"/> in the order given (OCCT's <c>BRepBuilderAPI_MakeWire</c>, each edge added in
        /// turn): each edge must meet the wire so far, sharing a vertex with it or ending within a vertex's tolerance of
        /// one, where the two vertices are merged. An edge that doesn't fails the wire with
        /// <c>construction.wire-not-connected</c>, never leaving the edge out: the message names the edge by its index
        /// (from 0) and says how far each of its ends is from the wire's open ends; the diagnostic carries the index as its
        /// value <c>edge</c>, the nearest of those distances as <c>gap</c>, and the edge as its shape. For edges in any
        /// order, use <c>Wire.FromEdgesInAnyOrder</c>. No edges is <c>construction.empty-wire</c>.
        /// </summary>
        /// <example><code>
        /// // A square's edges, the third and second swapped: edge 1 (the top) doesn't meet the bottom, edge 0
        /// Result&lt;Wire&gt; inOrder = Wire.FromEdges([bottom, top, right, left]);           // fails, naming edge 1
        /// Result&lt;Wire&gt; anyOrder = Wire.FromEdgesInAnyOrder([bottom, top, right, left]); // the closed square
        /// </code></example>
        /// <exception cref="ArgumentException">An edge is null.</exception>
        public static Result<Wire> FromEdges(IEnumerable<Edge> edges)
        {
            KernelArgumentNullException.ThrowIfNull(edges);
            Edge[] list = [.. edges];
            foreach (Edge e in list)
            {
                MakerOutcome.NotNull(e, nameof(edges));
            }
            return Guarded(() =>
            {
                var wire = new MakeWire();
                for (int i = 0; i < list.Length; i++)
                {
                    wire.Add(list[i]);
                    // OCCT's builder leaves out an edge that doesn't meet the wire and is done again once a later one does:
                    // the wire would come back without it (decision 3000)
                    if (wire.Error() == WireError.DisconnectedWire)
                    {
                        return Result<Wire>.Failure(NotConnected(list, i));
                    }
                }
                return wire.IsDone ? wire.Wire() : Result<Wire>.Failure(StatusDiagnostics.ToDiagnostic(wire.Error()) ?? Failed("wire"));
            });
        }

        /// <summary>
        /// The wire the edges make in whatever order they are given, each connected where it meets the others (OCCT's
        /// <c>BRepBuilderAPI_MakeWire</c> given the list: edges meeting within their vertices' tolerances share a vertex).
        /// <c>construction.wire-not-connected</c> (carrying the edges, decision 3045) or <c>construction.non-manifold-wire</c>
        /// if they don't make one wire.
        /// </summary>
        /// <exception cref="ArgumentException">An edge is null.</exception>
        public static Result<Wire> FromEdgesInAnyOrder(IEnumerable<Edge> edges)
        {
            KernelArgumentNullException.ThrowIfNull(edges);
            var list = new Kerf.Engine.NCollection_List<Shape>();
            foreach (Edge e in edges)
            {
                MakerOutcome.NotNull(e, nameof(edges));
                list.Append(e);
            }
            return Guarded(() =>
            {
                var wire = new MakeWire();
                wire.Add(list);
                wire.Build();
                if (wire.IsDone)
                {
                    return wire.Wire();
                }

                // Edges that don't all join have no one edge to blame, in any order: the failure carries them all, so a
                // caller can show which were given (the owner's ruling, decision 3045)
                var failure = StatusDiagnostics.ToDiagnostic(wire.Error()) ?? Failed("wire");
                return Result<Wire>.Failure(failure.Code == ConstructionDiagnostics.WireNotConnected
                    ? failure.WithShapes([.. list.Select(e => e)])
                    : failure);
            });
        }

        /// <summary>The polygon through <paramref name="points"/>, closed back to the first if <paramref name="closed"/>.</summary>
        /// <exception cref="ArgumentException">Fewer than two points.</exception>
        public static Result<Wire> Polygon(ReadOnlySpan<Point3D> points, bool closed = false)
        {
            if (points.Length < 2)
            {
                throw new KernelArgumentException("A polygon needs at least two points.", nameof(points));
            }
            Point3D[] copy = points.ToArray();
            return Guarded(() =>
            {
                var polygon = new MakePolygon();
                foreach (Point3D p in copy)
                {
                    polygon.Add(p);
                }
                if (closed)
                {
                    polygon.Close();
                }
                return polygon.IsDone
                    ? polygon.Wire()
                    : Result<Wire>.Failure(Diagnostic.Error(ConstructionDiagnostics.DegeneratePolygon, "The points don't make a polygon: they coincide."));
            });
        }
    }

    extension(Wire wire)
    {
        /// <summary>Whether the wire lies in a plane, and the plane if so (OCCT's <c>BRepLib_FindSurface</c>).</summary>
        public bool TryGetPlane(out Plane3D plane)
        {
            plane = default;
            if (wire.IsDefault || !wire.AsShape().TryFindSurface(-1, out Surface? surface, planarOnly: true) || surface is not PlaneSurface planar)
            {
                return false;
            }
            plane = planar.Plane;
            return true;
        }
    }

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>
        /// The shape with a 3D curve for each edge that has only curves on faces, approximated from them within
        /// <paramref name="tolerance"/> (OCCT's <c>BRepLib::BuildCurves3d</c>). An edge whose curve couldn't be computed is
        /// left without one, with a <c>construction.curves-3d-incomplete</c> warning. The shape isn't changed.
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<ShapeWithHistory<Shape>> WithCurves3D(double tolerance = 1e-5, Continuity continuity = Continuity.C1, int maxDegree = 14,
                                                 int maxSegments = 0)
        {
            Shape self = shape.AsShape();
            MakerOutcome.NotNull(self, nameof(shape));
            bool done = true;
            Result<ShapeWithHistory<Shape>> result = EngineOperation.Run<Shape>(_ =>
            {
                Shape built = BrepLibrary.Curves3dBuilt(self, tolerance, out done, out Engine.Topology.History history, continuity,
                                                        maxDegree, maxSegments);
                return new EngineOutcome(true, () => built, history);
            }, Diagnostic.Error(ConstructionDiagnostics.Failed, "The edges' 3D curves couldn't be computed."));
            return result.TryGetValue(out ShapeWithHistory<Shape>? value) && !done
                ? Result<ShapeWithHistory<Shape>>.Success(value, [.. result.Diagnostics,
                    Diagnostic.Warning(ConstructionDiagnostics.Curves3DIncomplete, "Some edges' 3D curves couldn't be computed from their curves on faces.")])
                : result;
        }

        /// <summary>Whether the shape's edges lie on one surface within <paramref name="tolerance"/> (negative: their own
        /// tolerances), and the surface if so (OCCT's <c>BRepLib_FindSurface</c>), placed as the shape is.</summary>
        public bool TryFindSurface(double tolerance, [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out Surface? surface, bool planarOnly = false)
        {
            surface = null;
            Shape self = shape.AsShape();
            if (self.IsDefault)
            {
                return false;
            }
            try
            {
                var find = new FindSurface(self, tolerance, planarOnly);
                if (!find.Found() || find.Surface() is not { } found)
                {
                    return false;
                }
                surface = find.Location().IsIdentity ? found : (Surface)found.Transformed(find.Location().Transform);
                return true;
            }
            catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
            {
                return false;
            }
        }
    }

    extension(Face)
    {
        /// <summary>The face bounded by <paramref name="wire"/>, on the surface it lies on (a plane if it can be;
        /// only a plane if <paramref name="planarOnly"/>).</summary>
        /// <param name="wire">The closed wire bounding the face.</param>
        /// <param name="planarOnly">Only a plane: a wire that doesn't lie in one fails.</param>
        /// <param name="checkResult">Check the face, and give it as an invalid result if it isn't valid.</param>
        /// <param name="fix">Fix the wire first and the face after (ShapeFix's defaults, its orientation), as Kerf.Modeling's
        /// faces are made (decision 3045): a wire drawn edge by edge may need its edges' tolerances and order mended.</param>
        public static Result<Face> FromWire(Wire wire, bool planarOnly = false, bool checkResult = true, bool fix = false)
        {
            MakerOutcome.NotNull(wire, nameof(wire));
            if (fix)
            {
                return Fixed(wire, [], planarOnly, checkResult);
            }

            return Validity.Checked(BuildFace(() => new MakeFace(wire, planarOnly)), checkResult, "The face");
        }

        /// <summary>
        /// The face bounded by <paramref name="outer"/> with <paramref name="holes"/> cut from it, on the surface the outer
        /// wire lies on (a plane if it can be; only a plane if <paramref name="planarOnly"/>). The holes must lie inside the
        /// outer wire. <b>A face with holes needs <paramref name="fix"/></b> unless the holes already run the opposite way round
        /// from the outer wire, as OCCT requires: a hole drawn the same way round (a circle, counterclockwise as every circle
        /// is) makes a face that isn't valid ("Bad orientation of subshape"), and the fix turns it (decision 3045).
        /// </summary>
        /// <param name="outer">The closed wire bounding the face.</param>
        /// <param name="holes">Closed wires inside it.</param>
        /// <param name="planarOnly">Only a plane: wires that don't lie in one fail.</param>
        /// <param name="checkResult">Check the face, and give it as an invalid result if it isn't valid.</param>
        /// <param name="fix">Fix the wires first and the face after (ShapeFix's defaults, its orientation), as Kerf.Modeling's
        /// faces are made: the holes are turned to run the right way round.</param>
        public static Result<Face> FromWires(Wire outer, IEnumerable<Wire> holes, bool planarOnly = false, bool checkResult = true, bool fix = false)
        {
            MakerOutcome.NotNull(outer, nameof(outer));
            KernelArgumentNullException.ThrowIfNull(holes);
            Wire[] inner = [.. holes];
            foreach (Wire hole in inner)
            {
                MakerOutcome.NotNull(hole, nameof(holes));
            }

            if (fix)
            {
                return Fixed(outer, inner, planarOnly, checkResult);
            }
            return Validity.Checked(BuildFace(() =>
            {
                var face = new MakeFace(outer, planarOnly);
                if (face.IsDone)
                {
                    foreach (Wire hole in inner)
                    {
                        face.Add(hole);
                    }
                }
                return face;
            }), checkResult, "The face");
        }

        // The wires fixed (ShapeFix's defaults, the result unchecked), the face on them unchecked, then the face fixed (its
        // orientation) and checked: Kerf.Modeling's steps for a face of wires, so its faces and these are the same to the bit
        private static Result<Face> Fixed(Wire outer, IReadOnlyList<Wire> holes, bool planarOnly, bool checkResult)
        {
            var options = new Kerf.Healing.FixOptions { CheckResult = false };
            var outerFixed = Kerf.Healing.HealingOperations.Fix(outer, options);
            if (!outerFixed.TryGetValue(out ShapeWithHistory<Shape>? fixedOuter))
            {
                return Result<Face>.Failure(outerFixed.Diagnostics);
            }

            var fixedHoles = new List<Wire>(holes.Count);
            foreach (Wire hole in holes)
            {
                var fixedHole = Kerf.Healing.HealingOperations.Fix(hole, options);
                if (!fixedHole.TryGetValue(out ShapeWithHistory<Shape>? one))
                {
                    return Result<Face>.Failure(fixedHole.Diagnostics);
                }

                fixedHoles.Add((Wire)one.Shape);
            }

            var made = FromWires((Wire)fixedOuter.Shape, fixedHoles, planarOnly, checkResult: false);
            if (!made.TryGetValue(out Face face))
            {
                return made;
            }

            var fixedFace = Kerf.Healing.HealingOperations.FixFace(face, checkResult);
            if (fixedFace.TryGetValue(out ShapeWithHistory<Shape>? built))
            {
                return built.Shape.Type == ShapeKind.Face
                    ? Result<Face>.Success((Face)built.Shape, fixedFace.Diagnostics)
                    : Result<Face>.Failure(Diagnostic.Error(ConstructionDiagnostics.Failed, $"The wires bound no single face: fixing the face made a {built.Shape.Type}."));
            }

            return fixedFace.TryGetInvalid(out ShapeWithHistory<Shape>? invalid) && invalid.Shape.Type == ShapeKind.Face
                ? Result<Face>.Invalid((Face)invalid.Shape, fixedFace.Diagnostics)
                : Result<Face>.Failure(fixedFace.Diagnostics);
        }

        /// <summary>A face on <paramref name="surface"/>: its natural bounds, <paramref name="bounds"/> of its parameters, or
        /// inside <paramref name="boundary"/>, a wire lying on it, with <paramref name="holes"/> (wires lying on it too) cut
        /// from it. Bounds wider than a period of the surface, which would lie over themselves, fail with
        /// <see cref="ConstructionDiagnostics.ParametersOutOfRange"/>.</summary>
        public static Result<Face> FromSurface(Surface surface, (Interval U, Interval V)? bounds = null, Wire? boundary = null,
                                               IEnumerable<Wire>? holes = null, bool checkResult = true)
        {
            KernelArgumentNullException.ThrowIfNull(surface);
            if (bounds is not null && boundary is not null)
            {
                throw new KernelArgumentException("Give the bounds or a boundary, not both.", nameof(boundary));
            }
            Wire[] inner = [.. holes ?? []];
            if (inner.Length > 0 && boundary is null)
            {
                throw new KernelArgumentException("Holes need a boundary.", nameof(holes));
            }
            foreach (Wire hole in inner)
            {
                MakerOutcome.NotNull(hole, nameof(holes));
            }
            if (bounds is { } round && IsMoreThanRound(surface, round))
            {
                return Result<Face>.Failure(StatusDiagnostics.ToDiagnostic(FaceError.ParametersOutOfRange)!);
            }
            Result<Face> made = BuildFace(() => boundary is { } w
                ? WithHoles(new MakeFace(surface, w), inner)
                : bounds is { } b
                    ? new MakeFace(surface, b.U.Minimum, b.U.Maximum, b.V.Minimum, b.V.Maximum, Tolerances.Linear)
                    : new MakeFace(surface, Tolerances.Linear));
            // A surface's own bounds make a good face; bounds off the surface don't (mkface/after_extsurf_and_offset C6 to C9,
            // decision 1919), nor bounds so narrow that an edge is shorter than its tolerance (a rectangle 1e-9 wide,
            // decision 2029), and wires may not bound one
            return Validity.Checked(made, checkResult && (boundary is not null || (bounds is { } limits && (IsOff(surface, limits) || IsNarrow(limits)))),
                                    "The face");
        }

        // Bounds narrower than this, in the surface's parameters, are checked: from 2e-7 up a rectangle was valid as built
        private static bool IsNarrow((Interval U, Interval V) limits) =>
            limits.U.Maximum - limits.U.Minimum < 1e-5 || limits.V.Maximum - limits.V.Minimum < 1e-5;

        // More than once round a periodic surface: the maker took the width less a period (0 to 7 about a cylinder gave the
        // face from 0 to 0.717), a valid face that isn't the one asked for (decision 82902)
        private static bool IsMoreThanRound(Surface surface, (Interval U, Interval V) limits) =>
            (surface.IsUPeriodic && limits.U.Maximum - limits.U.Minimum > surface.UPeriod + 1e-9)
            || (surface.IsVPeriodic && limits.V.Maximum - limits.V.Minimum > surface.VPeriod + 1e-9);

        private static bool IsOff(Surface surface, (Interval U, Interval V) limits)
        {
            surface.ParameterBounds(out double uFirst, out double uLast, out double vFirst, out double vLast);
            double margin = Tolerances.Linear;
            return (!surface.IsUPeriodic && (limits.U.Minimum < uFirst - margin || limits.U.Maximum > uLast + margin))
                   || (!surface.IsVPeriodic && (limits.V.Minimum < vFirst - margin || limits.V.Maximum > vLast + margin));
        }

        /// <summary>A face on <paramref name="plane"/>: infinite, or inside <paramref name="boundary"/>.</summary>
        public static Result<Face> FromPlane(in Plane3D plane, Wire? boundary = null)
        {
            Plane3D p = plane;
            return Validity.Checked(BuildFace(() => boundary is { } w ? new MakeFace(p, w) : new MakeFace(p)), boundary is not null, "The face");
        }
    }

    extension(Face face)
    {
        /// <summary>
        /// The face with <paramref name="holes"/> (wires lying in it, each running opposite its outer wire) cut from it: a
        /// copy of the face holding the holes as well (OCCT's <c>BRepBuilderAPI_MakeFace</c> of a face, then <c>Add</c>).
        /// The face isn't changed.
        /// </summary>
        /// <exception cref="ArgumentException">The face or a hole is null.</exception>
        public Result<Face> WithHoles(IEnumerable<Wire> holes, bool checkResult = true)
        {
            KernelArgumentNullException.ThrowIfNull(holes);
            Face f = face;
            MakerOutcome.NotNull(f, nameof(face));
            Wire[] inner = [.. holes];
            foreach (Wire hole in inner)
            {
                MakerOutcome.NotNull(hole, nameof(holes));
            }
            // BRepBuilderAPI_MakeFace of a face copies it without being done; each wire added makes it done
            return Validity.Checked(Guarded<Face>(() =>
            {
                var maker = new MakeFace(f);
                foreach (Wire hole in inner)
                {
                    maker.Add(hole);
                }

                return maker.Face();
            }), checkResult, "The face");
        }
    }

    extension(Shell)
    {
        /// <summary>A shell on <paramref name="surface"/>, over its natural bounds or <paramref name="bounds"/>: one face for
        /// each patch between the surface's creases. With bounds the result is checked. Bounds wider than a period of the surface
        /// fail with <see cref="ConstructionDiagnostics.ShellParametersOutOfRange"/>.</summary>
        public static Result<Shell> FromSurface(Surface surface, (Interval U, Interval V)? bounds = null)
        {
            KernelArgumentNullException.ThrowIfNull(surface);
            return Validity.Checked(Guarded(() =>
            {
                MakeShell shell = bounds is { } b ? new MakeShell(surface, b.U.Minimum, b.U.Maximum, b.V.Minimum, b.V.Maximum) : new MakeShell(surface);
                return shell.IsDone ? shell.Shell() : Result<Shell>.Failure(StatusDiagnostics.ToDiagnostic(shell.Error()) ?? Failed("shell"));
            }), bounds is not null, "The shell");
        }
    }

    extension(Shell)
    {
        /// <summary>
        /// The shell of planar polygons that share their corners (Kerf addition, decision 1995): one vertex for each
        /// point used, one straight edge for each pair of corners next to each other, used by every polygon that has
        /// it, so nothing is sewn. Each polygon lies on its plane, its corners in order anticlockwise about the plane's
        /// normal, which is the face's (taken as given: a polygon running the wrong way isn't turned round); corners within
        /// the edges' tolerance (1e-7) of the plane. The result is checked, so a polygon crossing itself fails.
        /// </summary>
        /// <param name="points">The corners, by index.</param>
        /// <param name="polygons">Each face's plane and its corners, as indices into <paramref name="points"/>.</param>
        /// <exception cref="ArgumentException">A polygon has fewer than three corners, or an index is out of range.</exception>
        public static Result<Shell> FromPolygons(IReadOnlyList<Point3D> points, IEnumerable<(Plane3D Plane, int[] Corners)> polygons)
        {
            KernelArgumentNullException.ThrowIfNull(points);
            KernelArgumentNullException.ThrowIfNull(polygons);
            var list = polygons.ToList();
            foreach (var (_, corners) in list)
            {
                if (corners is not { Length: >= 3 })
                {
                    throw new KernelArgumentException("A polygon needs at least three corners.", nameof(polygons));
                }
                if (corners.Any(i => i < 0 || i >= points.Count))
                {
                    throw new KernelArgumentException("A corner's index is out of range.", nameof(polygons));
                }
            }
            return Validity.Checked(Guarded<Shell>(() =>
            {
                var vertices = new Dictionary<int, Vertex>();
                Vertex VertexAt(int i) => vertices.TryGetValue(i, out Vertex v) ? v : vertices[i] = new MakeVertex(points[i]).Vertex();
                // Each edge once, from its lower index to its higher; a polygon running the other way uses it reversed
                var edges = new Dictionary<(int, int), Edge>();
                var faces = new List<Shape>(list.Count);
                foreach (var (plane, corners) in list)
                {
                    var wireEdges = new List<Shape>(corners.Length);
                    for (int k = 0; k < corners.Length; k++)
                    {
                        int a = corners[k], b = corners[(k + 1) % corners.Length];
                        var key = (Math.Min(a, b), Math.Max(a, b));
                        if (!edges.TryGetValue(key, out Edge edge))
                        {
                            var maker = new MakeEdge(VertexAt(key.Item1), VertexAt(key.Item2));
                            if (!maker.IsDone)
                            {
                                return Result<Shell>.Failure(StatusDiagnostics.ToDiagnostic(maker.Error()) ?? Failed("edge"));
                            }
                            edges[key] = edge = maker.Edge();
                        }
                        wireEdges.Add(a < b ? edge : edge.Reversed());
                    }
                    // The wire runs as given: OCCT's check of which side is inside can misjudge a thin polygon near its plane
                    var face = new MakeFace(plane, Builder.MakeWire(wireEdges), inside: false);
                    if (!face.IsDone)
                    {
                        return Result<Shell>.Failure(StatusDiagnostics.ToDiagnostic(face.Error()) ?? Failed("face"));
                    }
                    faces.Add(face.Face());
                }
                return Builder.MakeShell(faces);
            }), true, "The shell");
        }
    }

    extension(Solid)
    {
        /// <summary>The solid bounded by <paramref name="shells"/> (the first the outer, the others cavities).</summary>
        /// <exception cref="ArgumentException">No shells, or a null one.</exception>
        public static Result<Solid> FromShells(IEnumerable<Shell> shells, bool checkResult = true)
        {
            KernelArgumentNullException.ThrowIfNull(shells);
            Shell[] list = [.. shells];
            if (list.Length == 0)
            {
                throw new KernelArgumentException("A solid needs at least one shell.", nameof(shells));
            }
            foreach (Shell s in list)
            {
                MakerOutcome.NotNull(s, nameof(shells));
            }
            return Validity.Checked(Guarded(() =>
            {
                var solid = new MakeSolid();
                foreach (Shell s in list)
                {
                    solid.Add(s);
                }
                return solid.IsDone ? solid.Solid() : Result<Solid>.Failure(Failed("solid"));
            }), checkResult, "The solid");
        }
    }

    private static Result<Edge> BuildEdge(Func<MakeEdge> make, bool buildCurve = false) => Guarded(() =>
    {
        MakeEdge edge = make();
        if (!edge.IsDone)
        {
            return Result<Edge>.Failure(StatusDiagnostics.ToDiagnostic(edge.Error()) ?? Failed("edge"));
        }
        if (!buildCurve)
        {
            return edge.Edge();
        }

        // An edge on a surface gets its 3D curve before it is published
        Edge built = ShapeCasts.Edge(edge.InternalShape());
        BrepLibrary.BuildCurves3d(built);
        built.TShape()?.FreezeGraph();
        return built;
    });

    private static Result<Face> BuildFace(Func<MakeFace> make) => Guarded(() =>
    {
        MakeFace face = make();
        return face.IsDone ? face.Face() : Result<Face>.Failure(StatusDiagnostics.ToDiagnostic(face.Error()) ?? Failed("face"));
    });

    // A face maker given its holes (BRepBuilderAPI_MakeFace::Add), if it was made
    private static MakeFace WithHoles(MakeFace face, Wire[] holes)
    {
        if (face.IsDone)
        {
            foreach (Wire hole in holes)
            {
                face.Add(hole);
            }
        }
        return face;
    }

    private static Diagnostic Failed(string what) =>
        Diagnostic.Error(ConstructionDiagnostics.Failed, $"The {what} couldn't be built.");

    // Wire.FromEdges' failure at edges[index], which meets none of the wire the edges before it make: the edge by its
    // index, and its ends against that wire's open ends (its vertices used by one edge), or against all its vertices
    // where it has none (closed, or branching)
    private static Diagnostic NotConnected(Edge[] edges, int index)
    {
        var before = new MakeWire();
        for (int i = 0; i < index; i++)
        {
            before.Add(edges[i]);
        }
        var vertices = new List<Vertex>();
        var uses = new List<int>();
        foreach (Edge e in before.Wire().AllEdges())
        {
            Exploration.Vertices(e, out Vertex first, out Vertex last);
            foreach (Vertex v in (ReadOnlySpan<Vertex>)[first, last])
            {
                if (v.IsDefault)
                {
                    continue;
                }
                int at = vertices.FindIndex(w => w.IsSame(v));
                if (at < 0)
                {
                    vertices.Add(v);
                    uses.Add(1);
                }
                else
                {
                    uses[at]++;
                }
            }
        }
        List<Point3D> open = [.. vertices.Where((_, i) => uses[i] == 1).Select(v => BrepTool.Pnt(v))];
        bool hasOpenEnds = open.Count > 0;
        if (!hasOpenEnds)
        {
            open = [.. vertices.Select(v => BrepTool.Pnt(v))];
        }

        Exploration.Vertices(edges[index], out Vertex start, out Vertex end);
        Point3D[] ends = [.. new[] { start, end }.Where(v => !v.IsDefault).Select(v => BrepTool.Pnt(v))];
        double[] gaps = [.. ends.Select(p => open.Count == 0 ? double.PositiveInfinity : open.Min(q => p.DistanceTo(q)))];
        var invariant = System.Globalization.CultureInfo.InvariantCulture;
        string At(Point3D p) => string.Create(invariant, $"({p.X:G6}, {p.Y:G6}, {p.Z:G6})");
        string Gap(double d) => d.ToString("G3", invariant);
        string so = index == 1 ? "edge 0" : $"edges 0 to {index - 1}";
        string against = hasOpenEnds
            ? $"the wire's open end{(open.Count == 1 ? "" : "s")} at {Listed([.. open.Select(At)])}"
            : "the nearest vertex of the wire, which has no open end";
        // A closed edge's ends are one point: said once
        string where = ends.Length == 2 && At(ends[0]) == At(ends[1]) && Gap(gaps[0]) == Gap(gaps[1])
            ? $"both its ends, at {At(ends[0])}, are {Gap(gaps[0])} from {against}"
            : ends.Length == 2
                ? $"its ends, at {At(ends[0])} and {At(ends[1])}, are {Gap(gaps[0])} and {Gap(gaps[1])} from {against}"
                : ends.Length == 1
                    ? $"its end, at {At(ends[0])}, is {Gap(gaps[0])} from {against}"
                    : "it has no vertices";
        var diagnostic = Diagnostic.Error(ConstructionDiagnostics.WireNotConnected,
            $"Edge {index} doesn't meet the wire of {so}: {where}. Wire.FromEdges takes the edges in the order given, each "
            + "meeting the wire so far; Wire.FromEdgesInAnyOrder takes them in any order.")
            .WithValue("edge", index)
            .WithShapes(edges[index]);
        return gaps.Length > 0 && double.IsFinite(gaps.Min()) ? diagnostic.WithValue("gap", gaps.Min()) : diagnostic;
    }

    // "A", "A and B", "A, B and C"
    private static string Listed(string[] items) =>
        items.Length < 3 ? string.Join(" and ", items) : $"{string.Join(", ", items[..^1])} and {items[^1]}";

    // The engine's failures as a failed result, and approximations kept past their tolerance as a warning (decision 2797)
    private static Result<T> Guarded<T>(Func<Result<T>> run)
    {
        try
        {
            return InexactFits.Watched(run);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return Result<T>.Failure(FailureDiagnostics.ToDiagnostic(e));
        }
    }
}
