using Kerf.Construction;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// A one-dimensional piece of a curve (a line, an arc, a spline, …): the building block of wires, faces and the
/// operations on them such as fillets and chamfers.
/// </summary>
public static partial class EdgeExtensions
{
    extension(Edge self)
    {
        /// <summary>
        /// The vertex this edge shares with <paramref name="other"/> (the same vertex, not one at the same point), or null
        /// where they share none (decision 3043; it was the factory <c>Vertex.CommonVertex</c>, which gave an empty vertex).
        /// </summary>
        /// <param name="other">The other edge.</param>
        public Vertex? FindCommonVertex(Edge other)
        {
            foreach (var vertex1 in self.SubShapes<Vertex>())
                foreach (var vertex2 in other.SubShapes<Vertex>())
                    if (vertex1.IsSame(vertex2))
                        return vertex1;
            return null;
        }

        internal Edge TopoEdge => (Edge)self;

        /// <summary>
        /// The edges of <paramref name="parent"/> that meet this edge with at least the given continuity. A moved copy of one
        /// of the parent's edges gets its neighbours in its own frame; an edge the parent doesn't contain has none.
        /// </summary>
        /// <exception cref="ArgumentException">The edge or the parent is empty.</exception>
        public ShapeList<Edge> ConnectedEdges(Shape parent, Continuity continuity = Continuity.C0) =>
            OneD.ConnectedEdges(self, parent, continuity);

        /// <summary>
        /// Whether this edge and <paramref name="other"/> meet smoothly (Swarf's request 20): they share an end, and at each
        /// end they share, they leave it in opposite directions, within <see cref="Constants.Tolerance"/> radians, so one runs
        /// on into the other without a corner. Which way each edge runs doesn't matter. The tangent chain round a box's top
        /// after its upright edges are filleted is the edges that meet smoothly one after another.
        /// </summary>
        /// <exception cref="ArgumentException">Either edge is empty, or they are the same edge.</exception>
        public bool MeetsSmoothly(Edge other) => OneD.MeetsSmoothly(self, other);

        /// <summary>
        /// The faces of <paramref name="parent"/> that meet at this edge. A moved copy of one of the parent's edges gets the
        /// faces in its own frame; an edge the parent doesn't contain has none.
        /// </summary>
        /// <exception cref="ArgumentException">The edge is empty.</exception>
        /// <exception cref="InvalidOperationException">The parent is empty.</exception>
        public ShapeList<Face> ConnectedFaces(Shape parent) => new(OneD.ConnectedFaces(self, parent));

        /// <summary>The centre of the circle or ellipse the edge lies on; null for an edge on any other curve.</summary>
        /// <exception cref="InvalidOperationException">The edge is empty.</exception>
        public Point3D? ArcCenter
        {
            get
            {
                var type = self.GeometryKind;
                var geom = self.AsCurve();
                switch (type)
                {
                    case GeometryKind.Circle:
                    {
                        geom.TryGetCircle(out var c);
                        var pos = c.Frame;
                        var loc = pos.Origin;
                        return loc;
                    }
                    case GeometryKind.Ellipse:
                    {
                        geom.TryGetEllipse(out var c);
                        var pos = c.Frame;
                        var loc = pos.Origin;
                        return loc;
                    }
                    default:
                        return null;
                }
            }
        }

        /// <summary>Whether the edge is a line longer than 1e100: an axis made into an edge.</summary>
        public bool IsInfinite => self.GeometryKind == GeometryKind.Line && self.Length > 1e100;

        // ---- Curve parameters ----

        /// <summary>The kernel's curve of the edge (OCCT's <c>BRepAdaptor_Curve</c>), for evaluation and lengths.</summary>
        public EdgeCurve AsCurve()
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't find adaptor for empty edge");
            return self.ToCurve();
        }

        internal ShapeCurve CurveOfEdge() => new(self.AsCurve());

        internal (EdgeCurve Curve, double Param, bool Forward) OcctParamAtOfEdge(double position, PositionMode mode = PositionMode.Parameter)
        {
            var curve = self.AsCurve();
            var length = Failures.Measured(() => curve.Length);
            bool forward = self.IsForward;
            double value;
            if (mode == PositionMode.Parameter)
                value = forward ? position : 1 - position;
            else
            {
                var own = self.Length;
                value = (forward ? position : own - position) / own;
            }
            // A point by length the kernel can't give (measurement.length-past-end, decision 2988) is a failure that says so
            return (curve, Failures.Doing(() => "the position along the edge", () => curve.ParameterAtLength(length * value, curve.Range.Minimum).ValueOrFailure()), forward);
        }

        /// <summary>
        /// The OCCT curve parameter at a normalised arc-length position, 0 at the start of the edge and 1 at its end as the
        /// edge is oriented (on a reversed edge, <c>ParameterAt(0)</c> is larger than <c>ParameterAt(1)</c>). A closed edge may give a
        /// value outside its nominal range.
        /// </summary>
        internal double ParamAtOfEdge(double position)
        {
            var (curve, param, _) = self.OcctParamAt(position);
            return param;
        }

        /// <inheritdoc/>
        /// <remarks>
        /// A point at one of the edge's vertices uses that vertex's parameter. Otherwise the point is projected onto the curve,
        /// and if that fails to validate, the edge is searched numerically.
        /// </remarks>
        /// <exception cref="ArgumentException">The point isn't on the edge.</exception>
        internal double ParamAtPointOfEdge(Point3D point, bool normalize = true)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't find param on empty edge");
            var (paramMin, paramMax) = self.Range;

            // Method 1: the point is a vertex of the edge (on a closed edge, either end)
            var nearest = self.Vertices().MinBy(v => (v.Point - point).Magnitude);
            if (!nearest.IsEmpty && (nearest.Point - point).Magnitude <= Constants.Tolerance)
            {
                var param = self.ParameterOf(nearest);
                var adaptor = self.ToCurve();
                var u = adaptor.LengthBetween(paramMin, param) / adaptor.Length;
                // The length runs along the curve while PositionAt measures a reversed edge from its other end
                var normalized = self.IsForward ? u : 1 - u;
                return normalize ? normalized : param;
            }

            var separation = self.DistanceTo(point);
            if (!TopologyUtils.IsCloseB(separation, 0, absTol: Constants.Tolerance))
                throw new LayerArgumentException($"point ({point.Describe()}) is {separation} from edge");

            // Method 2: project the point onto the curve. Some curves give a value outside the range.
            double projected;
            {
                self.TryGetCurve(out var curve, out _);
                var pnt = point;
                var feet = curve is null ? [] : curve.Project(pnt);
                if (feet.IsEmpty)
                    throw Failures.Expected(DiagnosticCode.NotConverged, "The point couldn't be projected onto the edge's curve.", shapes: self);
                projected = feet[0].Parameter;
                // Where the edge crosses itself, the first place as it runs (decision 73002)
                if (feet.Length > 1 && feet[1].Distance <= feet[0].Distance + CurvePlaces.Hair
                    && CurvePlaces.Several([self], self.IsClosed, point) is { } places)
                    return normalize ? places[0].Position : self.ParameterAt(places[0].Position);
            }
            {
                var adaptor = self.ToCurve();
                if (adaptor.IsPeriodic)
                    projected = paramMin + Numerics.FloorMod(projected - paramMin, adaptor.Period);
                var u = adaptor.LengthBetween(paramMin, projected) / adaptor.Length;
                if (!self.IsForward)
                    u = 1 - u;
                if ((self.PositionAt(u) - point).Magnitude < Constants.Tolerance)
                    return normalize ? u : projected;
            }

            // Method 3: search the edge for the point, minimising the distance over ever finer subdivisions of [0, 1]
            // (a B-spline can have several local minima). The first minimum below the curve's resolution wins.
            for (int division = 0; division < 10; division++)
            {
                int intervals = 1 << division;
                double step = 1.0 / intervals;
                for (int i = 0; i < intervals; i++)
                {
                    var (x, fun) = Numerics.MinimizeBounded(u => (self.PositionAt(u) - point).Magnitude, i * step, (i + 1) * step,
                                                           Constants.Tolerance / 2);
                    if (fun < (self.PositionAt(x + Constants.Tolerance) - self.PositionAt(x - Constants.Tolerance)).Magnitude)
                    {
                        var normalized = Math.Round(x, Constants.ToleranceDigits);
                        return normalize ? normalized : self.ParameterAt(normalized);
                    }
                }
            }
            // A failure of the search on this curve, not misuse: said with the kernel's code for a search that didn't converge
            throw Failures.Expected(DiagnosticCode.NotConverged, "No parameter was found for the point: the search along the edge didn't converge.",
                                    shapes: self);
        }

        // ---- Edits ----

        /// <summary>
        /// A copy with the opposite orientation. With <paramref name="reconstruct"/> the curve itself is rebuilt reversed,
        /// rather than the orientation flag being set.
        /// </summary>
        public Edge Reversed(bool reconstruct)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("An empty edge can't be reversed");
            if (!reconstruct)
                return self.Reversed();
            self.TryGetCurve(out var curve, out var range);
            // A reversed edge runs against its curve already, so its opposite is the curve as it is (decision 3677); it was the
            // curve turned round, which runs as the edge itself does
            if (!self.IsForward)
                return (Edge)Failures.Get(Edge.FromCurve(curve!, range), () => "reverse");
            var rFirst = curve!.ReversedParameter(range.Minimum);
            var rLast = curve.ReversedParameter(range.Maximum);
            var reversedCurve = curve.Reversed();
            return (Edge)(Failures.Get(Edge.FromCurve(reversedCurve, new Interval(rLast, rFirst)), () => "reverse"));
        }

        /// <summary>
        /// A new edge of the section between two positions: shares of the edge's length from its start, 0 to 1 (as
        /// <c>PositionAt</c> takes, not the curve's own parameters), or points on the edge.
        /// </summary>
        public Edge Trim(CurvePosition start, CurvePosition end)
        {
            var startU = start.ToParam(self);
            var endU = end.ToParam(self);
            var startPoint = self.PositionAt(startU);
            var (startCurve, paramStart, _) = self.OcctParamAt(startU);
            var (endCurve, paramEnd, _) = self.OcctParamAt(endU);
            Edge trimmed;
            {
                self.TryGetCurve(out var curve, out _);
                // An end where the curve comes to a stop can be found by length a hair past the curve's own (decision 3676)
                double hair = 1e-6 * (curve!.Range.Maximum - curve.Range.Minimum);
                double Within(double at) => curve.IsPeriodic || !double.IsFinite(hair) || at < curve.Range.Minimum - hair || at > curve.Range.Maximum + hair
                    ? at : Math.Clamp(at, curve.Range.Minimum, curve.Range.Maximum);
                var range = new Interval(Math.Min(Within(paramStart), Within(paramEnd)), Math.Max(Within(paramStart), Within(paramEnd)));
                // A piece of a periodic curve spanning less of its parameter than the kernel resolves, the same
                // position twice included, would be the whole curve: refused, saying how short (decision 2859). The
                // kernel refuses the short ones too, but takes an empty range for the whole curve, as OCCT does
                if (curve!.IsPeriodic && range.Maximum - range.Minimum < Tolerances.Parametric)
                    throw Failures.Expected(ConstructionDiagnostics.PieceTooShort, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                        $"The piece of the edge to trim to spans {range.Maximum - range.Minimum:G3} of its curve's parameter, less than the {Tolerances.Parametric:G3} the kernel resolves: it can't be told from the whole curve."),
                        shapes: self);
                trimmed = Failures.Get(Edge.FromCurve(curve, range), () => "trim");
            }
            // Reverse it if necessary
            bool sameStart = (trimmed.PositionAt(0) - startPoint).Magnitude < Constants.Tolerance;
            bool sameDirection = self.TangentAt(startU).Dot(trimmed.TangentAt(0)) > 1 - Constants.Tolerance;
            return sameStart && sameDirection ? trimmed : trimmed.Reversed(reconstruct: true);
        }

        /// <summary>
        /// A new edge of a given length starting at a position (a normalised parameter or a point on the edge), along the
        /// edge as it is oriented (back towards its start for a negative length). The piece must lie on the edge: a length
        /// past what the edge has beyond <paramref name="start"/> is refused (<c>measurement.length-past-end</c>), as is
        /// one past the whole edge, which a closed periodic edge may otherwise wrap round to (decision 2970).
        /// </summary>
        public Edge TrimToLength(CurvePosition start, double length)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't trim empty edge");
            var startU = start.ToParam(self);
            // A length past the edge's end gave the whole rest of a spline, shorter than asked, without a word (the
            // kernel's search is held at a spline's end, which Kerf.Modeling's full round reads as the end, so the
            // refusal is here and not in the kernel), and ran a line or an arc on past the edge (decisions 2987, 2970)
            double edgeLength = self.Length;
            bool wraps = self.IsClosed && self.TryGetCurve(out var own, out _) && own!.IsPeriodic;
            double available = wraps ? edgeLength : edgeLength * (length >= 0 ? 1 - startU : startU);
            if (!(Math.Abs(length) <= available + Math.Max(Constants.Tolerance, 1e-9 * edgeLength)))
                throw Failures.Expected(MeasurementDiagnostics.LengthPastEnd, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The edge can't be trimmed to a length of {Math.Abs(length):G9} {(length >= 0 ? "on" : "back")} from {startU:G9} of the way along it: the edge is {edgeLength:G9} long, and only {Math.Max(available, 0):G9} of it lies that way."),
                    shapes: self);
            self.TryGetCurve(out var curve, out _);
            // Walk along the curve the way the edge is oriented
            var paramStart = self.ParameterAt(startU);
            var paramEnd = Failures.Doing(() => "the edge trimmed to a length", () => curve!.ParameterAtLength(self.IsForward ? length : -length, paramStart).ValueOrFailure());
            var trimmedCurve = new TrimmedCurve3D(curve!, Math.Min(paramStart, paramEnd), Math.Max(paramStart, paramEnd));
            var edge = EdgeExtensions.FromCurve(trimmedCurve);
            return self.IsForward ? edge : edge.Reversed(reconstruct: true);
        }

        /// <summary>The shortest piece of this edge from its start up to where it meets <paramref name="other"/>, or the empty Edge if they don't meet.</summary>
        public Edge TrimToOther(CurveExtent other)
        {
            other.Held(nameof(other));
            var intersections = self.Intersect(other);
            if (intersections.Count == 0)
                return default(Edge);
            var trims = new ShapeList<Edge>(intersections.Vertices().Select(p => self.Trim(0, self.ParameterAtPoint(p.Point))));
            return trims.OrderBy(e => e.Length).First();
        }

        /// <summary>An infinite line trimmed to 2 × <paramref name="halfLength"/> about its centre; any other edge unchanged.</summary>
        public Edge TrimInfinite(double halfLength)
        {
            if (!self.IsInfinite)
                return self;
            var origin = self.Center();
            var direction = (self.EndPoint() - self.StartPoint()).Normalized();
            return ShapeBuilders.LineEdge(origin - direction * halfLength, origin + direction * halfLength);
        }

        /// <summary>This edge if closed, else a wire closing it with a line.</summary>
        public IShape1D Close() => self.IsClosed ? self : WireExtensions.MakeWireOrEmpty([self]).Close();

        // ---- Queries ----

        /// <summary>The points where this planar edge crosses itself, within <paramref name="tolerance"/>; null, the default, for
        /// the query rule's for the edge (<see cref="ModelingTolerances.Query"/>, decision 3706: 1e-6 under 1 m).</summary>
        public ShapeList<Vertex> FindIntersectionPoints(double? tolerance = null) =>
            new(self.FindIntersections(tolerance).Select(p => Vertex.VertexAt(p)));

        /// <summary>The points where this planar edge crosses another in its plane; a null tolerance for the query rule's for both.</summary>
        public ShapeList<Vertex> FindIntersectionPoints(Edge other, double? tolerance = null) =>
            new(self.FindIntersections(other, tolerance).Select(p => Vertex.VertexAt(p)));

        /// <summary>The points where this planar edge crosses an axis in its plane; a null tolerance for the query rule's for the edge.</summary>
        public ShapeList<Vertex> FindIntersectionPoints(Axis3D other, double? tolerance = null) =>
            new(self.FindIntersections(other, tolerance).Select(p => Vertex.VertexAt(p)));

        /// <summary>The points where this planar edge crosses itself; a null tolerance for the query rule's for the edge (decision 3706).</summary>
        public IReadOnlyList<Point3D> FindIntersections(double? tolerance = null) =>
            EdgeExtensions.CrossingsOf(self, null, tolerance ?? ToleranceSizes.Query((Shape)self));

        /// <summary>The points where this planar edge crosses another in its plane; a null tolerance for the query rule's for both (decision 3706).</summary>
        public IReadOnlyList<Point3D> FindIntersections(Edge other, double? tolerance = null) =>
            EdgeExtensions.CrossingsOf(self, other, tolerance ?? ToleranceSizes.Query((Shape)self, (Shape)other));

        /// <summary>The points where this planar edge crosses an axis in its plane; a null tolerance for the query rule's for the edge (decision 3706).</summary>
        public IReadOnlyList<Point3D> FindIntersections(Axis3D other, double? tolerance = null)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't find intersections of empty edge");
            // The axis becomes an edge at least as large as this edge and the axis's start
            var diagonal = self.BoxWithWarnings().Union(Vertex.VertexAt(other.Origin).BoxWithWarnings()).Diagonal;
            return EdgeExtensions.CrossingsOf(self, ShapeBuilders.LineEdge(other.Origin - other.Direction * diagonal, other.Origin + other.Direction * diagonal), tolerance ?? ToleranceSizes.Query((Shape)self));
        }


        /// <summary>The parameters (0 to 1) where the tangent of this planar edge is at <paramref name="angle"/> (taken from 0° to 360°).</summary>
        public IReadOnlyList<double> ParametersWithTangentAngle(Angle angle)
        {
            double degrees = Numerics.FloorMod(angle.Degrees, 360);
            if (self.GeometryKind == GeometryKind.Line)
                return self.TangentAngleAt(0).Degrees == degrees ? [0] : [];
            // A curve of the tangent angle along the edge, intercepted by horizontal lines
            int periodic = self.IsClosed ? 1 : 0;   // a closed edge's end is its start
            var points = new List<Point3D>();
            double? previous = null;
            double discontinuities = 0.0;
            for (int i = 0; i < 101 - periodic; i++)
            {
                var tangent = self.TangentAngleAt(i / 100.0).Degrees + discontinuities * 360;
                // An angle wrapping from 360 to 0 is a discontinuity: add 360 and intercept another line
                if (previous is { } p && Math.Abs(p - tangent) > 300)
                {
                    discontinuities = Math.CopySign(1.0, p - tangent);
                    tangent += 360 * discontinuities;
                }
                previous = tangent;
                points.Add(new Point3D(i / 100.0, tangent, 0));
            }
            var tanCurve = ShapeBuilders.SplineEdge(points);
            var box = tanCurve.BoxWithWarnings();
            int minRange = 360 * (int)Math.Floor(box.Minimum.Y / 360);
            int maxRange = 360 * (int)Math.Ceiling(box.Maximum.Y / 360);
            var intercepts = new List<Point3D>();
            for (int i = minRange; i <= maxRange; i += 360)
            {
                var line = ShapeBuilders.LineEdge(new Point3D(0, degrees + i, 0), new Point3D(100, degrees + i, 0));
                intercepts.AddRange(tanCurve.FindIntersections(line));
            }
            return [.. intercepts.Select(p => p.X)];
        }

        /// <summary>
        /// Whether two edges have the same geometry within <paramref name="tolerance"/> (null, the default, for the query rule's
        /// for both edges, <see cref="ModelingTolerances.Query"/>, decision 3706: 1e-6 under 1 m), whatever their topology: two edges
        /// made independently along the same curve are equal. Points (ends, centers, control points) are compared within
        /// the tolerance, directions within <see cref="Constants.NearAngularTolerance"/> (<c>IsNear</c>; to five decimal
        /// places before 0.11, decision 3098).
        /// </summary>
        public bool IsGeometricallyEqual(Edge other, double? tolerance = null, int interpolationPointCount = 5)
        {
            // The query rule's for both edges where none is given (decision 3706): 1e-6 under 1 m, as before
            double reach = tolerance ?? ToleranceSizes.Query((Shape)self, (Shape)other);
            if (self.GeometryKind != other.GeometryKind)
                return false;
            if (!self.PositionAt(0).IsNear(other.PositionAt(0), reach) || !self.PositionAt(1).IsNear(other.PositionAt(1), reach))
                return false;
            var ga1 = self.AsCurve();
            var ga2 = other.AsCurve();
            switch (self.GeometryKind)
            {
                case GeometryKind.Line:
                    return true;   // the ends define it
                case GeometryKind.Circle:
                {
                    ga1.TryGetCircle(out var c1);
                    ga2.TryGetCircle(out var c2);
                    return Math.Abs(c1.Radius - c2.Radius) < reach && c1.Origin.IsNear(c2.Origin, reach)
                           && c1.Axis.Direction.IsNear(c2.Axis.Direction);
                }
                case GeometryKind.Ellipse:
                {
                    ga1.TryGetEllipse(out var e1);
                    ga2.TryGetEllipse(out var e2);
                    return Math.Abs(e1.MajorRadius - e2.MajorRadius) < reach
                           && Math.Abs(e1.MinorRadius - e2.MinorRadius) < reach
                           && e1.Origin.IsNear(e2.Origin, reach) && e1.Axis.Direction.IsNear(e2.Axis.Direction);
                }
                case GeometryKind.Hyperbola:
                {
                    ga1.TryGetHyperbola(out var h1);
                    ga2.TryGetHyperbola(out var h2);
                    return Math.Abs(h1.MajorRadius - h2.MajorRadius) < reach
                           && Math.Abs(h1.MinorRadius - h2.MinorRadius) < reach
                           && h1.Origin.IsNear(h2.Origin, reach) && h1.Axis.Direction.IsNear(h2.Axis.Direction);
                }
                case GeometryKind.Parabola:
                {
                    ga1.TryGetParabola(out var p1);
                    ga2.TryGetParabola(out var p2);
                    return Math.Abs(p1.FocalLength - p2.FocalLength) < reach && p1.Origin.IsNear(p2.Origin, reach)
                           && p1.Axis.Direction.IsNear(p2.Axis.Direction);
                }
                case GeometryKind.Bezier:
                {
                    ga1.TryGetBezier(out var b1);
                    ga2.TryGetBezier(out var b2);
                    if (b1!.Degree != b2!.Degree || b1.ControlPointCount != b2.ControlPointCount)
                        return false;
                    for (int i = 0; i < b1.ControlPointCount; i++)
                    {
                        if (!b1.ControlPoints[i].IsNear(b2.ControlPoints[i], reach))
                            return false;
                        if (b1.IsRational && Math.Abs(b1.Weights[i] - b2.Weights[i]) >= reach)
                            return false;
                    }
                    return true;
                }
                case GeometryKind.BSpline:
                {
                    ga1.TryGetBSpline(out var s1);
                    ga2.TryGetBSpline(out var s2);
                    if (s1!.Degree != s2!.Degree || s1.IsPeriodic != s2.IsPeriodic
                        || s1.ControlPointCount != s2.ControlPointCount || s1.KnotCount != s2.KnotCount)
                        return false;
                    for (int i = 0; i < s1.ControlPointCount; i++)
                    {
                        if (!s1.ControlPoints[i].IsNear(s2.ControlPoints[i], reach))
                            return false;
                        if (s1.IsRational && Math.Abs(s1.Weights[i] - s2.Weights[i]) >= reach)
                            return false;
                    }
                    for (int i = 0; i < s1.KnotCount; i++)
                        if (Math.Abs(s1.Knots[i] - s2.Knots[i]) >= reach || s1.Multiplicities[i] != s2.Multiplicities[i])
                            return false;
                    return true;
                }
                case GeometryKind.Offset:
                {
                    ga1.TryGetOffsetCurve(out var o1);
                    ga2.TryGetOffsetCurve(out var o2);
                    if (Math.Abs(o1!.Offset - o2!.Offset) >= reach)
                        return false;
                    var d1 = o1.Direction;
                    var d2 = o2.Direction;
                    if (!d1.IsNear(d2))
                        return false;
                    var basis1 = o1.BasisCurve;
                    var basis2 = o2.BasisCurve;
                    return EdgeExtensions.FromCurve(basis1!).IsGeometricallyEqual(EdgeExtensions.FromCurve(basis2!), reach);
                }
                default:
                    for (int i = 1; i <= interpolationPointCount; i++)
                    {
                        double t = i / (double)(interpolationPointCount + 1);
                        if (!self.PositionAt(t).IsNear(other.PositionAt(t), reach))
                            return false;
                    }
                    return true;
            }
        }

        /// <summary>
        /// The edge projected onto a shape along <paramref name="direction"/>, or from a <paramref name="center"/>; one of the
        /// two must be given. The projections run the same way as this edge.
        /// </summary>
        public ShapeList<Edge> ProjectToShape(Shape targetObject, Vector3D? direction = null, Point3D? center = null) =>
            WireExtensions.MakeWireOrEmpty([self]).ProjectToShape(targetObject, direction, center).Edges();
    }

    /// <summary>An edge along the whole of a curve.</summary>
    internal static Edge FromCurve(Curve3D curve) => Failures.Get(Edge.FromCurve(curve), () => "edge");

    internal static Point3D[] PointArray(IReadOnlyList<Point3D> points) => [.. points.Select(p => p)];

    private static Curve2D CurveOnPlane(Edge edge, Plane3D plane)
    {
        return edge.CurveOnPlane(plane).ValueOrFailure()?.Curve!;
    }

    private static IReadOnlyList<Point3D> CrossingsOf(Edge self, Edge? otherEdge, double tolerance)
    {
        if (self.IsEmpty)
            throw new InvalidOperationException("Can't find intersections of empty edge");
        Frame3D plane = self.CommonPlane(otherEdge) ?? throw new LayerArgumentException("All objects must be on the same plane");
        var pln = new Plane3D(new CoordinateSystem(plane));
        var selfCurve = EdgeExtensions.CurveOnPlane(self, pln);
        var intersected = otherEdge is { IsEmpty: false }
            ? selfCurve.Intersect(EdgeExtensions.CurveOnPlane(otherEdge!.Value, pln), tolerance)
            : selfCurve.SelfIntersections(tolerance);
        var crosses = new List<Point3D>();
        foreach (var hit in Failures.Get(intersected, () => "intersect"))
            crosses.Add(plane.FromLocalCoordinates(new Point3D(hit.Point.X, hit.Point.Y, 0)));
        // The crossings may lie beyond the ends of the edges
        var valid = new List<Point3D>();
        foreach (var pnt in crosses)
        {
            try
            {
                if (self.DistanceTo(pnt) <= Constants.Tolerance && (otherEdge is not { } oe || oe.DistanceTo(pnt) <= Constants.Tolerance))
                    valid.Add(pnt);
            }
            catch (InvalidOperationException e) when (!Failures.IsFailure(e)) { }
        }
        return valid;
    }
}
