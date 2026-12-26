using Kerf.Construction;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// A place along an edge or wire: a normalised parameter (or length, by <see cref="PositionMode"/>), or a point on it.
/// </summary>
public readonly record struct CurvePosition
{
    /// <summary>The parameter or length, if the position is given as a number.</summary>
    public double? Value { get; }

    /// <summary>The point, if the position is given as a point on the curve.</summary>
    public Point3D? Point { get; }

    private CurvePosition(double? value, Point3D? point) => (Value, Point) = (value, point);

    /// <summary>A position given as a parameter or length.</summary>
    public static implicit operator CurvePosition(double value) => new(value, null);

    /// <summary>A position given as a point on the curve.</summary>
    public static implicit operator CurvePosition(Point3D point) => new(null, point);

    /// <summary>A position given as a vertex on the curve.</summary>
    public static implicit operator CurvePosition(Vertex vertex) => new(null, vertex.Point);

    /// <summary>The normalised parameter on <paramref name="curve"/>: the number itself, or that of the point.</summary>
    /// <exception cref="ModelingException">The curve passes the point more than once, so the point doesn't say where
    /// (<see cref="ModelingDiagnostics.NotMeasurable"/>).</exception>
    internal double ToParam(IShape1D curve) => Value
        ?? (curve.PlacesOf(Point!.Value) is { } places ? throw CurvePlaces.Ambiguous(curve.AsShape(), Point!.Value, places, "the piece")
                                                      : curve.ParameterAtPoint(Point!.Value));
}

/// <summary>
/// The methods shared by edges and wires (build123d's <c>Mixin1D</c>).
/// </summary>
public static partial class Shape1DExtensions
{
    /// <summary>
    /// How <paramref name="parent"/> sits around an edge of it (see <c>ConvexityOf</c>), or null where no crease is there to
    /// classify: the edge lies on one face only (not its seam), or more than two faces meet at it.
    /// </summary>
    internal static Convexity? ConvexityIn(IShape1D edge, Shape parent)
    {
        var faces = OneD.ConnectedFaces(edge, parent);
        if (faces.Count == 1)
            return OneD.IsSeamOf((Edge)edge.AsShape(), faces[0]) ? Convexity.Smooth : null;
        if (faces.Count != 2)
            return null;
        return OneD.DihedralConvexity((Edge)edge.AsShape(), faces[0], faces[1]);
    }

    /// <summary>As <see cref="ConvexityIn"/>, where an answer is needed: the layer's failure where there is none.</summary>
    internal static Convexity ConvexityNeeded(IShape1D edge, Shape parent) =>
        ConvexityIn(edge, parent) ?? throw Failures.Expected(ModelingDiagnostics.NotMeasurable,
            "The edge has no convexity: it lies on one face only, or more than two faces meet at it, so there is no crease to classify.",
            shapes: edge.AsShape());

    extension<TSelf>(TSelf self) where TSelf : IShape1D
    {

        /// <summary>Whether the edge or wire runs forward along its curve (rather than reversed).</summary>
        public bool IsForward
        {
            get
            {
                if (self.IsEmpty)
                    throw new InvalidOperationException("Can't determine direction of empty Edge or Wire");
                return self.AsShape().Orientation == Orientation.Forward;
            }
        }

        /// <summary>The length.</summary>
        public double Length => self.IsEmpty ? 0.0 : self.AsShape().IntegrateLength().ValueOrFailure();

        /// <summary>
        /// The radius of the circle the edge lies on; for a wire, that of its first edge; null where the curve isn't a circle
        /// (a line, an ellipse, a spline), as a face's <c>Radius</c> is for a face that isn't a cylinder or sphere.
        /// </summary>
        /// <exception cref="InvalidOperationException">The edge or wire is empty: misuse, as for <c>Center</c>.</exception>
        public double? Radius
        {
            get
            {
                self.NeedsGeometry("radius");
                if (self.AsShape().TryAs<Wire>(out _))
                    // A wire: its comp curve reports OtherCurve, so ask its first edge
                    return self.Edges()[0].Radius;
                return ((Edge)self.AsShape()).AsCurve().TryGetCircle(out var circle) ? circle.Radius : null;
            }
        }

        /// <summary>The point at a position along the curve.</summary>
        /// <remarks>
        /// <para>Positions are normally within the shape: [0, 1] as a parameter or [0, length] as a length. Beyond that an edge
        /// extrapolates or wraps where its curve allows, while a wire clamps to its first or last point.</para>
        /// <para>Positions follow the shape's orientation: a reversed edge is measured from its other end, and a wire walks
        /// its edges as <c>Edges()</c> gives them, each the way it runs in the wire, so a reversed wire is walked the other
        /// way round (from its other end where it is open). 0 is <c>StartPoint()</c> and 1 <c>EndPoint()</c>; tangents,
        /// placements and <c>ParameterAtPoint</c> follow the same direction. Before 0.12 a reversed wire's positions ran as
        /// if it weren't reversed (decision 3418).</para>
        /// <para>A reversed closed wire starts where its <c>Edges()</c> do, which needn't be where the forward wire starts. To
        /// walk it from the forward wire's start, offset by that point's position:
        /// <c>var s = reversed.ParameterAtPoint(forward.StartPoint()); reversed.PositionAt((s + f) % 1)</c>. On a closed
        /// wire <c>ParameterAtPoint</c> gives the start as 0, never 1, and so a point within <see cref="Constants.Tolerance"/>
        /// (of length) before the end, the end included.</para>
        /// </remarks>
        public Point3D PositionAt(double position, PositionMode mode = PositionMode.Parameter)
        {
            var (curve, param, _) = self.OcctParamAt(position, mode);
            var p = curve.Evaluate(param);
            return p;
        }

        /// <summary>The points at several positions along the curve.</summary>
        public IReadOnlyList<Point3D> Positions(IEnumerable<double> distances, PositionMode mode = PositionMode.Parameter) =>
            [.. distances.Select(d => self.PositionAt(d, mode))];

        /// <summary>Points along the curve such that the polygon through them stays within <paramref name="deflection"/> of it,
        /// from its start to its end as it runs (a reversed edge's from its other end; before 0.12 from its curve's start).</summary>
        public IReadOnlyList<Point3D> Positions(double deflection)
        {
            var (curve, parameters) = self.DeflectionParameters(deflection);
            return [.. parameters.Select(p => { var pnt = curve.Evaluate(p); return pnt; })];
        }

        /// <summary>The curve and the parameters along it that keep a polygon through them within <paramref name="deflection"/>.</summary>
        private (ShapeCurve Curve, IReadOnlyList<double> Parameters) DeflectionParameters(double deflection)
        {
            var curve = self.Curve();
            // GCPnts_UniformDeflection where the curve is C2, else GCPnts_QuasiUniformDeflection (the kernel's Discretize)
            var parameters = curve.Discretize(deflection);
            if (parameters.IsEmpty)
                throw new InvalidOperationException("Deflection calculation failed");
            // From the start to the end as the shape runs: a reversed edge's curve runs from its end (decision 3418)
            return (curve, self.RunsWithCurve() ? parameters : [.. Enumerable.Reverse(parameters)]);
        }

        /// <summary>The derivative of the curve of the given <paramref name="order"/> at a position or point.</summary>
        /// <remarks>A point means the same place as for <c>TangentAt</c>, and is refused where the derivative differs between
        /// the places the curve passes it at.</remarks>
        /// <exception cref="ModelingException">A point is given that the curve passes more than once, with different derivatives:
        /// <see cref="ModelingDiagnostics.NotMeasurable"/>.</exception>
        public Vector3D DerivativeAt(CurvePosition position, int order = 2, PositionMode mode = PositionMode.Parameter)
        {
            return self.AtPosition(position, mode, "the derivative", at =>
            {
                var (curve, param, forward) = at;
                var derivative = curve.Derivative(param, order);
                if (derivative.Magnitude == 0)
                    return new Vector3D(0, 0, 0);
                // An odd derivative runs the way the shape does: the way the edge it falls on runs, as the wire is walked
                // in the edge's own orientation there (decision 3418)
                return order % 2 == 1 && !forward ? -derivative : derivative;
            });
        }

        /// <summary>
        /// The places where the shape passes a point, in order, or null where there is one (<see cref="CurvePlaces"/>).
        /// </summary>
        internal IReadOnlyList<CurvePlace>? PlacesOf(Point3D point)
        {
            var (edges, closed) = self.Walked();
            return CurvePlaces.Several(edges, closed, point);
        }

        /// <summary>The edges as the shape runs along them, and whether it ends where it starts.</summary>
        private (IReadOnlyList<Edge> Edges, bool IsClosed) Walked() =>
            self.IsEmpty ? ([], false) : Dispatch<TSelf, (IReadOnlyList<Edge>, bool)>(self, e => ([e], e.IsClosed), w => (w.Edges(), w.IsClosed));

        /// <summary>
        /// A direction of the curve at a position; or at a point, the one it has at every place the curve passes the point
        /// (decision 73002), given the curve of the edge there, its parameter, and whether the edge runs with it.
        /// </summary>
        /// <exception cref="ModelingException">It differs between those places.</exception>
        private Vector3D AtPosition(CurvePosition position, PositionMode mode, string what, Func<(EdgeCurve Curve, double Param, bool Forward), Vector3D> of)
        {
            if (position.Value is { } value)
                return of(self.OcctParamAt(value, mode));
            var point = position.Point!.Value;
            // A degenerate edge (a cone's tip) has no direction: the point is on the edges that meet there (decision 73001)
            var (edges, closed) = self.Walked();
            if (CurvePlaces.Several(edges, closed, point, out int nearest) is { } places)
            {
                var found = places.Select(p =>
                {
                    var edge = edges[p.Edge];
                    var there = of(edge.OcctParamAt(p.Share));
                    // How much it turns within the tolerance the point is taken in, so a circle's two ends agree at its start
                    double beside = 2 * Constants.Tolerance / edge.Length;
                    var near = of(edge.OcctParamAt(Math.Clamp(p.Share < 0.5 ? p.Share + beside : p.Share - beside, 0, 1)));
                    return (There: there, Turn: (near - there).Magnitude);
                }).ToList();
                var (first, turn) = found[0];
                if (found.Any(v => !((v.There - first).Magnitude <= Constants.Tolerance * first.Magnitude + turn + v.Turn)))
                    throw CurvePlaces.Ambiguous(self.AsShape(), point, places, what);
                return first;
            }
            // A curve of several pieces, or an empty one
            if (!self.AsShape().TryAs<Wire>(out _) && !self.AsShape().TryAs<Edge>(out _))
                return of(self.OcctParamAt(self.ParameterAtPoint(point)));
            if (nearest < 0)
                throw Failures.Expected(ModelingDiagnostics.NotMeasurable, "The curve is a point: it has no direction.", shapes: [self.AsShape()]);
            return of(edges[nearest].OcctParamAt(edges[nearest].ParameterAtPoint(point)));
        }

        /// <summary>The unit tangent at a position or point.</summary>
        /// <remarks>Beyond the shape an edge uses its extrapolated or periodic tangent, a wire its first or last.</remarks>
        /// <remarks>Where the curve comes to a stop at an end (a spline through two points with a tangent at one alone, a Bézier
        /// whose control point sits on its end), it is the direction the curve comes to there.</remarks>
        /// <remarks>
        /// A position is one place. A point can be passed twice: on the seam of a face that closes on itself (a cylinder's side,
        /// a cone's, a torus), which the face's outline runs along both ways, or where a curve crosses itself. The tangent is
        /// given where every pass within <see cref="Constants.Tolerance"/> of the point has the same, and refused where they
        /// differ. At a corner, which is one place, a point gives
        /// the tangent of the earlier of the two edges (at a closed wire's start, of its first; on a <see cref="Curve"/> of
        /// several pieces, of the later), while a position gives that of the later.
        /// </remarks>
        /// <exception cref="ModelingException">The curve has no one direction there, as it stops and turns back at a cusp, or is a
        /// point; or a point is given that it passes more than once, in different directions:
        /// <see cref="ModelingDiagnostics.NotMeasurable"/>.</exception>
        public Vector3D TangentAt(CurvePosition position, PositionMode mode = PositionMode.Parameter)
        {
            return self.AtPosition(position, mode, "the tangent", at =>
            {
                var (curve, param, forward) = at;
                var derivative = curve.Derivative(param, 1);
                double way = StoppedTangent.Speed(curve);
                if (!(derivative.Magnitude > StoppedTangent.Slow * way))
                    // Whether the curve stops there depends on the curve, so it is a failure, not the kernel's state refusal
                    // (decision 3034)
                    derivative = StoppedTangent.At(curve, param, derivative, way) ?? throw Failures.Expected(ModelingDiagnostics.NotMeasurable,
                        "The curve has no tangent there: it stops, and turns back or goes nowhere.", shapes: [self.AsShape()]);
                return (forward ? derivative : -derivative).Normalized();
            });
        }

        /// <summary>The unit tangent at the middle of the curve.</summary>
        public Vector3D TangentAt() => self.TangentAt(0.5);

        /// <summary>The angle of the tangent at a position, from 0° to 360°, measured in <paramref name="frame"/> (default XY); held in degrees.</summary>
        public Angle TangentAngleAt(double parameter = 0.5, PositionMode mode = PositionMode.Parameter, Frame3D? frame = null)
        {
            Frame3D planeFrame = frame ?? Frame3D.XY;
            var tangent = self.TangentAt(parameter, mode);
            return Angle.FromDegrees(Numerics.FloorMod(planeFrame.XDirection.ToVector().SignedAngleTo(tangent, planeFrame.ZDirection.ToVector()).Degrees + 360, 360.0));
        }

        /// <summary>The start point, as the shape runs: a reversed edge's or open wire's other end. A circle may start and
        /// end at the same point.</summary>
        public Point3D StartPoint()
        {
            var curve = self.Curve();
            var p = curve.Evaluate(self.RunsWithCurve() ? curve.Range.Minimum : curve.Range.Maximum);
            return p;
        }

        /// <summary>The end point, as the shape runs: a reversed edge's or open wire's other end. A circle may start and
        /// end at the same point.</summary>
        public Point3D EndPoint()
        {
            var curve = self.Curve();
            var p = curve.Evaluate(self.RunsWithCurve() ? curve.Range.Maximum : curve.Range.Minimum);
            return p;
        }

        /// <summary>
        /// Whether the shape runs the way its kernel curve (<see cref="Curve"/>) is parametrised: an edge's curve ignores the
        /// edge's orientation, while a wire's (OCCT's <c>BRepAdaptor_CompCurve</c>) already walks the edges as the wire is
        /// oriented, as <c>Edges()</c> gives them, so a wire always does (decision 3418).
        /// </summary>
        private bool RunsWithCurve() => self.AsShape().TryAs<Wire>(out _) || self.IsForward;

        /// <summary>As the other forms of <c>Center</c>.</summary>
        internal Point3D CenterOfShape1D(CenterOf centerOf)
        {
            self.NeedsGeometry("center");
            switch (centerOf)
            {
                case CenterOf.Geometry:
                    return self.PositionAt(0.5);
                case CenterOf.Mass:
                    return TopoUtil.MassOf(self.AsShape(), Dimension.Length).CenterOfMass;
                default:
                    return self.BoxWithWarnings().Center;
            }
        }

        // ---- Placements ----

        /// <summary>The local coordinate system at a position along the curve: x along the normal, z along the tangent.</summary>
        /// <param name="distance">Normalised parameter, or length.</param>
        /// <param name="mode">How <paramref name="distance"/> is measured.</param>
        /// <param name="frameMode">
        /// The moving frame: MinimalTwist (the default) doesn't turn about the tangent, as a swept profile doesn't, so a section
        /// placed with it lies in the frame <see cref="Operations"/>' sweep carries it in; Frenet follows the curvature, and
        /// can twist or flip near flat spots and where the curve bends the other way.
        /// </param>
        /// <param name="xDirection">An x direction to use instead, which must be perpendicular to the tangent.</param>
        public Placement PlacementAt(double distance, PositionMode mode = PositionMode.Parameter,
                                   CurveFrameMode frameMode = CurveFrameMode.MinimalTwist, Vector3D? xDirection = null)
        {
            ShapeCurve curve;
            double param;
            // Whether the curve the frame is taken on runs the way the shape does there, so its tangent needs no turning
            bool runsWithShape;
            // ParamAt and OcctParamAt measure a reversed shape from its other end
            if (self.AsShape().TryAs<Wire>(out _))
            {
                if (frameMode == CurveFrameMode.MinimalTwist)
                {
                    // A comp-curve parameter: that curve walks the wire as it runs
                    curve = self.Curve();
                    param = self.ParameterAt(mode == PositionMode.Parameter ? distance : distance / self.Length);
                    runsWithShape = true;
                }
                else
                {
                    // An edge-curve parameter: that curve runs the way the edge does only where the edge is forward in the
                    // wire as walked (decision 3418)
                    var (c, p, edgeForward) = self.OcctParamAt(mode == PositionMode.Parameter ? distance * self.Length : distance, PositionMode.Length);
                    (curve, param, runsWithShape) = (new ShapeCurve(c), p, edgeForward);
                }
            }
            else
            {
                param = self.ParameterAt(mode == PositionMode.Parameter ? distance : distance / self.Length);
                curve = self.Curve();
                runsWithShape = self.IsForward;
            }
            return Shape1DExtensions.FrameLocation(curve.Frames([param], Shape1DExtensions.Law(frameMode))[0], xDirection, runsWithShape);
        }

        /// <summary>The local coordinate systems at several positions along the curve.</summary>
        public IReadOnlyList<Placement> Placements(IEnumerable<double> distances, PositionMode mode = PositionMode.Parameter,
                                                 CurveFrameMode frameMode = CurveFrameMode.MinimalTwist, Vector3D? xDirection = null) =>
            [.. distances.Select(d => self.PlacementAt(d, mode, frameMode, xDirection))];

        /// <summary>
        /// Local coordinate systems wherever the curve needs one for the polygon through them to stay within
        /// <paramref name="deflection"/> of it, found in one pass over the whole curve, from its start to its end as it runs
        /// (a reversed edge's from its other end; before 0.12 from its curve's start).
        /// </summary>
        public IReadOnlyList<Placement> Placements(double deflection, CurveFrameMode frameMode = CurveFrameMode.MinimalTwist, Vector3D? xDirection = null)
        {
            var (curve, parameters) = self.DeflectionParameters(deflection);
            bool runsWithShape = self.RunsWithCurve();
            return [.. curve.Frames([.. parameters], Shape1DExtensions.Law(frameMode)).Select(f => Shape1DExtensions.FrameLocation(f, xDirection, runsWithShape))];
        }

        /// <summary>Placements evenly spread along the curve, from <paramref name="start"/> to <paramref name="stop"/>.</summary>
        /// <param name="count">How many (two or more).</param>
        /// <param name="start">Where to start, as a parameter.</param>
        /// <param name="stop">Where to stop, as a parameter.</param>
        /// <param name="positionsOnly">Leave out the orientation.</param>
        public IReadOnlyList<Placement> DistributePlacements(int count, double start = 0.0, double stop = 1.0, bool positionsOnly = false)
        {
            if (count < 2)
                throw new LayerArgumentException("count must be two or greater", nameof(count));
            Checks.Finite(start, nameof(start));
            Checks.Finite(stop, nameof(stop));
            var placements = self.Placements(Enumerable.Range(0, count).Select(i => start + i * (stop - start) / (count - 1)));
            return positionsOnly ? [.. placements.Select(l => l.WithEulerAngles(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(0)))] : placements;
        }

        // ---- Geometry ----

        /// <summary>
        /// The plane containing this and the other edges or wires, or null if there is none. Coaxial lines lie in infinitely
        /// many planes, of which one is chosen.
        /// </summary>
        public Frame3D? CommonPlane<T>(IEnumerable<T> lines, double? tolerance = null) where T : IShape1D =>
            self.CommonPlane(lines.Select(l => (IShape1D?)l), tolerance);

        /// <summary>
        /// The plane containing this and the other edges or wires, or null if there is none. Coaxial lines lie in infinitely
        /// many planes, of which one is chosen. A null <paramref name="tolerance"/>, the default, is the query rule's for the
        /// lines together (<see cref="ModelingTolerances.Query"/>, decision 3706: 1e-6 under 1 m).
        /// </summary>
        public Frame3D? CommonPlane(IEnumerable<IShape1D?> lines, double? tolerance = null)
        {
            var allLines = lines.OfType<IShape1D>().Prepend(self).ToList();
            if (allLines.Any(l => l.IsEmpty))
                return null;   // nothing lies in no plane
            double reach = tolerance ?? ToleranceSizes.Query([.. allLines.Select(l => l.AsShape())]);
            Frame3D? result = null;

            // All co-axial: pick one of the infinite planes
            var allEdges = allLines.SelectMany(l => l.Edges()).ToList();
            if (allEdges.All(e => e.GeometryKind == GeometryKind.Line))
            {
                var asAxis = allEdges.Select(e => Axis3D.Through(e.PositionAt(0), e.TangentAt(0))).ToList();
                bool coaxial = true;
                for (int i = 0; i < asAxis.Count && coaxial; i++)
                    for (int j = i + 1; j < asAxis.Count && coaxial; j++)
                        coaxial = asAxis[i].IsCoaxial(asAxis[j], Constants.AngularTolerance, 1e-5);
                if (coaxial)
                    result = Frame3D.At(asAxis[0].Origin, zDirection: Frame3D.Of(asAxis[0]).XDirection);
            }

            if (result is null)
            {
                // Shorten infinite lines (from axes)
                var normalLines = allLines.Where(l => l.Length <= 1e50);
                var shortened = allLines.Where(l => l.Length > 1e50).Select(l => (IShape1D)((Edge)l.AsShape()).TrimToLength(0.5, 10));
                allLines = [.. normalLines, .. shortened];
                var points = new List<Point3D>();
                foreach (var line in allLines)
                {
                    int n = line.GeometryKind == GeometryKind.Line ? 2 : 8;
                    points.AddRange(Enumerable.Range(0, n).Select(i => line.PositionAt(i / (double)(n - 1))));
                }
                points = PointOrder.Distinct(points);   // the distinct points, in build123d's order
                // The points making the largest triangle make the most accurate plane; on ties the last such found wins
                double bestArea = double.NegativeInfinity;
                (Point3D, Point3D, Point3D) extremes = default;
                for (int i = 0; i < points.Count; i++)
                    for (int j = i + 1; j < points.Count; j++)
                        for (int k = j + 1; k < points.Count; k++)
                        {
                            var area = 0.5 * (points[j] - points[i]).Cross(points[k] - points[i]).Magnitude;
                            if (area >= bestArea)
                                (bestArea, extremes) = (area, (points[i], points[j], points[k]));
                        }
                var (e0, e1, e2) = extremes;
                var zDir = (e2 - e0).Cross((e1 - e0).Normalized());
                // Points in a line have no normal, so no valid common plane
                Frame3D? candidate = zDir.Magnitude == 0.0 || !double.IsFinite(zDir.Magnitude) ? null
                    : Frame3D.At(((e0.ToVector() + e1.ToVector() + e2.ToVector()) * (1.0 / 3)).ToPoint(), zDirection: zDir);
                // Points along a wire miss its short edges, so every corner and curve is asked too (decision 81215); and where the
                // plane those few points gave doesn't hold them all, the plane is found from them all
                var every = allLines.SelectMany(Corners).ToList();
                bool Holds(Frame3D? plane) => plane is { } c && points.All(p => c.Contains(p, reach)) && every.All(p => c.Contains(p, reach));
                result = Holds(candidate) ? candidate : Widest([.. points, .. every]) is { } wide && Holds(wide) ? wide : null;
            }
            if (result is null)
                return null;

            // Centre the plane on the lines
            var globalCenter = (allLines.Aggregate(Vector3D.Zero, (sum, l) => sum + l.PositionAt(0.5).ToVector()) * (1.0 / allLines.Count)).ToPoint();
            Frame3D common = result.Value;
            var origin = (Point3D)common.Intersect(Axis3D.Through(globalCenter, common.ZDirection))!;
            return common.ShiftOrigin(origin);

            static IEnumerable<Point3D> Corners(IShape1D line)
            {
                foreach (var edge in line.Edges())
                {
                    if (edge.GeometryKind == GeometryKind.Line || !edge.TryGetCurve(out var curve, out var range) || !double.IsFinite(range.Maximum - range.Minimum))
                    {
                        yield return edge.PositionAt(0);
                        yield return edge.PositionAt(1);
                        continue;
                    }
                    var (knots, each) = CurveSites.Stretches(curve, range);
                    foreach (var t in CurveSites.Sites(range.Minimum, range.Maximum, knots, Math.Max(each, 8)))
                        yield return curve.Evaluate(t);
                }
            }

            // The plane through the first point, the one farthest from it, and the one farthest from the line through those two
            static Frame3D? Widest(List<Point3D> points)
            {
                var a = points[0];
                var b = points.MaxBy(p => p.DistanceTo(a));
                var across = (b - a).Magnitude > 0 ? (b - a).Normalized() : Vector3D.Zero;
                var c = points.MaxBy(p => (p - a).Cross(across).Magnitude);
                var normal = across.Cross(c - a);
                return normal.Magnitude > 0 && double.IsFinite(normal.Magnitude) ? Frame3D.At(a, zDirection: normal) : null;
            }
        }

        /// <summary>As the other forms of <c>CommonPlane</c>.</summary>
        public Frame3D? CommonPlane(params IShape1D?[] lines) => self.CommonPlane((IEnumerable<IShape1D?>)lines);

        /// <summary>The normal of a planar curve, or null for a curve that doesn't lie in a plane (a helix).</summary>
        /// <exception cref="InvalidOperationException">The curve is empty.</exception>
        public Vector3D? Normal()
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't find normal of empty edge/wire");
            switch (self.GeometryKind)
            {
                case GeometryKind.Circle:
                {
                    ((Edge)self.AsShape()).AsCurve().TryGetCircle(out var circ);
                    var axis = circ.Axis;
                    var dir = axis.Direction;
                    return dir;
                }
                case GeometryKind.Ellipse:
                {
                    ((Edge)self.AsShape()).AsCurve().TryGetEllipse(out var ell);
                    var axis = ell.Axis;
                    var dir = axis.Direction;
                    return dir;
                }
                default:
                {
                    self.AsShape().TryFindSurface(-1, out var surface, planarOnly: true);
                    if (surface is not PlaneSurface plane)
                        return null;
                    var pln = plane.Plane;
                    var axis = pln.Axis;
                    var dir = axis.Direction;
                    return dir;
                }
            }
        }

        /// <summary>A line on <paramref name="frame"/> (default XY) of a given length, perpendicular to and centered on the curve at a position.</summary>
        public Edge PerpendicularLine(double length, double parameter, Frame3D? frame = null)
        {
            Frame3D planeFrame = frame ?? Frame3D.XY;
            var start = self.PositionAt(parameter);
            var local = Frame3D.At(start, self.TangentAt(parameter), planeFrame.ZDirection);
            return ShapeBuilders.LineEdge(start + local.YDirection * length / 2, start - local.YDirection * length / 2);
        }

        /// <summary>
        /// The curvature comb of a curve in the XY plane: short lines erected perpendicular to the curve, of a length
        /// proportional to the signed curvature, for inspecting fairness and continuity.
        /// </summary>
        /// <param name="count">How many samples along the curve.</param>
        /// <param name="maxToothSize">The tallest tooth; by default a tenth of the curve's largest dimension.</param>
        public ShapeList<Edge> CurvatureComb(int count = 100, double? maxToothSize = null)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("An empty curve has no curvature comb.");
            if (self.CommonPlane() is not { } pln || !TopologyUtils.IsCloseB(Math.Abs(pln.ZDirection.Z), 1.0, absTol: Constants.Tolerance))
                throw new InvalidOperationException("A curvature comb needs a curve on Frame3D.XY.");
            // A closed curve's first and last tooth would be the same, so the last is left out
            bool endpoint = !self.IsClosed;
            var uValues = Enumerable.Range(0, count)
                .Select(i => count == 1 ? 0.0 : i / (double)(endpoint ? count - 1 : count)).ToList();
            var kappas = new List<double>();
            var tangents = new List<Vector3D>();
            foreach (var u in uValues)
            {
                var tangent = self.DerivativeAt(u, 1);
                var curvature = self.DerivativeAt(u, 2);
                tangents.Add(tangent);
                var cross = tangent.Cross(curvature);
                var kappa = cross.Magnitude / (Math.Pow(tangent.Magnitude, 3) + Constants.Tolerance);
                kappas.Add(cross.Z >= 0 ? kappa : -kappa);
            }
            var maxKappa = Math.Max(Constants.Tolerance, kappas.Max(Math.Abs));
            var size = self.BoxWithWarnings().Size;
            var tooth = maxToothSize ?? Math.Max(size.X, Math.Max(size.Y, size.Z)) / 10;
            var scale = tooth / maxKappa;
            var comb = new List<Edge>();
            for (int i = 0; i < uValues.Count; i++)
            {
                var length = scale * kappas[i];
                if (Math.Abs(length) < Constants.Tolerance)
                    continue;   // avoid tiny teeth
                var onCurve = self.PositionAt(uValues[i]);
                var kappaDir = tangents[i].Normalized().Cross(new Vector3D(0, 0, 1));
                comb.Add(ShapeBuilders.LineEdge(onCurve, onCurve + kappaDir * length));
            }
            return new ShapeList<Edge>(comb);
        }

        /// <summary>The curve projected onto a face along a direction: the projection closest to the curve, or all of them.</summary>
        public ShapeList<IShape1D> Project(Face face, Vector3D direction, bool closest = true)
        {
            if (self.IsEmpty || face.IsEmpty)
                throw new InvalidOperationException("Can't project an empty Edge or Wire onto empty Face");
            var dir = direction.ToDirection();
            var projected = self.AsShape().IsEdge()
                ? ShapeProjections.Project((Edge)self.AsShape(), face, dir)
                : ShapeProjections.Project((Wire)self.AsShape(), face, dir);
            // A projection that meets nothing is no pieces
            var pieces = projected.TryKeep(out var wires) ? wires.Select(w => w.AsShape()).ToList() : [];
            if (!closest)
                return new ShapeList<IShape1D>(pieces.Select(p => TopoUtil.As1D(p)));
            IShape1D? best = null;
            double minDist = double.PositiveInfinity;
            foreach (var piece in pieces)
            {
                var d = Failures.Get(MeasureOperations.Distance(self.AsShape(), piece), () => "distance").Value;
                if (d < minDist)
                    (minDist, best) = (d, TopoUtil.As1D(piece));
            }
            return best is null ? [] : [best];
        }

        // ---- Combining ----

        internal ShapeList<Shape>? IntersectCoreOfShape1D(object other, double tolerance, bool includeTouched)
        {
            other = other switch
            {
                Point3D v => Vertex.VertexAt(v),
                Placement l => Vertex.VertexAt(l.Origin),
                Axis3D a => ShapeBuilders.AxisEdge(a),
                _ => other,
            };
            var results = new List<Shape>();
            // Trim infinite edges before OCCT operations
            if (other is Edge { IsInfinite: true } infinite)
            {
                var box = self.BoxWithWarnings(optimal: false);
                other = infinite.TrimInfinite(box.Diagonal + (infinite.Center() - box.Center).Magnitude);
            }
            switch (other)
            {
                case Frame3D plane:
                {
                    // 1D + plane: a section with the plane's face
                    var face = FaceExtensions.FromTopoFace(ShapeExtensions.MakePlaneFace(plane));
                    results.AddRange(ShapeExtensions.BoolOpList([self.AsShape()], [face], BooleanKind.Section).Expand());
                    break;
                }
                case IShape1D line:
                {
                    // 1D + 1D: the common part (collinear overlap) and the section (crossings)
                    results.AddRange(ShapeExtensions.BoolOpList([self.AsShape()], [line.AsShape()], BooleanKind.Common).Expand());
                    results.AddRange(ShapeExtensions.BoolOpList([self.AsShape()], [line.AsShape()], BooleanKind.Section).OfType<Vertex>().Where(v => !v.IsEmpty).AsShapes());
                    break;
                }
                case Vertex vertex:
                    if (vertex.DistanceTo(self.AsShape()) <= tolerance)
                        results.Add(vertex);
                    break;
                case IShape shape:
                    // Delegate to higher-order shapes
                    if (ShapeExtensions.IntersectOne(shape.AsShape(), self.AsShape(), tolerance, includeTouched) is { } found)
                        results.AddRange(found);
                    break;
            }
            return results.Count > 0 ? new ShapeList<Shape>(results) : null;
        }
    }



    private static CurveFrameMode Law(CurveFrameMode method) => method == CurveFrameMode.Frenet ? CurveFrameMode.Frenet : CurveFrameMode.MinimalTwist;

    /// <summary>The Placement of a frame on the curve: at its point, its Z along the tangent, turned round where the curve
    /// runs against the shape there.</summary>
    private static Placement FrameLocation(CurveFrame frame, Vector3D? xDir, bool runsWithShape)
    {
        var (pnt, tangent, normal, _) = frame;
        var trsf = new Transform3D();
        var zDir = new Direction3D(tangent);
        var target = new CoordinateSystem();
        if (xDir is { } x)
        {
            var xd = x.ToDirection();
            // Whether the X direction lies along the tangent depends on the curve, so it is a failure, not an argument
            // error (decision 3034); the kernel's coordinate system would refuse it as an argument
            if (zDir.ToVector().Cross(xd.ToVector()).Magnitude == 0.0)
                throw Failures.Expected(ModelingDiagnostics.ConstructionFailed,
                    $"Unable to create placement with given x_dir {x.Describe()}. x_dir must not lie along the shape's tangent {tangent.Describe()}.");
            trsf = trsf.WithChangeOfCoordinates(new CoordinateSystem(pnt, zDir, xd), target);
        }
        else
        {
            var nd = new Direction3D(normal);
            var ax3 = new CoordinateSystem(pnt, zDir, nd);
            trsf = trsf.WithChangeOfCoordinates(ax3, target);
        }
        var loc = Placement.FromTransform(trsf);
        return runsWithShape ? loc : Placement.FromFrame(loc.Frame.Reversed());
    }
}

/// <summary>The kernel's curve of an edge or a wire, for the code the two share (OCCT's adaptors, once).</summary>
internal sealed class ShapeCurve
{
    private readonly EdgeCurve? _edge;
    private readonly WireCurve? _wire;

    internal ShapeCurve(EdgeCurve edge) => _edge = edge;

    internal ShapeCurve(WireCurve wire) => _wire = wire;

    public Interval Range => _edge?.Range ?? _wire!.Range;

    public Continuity Continuity => _edge?.Continuity ?? _wire!.Continuity;

    public Point3D Evaluate(double u) => _edge?.Evaluate(u) ?? _wire!.Evaluate(u);

    public Vector3D DerivativeN(double u, int n) => _edge?.Derivative(u, n) ?? _wire!.Derivative(u, n);

    // A length the kernel refuses is the layer's failure (kernel decision 3685)
    public double Length => Failures.Measured(() => _edge?.Length ?? _wire!.Length);

    public double LengthBetween(double u1, double u2) => Failures.Measured(() => _edge?.LengthBetween(u1, u2) ?? _wire!.LengthBetween(u1, u2));

    public double ParameterAtLength(double length, double from) =>
        _edge?.ParameterAtLength(length, from).ValueOrFailure() ?? _wire!.ParameterAtLength(length, from).ValueOrFailure();

    public System.Collections.Immutable.ImmutableArray<double> Discretize(double deflection) =>
        _edge?.Discretize(deflection) ?? _wire!.Discretize(deflection);

    public System.Collections.Immutable.ImmutableArray<CurveFrame> Frames(ReadOnlySpan<double> parameters, CurveFrameMode law) =>
        _edge is not null ? _edge.Frames(parameters, law) : _wire!.Frames(parameters, law);
}