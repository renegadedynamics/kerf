namespace Kerf.Modeling;

/// <summary>
/// The selections suited to CAD, on any sequence of shapes: by geometry type, direction, position or measure, sorted
/// along an axis, and grouped. They sit beside LINQ's own and chain with them, each returning a
/// <see cref="ShapeList{T}"/>: <c>part.Edges().Where(e =&gt; e.IsClosed).OrderBy(Axis3D.ZAxis).Last()</c>.
/// </summary>
/// <remarks>
/// They are build123d's <c>filter_by</c>, <c>filter_by_position</c>, <c>filter_by_value</c>, <c>sort_by</c>,
/// <c>sort_by_distance</c> and <c>group_by</c>, with typed arguments in place of its operators and its
/// <c>reverse</c> flag: <c>OrderByDescending</c>, <c>NotParallelTo</c> and <c>WhereNot</c> for the reverse. Every one
/// takes plain values (an axis, an enum, a number), so a caller that can't pass a delegate, such as a spreadsheet
/// formula, can still select. A sort is stable: shapes with equal keys keep their order.
/// </remarks>
public static class ShapeSelection
{
    extension<T>(IEnumerable<T> shapes) where T : IShape
    {
        /// <summary>The shapes as a <see cref="ShapeList{T}"/>, in order.</summary>
        public ShapeList<T> ToShapeList() => shapes as ShapeList<T> ?? new ShapeList<T>(shapes);

        /// <summary>
        /// The shapes as a list of <see cref="Shape"/>, in order, keeping a <see cref="ShapeList{T}"/>'s
        /// <see cref="ShapeList{T}.Origin"/>: for an operation's form that takes kernel shapes, or to mix kinds in one list.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="shapes"/> is null.</exception>
        public ShapeList<Shape> AsShapes()
        {
            LayerArgumentNullException.ThrowIfNull(shapes);
            return new ShapeList<Shape>(shapes.Select(s => s.AsShape()), (shapes as ShapeList<T>)?.Origin);
        }

        // ---- Filtering ----

        /// <summary>The shapes of a geometry type: <c>faces.Where(GeometryKind.Plane)</c>.</summary>
        public ShapeList<T> Where(GeometryKind geometryKind) => Keep(shapes, s => s.AsShape().GeometryKind == geometryKind);

        /// <summary>The shapes not of a geometry type.</summary>
        public ShapeList<T> WhereNot(GeometryKind geometryKind) => Keep(shapes, s => s.AsShape().GeometryKind != geometryKind);

        /// <summary>The shapes of a convexity relative to the shape the list was selected from (its <see cref="ShapeList{T}.Origin"/>).</summary>
        /// <exception cref="InvalidOperationException">The list wasn't selected from a shape.</exception>
        public ShapeList<T> Where(Convexity convexity)
        {
            var of = ConvexityKey(shapes);
            return Keep(shapes, s => of(s) == convexity);
        }

        /// <summary>The shapes not of a convexity relative to the shape the list was selected from (its <see cref="ShapeList{T}.Origin"/>).</summary>
        /// <exception cref="InvalidOperationException">The list wasn't selected from a shape.</exception>
        public ShapeList<T> WhereNot(Convexity convexity)
        {
            var of = ConvexityKey(shapes);
            return Keep(shapes, s => of(s) != convexity);
        }

        /// <summary>
        /// The planar faces whose normal, and the linear edges whose direction, is parallel to <paramref name="axis"/>
        /// within <paramref name="tolerance"/>; null (the default) for 1e-5° (about 1.7e-7 radians).
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative.</exception>
        public ShapeList<T> ParallelTo(Axis3D axis, Angle? tolerance = null)
        {
            double degrees = tolerance is { } given ? CheckedAngle(given).Degrees : 1e-5;
            return Keep(shapes, s => IsParallelTo(s.AsShape(), axis, degrees));
        }

        /// <summary>The shapes that <c>ParallelTo(axis)</c> leaves out.</summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative.</exception>
        public ShapeList<T> NotParallelTo(Axis3D axis, Angle? tolerance = null)
        {
            double degrees = tolerance is { } given ? CheckedAngle(given).Degrees : 1e-5;
            return Keep(shapes, s => !IsParallelTo(s.AsShape(), axis, degrees));
        }

        /// <summary>
        /// The faces, wires and edges parallel to <paramref name="frame"/>'s plane within <paramref name="tolerance"/>, an
        /// angle; null (the default) for 1e-5° (about 1.7e-7 radians). A planar face is judged by its normal: within the
        /// angle of the plane's normal, either way. An edge is parallel when it lies in a plane, to within
        /// <paramref name="planarTolerance"/> (a distance; null, the default, for the query rule's for the edge's size,
        /// <see cref="ModelingTolerances.Query"/>: 1e-6 for anything under 1 m, 1e-9 of its size beyond; 0 is the kernel's
        /// 1e-7), whose normal
        /// is within the angle of the plane's; a straight edge, which lies in a plane for every normal across it, when its
        /// direction is within the angle of the plane. A spline's distance is its poles', which may stand a little further
        /// from the plane than the curve passes. So a line or a circle tilted 1° out of the plane is parallel at 5°
        /// and not at 0.5°, and a curve that doesn't lie in one plane (a spline wobbling 0.3 mm out of it) isn't parallel
        /// at any angle. A wire is parallel when each of its edges is. Before 0.11 an edge's tolerance was ignored for a
        /// line or a conic, and read as a distance in millimeters for a spline (decision 3100).
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative, or <paramref name="planarTolerance"/> negative or NaN.</exception>
        public ShapeList<T> ParallelTo(Frame3D frame, Angle? tolerance = null, double? planarTolerance = null)
        {
            var test = PlaneTest(frame, tolerance, planarTolerance);
            return Keep(shapes, s => test(s.AsShape()));
        }

        /// <summary>The shapes that <c>ParallelTo(frame)</c> leaves out.</summary>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative, or <paramref name="planarTolerance"/> negative or NaN.</exception>
        public ShapeList<T> NotParallelTo(Frame3D frame, Angle? tolerance = null, double? planarTolerance = null)
        {
            var test = PlaneTest(frame, tolerance, planarTolerance);
            return Keep(shapes, s => !test(s.AsShape()));
        }

        /// <summary>
        /// The shapes whose centre lies between <paramref name="minimum"/> and <paramref name="maximum"/> along
        /// <paramref name="axis"/>, sorted along it (build123d's <c>filter_by_position</c>).
        /// </summary>
        public ShapeList<T> Between(Axis3D axis, double minimum, double maximum, bool includeMinimum = true, bool includeMaximum = true)
        {
            var plane = Frame3D.Of(axis);
            return Keep(shapes, o =>
            {
                var z = plane.ToLocalCoordinates(o.AsShape()).Center().Z;
                return (includeMinimum ? minimum <= z : minimum < z) && (includeMaximum ? z <= maximum : z < maximum);
            }).OrderBy(axis);
        }

        /// <summary>
        /// The shapes whose <paramref name="key"/> is within <paramref name="tolerance"/> of <paramref name="value"/>: the
        /// edges of a length, the faces of a radius (build123d's <c>filter_by_value</c>). Null, the default, for the query
        /// rule's for the value (<see cref="ModelingTolerances.Query"/>, decision 97807): 1e-6 up to a value of 1000, 1e-9 of
        /// it beyond, so an area of 1e6 mm² is matched within 1e-3. A shape without the measure (the radius of a planar face)
        /// doesn't match.
        /// </summary>
        public ShapeList<T> WithValue(ShapeKey key, double value, double? tolerance = null) =>
            Keep(shapes, o => HasValue(o.AsShape(), key, value, tolerance));

        /// <summary>
        /// The shapes whose <paramref name="measure"/> is <paramref name="value"/>: within <paramref name="tolerance"/>
        /// for numbers (null for the query rule's for the value, as <c>WithValue(key, value)</c>), equal otherwise (an enum). A shape whose measure is null never matches.
        /// </summary>
        public ShapeList<T> WithValue<TValue>(Func<T, TValue> measure, TValue value, double? tolerance = null) =>
            Keep(shapes, o => HasValue(measure(o), value, tolerance));

        /// <summary>The shapes that <c>WithValue(key, value)</c> leaves out, those without the measure among them.</summary>
        public ShapeList<T> WithoutValue(ShapeKey key, double value, double? tolerance = null) =>
            Keep(shapes, o => !HasValue(o.AsShape(), key, value, tolerance));

        /// <summary>The shapes that <c>WithValue(measure, value)</c> leaves out, those whose measure is null among them.</summary>
        public ShapeList<T> WithoutValue<TValue>(Func<T, TValue> measure, TValue value, double? tolerance = null) =>
            Keep(shapes, o => !HasValue(measure(o), value, tolerance));

        // ---- Sorting ----

        /// <summary>The shapes sorted by the position of their centres along <paramref name="axis"/>.</summary>
        public ShapeList<T> OrderBy(Axis3D axis) => Sorted(shapes, AlongAxis<T>(axis), descending: false);

        /// <summary>The shapes sorted along <paramref name="axis"/>, the furthest first.</summary>
        public ShapeList<T> OrderByDescending(Axis3D axis) => Sorted(shapes, AlongAxis<T>(axis), descending: true);

        /// <summary>
        /// The shapes sorted by a measure, the smallest first. Shapes without it (a vertex has no radius) are left out of
        /// a sort by radius.
        /// </summary>
        public ShapeList<T> OrderBy(ShapeKey key) => SortedByKey(shapes, key, descending: false);

        /// <summary>The shapes sorted by a measure, the largest first.</summary>
        public ShapeList<T> OrderByDescending(ShapeKey key) => SortedByKey(shapes, key, descending: true);

        /// <summary>The shapes sorted by where along an edge or wire the point closest to each one's centre lies.</summary>
        /// <exception cref="ArgumentException"><paramref name="path"/> is empty.</exception>
        public ShapeList<T> OrderBy(IShape1D path) => Sorted(shapes, AlongPath<T>(path, "sort"), descending: false);

        /// <summary>The shapes sorted along <paramref name="path"/>, the furthest along first.</summary>
        public ShapeList<T> OrderByDescending(IShape1D path) => Sorted(shapes, AlongPath<T>(path, "sort"), descending: true);

        /// <summary>The shapes sorted by their minimal distance to <paramref name="other"/>, the nearest first.</summary>
        public ShapeList<T> OrderByDistanceTo(Shape other) => Sorted(shapes, o => o.DistanceTo(other), descending: false);

        /// <summary>The shapes sorted by their minimal distance to a point, the nearest first.</summary>
        public ShapeList<T> OrderByDistanceTo(Point3D point) => Sorted(shapes, o => o.DistanceTo(point), descending: false);

        /// <summary>The shapes sorted by their minimal distance to <paramref name="other"/>, the furthest first.</summary>
        public ShapeList<T> OrderByDescendingDistanceTo(Shape other) => Sorted(shapes, o => o.DistanceTo(other), descending: true);

        /// <summary>The shapes sorted by their minimal distance to a point, the furthest first.</summary>
        public ShapeList<T> OrderByDescendingDistanceTo(Point3D point) => Sorted(shapes, o => o.DistanceTo(point), descending: true);

        // ---- Grouping ----

        /// <summary>
        /// The shapes grouped by the position of their centres along <paramref name="axis"/>, rounded to
        /// <paramref name="digits"/> decimal places, the groups in order along it: <c>edges.GroupBy(Axis3D.ZAxis).Last()</c> is
        /// the topmost group.
        /// </summary>
        public ShapeGroups<T, double> GroupBy(Axis3D axis, int digits = 6)
        {
            var along = AlongAxis<T>(axis);
            return new(o => Math.Round(along(o), digits), shapes);
        }

        /// <summary>The shapes grouped by a measure rounded to <paramref name="digits"/> decimal places, the smallest first.</summary>
        /// <exception cref="ModelingException">A shape hasn't the measure (<see cref="ModelingDiagnostics.NotMeasurable"/>, naming
        /// it): a straight edge has no radius.</exception>
        public ShapeGroups<T, double> GroupBy(ShapeKey key, int digits = 6) => key switch
        {
            ShapeKey.Length or ShapeKey.Radius or ShapeKey.Distance or ShapeKey.Area or ShapeKey.Volume =>
                new(o => Math.Round(Measures.Of(o.AsShape(), key), digits), shapes),
            _ => throw new LayerArgumentOutOfRangeException(nameof(key)),
        };

        /// <summary>The shapes grouped by where along an edge or wire the point closest to each one's centre lies.</summary>
        /// <exception cref="ArgumentException"><paramref name="path"/> is empty.</exception>
        public ShapeGroups<T, double> GroupBy(IShape1D path, int digits = 6)
        {
            var along = AlongPath<T>(path, "group");
            return new(o => Math.Round(along(o), digits), shapes);
        }

        /// <summary>The shapes grouped by their convexity relative to the shape the list was selected from, in the enum's order.</summary>
        public ShapeGroups<T, Convexity> GroupByConvexity() => new(ConvexityKey(shapes), shapes);

        /// <summary>
        /// The shapes carrying <paramref name="tag"/> on the object the list was selected from (its
        /// <see cref="ShapeList{T}.Origin"/>), in the list's order: <c>part.Vertices().Tagged("A")</c>. Whether the tag finds
        /// anything is asked of the whole object, of the list's kind: none of its vertices carrying it fails, while a list an
        /// earlier selection narrowed to none of them is simply empty (decision 3403). The kind is the list's type
        /// (<c>ShapeList&lt;Face&gt;</c>: faces); a <c>ShapeList&lt;Shape&gt;</c> takes it from what it holds, when all of one kind
        /// (so a list of vertices <c>Tagged("A")</c> gave asks for vertices only), and asks of every kind when it is empty or
        /// mixed.
        /// </summary>
        /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text (1 to 32 letters, digits, '-' and
        /// '_', starting with a letter).</exception>
        /// <exception cref="InvalidOperationException">The list wasn't selected from a shape.</exception>
        /// <exception cref="ModelingException">The tag finds nothing of the list's kind on the object
        /// (<see cref="ModelingDiagnostics.TagNotFound"/>), the list was selected from a kernel shape, which carries no tags
        /// (the same), or the tag is on an object this one was made from (<see cref="ModelingDiagnostics.TagNotCarried"/>).</exception>
        public ShapeList<T> Tagged(string tag)
        {
            TagTable.Checked(tag, nameof(tag));
            LayerArgumentNullException.ThrowIfNull(shapes);
            var origin = OriginOf(shapes) ?? throw new InvalidOperationException(
                "this selection was not taken from an object, so there are no tags to find - select from the object: part.Vertices().Tagged(tag)");
            ShapeKind? kind = typeof(T) == typeof(Vertex) ? ShapeKind.Vertex : typeof(T) == typeof(Edge) ? ShapeKind.Edge
                : typeof(T) == typeof(Face) ? ShapeKind.Face : null;
            if (kind is null)
            {
                var kinds = shapes.Select(s => s.AsShape()).Where(s => !s.IsDefault).Select(s => s.Type).Distinct().ToList();
                if (kinds.Count == 1 && kinds[0] is ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face)
                    kind = kinds[0];
            }
            if (!TaggedIn(origin, tag, kind, out var found, out var error))
                throw Failures.Failed([error]);
            var set = new HashSet<Shape>(found, ShapeComparer.Same);
            return Keep(shapes, s => set.Contains(s.AsShape()));
        }

        /// <summary>
        /// The shapes grouped by a numeric key rounded to <paramref name="digits"/> decimal places, the groups in key
        /// order (where LINQ's <c>GroupBy</c> keeps them in the order met and compares keys exactly).
        /// </summary>
        public ShapeGroups<T, double> GroupByValue(Func<T, double> key, int digits = 6) => new(o => Math.Round(key(o), digits), shapes);

        /// <summary>
        /// The shapes grouped by a key, the groups in the order of <paramref name="comparer"/>, by default a key's own
        /// order, null first, and a sequence (an inertia matrix, say) element by element.
        /// </summary>
        public ShapeGroups<T, TKey> GroupByValue<TKey>(Func<T, TKey> key, IComparer<TKey>? comparer = null) => new(key, shapes, comparer);
    }

    // A selection keeps the list's origin
    private static IShape? OriginOf<T>(IEnumerable<T> shapes) where T : IShape => (shapes as ShapeList<T>)?.Origin;

    /// <summary>
    /// The sub-shapes of <paramref name="origin"/> carrying <paramref name="tag"/> (of <paramref name="kind"/>, if given), or
    /// the error saying why there are none: a kernel shape carries no tags, an object is asked (decision 3403).
    /// </summary>
    internal static bool TaggedIn(IShape origin, string tag, ShapeKind? kind, out ShapeList<Shape> found, out Diagnostic error)
    {
        if (origin is ModelShape model)
            return model.TryTagged(tag, kind, out found, out error);
        found = ShapeList<Shape>.Empty;
        error = Diagnostic.Error(ModelingDiagnostics.TagNotFound,
            $"The tag \"{tag}\" was asked of a kernel {TopoUtil.KindName(origin.AsShape()).ToLowerInvariant()}, which carries no tags: they are on "
            + "objects (a Part, Sketch or Curve). Select from the object, or apply the selector to it rather than to its Shape.").WithIds(tag);
        return false;
    }

    private static Func<T, Convexity> ConvexityKey<T>(IEnumerable<T> shapes) where T : IShape
    {
        var origin = OriginOf(shapes) ?? throw new InvalidOperationException(
            "this selection was not taken from a shape, so there is nothing to classify it against - select from the shape, or ask it: shape.ConvexityOf(edge)");
        return s => origin.ConvexityOfAny(s.AsShape(), origin.AsShape().TryAs(out Face f) && origin.AsShape().IsFace() ? f : null);
    }

    private static ShapeList<T> Keep<T>(IEnumerable<T> shapes, Func<T, bool> keep) where T : IShape =>
        new(Enumerable.Where(shapes, keep), OriginOf(shapes));

    private static ShapeList<T> Sorted<T>(IEnumerable<T> shapes, Func<T, double> key, bool descending) where T : IShape =>
        new(descending ? Enumerable.OrderByDescending(shapes, key) : Enumerable.OrderBy(shapes, key), OriginOf(shapes));

    private static ShapeList<T> SortedByKey<T>(IEnumerable<T> shapes, ShapeKey key, bool descending) where T : IShape => key switch
    {
        ShapeKey.Radius => Sorted(Keep(shapes, o => Measures.HasRadius(o.AsShape())), o => Measures.Radius(o.AsShape()), descending),
        ShapeKey.Length or ShapeKey.Distance or ShapeKey.Area or ShapeKey.Volume => Sorted(shapes, o => Measures.Of(o.AsShape(), key), descending),
        _ => throw new LayerArgumentOutOfRangeException(nameof(key)),
    };

    private static Func<T, double> AlongAxis<T>(Axis3D axis) where T : IShape
    {
        var axisAsLocation = Placement.FromFrame(Frame3D.At(axis.Origin, zDirection: axis.Direction)).Inverted();
        return o => (axisAsLocation * Placement.At(o.Center())).Origin.Z;
    }

    private static Func<T, double> AlongPath<T>(IShape1D path, string verb) where T : IShape
    {
        if (path is null)
            throw new LayerArgumentNullException(nameof(path));
        if (path.IsEmpty)
            throw new LayerArgumentException($"Can't {verb} along an empty path.", nameof(path));
        return o => path.ParameterAtPoint(path.ClosestPoints(o.Center()).OnThis);
    }

    // A radius only some shapes have; any other measure of a shape that lacks it throws, as build123d's does
    // The tolerance a measure is compared within: the one given, or the query rule's for the value compared (decision 97807)
    private static double Within(double? tolerance, double value) => tolerance ?? ToleranceSizes.Query(Math.Abs(value));

    private static bool HasValue(Shape o, ShapeKey key, double value, double? given)
    {
        double tolerance = Within(given, value);
        return key == ShapeKey.Radius
            ? Measures.RadiusOrNull(o) is { } r && Math.Abs(r - value) <= tolerance
            : Math.Abs(Measures.Of(o, key) - value) <= tolerance;
    }

    private static bool HasValue<TValue>(TValue measured, TValue value, double? tolerance) =>
        measured is not null &&
        (AsDouble(measured) is { } m && AsDouble(value) is { } v
            ? Math.Abs(m - v) <= Within(tolerance, v)
            : EqualityComparer<TValue>.Default.Equals(measured, value));

    private static double? AsDouble(object? x) => x switch
    {
        double d => d,
        float f => f,
        int i => i,
        long l => l,
        _ => null,
    };

    private static bool IsParallelTo(Shape shape, Axis3D axis, double tolerance)
    {
        Axis3D shapeAxis;
        if (shape.IsFace() && shape.TryAs(out Face face) && face.IsPlanarSurface())
        {
            var (u0, _, v0, _) = face.ParameterRange();
            shapeAxis = Axis3D.Through(shape.Center(), face.NormalAtParameters(u0, v0));
        }
        else if (shape.IsEdge() && shape.TryAs(out Edge edge) && shape.GeometryKind == GeometryKind.Line)
        {
            var curve = edge.AsCurve();
            var d = curve.Derivatives(curve.Range.Minimum, 1);
            var dir = new Direction3D(d.FirstDerivative);
            shapeAxis = Axis3D.Through(d.Point, dir);
        }
        else
            return false;
        return axis.IsParallel(shapeAxis, Angle.FromDegrees(tolerance));
    }

    // The parallel tests' angle, null for 1e-5°: zero or more, else ArgumentOutOfRangeException (it selected nothing)
    private static Angle CheckedAngle(Angle? tolerance) =>
        tolerance is not { } angle ? Angle.FromDegrees(1e-5)
        : angle.Radians >= 0 ? angle
        : throw new LayerArgumentOutOfRangeException(nameof(tolerance), angle, "An angular tolerance is an angle, zero or more.");

    // ParallelTo(frame)'s test, its tolerances checked once
    // The distance given, or each shape's own by the query rule (decision 97807)
    private static Func<Shape, bool> PlaneTest(Frame3D frame, Angle? tolerance, double? planarTolerance)
    {
        var angle = CheckedAngle(tolerance);
        double? distance = planarTolerance is { } given ? PointExtensions.NearDistance(given, nameof(planarTolerance)) : null;
        var planeAxis = Axis3D.Through(frame.Origin, frame.ZDirection);
        return shape => IsParallelTo(shape, frame, planeAxis, angle, distance ?? ToleranceSizes.Query(shape));
    }

    private static bool IsParallelTo(Shape shape, Frame3D plane, Axis3D planeAxis, Angle tolerance, double planarTolerance)
    {
        if (shape.IsDefault)
            return false;
        switch (shape.Type)
        {
            case ShapeKind.Face when ((Face)shape).IsPlanarSurface():
            {
                var face = (Face)shape;
                var (u0, _, v0, _) = face.ParameterRange();
                return planeAxis.IsParallel(Axis3D.Through(shape.Center(), face.NormalAtParameters(u0, v0)), tolerance);
            }
            case ShapeKind.Wire:
                return shape.Edges().All(e => IsParallelTo(e, plane, planeAxis, tolerance, planarTolerance));
            case ShapeKind.Edge:
            {
                var edge = (Edge)shape;
                if (!edge.TryGetLocalCurve(out var curve, out var range, out var placement))
                    return false;
                // The plane's normal in the curve's own coordinates
                var normal = (placement.Inverted() * plane).ZDirection;
                return IsParallelTo(curve, range, normal, tolerance, planarTolerance);
            }
            default:
                return false;
        }
    }

    // Points along a curve that ParallelTo(frame) fits a plane to: 25, the ends and 23 between
    private const int PlaneSamples = 24;

    /// <summary>
    /// Whether a curve on <paramref name="range"/> lies in a plane, to within <paramref name="planarTolerance"/>, whose
    /// normal is within <paramref name="tolerance"/> of <paramref name="normal"/> (either way); a straight curve, whether
    /// its direction is within the angle of the plane normal to <paramref name="normal"/> (decision 3100). The planes
    /// that can qualify are tried in turn, the kernel's <c>IsPlanar</c> checking the curve lies in each (a conic exactly,
    /// a spline by its poles): the frame's own plane; a conic's plane, by its axis; the plane fitted to points along the
    /// curve, as OCCT's <c>ShapeAnalysis_Curve::IsPlanar</c> fits one; and the plane whose normal is the frame's turned
    /// toward the fitted one by as much of the angle as it takes, the nearest the fitted plane within the angle.
    /// </summary>
    private static bool IsParallelTo(Curve3D curve, Interval range, Direction3D normal, Angle tolerance, double planarTolerance)
    {
        if (curve.Kind == CurveKind.Line)
            return new Direction3D(curve.Derivative(range.Minimum, 1)).IsNormal(normal, tolerance);

        // The frame's own plane: every curve within the distance of a plane parallel to it
        if (curve.IsPlanar(normal, planarTolerance))
            return true;

        // A conic lies in its plane exactly, its axis the plane's normal (points along a short arc are too nearly
        // collinear to fit it)
        var basis = curve;
        while (basis is TrimmedCurve3D trimmed)
            basis = trimmed.BasisCurve;
        if (basis is ConicCurve3D conic)
            return conic.Axis.Direction.IsParallel(normal, tolerance);

        var points = new Point3D[PlaneSamples + 1];
        for (int i = 0; i <= PlaneSamples; i++)
            points[i] = curve.Evaluate(range.Minimum + range.Length * i / PlaneSamples);
        var center = new Vector3D(0, 0, 0);
        foreach (var p in points)
            center += p.ToVector();
        var c = (center / points.Length).ToPoint();

        // OCCT's plane of points: the cross products of the points about their center, summed with one sense
        var sum = (points[^1] - c).Cross(points[0] - c);
        double reach = 0;
        for (int i = 0; i < points.Length - 1; i++)
        {
            var delta = (points[i] - c).Cross(points[i + 1] - c);
            sum += sum.Dot(delta) < 0 ? -delta : delta;
            reach = Math.Max(reach, (points[i] - c).MagnitudeSquared);
        }
        reach = Math.Max(reach, (points[^1] - c).MagnitudeSquared);
        if (reach == 0)
            return false;   // a point, no direction

        if (sum.Magnitude > 1e-9 * reach)
        {
            var own = new Direction3D(sum);
            if (own.IsParallel(normal, tolerance) && curve.IsPlanar(own, planarTolerance))
                return true;
            // The fitted plane tilts by about the curve's lift over its size: the normal nearest it within the angle
            return Toward(normal, own, tolerance) is { } nearest && curve.IsPlanar(nearest, planarTolerance);
        }

        // Straight: its direction within the angle of the plane, and the curve in the plane along it nearest the frame's
        var chord = points[^1] - points[0];
        if (chord.Magnitude == 0)
            return false;
        var along = new Direction3D(chord);
        if (!along.IsNormal(normal, tolerance))
            return false;
        var across = normal.ToVector() - along.ToVector() * along.Dot(normal.ToVector());
        return across.Magnitude > 1e-12 ? curve.IsPlanar(new Direction3D(across), planarTolerance) : curve.IsPlanar(null, planarTolerance);
    }

    // The normal turned toward another, the nearer sense of it, by at most the angle; null where they are parallel already
    private static Direction3D? Toward(Direction3D normal, Direction3D other, Angle tolerance)
    {
        var to = other.ToVector().Dot(normal.ToVector()) < 0 ? -other.ToVector() : other.ToVector();
        var across = to - normal.ToVector() * to.Dot(normal.ToVector());
        if (across.Magnitude < 1e-15)
            return null;
        double turn = Math.Min(tolerance.Radians, normal.AngleTo(new Direction3D(to)).Radians);
        return new Direction3D(normal.ToVector() * Math.Cos(turn) + across.Normalized() * Math.Sin(turn));
    }
}
