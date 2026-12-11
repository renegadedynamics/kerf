using System.Globalization;
using Kerf.Booleans;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// Points fixed in space, derived from geometry and numbers: the points 3D curves, rails and sweep paths run through
/// (decisions 84001 and 84002). There is no solving: each is found from what it is given, and a failure where geometry
/// decides there is no such point. A vertex's point is <c>vertex.Point</c>, and a point by its coordinates in a frame
/// <c>frame.FromLocalCoordinates(new Point3D(x, y, z))</c>; the forms here are the others.
/// </summary>
public static partial class ReferencePoints
{
    /// <summary>
    /// The point at <paramref name="fraction"/> of the edge's arc length from its start, as the edge runs (a reversed edge
    /// from its other end; a closed one from its seam vertex): 0 its start, 1 its end. The length is found to 1e-9 of it.
    /// </summary>
    /// <exception cref="ArgumentException">The edge is empty, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public static Result<Point3D> Along(Edge edge, double fraction)
    {
        CheckFraction(fraction, nameof(fraction));
        var walk = Walk.Of(edge, nameof(edge));
        return Failures.Try(() => walk.At(fraction));
    }

    /// <summary>
    /// The point at <paramref name="fraction"/> of the wire's arc length from its start, as its edges run one after another
    /// (as <c>wire.Edges()</c> gives them, each the way it runs in the wire): 0 its start, 1 its end.
    /// </summary>
    /// <exception cref="ArgumentException">The wire is empty, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public static Result<Point3D> Along(Wire wire, double fraction)
    {
        CheckFraction(fraction, nameof(fraction));
        var walk = Walk.Of(wire, nameof(wire));
        return Failures.Try(() => walk.At(fraction));
    }

    /// <summary>
    /// The point at <paramref name="fraction"/> of the way along the edge from <paramref name="from"/> to
    /// <paramref name="to"/>, by arc length along the edge, not in a straight line. On an open edge it runs from
    /// <paramref name="from"/> towards <paramref name="to"/> whichever comes first (backwards if <paramref name="to"/> is
    /// nearer the start); on a closed one it runs the way the edge does, from <paramref name="from"/> on round to
    /// <paramref name="to"/>, across the seam if that is between them. The same point twice is that point.
    /// </summary>
    /// <returns>The point; or a failure, <see cref="ModelingDiagnostics.PointNotOnCurve"/>, where <paramref name="from"/> or
    /// <paramref name="to"/> is further from the edge than its tolerance or <see cref="Constants.Tolerance"/>.</returns>
    /// <exception cref="ArgumentException">The edge is empty, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public static Result<Point3D> Between(Edge edge, Point3D from, Point3D to, double fraction)
    {
        CheckFraction(fraction, nameof(fraction));
        var walk = Walk.Of(edge, nameof(edge));
        return Failures.Try(() => walk.At(walk.Between(from, to, fraction)));
    }

    /// <summary>
    /// The point at <paramref name="fraction"/> of the way along the wire from <paramref name="from"/> to
    /// <paramref name="to"/>, as for an edge (<see cref="Between(Edge, Point3D, Point3D, double)"/>), the wire running as
    /// <see cref="Along(Wire, double)"/> has it.
    /// </summary>
    /// <exception cref="ArgumentException">The wire is empty, or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public static Result<Point3D> Between(Wire wire, Point3D from, Point3D to, double fraction)
    {
        CheckFraction(fraction, nameof(fraction));
        var walk = Walk.Of(wire, nameof(wire));
        return Failures.Try(() => walk.At(walk.Between(from, to, fraction)));
    }

    /// <summary>
    /// The point of the face at (<paramref name="u"/>, <paramref name="v"/>): fractions of the face's parameter ranges, its
    /// surface's own u and v scaled so 0 and 1 are the ends of the face's box in them (as <c>face.PositionAt</c>). They are
    /// not fractions of length: on a sphere, v = 0.5 is the equator, but u = 0.25 a quarter turn round it whatever v is.
    /// Unlike <c>face.PositionAt</c>, the point is checked to be in the face as trimmed.
    /// </summary>
    /// <returns>The point; or a failure, <see cref="ModelingDiagnostics.PointOutsideFace"/>, where it is on the surface but
    /// outside the face (beyond its boundary, or in a hole; within <see cref="Constants.Tolerance"/> counts as in).</returns>
    /// <exception cref="ArgumentException">The face is empty, or <paramref name="u"/> or <paramref name="v"/> isn't from 0 to
    /// 1.</exception>
    public static Result<Point3D> OnFace(Face face, double u, double v)
    {
        CheckFraction(u, nameof(u));
        CheckFraction(v, nameof(v));
        if (face.IsDefault || face.IsEmpty)
            throw new ArgumentException("The face is empty.", nameof(face));
        return Failures.Try(() =>
        {
            var point = face.PositionAt(u, v);
            if (!InFace(face, point))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PointOutsideFace, string.Create(CultureInfo.InvariantCulture,
                        $"The point at ({u:G6}, {v:G6}) of the face's parameter box, {point.Describe()}, is outside the face: beyond its boundary, or in a hole."))
                    .WithShapes([face])]);
            return point;
        });
    }

    /// <summary>
    /// The point at <paramref name="radius"/> from the axis, <paramref name="angle"/> round it and <paramref name="along"/>
    /// it: origin + along·a + radius·(cos angle·x + sin angle·y), where a is the axis's direction, x is
    /// <paramref name="reference"/> made square to it, and y = a × x, so the angle turns right-handed about the axis.
    /// Quarter turns are exact (360° is 0°), and radius 0 is on the axis.
    /// </summary>
    /// <exception cref="ArgumentException">A value isn't finite; the radius is less than 0; or the reference has no length,
    /// or lies along the axis (within 1e-9 rad).</exception>
    public static Point3D Cylindrical(Axis3D axis, Vector3D reference, double radius, Angle angle, double along)
    {
        if (!double.IsFinite(radius) || radius < 0)
            throw new ArgumentException($"The radius must be finite and not less than 0, not {radius.ToString(CultureInfo.InvariantCulture)}.", nameof(radius));
        if (!double.IsFinite(along))
            throw new ArgumentException("The distance along the axis must be finite.", nameof(along));
        var (a, x, y) = Basis(axis, reference);
        var (cos, sin) = CosSin(angle, nameof(angle));
        return axis.Origin + a * along + (x * cos + y * sin) * radius;
    }

    /// <summary>
    /// The point at <paramref name="radius"/> from the axis's origin (the centre), <paramref name="azimuth"/> round the axis
    /// and <paramref name="elevation"/> above its equator: centre + radius·(cos e·(cos az·x + sin az·y) + sin e·a), with a, x
    /// and y as for <see cref="Cylindrical"/>. Elevation 90° is the pole along the axis, −90° the other, exactly.
    /// </summary>
    /// <exception cref="ArgumentException">A value isn't finite; the radius is less than 0; the elevation is outside −90° to
    /// 90°; or the reference has no length, or lies along the axis (within 1e-9 rad).</exception>
    public static Point3D Spherical(Axis3D axis, Vector3D reference, double radius, Angle azimuth, Angle elevation)
    {
        if (!double.IsFinite(radius) || radius < 0)
            throw new ArgumentException($"The radius must be finite and not less than 0, not {radius.ToString(CultureInfo.InvariantCulture)}.", nameof(radius));
        if (!double.IsFinite(elevation.Degrees) || elevation.Degrees is < -90 or > 90)
            throw new ArgumentException($"The elevation must be from -90° to 90°, not {elevation}.", nameof(elevation));
        var (a, x, y) = Basis(axis, reference);
        var (cosA, sinA) = CosSin(azimuth, nameof(azimuth));
        var (cosE, sinE) = CosSin(elevation, nameof(elevation));
        return axis.Origin + ((x * cosA + y * sinA) * cosE + a * sinE) * radius;
    }

    /// <summary>
    /// The one point where the edge crosses or touches the face (the face as trimmed; a touch is one point, and points
    /// within <see cref="Constants.Tolerance"/> are one). Where the edge lies in the face along a stretch, that stretch is
    /// no point: a line on a planar face is settled exactly, and otherwise every place the edge runs along the face's
    /// surface (its tangent within <see cref="Constants.AngularTolerance"/> of the surface) is examined until it is known
    /// to be a touch or a stretch, however short the stretch or narrow the face. Every place the edge comes within the
    /// tolerance of the face is shown to have been found: a bound on how fast the edge's distance from the face can change
    /// rules out the rest of it.
    /// </summary>
    /// <returns>The point; or a failure: <see cref="ModelingDiagnostics.IntersectionCount"/>, saying how many points there
    /// are (value <c>count</c>, those not on a stretch) and how many stretches the edge lies in the face along (value
    /// <c>stretches</c>); <see cref="ModelingDiagnostics.IntersectionUnsettled"/> where the edge runs along the face's
    /// surface somewhere and whether it lies in it there can't be settled, or where it can't be shown that every place they
    /// meet has been found; or <see cref="ModelingDiagnostics.IntersectionFailed"/> where the kernel couldn't intersect them.</returns>
    /// <exception cref="ArgumentException">The edge or face is empty.</exception>
    public static Result<Point3D> Intersection(Edge edge, Face face)
    {
        if (edge.IsDefault || edge.IsEmpty)
            throw new ArgumentException("The edge is empty.", nameof(edge));
        if (face.IsDefault || face.IsEmpty)
            throw new ArgumentException("The face is empty.", nameof(face));
        return Failures.Try(() =>
        {
            if (!edge.TryGetCurve(out var curve, out var range))
                throw new ArgumentException("The edge has no curve (it is degenerate).", nameof(edge));
            var (points, stretches) = edge.GeometryKind == GeometryKind.Line && face.TryGetPlane(out var plane)
                ? Meeting.LineOnPlane(edge, face, plane)
                : Meeting.Of(curve, range, edge, face);
            if (points.Count == 1 && stretches == 0)
                return points[0];
            string along = stretches == 0 ? ""
                : string.Create(CultureInfo.InvariantCulture, $" and lies in it along {stretches} stretch{(stretches == 1 ? "" : "es")}, which {(stretches == 1 ? "is" : "are")} no point");
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionCount, string.Create(CultureInfo.InvariantCulture,
                    $"The edge meets the face in {points.Count} point{(points.Count == 1 ? "" : "s")}{along}; one point was asked for."))
                .WithValue("count", points.Count).WithValue("stretches", stretches).WithShapes([edge, face])]);
        });
    }

    // Where an edge meets a face: the points apart from any stretch, and how many stretches it lies in the face along
    private static partial class Meeting
    {
        private static double SinAngular => Math.Sin(Constants.AngularTolerance.Radians);

        // A line and a planar face, exactly: two dot products say whether the line crosses the plane, misses it or lies in
        // it; lying in it, it is cut where the face's edges and vertices meet it, and each piece is in the face or not
        internal static (List<Point3D> Points, int Stretches) LineOnPlane(Edge line, Face face, Frame3D plane)
        {
            Point3D p0 = line.StartPoint(), p1 = line.EndPoint();
            Vector3D d = p1 - p0;
            double length = d.Magnitude;
            Vector3D n = (Vector3D)plane.ZDirection;
            Point3D o = plane.Origin;
            double along = d.Dot(n) / length;           // the sine of the line's angle to the plane
            double height = (p0 - o).Dot(n);            // the start's height above the plane
            if (Math.Abs(along) > SinAngular)
            {
                // Crossing the plane once: inside the line and the face, or nowhere
                double t = -height / d.Dot(n);
                if (t * length < -Constants.Tolerance || (t - 1) * length > Constants.Tolerance)
                    return ([], 0);
                var crossing = p0 + d * Math.Clamp(t, 0, 1);
                return InFace(face, crossing) ? ([crossing], 0) : ([], 0);
            }
            if (Math.Abs(height) > Constants.Tolerance || Math.Abs(height + along * length) > Constants.Tolerance)
                return ([], 0);   // parallel to the plane, off it
            // In the plane: cut at the face's boundary and vertices, then each piece in or out by its middle
            var cuts = new List<double> { 0, 1 };
            double T(Point3D q) => (q - p0).Dot(d) / (length * length);
            foreach (var boundary in face.Edges())
                foreach (var q in line.FindIntersections(boundary, Constants.Tolerance))
                    cuts.Add(Math.Clamp(T(q), 0, 1));
            foreach (var vertex in face.Vertices())
            {
                double t = T(vertex.Point);
                if (t >= 0 && t <= 1 && (p0 + d * t).DistanceTo(vertex.Point) <= Constants.Tolerance)
                    cuts.Add(t);
            }
            cuts.Sort();
            var at = new List<double>();
            foreach (double t in cuts)
                if (at.Count == 0 || (t - at[^1]) * length > Constants.Tolerance)
                    at.Add(t);
            if ((1 - at[^1]) * length <= Constants.Tolerance)
                at[^1] = 1;
            var inside = new bool[at.Count - 1];
            for (int i = 0; i + 1 < at.Count; i++)
                inside[i] = InFace(face, p0 + d * ((at[i] + at[i + 1]) / 2));
            int stretches = 0;
            for (int i = 0; i < inside.Length; i++)
                if (inside[i] && (i == 0 || !inside[i - 1]))
                    stretches++;
            var points = new List<Point3D>();
            for (int i = 0; i < at.Count; i++)
            {
                bool before = i > 0 && inside[i - 1];
                bool after = i < inside.Length && inside[i];
                var q = p0 + d * at[i];
                if (!before && !after && InFace(face, q))
                    points.Add(q);
            }
            return (points, stretches);
        }

        // Any edge and face: the kernel's points where the curve meets the surface, and the Boolean section's points and
        // coincident edges, each point where the curve runs along the surface settled as a touch or a stretch
        internal static (List<Point3D> Points, int Stretches) Of(Curve3D curve, Interval range, Edge edge, Face face)
        {
            var surface = face.AsSurface();
            var hits = curve.Intersect(surface);
            var section = BooleanOperations.Section([edge.AsShape()], [face.AsShape()]);
            bool sectioned = section.TryGetValue(out var built);
            if (!hits.IsSuccess && !sectioned)
                throw Failures.Expected(ModelingDiagnostics.IntersectionFailed,
                    "The kernel couldn't intersect the edge with the face (neither the curve with the surface nor the edges with the face), so where they meet isn't known.",
                    [.. hits.Diagnostics, .. section.Diagnostics], shapes: [edge, face]);

            var stretches = new List<(double A, double B)>();
            var candidates = new List<double>();
            double span = range.Maximum - range.Minimum;
            double slack = 1e-9 * Math.Max(1, span);
            double? InRange(double w)
            {
                if (curve.IsPeriodic)
                    w = range.Minimum + Numerics.FloorMod(w - range.Minimum, curve.Period);
                if (w >= range.Minimum - slack && w <= range.Maximum + slack)
                    return Math.Clamp(w, range.Minimum, range.Maximum);
                return curve.IsPeriodic && Math.Abs(w - range.Minimum - curve.Period) <= slack ? range.Maximum : null;
            }
            double? ParameterOf(Point3D q) =>
                curve.TryProjectNearest(q, out var c) && c.Distance <= Constants.Tolerance ? InRange(c.Parameter) : null;
            // A closed edge's runs go on round its seam
            double period = curve.IsPeriodic && Math.Abs(span - curve.Period) <= slack ? curve.Period : 0;

            // The kernel's hits, each brought onto the surface first: one it gives off the surface, which can't be
            // brought within the tolerance of it, is a crossing whose place isn't known, so the meeting isn't either
            if (hits.TryGetValue(out var found))
                foreach (var hit in found)
                    if (InRange(hit.CurveParameter) is { } w0)
                    {
                        if (OntoSurface(curve, range, surface, w0) is not { } w)
                            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionFailed, string.Create(CultureInfo.InvariantCulture,
                                    $"The kernel found the edge meeting the face's surface at {curve.Evaluate(w0).Describe()}, but the edge is off the surface there and can't be brought onto it within the tolerance, so where they meet isn't known."))
                                .WithShapes([edge, face])]);
                        if (InFace(face, curve.Evaluate(w)))
                            candidates.Add(w);
                    }
            if (sectioned)
            {
                foreach (var common in TopoUtil.Entities(built!.Shape, ShapeKind.Edge))
                {
                    var piece = common.As<Edge>();
                    if (piece.Length > Constants.Tolerance && ParameterOf(piece.StartPoint()) is { } a && ParameterOf(piece.EndPoint()) is { } b)
                        stretches.Add((Math.Min(a, b), Math.Max(a, b)));
                }
                foreach (var vertex in TopoUtil.Entities(built!.Shape, ShapeKind.Vertex))
                    if (ParameterOf(vertex.As<Vertex>().Point) is { } w)
                        candidates.Add(w);
            }
            // The distance's minima are settled whatever the curve's direction there: near a touch the curve can be
            // within the tolerance of the surface yet further from parallel to it than the angular tolerance
            var (starts, parallel) = Nearest(curve, range, surface, edge, face);
            var minima = starts.Select(w => InRange(w)).OfType<double>()
                .Where(w => InFace(face, curve.Evaluate(w))).ToHashSet();
            // A minimum at a crossing the kernel already gave, the curve not running along the surface there, is that
            // crossing: settling it would only find it again
            minima.RemoveWhere(m => !Grazes(curve, surface, m)
                && candidates.Any(c => curve.Evaluate(c).DistanceTo(curve.Evaluate(m)) <= Constants.Tolerance));
            candidates.AddRange(minima);

            // Each candidate where the curve runs along the surface: a touch, or a stretch. Candidates in a run near the
            // surface already settled are that run's, so the kernel's several hits along one flat touch are one point
            var points = new List<(double W, Point3D Point, bool Settled)>();
            var settled = new List<(double A, double B)>();
            var accounted = new List<(double A, double B)>(stretches);
            foreach (double candidate in candidates.Order())
            {
                double w = candidate;
                var point = curve.Evaluate(w);
                if (points.Any(p => p.Point.DistanceTo(point) <= Constants.Tolerance) || stretches.Any(s => Covers(curve, period, s, w))
                    || settled.Any(s => Within(period, s, w)))
                    continue;
                if (minima.Contains(candidate) || Grazes(curve, surface, w))
                {
                    var (kind, a, b, run, reach) = Settle(curve, range, period, surface, face, w);
                    settled.Add(run);
                    accounted.Add(reach);
                    // Points taken before in the run (crossings the kernel gave in the band round a touch) are its
                    points.RemoveAll(p => !p.Settled && Within(period, run, p.W));
                    switch (kind)
                    {
                        case Kind.Stretch:
                            stretches.Add((a, b));
                            continue;
                        case Kind.Unsettled:
                            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionUnsettled, string.Create(CultureInfo.InvariantCulture,
                                    $"The edge runs along the face's surface at {point.Describe()}, and whether it touches the face there or lies in it along a stretch can't be settled."))
                                .WithShapes([edge, face])]);
                    }
                    // A touch is where the curve comes nearest the surface, if that is in the face
                    if (InRange(a) is { } touch && InFace(face, curve.Evaluate(touch)))
                        (w, point) = (touch, curve.Evaluate(touch));
                    if (!points.Any(p => p.Point.DistanceTo(point) <= Constants.Tolerance))
                        points.Add((w, point, true));
                    continue;
                }
                points.Add((w, point, false));
            }
            // Then the proof that nothing else is missed, which settles what it finds
            Complete(curve, range, period, surface, face, edge, parallel, points, stretches, accounted);
            // Stretches that overlap are one; points on a stretch are part of it
            stretches.Sort();
            var merged = new List<(double A, double B)>();
            foreach (var s in stretches)
                if (merged.Count > 0 && curve.Evaluate(s.A).DistanceTo(curve.Evaluate(merged[^1].B)) <= Constants.Tolerance || merged.Count > 0 && s.A <= merged[^1].B)
                    merged[^1] = (merged[^1].A, Math.Max(merged[^1].B, s.B));
                else
                    merged.Add(s);
            return ([.. points.Where(p => !merged.Any(s => Covers(curve, period, s, p.W))).Select(p => p.Point)], merged.Count);
        }

        // A parameter near w where the curve is within the tolerance of the surface: w itself if it is, else Newton's steps
        // along the surface's normal; null where they don't come within it
        private static double? OntoSurface(Curve3D curve, Interval range, Surface surface, double w)
        {
            for (int i = 0; i < 30; i++)
            {
                var p = curve.Evaluate(w);
                if (!surface.TryProjectNearest(p, out var on))
                    return null;
                if (on.Distance <= Constants.Tolerance)
                    return w;
                var normal = surface.Derivative(on.U, on.V, 1, 0).Cross(surface.Derivative(on.U, on.V, 0, 1));
                double slope = curve.Derivative(w, 1).Dot(normal);
                if (normal.Magnitude <= 1e-12 || Math.Abs(slope) <= 1e-300)
                    return null;
                w = Math.Clamp(w - (p - on.Point).Dot(normal) / slope, range.Minimum, range.Maximum);
            }
            return null;
        }

        // Newton's steps from t on g(t) = C'(t) . n, n the surface's normal at the curve's nearest point, the slope of the
        // distance along the curve; g' by central differences a millionth of the run apart. NaN where a step can't be made
        private static double Refine(Curve3D curve, Surface surface, double t, double run)
        {
            double Slope(double x)
            {
                if (!surface.TryProjectNearest(curve.Evaluate(x), out var on))
                    return double.NaN;
                var normal = surface.Derivative(on.U, on.V, 1, 0).Cross(surface.Derivative(on.U, on.V, 0, 1));
                return normal.Magnitude <= 1e-300 ? double.NaN : curve.Derivative(x, 1).Dot(normal.Normalized());
            }
            double h = Math.Max(1e-6 * run, 1e-15 * Math.Max(1, Math.Abs(t)));
            for (int i = 0; i < 6; i++)
            {
                double g = Slope(t), slope = (Slope(t + h) - Slope(t - h)) / (2 * h);
                if (double.IsNaN(g) || double.IsNaN(slope) || slope == 0)
                    return double.NaN;
                double step = g / slope;
                t -= step;
                if (Math.Abs(step) <= 1e-16 * Math.Max(1, Math.Abs(t)))
                    break;
            }
            return t;
        }

        // Places to start where the curve may touch the surface without crossing it, which roots needn't find: the
        // kernel's local minima of the distance within the tolerance, each brought to its least by golden sections if it
        // is within ten times it; where the extrema can't be found, the local minima of the distance sampled at 1024
        // places along the part of the curve within the face's box, only as places to start. A distance that can't be
        // measured where a start is needed fails loudly
        private static (List<double> Starts, double? Parallel) Nearest(Curve3D curve, Interval range, Surface surface, Edge edge, Face face)
        {
            double Distance(double t) => surface.TryProjectNearest(curve.Evaluate(t), out var on) ? on.Distance : double.NaN;
            var starts = new List<double>();
            void Start(double t, double lo, double hi)
            {
                double best = t, least = Distance(t);
                const double golden = 0.6180339887498949;
                for (int i = 0; i < 100 && least > Constants.Tolerance && hi - lo > 1e-15 * Math.Max(1, Math.Abs(t)); i++)
                {
                    double x1 = hi - golden * (hi - lo), x2 = lo + golden * (hi - lo);
                    double d1 = Distance(x1), d2 = Distance(x2);
                    if (double.IsNaN(d1) || double.IsNaN(d2))
                        break;
                    if (d1 <= d2) hi = x2; else lo = x1;
                    foreach (var (x, d) in new[] { (x1, d1), (x2, d2) })
                        if (d < least)
                            (best, least) = (x, d);
                }
                if (double.IsNaN(least))
                    throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionFailed, string.Create(CultureInfo.InvariantCulture,
                            $"The edge's distance from the face's surface can't be measured near {curve.Evaluate(t).Describe()}, where it may touch it, so where they meet isn't known."))
                        .WithShapes([edge, face])]);
                if (least <= Constants.Tolerance)
                    starts.Add(best);
            }
            var (us, vs) = face.UVBounds().ValueOrFailure();
            var extrema = curve.Extrema(surface, range, us, vs);
            if (extrema.TryGetValue(out var found))
            {
                double reach = 1e-3 * (range.Maximum - range.Minimum);
                foreach (var e in found)
                {
                    // On a periodic curve the kernel may give the parameter a period away from the edge's range
                    double t = e.CurveParameter;
                    if (curve.IsPeriodic && (t < range.Minimum || t > range.Maximum))
                        t = range.Minimum + Numerics.FloorMod(t - range.Minimum, curve.Period);
                    if (e.Distance <= 10 * Constants.Tolerance && t >= range.Minimum && t <= range.Maximum)
                        Start(t, Math.Max(range.Minimum, t - reach), Math.Min(range.Maximum, t + reach));
                }
                return (starts, null);
            }
            // The curve keeps one distance from the surface, beyond the tolerance: no starts are needed
            double? parallel = extrema.Diagnostics.Select(d => d.TryGetValue("distance", out double x) ? x : (double?)null).FirstOrDefault(x => x is not null);
            if (parallel is > Constants.Tolerance)
                return (starts, parallel);
            // The extrema failed: sampled minima over the part of the curve within the face's box, grown by ten times
            // the tolerance (the whole curve where the box isn't known)
            bool known = face.AsShape().Bounds(false).TryGetValue(out var box);
            box = known ? box.Enlarged(10 * Constants.Tolerance) : box;
            bool InBox(Point3D q) => !known || box.Contains(q);
            const int n = 1024;
            var ts = new double[n + 1];
            var ds = new double[n + 1];
            for (int i = 0; i <= n; i++)
            {
                ts[i] = i == n ? range.Maximum : range.Minimum + (range.Maximum - range.Minimum) * i / n;
                ds[i] = InBox(curve.Evaluate(ts[i])) ? Distance(ts[i]) : double.PositiveInfinity;
                if (double.IsNaN(ds[i]))
                    throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.IntersectionFailed, string.Create(CultureInfo.InvariantCulture,
                            $"The edge's distance from the face's surface can't be measured at {curve.Evaluate(ts[i]).Describe()}, and the kernel couldn't find its extrema either, so where they meet isn't known."))
                        .WithShapes([edge, face])]);
            }
            for (int i = 0; i <= n; i++)
                if (ds[i] <= 10 * Constants.Tolerance && (i == 0 || ds[i] <= ds[i - 1]) && (i == n || ds[i] <= ds[i + 1]))
                    Start(ts[i], ts[Math.Max(i - 1, 0)], ts[Math.Min(i + 1, n)]);
            return (starts, parallel);
        }

        // Whether w is in [A, B], on a closed edge (period not 0) round its seam
        private static bool Within(double period, (double A, double B) run, double w) =>
            period > 0 ? run.A + Numerics.FloorMod(w - run.A, period) <= run.B : w >= run.A && w <= run.B;

        private static bool Covers(Curve3D curve, double period, (double A, double B) stretch, double w) =>
            Within(period, stretch, w)
            || curve.Evaluate(w).DistanceTo(curve.Evaluate(stretch.A)) <= Constants.Tolerance
            || curve.Evaluate(w).DistanceTo(curve.Evaluate(stretch.B)) <= Constants.Tolerance;

        // Whether the curve runs along the surface at w: its tangent within the angular tolerance of the surface's tangent
        // plane there. Where either has no direction (a cusp, a pole), it may, so it is examined
        private static bool Grazes(Curve3D curve, Surface surface, double w)
        {
            var tangent = curve.Derivative(w, 1);
            if (!surface.TryProjectNearest(curve.Evaluate(w), out var on))
                return true;
            var normal = surface.Derivative(on.U, on.V, 1, 0).Cross(surface.Derivative(on.U, on.V, 0, 1));
            if (tangent.Magnitude <= 1e-12 || normal.Magnitude <= 1e-12)
                return true;
            return Math.Abs(tangent.Normalized().Dot(normal.Normalized())) <= SinAngular;
        }

        private enum Kind { Point, Stretch, Unsettled }

        // A place the curve runs along the surface, settled. First the run of parameters round w where the curve is within
        // the tolerance of the surface, and in it the least distance, d, and where it is. Then, centred there, the run
        // where the distance is within d and the tolerance, then a hundredth of it, and so on down to a ten-thousandth of
        // a millionth, while that is at least a hundred times the coordinates' rounding; each run found by zooming in
        // until at least 16 samples lie in it. On a touch of order k the run shrinks by 100^(1/k) each time (a tenth on a
        // quadratic touch, about a half on one of the sixth order); lying in the surface, or along it within the
        // tolerance, it shrinks to the stretch itself. Shrunk to a half or less at every step, its runs nested round one
        // middle, it is a touch, at the middle of a run; kept to four fifths or more at the last step, a stretch, whose
        // part in the face round w is found the same way (none longer than a point, and it is a touch at the face's edge);
        // anything else, unsettled. The first run is returned too: other candidates in it are this one's.
        private static (Kind Kind, double A, double B, (double A, double B) Run, (double A, double B) Reach) Settle(Curve3D curve, Interval range, double period, Surface surface, Face face, double w)
        {
            // An open edge's runs stop at its ends; a closed one's go round its seam
            var (first, last) = period > 0 ? (w - period / 2, w + period / 2) : (range.Minimum, range.Maximum);
            double Distance(double t) => surface.TryProjectNearest(curve.Evaluate(t), out var on) ? on.Distance : double.NaN;
            var unsettled = (Kind.Unsettled, 0.0, 0.0, (w, w), (w, w));
            if (RunAround(curve, Distance, Constants.Tolerance, w, first, last) is not var (ws0, ds0, l0, r0))
                return unsettled;
            var run = (ws0[l0], ws0[r0]);
            // The run reaches to the samples either side of it, beyond the tolerance (or the edge's ends): the proof takes
            // all of that as this place's (decision 84001)
            var reach = (ws0[Math.Max(l0 - 1, 0)], ws0[Math.Min(r0 + 1, ws0.Length - 1)]);
            unsettled = (Kind.Unsettled, 0.0, 0.0, run, reach);
            // The least distance in the run: the least sample, then golden sections between its neighbours
            int m = l0;
            for (int i = l0; i <= r0; i++)
                if (ds0[i] < ds0[m])
                    m = i;
            double lo = ws0[Math.Max(m - 1, l0)], hi = ws0[Math.Min(m + 1, r0)], centre = ws0[m], least = Distance(centre);
            const double golden = 0.6180339887498949;
            for (int i = 0; i < 100 && hi - lo > 1e-15 * Math.Max(1, Math.Abs(centre)); i++)
            {
                double x1 = hi - golden * (hi - lo), x2 = lo + golden * (hi - lo);
                double d1 = Distance(x1), d2 = Distance(x2);
                if (double.IsNaN(d1) || double.IsNaN(d2))
                    return unsettled;
                if (d1 <= d2) hi = x2; else lo = x1;
                foreach (var (x, d) in new[] { (x1, d1), (x2, d2) })
                    if (d < least)
                        (centre, least) = (x, d);
            }
            if (double.IsNaN(least))
                return unsettled;

            // The coordinates' rounding: 2.2e-16 of the largest coordinate at the run's samples and the curve's ends
            double size = 0;
            foreach (var q in ws0.Select(curve.Evaluate).Append(curve.Evaluate(range.Minimum)).Append(curve.Evaluate(range.Maximum)))
                size = Math.Max(size, Math.Max(Math.Abs(q.X), Math.Max(Math.Abs(q.Y), Math.Abs(q.Z))));
            double rounding = 2.2e-16 * size;
            var runs = new List<(double Margin, double Limit, double[] Ws, double[] Ds, int L, int R)>();
            double a = ws0[Math.Max(l0 - 1, 0)], b = ws0[Math.Min(r0 + 1, ws0.Length - 1)];
            for (double margin = Constants.Tolerance; margin >= 100 * rounding && runs.Count < 5; margin /= 100)
            {
                double limit = least + margin;
                if (RunAround(curve, Distance, limit, centre, a, b, Math.Max(1e-3 * margin, 1e3 * rounding)) is not var (ws, ds, l, r))
                    return unsettled;
                runs.Add((margin, limit, ws, ds, l, r));
                (a, b) = (ws[Math.Max(l - 1, 0)], ws[Math.Min(r + 1, ws.Length - 1)]);
            }
            if (runs.Count < 2)
                return unsettled;
            double Length(int i) => runs[i].Ws[runs[i].R] - runs[i].Ws[runs[i].L];
            double Kept(int i) => Length(i - 1) <= 0 ? 0 : Length(i) / Length(i - 1);
            var (coreA, coreB) = (runs[^1].Ws[runs[^1].L], runs[^1].Ws[runs[^1].R]);
            // A touch shrinks at every step, and its runs are nested round one middle: where the curve wanders within the
            // tolerance (a long, flat touch whose evaluation rounds at that size), a deeper run is round some other place
            // At an open edge's end the runs are cut there, one-sided, and judged by how they shrink alone
            double Middle(int i) => (runs[i].Ws[runs[i].R] + runs[i].Ws[runs[i].L]) / 2;
            bool cut = runs.Any(x => x.Ws[x.L] <= first || x.Ws[x.R] >= last);
            if (Enumerable.Range(1, runs.Count - 1).All(i => Kept(i) <= 0.5)
                && (cut || Enumerable.Range(1, runs.Count - 1).All(i => Math.Abs(Middle(i) - Middle(i - 1)) <= 0.25 * Length(i - 1))))
            {
                // The touch: the middle of a run, each end found by halving where the distance passes its limit; the
                // deepest run whose margin is ten thousand times the rounding, so that rounding moves its ends little
                var (_, limit, ws, ds, l, r) = runs.LastOrDefault(x => x.Margin >= 1e4 * rounding, runs[0]);
                double End(int inside, int outside)
                {
                    if (outside < 0 || outside >= ws.Length || ds[outside] <= limit)
                        return ws[inside];
                    double i = ws[inside], o = ws[outside];
                    for (int n = 0; n < 60; n++)
                    {
                        double mid = (i + o) / 2, d = Distance(mid);
                        if (d <= limit) i = mid; else o = mid;
                    }
                    return (i + o) / 2;
                }
                double touch = cut ? centre : (End(l, l - 1) + End(r, r + 1)) / 2;
                // Then Newton's steps where the distance's slope along the curve, C'(t) . n, is nought: well-conditioned
                // on a simple touch, where the middle is fixed by where a quadratic passes a limit and is off by about the
                // root of the rounding times the radius; kept only inside the deepest run, the distance no larger than the
                // rounding allows (sixteen times it: both distances are rounding there)
                var deepest = runs[^1];
                double refined = Refine(curve, surface, touch, deepest.Ws[deepest.R] - deepest.Ws[deepest.L]);
                if (refined >= deepest.Ws[deepest.L] && refined <= deepest.Ws[deepest.R] && refined >= first && refined <= last
                    && Distance(refined) <= Distance(touch) + 16 * rounding)
                    touch = refined;
                return (Kind.Point, touch, touch, run, reach);
            }
            double kept = Kept(runs.Count - 1);
            if (kept < 0.8)
                return unsettled;
            double Outside(double t) => InFace(face, curve.Evaluate(t)) ? 0 : 1;
            if (RunAround(curve, Outside, 0.5, w, coreA, coreB) is not var (fs, _, fl, fr))
                return unsettled;
            return fr - fl < 16 ? (Kind.Point, w, w, run, reach) : (Kind.Stretch, fs[fl], fs[fr], run, reach);
        }

        // The samples of [a, b] and the run of them round w where measure is at most limit (w's own counting as in), zoomed
        // in on the run until it has at least 16 samples or they are floor apart (a thousandth of the tolerance by
        // default); null where a measure can't be made
        private static (double[] W, double[] M, int L, int R)? RunAround(Curve3D curve, Func<double, double> measure, double limit, double w, double a, double b, double floor = 1e-3 * Constants.Tolerance)
        {
            const int n = 256;
            for (int round = 0; round < 40; round++)
            {
                var ws = new double[n + 1];
                var ms = new double[n + 1];
                int k = 0;
                for (int i = 0; i <= n; i++)
                {
                    ws[i] = i == n ? b : a + (b - a) * i / n;
                    ms[i] = measure(ws[i]);
                    if (double.IsNaN(ms[i]))
                        return null;
                    if (Math.Abs(ws[i] - w) < Math.Abs(ws[k] - w))
                        k = i;
                }
                ms[k] = Math.Min(ms[k], limit);
                int l = k, r = k;
                while (l > 0 && ms[l - 1] <= limit)
                    l--;
                while (r < n && ms[r + 1] <= limit)
                    r++;
                double step = curve.Evaluate(ws[Math.Min(k + 1, n)]).DistanceTo(curve.Evaluate(ws[Math.Max(k - 1, 0)])) / 2;
                if (r - l >= 16 || step <= floor)
                    return (ws, ms, l, r);
                (a, b) = (ws[Math.Max(l - 1, 0)], ws[Math.Min(r + 1, n)]);
            }
            return null;
        }
    }

    // Whether a point is on the face, its boundary included, within the tolerance: by its distance from the face. The kernel's
    // point classifier (TopoUtil.PointOnFace) takes a point a billionth off a cylindrical face as off it whatever the
    // tolerance asked, which lost touches that the extrema found (review 3)
    private static bool InFace(Face face, Point3D point) => face.DistanceTo(point) <= Constants.Tolerance;

    internal static void CheckFraction(double fraction, string name)
    {
        if (!(fraction >= 0 && fraction <= 1))
            throw new ArgumentException($"A fraction is from 0 to 1, not {fraction.ToString(CultureInfo.InvariantCulture)}.", name);
    }

    // The axis's direction, the reference made square to it, and the third direction of a right-handed frame
    private static (Vector3D A, Vector3D X, Vector3D Y) Basis(Axis3D axis, Vector3D reference)
    {
        double length = reference.Magnitude;
        if (!(length > 0) || !double.IsFinite(length))
            throw new ArgumentException("The reference direction must have a finite length more than 0.", nameof(reference));
        Vector3D a = axis.Direction;
        var x = reference - a * a.Dot(reference);
        if (!(x.Magnitude > 1e-9 * length))
            throw new ArgumentException("The reference direction lies along the axis, so it says no direction round it.", nameof(reference));
        x = x.Normalized();
        return (a, x, a.Cross(x));
    }

    // Cosine and sine, exact at quarter turns, so a point a whole or quarter turn round lies exactly where it should
    internal static (double Cos, double Sin) CosSin(Angle angle, string name)
    {
        double degrees = angle.Degrees;
        if (!double.IsFinite(degrees))
            throw new ArgumentException("The angle must be finite.", name);
        double turn = degrees - 360 * Math.Floor(degrees / 360);
        return turn switch
        {
            0 or 360 => (1, 0),
            90 => (0, 1),
            180 => (-1, 0),
            270 => (0, -1),
            _ => (Math.Cos(angle.Radians), Math.Sin(angle.Radians)),
        };
    }

    /// <summary>
    /// A curve walked by arc length: an edge as it runs, or a wire's edges one after another as they run in it (decision
    /// 84001). Positions on it are fractions of its whole length.
    /// </summary>
    internal sealed class Walk
    {
        private readonly Edge[] _edges;
        private readonly double[] _lengths;
        private readonly double _total;

        private Walk(Edge[] edges, bool closed)
        {
            _edges = edges;
            _lengths = [.. edges.Select(e => e.Length)];
            _total = _lengths.Sum();
            IsClosed = closed;
        }

        internal bool IsClosed { get; }

        internal static Walk Of(Edge edge, string name)
        {
            if (edge.IsDefault || edge.IsEmpty)
                throw new ArgumentException("The edge is empty.", name);
            return new Walk([edge], edge.IsClosed);
        }

        internal static Walk Of(Wire wire, string name)
        {
            if (wire.IsDefault || wire.IsEmpty)
                throw new ArgumentException("The wire is empty.", name);
            var edges = wire.Edges().ToArray();
            if (edges.Length == 0)
                throw new ArgumentException("The wire has no edges.", name);
            return new Walk(edges, wire.IsClosed);
        }

        /// <summary>The point at a fraction of the whole length.</summary>
        internal Point3D At(double fraction)
        {
            if (_edges.Length == 1)
                return PointOf(_edges[0], fraction);
            double distance = fraction * _total;
            double before = 0;
            for (int i = 0; i < _edges.Length; i++)
            {
                if (_lengths[i] <= 0)
                    continue;
                if (distance <= before + _lengths[i] || i == _edges.Length - 1)
                    return PointOf(_edges[i], Math.Clamp((distance - before) / _lengths[i], 0, 1));
                before += _lengths[i];
            }
            return _edges[^1].EndPoint();
        }

        // The point at a fraction of an edge's length, its ends exactly: the kernel's arc-length inverse settles to 1e-9, so
        // PositionAt(1) on a full ellipse can miss the end by 1e-10 of the length
        internal static Point3D PointOf(Edge edge, double fraction) =>
            fraction <= 0 ? edge.StartPoint() : fraction >= 1 ? edge.EndPoint() : edge.PositionAt(fraction);

        /// <summary>The fraction of the whole length at <paramref name="fraction"/> of the way from one point on it to another.</summary>
        internal double Between(Point3D from, Point3D to, double fraction)
        {
            double a = FractionOf(from, 0), b = FractionOf(to, 1);
            if (!IsClosed)
                return a + fraction * (b - a);
            double span = b - a;
            span -= Math.Floor(span);
            double g = a + fraction * span;
            return g >= 1 ? g - 1 : g;
        }

        /// <summary>The fraction of the whole length at a point on the curve.</summary>
        internal double FractionOf(Point3D point, int which)
        {
            int best = -1;
            double nearest = double.MaxValue;
            for (int i = 0; i < _edges.Length; i++)
            {
                double d = _edges[i].DistanceTo(point);
                if (d < nearest)
                    (nearest, best) = (d, i);
            }
            double allowed = Math.Max(Constants.Tolerance, _edges[best].Tolerance);
            if (!(nearest <= allowed))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PointNotOnCurve, string.Create(CultureInfo.InvariantCulture,
                        $"The {(which switch { 0 => "first point", 1 => "second point", _ => "point" })}, {point.Describe()}, is {nearest:G6} from the curve; it must be on it (within {allowed:G3})."))
                    .WithValue("distance", nearest).WithValue("which", Math.Max(which, 0)).WithShapes([.. _edges])]);
            double before = 0;
            for (int i = 0; i < best; i++)
                before += _lengths[i];
            return (before + EdgeFraction(_edges[best], point) * _lengths[best]) / _total;
        }

        // The fraction of an edge's length, as it runs, at a point on it: at a vertex its own parameter, else the nearest
        // point of its curve (not ParamAtPoint, whose search rounds to six digits)
        internal static double EdgeFraction(Edge edge, Point3D point)
        {
            var curve = edge.AsCurve();
            var (min, max) = (curve.Range.Minimum, curve.Range.Maximum);
            double u;
            // A closed edge's seam is its start: 0
            if (edge.StartPoint().DistanceTo(point) <= Constants.Tolerance)
                return 0;
            if (edge.EndPoint().DistanceTo(point) <= Constants.Tolerance)
                return 1;
            if (!edge.TryGetCurve(out var placed, out _) || !placed.TryProjectNearest(point, out var nearest))
                throw Failures.Expected(DiagnosticCode.NotConverged, "The point couldn't be projected onto the edge's curve.", shapes: edge);
            u = nearest.Parameter;
            if (curve.IsPeriodic)
                u = min + Numerics.FloorMod(u - min, curve.Period);
            u = Math.Clamp(u, min, max);
            double s = curve.LengthBetween(min, u) / curve.Length;
            return edge.IsForward ? s : 1 - s;
        }
    }
}
