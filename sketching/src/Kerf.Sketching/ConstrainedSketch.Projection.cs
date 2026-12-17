using System.Globalization;
using Kerf.Modeling;
using Kerf.Sketching.Numerics;
using Kerf.Topology;

namespace Kerf.Sketching;

public static partial class SketchingDiagnostics
{
    /// <summary>
    /// Reference geometry whose projection degenerated (a warning, said by every solve of the sketch):
    /// <c>sketching.projection-degenerate</c>. A straight edge seen end-on is projected as a point, a circle or arc seen
    /// edge-on as a line; the issue names the entities.
    /// </summary>
    public static DiagnosticCode ProjectionDegenerate { get; } = new("sketching.projection-degenerate");
}

public sealed partial class ConstrainedSketch
{
    /// <summary>
    /// An empty sketch in the plane of a planar face, <c>Frame3D.Of(face, xDir)</c>: its origin at the face's center of mass,
    /// its normal the face's (outwards from a solid), its x axis the face's surface's own (or <paramref name="xDirection"/>).
    /// Project the face's edges, or any others, with <see cref="Project(string, Edge)"/> or <see cref="ProjectEdges"/>.
    /// </summary>
    /// <exception cref="ArgumentException">The face isn't planar.</exception>
    public static ConstrainedSketch OnFace(Face face, Vector3D? xDirection = null)
    {
        if (face.IsEmpty)
            throw new LayerArgumentException("The face is empty.", nameof(face));
        return new ConstrainedSketch(Frame3D.Of(face, xDirection));
    }

    /// <summary>
    /// A sketch with a point in space projected onto its plane, along the plane's normal, as reference geometry: a fixed
    /// point (<see cref="SketchEntity.IsReference"/>), which constraints refer to by its id and the solve never moves.
    /// </summary>
    public ConstrainedSketch Project(string id, Point3D point)
    {
        CheckNewId(id);
        var projected = Projection.Local(Frame, point);
        CheckFinite(projected, nameof(point));
        return WithEntity(new SketchPoint(id, projected).AsReference(null));
    }

    /// <summary>A sketch with a vertex projected onto its plane as a fixed point, as <see cref="Project(string, Point3D)"/>.</summary>
    public ConstrainedSketch Project(string id, Vertex vertex)
    {
        if (vertex.IsEmpty)
            throw new LayerArgumentException("The vertex is empty.", nameof(vertex));
        return Project(id, vertex.Point);
    }

    /// <summary>
    /// A sketch with an edge projected onto its plane, along the plane's normal, as reference geometry
    /// (<see cref="SketchEntity.IsReference"/>): fixed where it was projected, never moved by the solve, left out of
    /// <see cref="SketchSolution.Edges()"/>, and referred to by constraints as any entity is (its points
    /// <c>id.start</c>, <c>id.end</c>, <c>id.center</c>, <c>id.major</c>). A straight edge becomes a line, from its start to
    /// its end as the edge runs; a circular edge whose circle is parallel to the plane a circle (whole) or an arc
    /// (counter-clockwise, as every arc); a circular edge at an angle to the plane an ellipse or an elliptical arc, its major
    /// axis the circle's diameter along the line the two planes share, its minor radius r·|cos θ|; an elliptical edge the
    /// ellipse or elliptical arc it projects to. What degenerates is kept and said, by a
    /// <see cref="SketchingDiagnostics.ProjectionDegenerate"/> warning from each solve: a straight edge seen end-on becomes a point,
    /// a circular or elliptical one seen edge-on the line it covers.
    /// </summary>
    /// <remarks>
    /// A circle is parallel when tilting it changes its projection by no more than <see cref="Tolerance"/> (r·(1 − cos θ)),
    /// and seen edge-on when its projection is no wider than that (r·|cos θ|); an ellipse likewise, by its major radius and
    /// its projection's minor radius. The projection is arithmetic on the edge's points, centre, radii and directions as
    /// Kerf.Modeling gives them, which may differ in the last bits between platforms (sketching/docs/determinism.md); the
    /// solve given the projected numbers is the same everywhere.
    /// </remarks>
    /// <exception cref="ArgumentException">The edge can't be held yet: a B-spline, a Bézier or another curve.</exception>
    public ConstrainedSketch Project(string id, Edge edge)
    {
        CheckNewId(id);
        if (edge.IsEmpty)
            throw new LayerArgumentException("The edge is empty.", nameof(edge));
        var (entity, degenerated) = Projection.Of(Frame, id, edge);
        foreach (int i in Enumerable.Range(0, entity.PointNames.Length))
            CheckFinite(entity.PointAt(i), nameof(edge));
        return WithEntity(entity.AsReference(degenerated));
    }

    /// <summary>
    /// A sketch with edges projected as <see cref="Project(string, Edge)"/> projects one, in the order given, with the ids
    /// <paramref name="prefix"/> followed by 0, 1, 2 and on: a face's boundary is <c>ProjectEdges("top", face.Edges())</c>.
    /// </summary>
    /// <exception cref="ArgumentException">An edge can't be held yet, or an id it would take is taken.</exception>
    public ConstrainedSketch ProjectEdges(string prefix, IEnumerable<Edge> edges)
    {
        LayerArgumentNullException.ThrowIfNull(prefix);
        LayerArgumentNullException.ThrowIfNull(edges);
        var sketch = this;
        int i = 0;
        foreach (var edge in edges)
            sketch = sketch.Project(prefix + (i++).ToString(CultureInfo.InvariantCulture), edge);
        return sketch;
    }

    /// <summary>
    /// A sketch with the entity <paramref name="id"/> made reference geometry, fixed where it is drawn, as projected
    /// geometry is (<see cref="SketchEntity.IsReference"/>). A projection's numbers, saved, make the same sketch again to the
    /// bit on any platform, where projecting again uses Kerf.Modeling's geometry, which may differ in the last bits
    /// (sketching/docs/determinism.md): <c>Line("edge", start, end).Reference("edge")</c> is the projected line.
    /// </summary>
    /// <exception cref="ArgumentException">No entity has that id, or it is a copy (<see cref="Translated"/> and its kin).</exception>
    public ConstrainedSketch Reference(string id)
    {
        var entity = ResolveEntity(id, nameof(id));
        if (entity.IsReference)
            return this;
        if (CopiedBy(id) is { } holder)
            throw new LayerArgumentException($"'{id}' is a copy, held by '{holder.Id}'; a copy can't also be fixed as reference geometry.", nameof(id));
        var reference = entity.AsReference(null);
        return new(Frame, Entities.Replace(entity, reference), Constraints, _entityById.SetItem(id, reference), _constraintById, tags: _tags, derived: _derived);
    }

    private static void CheckNotReference(SketchEntity entity, string parameter)
    {
        if (entity.IsReference)
            throw new LayerArgumentException($"'{entity.Id}' is projected geometry, which doesn't move; remove it and project it again.", parameter);
    }

    /// <summary>
    /// Projecting points and edges onto a sketch's plane: only + − × ÷ and √ (and Kerf's own angles), each sum in a fixed
    /// order, on the numbers Kerf.Modeling gives (decision 2602).
    /// </summary>
    private static class Projection
    {
        // A point's local coordinates: (p − origin)·x and (p − origin)·y
        public static Point2D Local(Frame3D plane, Point3D p)
        {
            double dx = p.X - plane.Origin.X, dy = p.Y - plane.Origin.Y, dz = p.Z - plane.Origin.Z;
            var x = plane.XDirection;
            var y = plane.YDirection;
            return new Point2D(dx * x.X + dy * x.Y + dz * x.Z, dx * y.X + dy * y.Y + dz * y.Z);
        }

        public static (SketchEntity Entity, string? Degenerated) Of(Frame3D plane, string id, Edge edge)
        {
            var curve = edge.ToCurve();
            var range = curve.Range;
            if (curve.TryGetLine(out _))
            {
                bool forward = edge.IsForward;
                var start = Local(plane, curve.Evaluate(forward ? range.Minimum : range.Maximum));
                var end = Local(plane, curve.Evaluate(forward ? range.Maximum : range.Minimum));
                if (SketchEntity.Distance(start, end) <= Tolerance)
                    return (new SketchPoint(id, start), $"'{id}', a straight edge seen end-on, is a point");
                return (new SketchLine(id, start, end), null);
            }

            if (curve.TryGetCircle(out var circle))
                return Circle(plane, id, edge, curve, circle);

            if (curve.TryGetEllipse(out var ellipse))
                return Ellipse(plane, id, edge, curve, ellipse);

            string kind = curve.Kind switch
            {
                CurveKind.BSplineCurve => "a B-spline, which Kerf.Sketching can't hold yet",
                CurveKind.BezierCurve => "a Bézier curve, which Kerf.Sketching can't hold yet",
                _ => $"a curve of kind {curve.Kind}, which Kerf.Sketching can't hold",
            };
            throw new LayerArgumentException($"'{id}' can't be projected: the edge is {kind}; a straight, circular or elliptical edge can.", nameof(edge));
        }

        private static (SketchEntity, string?) Circle(Frame3D plane, string id, Edge edge, EdgeCurve curve, Circle3D circle)
        {
            var z = plane.ZDirection;
            var n = circle.Axis.Direction;
            double r = circle.Radius;
            double cos = n.X * z.X + n.Y * z.Y + n.Z * z.Z;
            double absCos = Math.Abs(cos);
            var center = circle.Origin;
            bool whole = edge.IsClosed;
            var range = curve.Range;
            var first = curve.Evaluate(range.Minimum);
            var last = curve.Evaluate(range.Maximum);

            if (r * (1 - absCos) <= Tolerance)
            {
                // Parallel: the same circle, its centre projected. Its parameter runs counter-clockwise about its axis, so
                // seen from a plane whose normal is opposite, the arc runs from its last point to its first
                var c = Local(plane, center);
                if (whole)
                    return (new SketchCircle(id, c, r), null);
                var (s, e) = cos > 0 ? (first, last) : (last, first);
                return (new SketchArc(id, c, Local(plane, s), Local(plane, e)), null);
            }

            var (ex, ey, ez) = Across(z, n);
            if (r * absCos <= Tolerance)
            {
                // Edge-on: the line the circle (or the arc) covers, along e = z × n, in the plane of both
                return EdgeOn(plane, id, whole, n, center, first, last, ex, ey, ez, r,
                              Offset(center, r, ex, ey, ez), Offset(center, -r, ex, ey, ez), whole ? "a circle" : "a circular arc");
            }

            // At an angle: an ellipse (unit 19D1), centred on the centre's projection, its major axis r along e = z × n,
            // which lies in both planes and so isn't foreshortened, and its minor radius r·|cos θ| (decision 2627)
            var major = Local(plane, Offset(center, r, ex, ey, ez));
            return (Elliptical(plane, id, whole, cos, Local(plane, center), major, r * absCos, first, last), null);
        }

        // An ellipse edge: parallel to the plane, itself; at an angle, the ellipse it projects to; edge-on, the line it
        // covers (decision 2627)
        private static (SketchEntity, string?) Ellipse(Frame3D plane, string id, Edge edge, EdgeCurve curve, Ellipse3D ellipse)
        {
            var z = plane.ZDirection;
            var n = ellipse.Axis.Direction;
            var xd = ellipse.Frame.XDirection;
            var yd = ellipse.Frame.YDirection;
            double big = ellipse.MajorRadius, small = ellipse.MinorRadius;
            double cos = n.X * z.X + n.Y * z.Y + n.Z * z.Z;
            double absCos = Math.Abs(cos);
            var center = ellipse.Origin;
            bool whole = edge.IsClosed;
            var range = curve.Range;
            var first = curve.Evaluate(range.Minimum);
            var last = curve.Evaluate(range.Maximum);
            var c = Local(plane, center);

            if (big * (1 - absCos) <= Tolerance)
            {
                // Parallel: the same ellipse, its centre and its major axis's end projected
                var end = Local(plane, Offset(center, big, xd.X, xd.Y, xd.Z));
                return (Elliptical(plane, id, whole, cos, c, end, small, first, last), null);
            }

            // Its conjugate semi-diameters projected, p = A·x and q = B·y in the plane's coordinates: the projection is the
            // ellipse c + cos t·p + sin t·q, whose semi-axes are the square roots of the eigenvalues of S = p·pᵀ + q·qᵀ
            var x = plane.XDirection;
            var y = plane.YDirection;
            double px = big * (xd.X * x.X + xd.Y * x.Y + xd.Z * x.Z), py = big * (xd.X * y.X + xd.Y * y.Y + xd.Z * y.Z);
            double qx = small * (yd.X * x.X + yd.Y * x.Y + yd.Z * x.Z), qy = small * (yd.X * y.X + yd.Y * y.Y + yd.Z * y.Z);
            double s11 = px * px + qx * qx, s12 = px * py + qx * qy, s22 = py * py + qy * qy;
            double half = (s11 - s22) / 2;
            double lambda = (s11 + s22) / 2 + Math.Sqrt(half * half + s12 * s12);
            double a = Math.Sqrt(lambda);
            double b = Math.Abs(px * qy - py * qx) / a;   // |det| = a·b: steadier than the smaller eigenvalue's root

            var (ex, ey, ez) = Across(z, n);
            if (b <= Tolerance)
            {
                // Edge-on: the line it covers, along e = z × n; its extremes along e are c ± (A·α·x + B·β·y)/L, with
                // α = A·(x·e), β = B·(y·e) and L = √(α² + β²) how far they are from the centre
                double alpha = big * (xd.X * ex + xd.Y * ey + xd.Z * ez), beta = small * (yd.X * ex + yd.Y * ey + yd.Z * ez);
                double extent = Math.Sqrt(alpha * alpha + beta * beta);
                double fx = (big * alpha * xd.X + small * beta * yd.X) / extent;
                double fy = (big * alpha * xd.Y + small * beta * yd.Y) / extent;
                double fz = (big * alpha * xd.Z + small * beta * yd.Z) / extent;
                return EdgeOn(plane, id, whole, n, center, first, last, ex, ey, ez, extent,
                              new Point3D(center.X + fx, center.Y + fy, center.Z + fz), new Point3D(center.X - fx, center.Y - fy, center.Z - fz),
                              whole ? "an ellipse" : "an elliptical arc");
            }

            // The major axis along the eigenvector of the larger eigenvalue, (λ − s22, s12) or (s12, λ − s11), whichever is
            // the longer; where both vanish the projection is a circle, and p's direction serves
            double ux = lambda - s22, uy = s12, wx = s12, wy = lambda - s11;
            if (wx * wx + wy * wy > ux * ux + uy * uy)
                (ux, uy) = (wx, wy);
            double u = Math.Sqrt(ux * ux + uy * uy);
            if (!(u > Tolerance * a))
                (ux, uy, u) = (px, py, Math.Sqrt(px * px + py * py));
            var major = new Point2D(c.X + a * ux / u, c.Y + a * uy / u);
            return (Elliptical(plane, id, whole, cos, c, major, b, first, last), null);
        }

        // An ellipse, or the arc of it between the projections of the edge's first and last points, counter-clockwise seen
        // from the plane's normal: from its last point to its first when the curve's axis is opposite the normal
        private static SketchEntity Elliptical(Frame3D plane, string id, bool whole, double cos, Point2D center, Point2D major, double minor,
                                               Point3D first, Point3D last)
        {
            if (whole)
                return new SketchEllipse(id, center, major, minor);
            var (s, e) = cos > 0 ? (first, last) : (last, first);
            return new SketchEllipseArc(id, center, major, minor, Local(plane, s), Local(plane, e));
        }

        // e = z × n, normalised: the direction a curve's plane and the sketch's share
        private static (double X, double Y, double Z) Across(Direction3D z, Direction3D n)
        {
            double ex = z.Y * n.Z - z.Z * n.Y, ey = z.Z * n.X - z.X * n.Z, ez = z.X * n.Y - z.Y * n.X;
            double length = Math.Sqrt(ex * ex + ey * ey + ez * ez);
            return (ex / length, ey / length, ez / length);
        }

        // A curve seen edge-on, its plane holding the normal: the line it covers along e, from lo to hi from its centre: a
        // whole curve from −extent to extent; an arc between its ends' projections, widened to an extreme it passes (plus,
        // at extent, or minus, at −extent)
        private static (SketchEntity, string?) EdgeOn(Frame3D plane, string id, bool whole, Direction3D n, Point3D center, Point3D first,
                                                      Point3D last, double ex, double ey, double ez, double extent, Point3D plus,
                                                      Point3D minus, string what)
        {
            double lo, hi;
            if (whole)
            {
                (lo, hi) = (-extent, extent);
            }
            else
            {
                double a = Along(first, center, ex, ey, ez), b = Along(last, center, ex, ey, ez);
                (lo, hi) = (Math.Min(a, b), Math.Max(a, b));
                double sweep = Turn(n, center, first, last);
                if (Turn(n, center, first, plus) <= sweep)
                    hi = extent;
                if (Turn(n, center, first, minus) <= sweep)
                    lo = -extent;
            }

            var start = Local(plane, Offset(center, lo, ex, ey, ez));
            var end = Local(plane, Offset(center, hi, ex, ey, ez));
            if (SketchEntity.Distance(start, end) <= Tolerance)
                return (new SketchPoint(id, start), $"'{id}', an arc seen edge-on and end-on, is a point");
            return (new SketchLine(id, start, end), $"'{id}', {what} seen edge-on, is the line it covers");
        }

        // (p − c)·e
        private static double Along(Point3D p, Point3D c, double ex, double ey, double ez) =>
            (p.X - c.X) * ex + (p.Y - c.Y) * ey + (p.Z - c.Z) * ez;

        private static Point3D Offset(Point3D c, double t, double ex, double ey, double ez) => new(c.X + t * ex, c.Y + t * ey, c.Z + t * ez);

        // The angle from a − c to b − c, counter-clockwise about n, in degrees in [0, 360)
        private static double Turn(Direction3D n, Point3D c, Point3D a, Point3D b)
        {
            double ux = a.X - c.X, uy = a.Y - c.Y, uz = a.Z - c.Z, vx = b.X - c.X, vy = b.Y - c.Y, vz = b.Z - c.Z;
            double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
            double angle = KerfAngles.Atan2Degrees(cx * n.X + cy * n.Y + cz * n.Z, ux * vx + uy * vy + uz * vz);
            return angle < 0 ? angle + 360.0 : angle;
        }
    }
}
