using System.Globalization;
using Kerf.Modeling;
using Kerf.Sketching.Numerics;
using Kerf.Topology;

namespace Kerf.Sketching;

public static partial class SketchCodes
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
    /// An empty sketch in the plane of a planar face, <c>new Plane(face, xDir)</c>: its origin at the face's centre of mass,
    /// its normal the face's (outwards from a solid), its x axis the face's surface's own (or <paramref name="xDir"/>).
    /// Project the face's edges, or any others, with <see cref="Project(string, Edge)"/> or <see cref="ProjectEdges"/>.
    /// </summary>
    /// <exception cref="ArgumentException">The face isn't planar.</exception>
    public static ConstrainedSketch OnFace(Face face, Vector3D? xDir = null)
    {
        if (face.IsEmpty)
            throw new ArgumentException("The face is empty.", nameof(face));
        return new ConstrainedSketch(new Plane(face, xDir));
    }

    /// <summary>
    /// A sketch with a point in space projected onto its plane, along the plane's normal, as reference geometry: a fixed
    /// point (<see cref="SketchEntity.IsReference"/>), which constraints refer to by its id and the solve never moves.
    /// </summary>
    public ConstrainedSketch Project(string id, Point3D point)
    {
        CheckNewId(id);
        var projected = Projection.Local(Plane, point);
        CheckFinite(projected, nameof(point));
        return WithEntity(new SketchPoint(id, projected).AsReference(null));
    }

    /// <summary>A sketch with a vertex projected onto its plane as a fixed point, as <see cref="Project(string, Point3D)"/>.</summary>
    public ConstrainedSketch Project(string id, Vertex vertex)
    {
        if (vertex.IsEmpty)
            throw new ArgumentException("The vertex is empty.", nameof(vertex));
        return Project(id, vertex.Point);
    }

    /// <summary>
    /// A sketch with an edge projected onto its plane, along the plane's normal, as reference geometry
    /// (<see cref="SketchEntity.IsReference"/>): fixed where it was projected, never moved by the solve, left out of
    /// <see cref="SketchSolution.Edges()"/>, and referred to by constraints as any entity is (its points
    /// <c>id.start</c>, <c>id.end</c>, <c>id.center</c>). A straight edge becomes a line, from its start to its end as the
    /// edge runs; a circular edge whose circle is parallel to the plane a circle (whole) or an arc (counter-clockwise, as
    /// every arc). What degenerates is kept and said, by a <see cref="SketchCodes.ProjectionDegenerate"/> warning from
    /// each solve: a straight edge seen end-on becomes a point, a circular one seen edge-on the line it covers.
    /// </summary>
    /// <remarks>
    /// A circle is parallel when tilting it changes its projection by no more than <see cref="Tolerance"/> (r·(1 − cos θ)),
    /// and seen edge-on when its projection is no wider than that (r·|cos θ|). The projection is arithmetic on the edge's
    /// points, centre and directions as Kerf.Modeling gives them, which may differ in the last bits between platforms
    /// (sketching/docs/determinism.md); the solve given the projected numbers is the same everywhere.
    /// </remarks>
    /// <exception cref="ArgumentException">
    /// The edge can't be held yet: a circle at an angle to the plane (it projects to an ellipse), an ellipse, a B-spline
    /// or another curve.
    /// </exception>
    public ConstrainedSketch Project(string id, Edge edge)
    {
        CheckNewId(id);
        if (edge.IsEmpty)
            throw new ArgumentException("The edge is empty.", nameof(edge));
        var (entity, degenerated) = Projection.Of(Plane, id, edge);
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
        ArgumentNullException.ThrowIfNull(prefix);
        ArgumentNullException.ThrowIfNull(edges);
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
    /// <exception cref="ArgumentException">No entity has that id.</exception>
    public ConstrainedSketch Reference(string id)
    {
        var entity = ResolveEntity(id, nameof(id));
        if (entity.IsReference)
            return this;
        var reference = entity.AsReference(null);
        return new(Plane, Entities.Replace(entity, reference), Constraints, _entityById.SetItem(id, reference), _constraintById);
    }

    private static void CheckNotReference(SketchEntity entity, string parameter)
    {
        if (entity.IsReference)
            throw new ArgumentException($"'{entity.Id}' is projected geometry, which doesn't move; remove it and project it again.", parameter);
    }

    /// <summary>
    /// Projecting points and edges onto a sketch's plane: only + − × ÷ and √ (and Kerf's own angles), each sum in a fixed
    /// order, on the numbers Kerf.Modeling gives (decision 32903).
    /// </summary>
    private static class Projection
    {
        // A point's local coordinates: (p − origin)·x and (p − origin)·y
        public static Point2D Local(Plane plane, Point3D p)
        {
            double dx = p.X - plane.Origin.X, dy = p.Y - plane.Origin.Y, dz = p.Z - plane.Origin.Z;
            var x = plane.XDir;
            var y = plane.YDir;
            return new Point2D(dx * x.X + dy * x.Y + dz * x.Z, dx * y.X + dy * y.Y + dz * y.Z);
        }

        public static (SketchEntity Entity, string? Degenerated) Of(Plane plane, string id, Edge edge)
        {
            var curve = edge.ToCurve();
            var range = curve.Range;
            if (curve.TryGetLine(out _))
            {
                bool forward = edge.IsForward;
                var start = Local(plane, curve.Evaluate(forward ? range.Min : range.Max));
                var end = Local(plane, curve.Evaluate(forward ? range.Max : range.Min));
                if (SketchEntity.Distance(start, end) <= Tolerance)
                    return (new SketchPoint(id, start), $"'{id}', a straight edge seen end-on, is a point");
                return (new SketchLine(id, start, end), null);
            }

            if (curve.TryGetCircle(out var circle))
                return Circle(plane, id, edge, curve, circle);

            string kind = curve.Kind switch
            {
                CurveKind.Ellipse => "an ellipse, which Kerf.Sketching can't hold yet",
                CurveKind.BSplineCurve => "a B-spline, which Kerf.Sketching can't hold yet",
                CurveKind.BezierCurve => "a Bézier curve, which Kerf.Sketching can't hold yet",
                _ => $"a curve of kind {curve.Kind}, which Kerf.Sketching can't hold",
            };
            throw new ArgumentException($"'{id}' can't be projected: the edge is {kind}; a straight or circular edge can.", nameof(edge));
        }

        private static (SketchEntity, string?) Circle(Plane plane, string id, Edge edge, EdgeCurve curve, Circle3D circle)
        {
            var z = plane.ZDir;
            var n = circle.Axis.Direction;
            double r = circle.Radius;
            double cos = n.X * z.X + n.Y * z.Y + n.Z * z.Z;
            double absCos = Math.Abs(cos);
            var center = circle.Location;
            bool whole = edge.IsClosed;
            var range = curve.Range;
            var first = curve.Evaluate(range.Min);
            var last = curve.Evaluate(range.Max);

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

            if (r * absCos <= Tolerance)
            {
                // Edge-on: the line the circle (or the arc) covers, along e = z × n, in the plane of both
                double ex = z.Y * n.Z - z.Z * n.Y, ey = z.Z * n.X - z.X * n.Z, ez = z.X * n.Y - z.Y * n.X;
                double length = Math.Sqrt(ex * ex + ey * ey + ez * ez);
                ex /= length;
                ey /= length;
                ez /= length;
                double lo, hi;
                if (whole)
                {
                    (lo, hi) = (-r, r);
                }
                else
                {
                    double a = Along(first, center, ex, ey, ez), b = Along(last, center, ex, ey, ez);
                    (lo, hi) = (Math.Min(a, b), Math.Max(a, b));
                    double sweep = Turn(n, center, first, last);
                    if (Turn(n, center, first, Offset(center, r, ex, ey, ez)) <= sweep)
                        hi = r;
                    if (Turn(n, center, first, Offset(center, -r, ex, ey, ez)) <= sweep)
                        lo = -r;
                }

                var start = Local(plane, Offset(center, lo, ex, ey, ez));
                var end = Local(plane, Offset(center, hi, ex, ey, ez));
                if (SketchEntity.Distance(start, end) <= Tolerance)
                    return (new SketchPoint(id, start), $"'{id}', an arc seen edge-on and end-on, is a point");
                return (new SketchLine(id, start, end), $"'{id}', a {(whole ? "circle" : "circular arc")} seen edge-on, is the line it covers");
            }

            // At an angle: an ellipse, of semi-axes r and r·|cos θ| (decision 32904: 19D1's ellipses are where it would go)
            double tilt = KerfAngles.Atan2Degrees(Math.Sqrt(Math.Max(0, 1 - cos * cos)), absCos);
            throw new ArgumentException(
                $"'{id}' can't be projected yet: its circle (radius {r.ToString("G6", CultureInfo.InvariantCulture)} mm) is at "
                + $"{tilt.ToString("G4", CultureInfo.InvariantCulture)}° to the sketch's plane, so it projects to an ellipse, which Kerf.Sketching "
                + "can't hold yet; a circle parallel to the plane, or seen edge-on, can be projected.", nameof(edge));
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
