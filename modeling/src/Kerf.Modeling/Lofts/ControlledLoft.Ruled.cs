namespace Kerf.Modeling;

// A Straight loft's faces and edges as the plain geometry they are (decision 3377): a ruled face between two lines in a
// plane is that plane, one between two arcs of coaxial circles a cone (or cylinder); its sections' lines and arcs stay
// lines and arcs, and its edges along the loft are lines. 0.11's loft (the kernel's ruled Sweeps.Loft) made them so; the
// one loft (decision 3309) made every face a B-spline and every edge a B-spline curve of the same shape.
internal static partial class ControlledLoft
{
    /// <summary>
    /// A lateral face's elementary surface (decision 3377), its parameters at a point on it, and which kind it is. Its
    /// normal points the way the B-spline face's does (S_u × S_v), so the face's loop runs anticlockwise in its parameters
    /// as it does in the B-spline's. A cone's or cylinder's u is kept within half a turn of the face's middle (a face of a
    /// conic spans at most half a turn: the breakpoints cut wider arcs).
    /// </summary>
    private sealed record RuledFace(Surface Surface, Func<Point3D, Point2D> UV, bool Planar, Vector3D Turning);

    /// <summary>
    /// The plane, cylinder or cone a ruled column's band lies on, or null: between two lines, the plane they lie in;
    /// between two arcs of coaxial circles in different planes, the cylinder (radii equal) or cone through them. The
    /// B-spline face is sampled on a 9 × 9 grid and every point must lie within <paramref name="tolerance"/> of the
    /// surface, so the face is the same point set either way (the rulings of a ruled face between two such arcs lie on
    /// the cone only where they join points at the same angle, as pairing by arc length or by parameter does).
    /// </summary>
    private static RuledFace? RuledFaceOf(Surface piece, double v0, double v1, Piece a, Piece b, double tolerance)
    {
        var middle = piece.Derivatives(0.5, 0.5 * (v0 + v1), 1);
        var normal = middle.DerivativeU.Cross(middle.DerivativeV);
        if (!(normal.Magnitude > 0))
            return null;
        RuledFace? made = null;
        Func<Point3D, double>? distance = null;
        if (a.Kind == PieceKind.Line && b.Kind == PieceKind.Line)
        {
            var z = normal.Normalized();
            var origin = middle.Point;
            var corner = piece.Evaluate(0, v0);
            var x = (corner - origin) - z * (corner - origin).Dot(z);
            if (!(x.Magnitude > 0))
                x = middle.DerivativeU - z * middle.DerivativeU.Dot(z);
            if (!(x.Magnitude > 0))
                return null;
            var frame = new CoordinateSystem(origin, z.ToDirection(), x.Normalized().ToDirection());
            var (ex, ey) = (new Vector3D(frame.XDirection), new Vector3D(frame.YDirection));
            made = new RuledFace(new PlaneSurface(frame), p => new Point2D((p - origin).Dot(ex), (p - origin).Dot(ey)), true, ex.Cross(ey));
            distance = p => Math.Abs((p - origin).Dot(z));
        }
        else if (a.Curve.Kind == CurveKind.Circle && b.Curve.Kind == CurveKind.Circle
                 && a.Curve.TryGetCircle(out var ca) && b.Curve.TryGetCircle(out var cb))
        {
            var axis = new Vector3D(ca.Axis.Direction);
            var (oa, ob) = (ca.Axis.Origin, cb.Axis.Origin);
            if (!(axis.Cross(new Vector3D(cb.Axis.Direction)).Magnitude <= 1e-9))
                return null;
            var h = (ob - oa).Dot(axis);
            // Coaxial, in different planes
            if (!((ob - oa - axis * h).Magnitude <= tolerance) || !(Math.Abs(h) > tolerance))
                return null;
            var z = h > 0 ? axis : -axis;
            var height = Math.Abs(h);
            var (ra, rb) = (ca.Radius, cb.Radius);
            // u's zero at the face's middle, so it runs continuously over the face
            var radial = middle.Point - oa - z * (middle.Point - oa).Dot(z);
            if (!(radial.Magnitude > tolerance))
                return null;
            var frame = new CoordinateSystem(oa, z.ToDirection(), radial.Normalized().ToDirection());
            // The B-spline's normal towards the axis (a hollow: a concave arc's face, or a hole's): u runs the other way round
            if (normal.Dot(radial) < 0)
                frame = frame.YReversed();
            var (ex, ey) = (new Vector3D(frame.XDirection), new Vector3D(frame.YDirection));
            double U(Point3D p) => Math.Atan2((p - oa).Dot(ey), (p - oa).Dot(ex));
            if (Math.Abs(rb - ra) <= tolerance)
            {
                made = new RuledFace(new CylindricalSurface(frame, ra), p => new Point2D(U(p), (p - oa).Dot(z)), false, ex.Cross(ey));
                distance = p =>
                {
                    var d = p - oa;
                    return Math.Abs((d - z * d.Dot(z)).Magnitude - ra);
                };
            }
            else
            {
                var angle = Math.Atan2(rb - ra, height);
                var (sin, cos) = (Math.Sin(angle), Math.Cos(angle));
                made = new RuledFace(new ConicalSurface(frame, Kerf.Geometry.Angle.FromRadians(angle), ra), p => new Point2D(U(p), (p - oa).Dot(z) / cos), false, ex.Cross(ey));
                distance = p =>
                {
                    var d = p - oa;
                    var along = d.Dot(z);
                    return Math.Abs((d - z * along).Magnitude - (ra + along * sin / cos)) * cos;
                };
            }
        }
        if (made is null || distance is null)
            return null;
        for (int i = 0; i <= 8; i++)
            for (int k = 0; k <= 8; k++)
                if (!(distance(piece.Evaluate(i / 8.0, v0 + (v1 - v0) * k / 8.0)) <= tolerance))
                    return null;
        return made;
    }

    /// <summary>
    /// A section's line or arc across a column as the curve it is (decision 3377), and the parameters the column runs
    /// over on it; null for other curves, or where the curve made from the edge doesn't give the edge's points at its
    /// parameters.
    /// </summary>
    private static Curve3D? OwnCurveOf(Piece piece, double ta, double tb, double tolerance)
    {
        Curve3D? curve = piece.Kind == PieceKind.Line && piece.Curve.TryGetLine(out var line) ? new LineCurve3D(line)
            : piece.Curve.Kind == CurveKind.Circle && piece.Curve.TryGetCircle(out var circle) ? new CircleCurve3D(circle)
            : null;
        if (curve is null)
            return null;
        for (int i = 0; i <= 4; i++)
        {
            var t = ta + (tb - ta) * i / 4;
            if (!(curve.Evaluate(t).DistanceTo(piece.At(t)) <= tolerance))
                return null;
        }
        return curve;
    }

    /// <summary>
    /// The curve of a section's line or arc on a ruled face's surface, at the curve's own parameter (decision 3377): a line
    /// in a plane's parameters; an arc at a constant v in a cone's or cylinder's, its u running with the arc's angle, one
    /// way or the other.
    /// </summary>
    private static Curve2D OwnCurveOn(RuledFace face, Curve3D curve, double t0)
    {
        var p0 = face.UV(curve.Evaluate(t0));
        if (curve is LineCurve3D line)
        {
            var d = face.UV(curve.Evaluate(t0) + new Vector3D(line.Line.Direction)) - p0;
            var direction = new Direction2D(d.X, d.Y);
            return new LineCurve2D(new Point2D(p0.X - t0 * direction.X, p0.Y - t0 * direction.Y), direction);
        }
        var circle = ((CircleCurve3D)curve).Circle;
        // u runs anticlockwise about X × Y of the surface's frame; the arc's angle about its own axis
        var s = new Vector3D(circle.Axis.Direction).Dot(face.Turning) > 0 ? 1.0 : -1.0;
        return new LineCurve2D(new Point2D(p0.X - s * t0, p0.Y), new Direction2D(s, 0));
    }

    /// <summary>
    /// A straight curve in parameters from one point to another over a range: the line through them where the range is as
    /// long as they are apart, as on a primitive's faces (decision 86402), else a degree-1 B-spline, as a line runs at unit
    /// speed. A segment ends where the face does, and moving a face's neighbor carries its edges on past there.
    /// </summary>
    private static Curve2D Segment2D(Point2D from, Point2D to, double t0, double t1)
    {
        var along = to - from;
        if (!(Math.Abs(along.Magnitude - (t1 - t0)) <= 1e-9 * Math.Max(1, 1e-3 * (t1 - t0))))
            return new BSplineCurve2D([from, to], [t0, t1], [2, 2], 1);
        var direction = new Direction2D(along.X, along.Y);
        return new LineCurve2D(new Point2D(from.X - t0 * direction.X, from.Y - t0 * direction.Y), direction);
    }
}
