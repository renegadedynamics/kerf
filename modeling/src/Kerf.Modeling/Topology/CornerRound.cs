namespace Kerf.Modeling;

/// <summary>
/// A sharp corner rounded at a constant radius from a line, exactly: the round is a cylinder about the line (a radius that
/// stays the same) or a cone (a radius growing along it), tangent to the two sides that meet at the corner. Shared by a
/// tapered extrusion's shell, whose arc join rounds a concave corner with a cylinder of the shell's thickness about the
/// taper's corner edge (decision 2940), and by a taper's own rounded corners, the true offset of a sharp corner, which
/// round it with a cone about the vertical through the profile's vertex whose radius is the distance the taper has moved
/// the outline.
/// </summary>
/// <remarks>
/// Across the axis, at a distance s along it, the round is the circle of radius r(s) = r₀ + k·s about the axis, and the two
/// sides are the lines tangent to it, at the feet r(s)·a and r(s)·b from the axis (a and b unit vectors across it, towards
/// each side). The room the round takes from the sharp corner is the kite of the axis, the two feet and the sides' sharp
/// corner, r(s)·(a + b)/(1 + a·b), less the disc. With k = 0 that region is carried along the axis unchanged, and its round
/// face is a cylinder; otherwise it scales with r(s), and the round face is a cone. Either is cut to the heights asked
/// along the extrusion.
/// </remarks>
internal static class CornerRound
{
    /// <summary>The line a corner is rounded about: a point, its unit direction, the radius there and how fast it grows.</summary>
    internal readonly record struct Axis(Point3D Origin, Vector3D Direction, double Radius, double Slope)
    {
        public Point3D At(double s) => Origin + s * Direction;

        public double RadiusAt(double s) => Radius + Slope * s;
    }

    /// <summary>
    /// The room the round about <paramref name="axis"/> takes from the sharp corner, between <paramref name="from"/> and
    /// <paramref name="to"/> along it (where its radius isn't negative), cut to the heights <paramref name="low"/> to
    /// <paramref name="high"/> along <paramref name="up"/> from <paramref name="origin"/>; <paramref name="towardA"/> and
    /// <paramref name="towardB"/> are the unit vectors across the axis towards the two sides. Its round face is the blend:
    /// cut from a solid, the room leaves the corner rounded; added to one, it fills a rounded corner out sharp.
    /// </summary>
    internal static Shape Room(Axis axis, Vector3D towardA, Vector3D towardB, double from, double to, Vector3D up, Point3D origin, double low, double high)
    {
        var e = axis.Direction;
        var m = (1 / (1 + towardA.Dot(towardB))) * (towardA + towardB);
        Shape carried;
        if (axis.Slope == 0)
        {
            // A cylinder: the curved kite across the axis carried along it, its arc swept into the cylinder exactly
            var (o, r) = (axis.At(from), axis.Radius);
            var section = FaceExtensions.MakeFromWires(WireExtensions.MakeWireOrEmpty([ShapeBuilders.LineEdge(o + r * towardA, o + r * m), ShapeBuilders.LineEdge(o + r * m, o + r * towardB),
                                               ShapeBuilders.ThreePointArcEdge(o + r * towardB, o + (r / m.Magnitude) * m, o + r * towardA)]), null, null);
            carried = Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(section, (to - from) * e));
        }
        else
        {
            // A cone: the kite scaled with the radius (a pyramid from the apex, where the radius is nothing), less the cone
            Shape Kite(double s)
            {
                var (o, r) = (axis.At(s), axis.RadiusAt(s));
                return r <= 1e-12 * (1 + Math.Abs(s)) ? (Shape)Kerf.Construction.ShapeFactory.VertexAt(o) : (Shape)ShapeBuilders.PolygonWire([o, o + r * towardA, o + r * m, o + r * towardB], close: true);
            }
            var kites = Failures.Doing(() => "loft", () => (Solid)TopoUtil.MakeLoft([Kite(from), Kite(to)], true, true));
            var (r0, r1) = (axis.RadiusAt(from), axis.RadiusAt(to));
            var cone = ShapeBuilders.ConeSolid(r0, r1, to - from, Frame3D.At(axis.At(from), zDirection: e));
            carried = ShapeExtensions.BoolOp([kites], [cone], BooleanKind.Cut);
        }
        // Cut to the heights asked, in a box about the axis
        var size = 4 * ((to - from) + Math.Abs(axis.RadiusAt(from)) + Math.Abs(axis.RadiusAt(to)));
        var frame = Frame3D.At(origin + low * up, zDirection: up);
        var across = axis.Origin - origin - (axis.Origin - origin).Dot(up) * up;
        var box = ShapeBuilders.BoxSolid(size, size, high - low, Frame3D.At(frame.Origin + across - 0.5 * size * frame.XDirection - 0.5 * size * frame.YDirection, frame.XDirection, up));
        return ShapeExtensions.BoolOp([carried], [box], BooleanKind.Common);
    }
}
