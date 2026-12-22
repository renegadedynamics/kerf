// Kernel decision 2792: a point just inside a solid is no distance from it. OCCT classifies the other shape's vertices
// in the solid with a tolerance of 0.001, so a point up to that far inside was on the boundary to it and was given its
// distance to the boundary, up to 0.00099, with no warning: the review's 29 of 43 points just inside a revolution of a
// rational spline and 4 of 6 just inside a box. A caller that tests a distance above 0, or at most 1e-5, misread them.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Measurement;
using Kerf.Modeling;

public class DistanceInsideTests
{
    // The review's solid: a cubic with weights 1, 20, 1, 20, 1 from the axis back to it in the XZ plane, closed by the
    // axis, turned a whole turn about Z
    private static Solid Revolution()
    {
        Point3D[] poles = [new(0, 0, 0), new(4, 0, 0.2), new(0.3, 0, 3), new(5, 0, 5), new(0, 0, 6)];
        var spline = new BSpline(poles, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], 3, [1, 20, 1, 20, 1]).Edge;
        // Solid.Revolve of a wire, deleted (decision 3039): the face of the wire, as Face.Make made it, revolved
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([spline, global::Kerf.Construction.ShapeFactory.Line(poles[^1], poles[0]).Value]).Value, planarOnly: true, fix: true).Value;
        return (Solid)global::Kerf.Construction.Sweeps.Revolve(face, Axis3D.ZAxis, Angle.FromDegrees(360), copyProfile: true).Value.Shape;
    }

    // Points off the revolved face along its normal, at each depth in turn, at parameters drawn from a fixed seed: inside
    // and outside, told apart by a point 0.05 along the same line, well clear of the face (the normal's sense isn't known)
    private static List<(Point3D Inside, Point3D Outside, double Depth)> Near(Solid solid, Face face, int count, int seed)
    {
        var random = new Random(seed);
        var surface = face.AsSurface();
        var (u0, u1, v0, v1) = face.ParameterRange();
        var points = new List<(Point3D, Point3D, double)>();
        for (int guard = 0; points.Count < count && guard < count * 10; guard++)
        {
            double u = u0 + random.NextDouble() * (u1 - u0), v = v0 + random.NextDouble() * (v1 - v0);
            SurfaceDerivatives d = surface.Derivatives(u, v, 1);
            Vector3D n = d.DerivativeU.Cross(d.DerivativeV);
            if (n.Magnitude < 1e-9)
                continue;
            n /= n.Magnitude;
            Point3D at = surface.Evaluate(u, v);
            if (solid.IsInside(at.Translated(n * 0.05)) == solid.IsInside(at.Translated(n * -0.05)))
                continue;
            if (solid.IsInside(at.Translated(n * 0.05)))
                n = -n;
            double depth = Depths[points.Count % Depths.Length];
            points.Add((at.Translated(n * -depth), at.Translated(n * depth), depth));
        }
        return points;
    }

    private static readonly double[] Depths = [1e-6, 1e-5, 1e-4, 5e-4, 9e-4, 2e-3];

    [Fact]
    public void Points_just_inside_a_revolution_are_no_distance_from_it()
    {
        // The review's sampling found 43 points, of which OCCT's classification gave 29 their distance to the face
        Solid solid = Revolution();
        Face side = solid.Faces().Single(f => f.GeometryKind == GeometryKind.Revolution);
        var points = Near(solid, side, 60, 60);
        Assert.True(points.Count >= 50, $"{points.Count} points");
        foreach (var (p, _, depth) in points)
        {
            Result<DistanceResult> result = MeasureOperations.Distance(solid, global::Kerf.Construction.ShapeFactory.VertexAt(p));
            Assert.Empty(result.Diagnostics);
            Assert.True(result.Value.Value == 0 && result.Value.IsInside, $"({p.X:R}, {p.Y:R}, {p.Z:R}), {depth} inside, is given {result.Value.Value:R}");
        }
    }

    [Fact]
    public void Points_just_outside_a_revolution_keep_their_distance()
    {
        Solid solid = Revolution();
        Face side = solid.Faces().Single(f => f.GeometryKind == GeometryKind.Revolution);
        var points = Near(solid, side, 60, 61);
        Assert.True(points.Count >= 50, $"{points.Count} points");
        foreach (var (_, p, depth) in points)
        {
            Result<DistanceResult> result = MeasureOperations.Distance(solid, global::Kerf.Construction.ShapeFactory.VertexAt(p));
            Assert.False(result.Value.IsInside);
            Assert.Equal(depth, result.Value.Value, 9);
        }
    }

    [Theory]
    // The review's box points: 0.0001, 0.0005 and 0.00099 above its floor, and 0.0001 in from a corner were given those
    // distances; a point 1e-6 in was within the review's allowance, and one 0.0011 in was already inside
    [InlineData(5, 5, 1e-6)]
    [InlineData(5, 5, 1e-4)]
    [InlineData(5, 5, 5e-4)]
    [InlineData(5, 5, 9.9e-4)]
    [InlineData(5, 5, 1.1e-3)]
    [InlineData(1e-4, 1e-4, 1e-4)]
    public void Points_just_inside_a_box_are_no_distance_from_it(double x, double y, double z)
    {
        Result<DistanceResult> result = MeasureOperations.Distance(global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(x, y, z)));
        Assert.Empty(result.Diagnostics);
        Assert.Equal(0, result.Value.Value);
        Assert.True(result.Value.IsInside);
    }

    [Theory]
    // A box sitting on another, sunk into it, touching or a gap above: sunk is inside, touching on its face, apart by the gap
    [InlineData(-5e-4, 0, true)]
    [InlineData(-1e-5, 0, true)]
    [InlineData(0, 0, false)]
    [InlineData(1e-5, 1e-5, false)]
    [InlineData(5e-4, 5e-4, false)]
    public void A_box_just_into_another_is_inside_it(double gap, double expected, bool inner)
    {
        Shape lid = global::Kerf.Construction.Primitives.Box(3, 3, 3).Value.Shape.Moved(Placement.At(new Point3D(2, 2, 10 + gap)));
        Result<DistanceResult> result = MeasureOperations.Distance(global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape, lid);
        Assert.Empty(result.Diagnostics);
        Assert.Equal(expected, result.Value.Value, 9);
        Assert.Equal(inner, result.Value.IsInside);
    }

    // Kernel decision 2796: a point on a cone's axis in the last 0.6 below its apex was classified OUT at any tolerance,
    // never undecided, as every line the classifier tried from it ran through the apex's vertex and was given up, and a
    // line given up on read as OUT: its distance was its distance to the side (0.0277 at 0.05 inside), and IsInside false.
    // Lines in fixed directions are tried there now
    [Theory]
    [InlineData(0.05)]
    [InlineData(0.002)]
    [InlineData(0.0015)]
    [InlineData(0.001)]
    [InlineData(1e-4)]
    [InlineData(0.5)]
    public void A_point_on_a_cones_axis_below_its_apex_is_inside_it(double depth)
    {
        Solid cone = global::Kerf.Construction.Primitives.Cone(4, 0, 6).Value.Shape;
        var p = new Point3D(0, 0, 6 - depth);
        Assert.True(cone.IsInside(p));
        Result<DistanceResult> result = MeasureOperations.Distance(global::Kerf.Construction.ShapeFactory.VertexAt(p), cone);
        Assert.Empty(result.Diagnostics);
        Assert.Equal(0, result.Value.Value);
        Assert.True(result.Value.IsInside);
    }

    [Fact]
    public void A_point_on_a_tilted_cones_axis_below_its_apex_is_inside_it()
    {
        var axis = new Vector3D(0.6, 0, 0.8);
        Solid cone = global::Kerf.Construction.Primitives.Cone(4, 0, 6, Frame3D.At(new Point3D(1, 2, 3), new Vector3D(0, 1, 0), axis)).Value.Shape;
        foreach (double t in new[] { 5.5, 5.9 })
        {
            Point3D p = new Point3D(1, 2, 3).Translated(axis * t);
            Assert.True(cone.IsInside(p));
            Assert.True(MeasureOperations.Distance(global::Kerf.Construction.ShapeFactory.VertexAt(p), cone).Value.IsInside);
        }
        // Above the apex, on the axis, it is outside
        Assert.False(cone.IsInside(new Point3D(1, 2, 3).Translated(axis * 6.001)));
    }
}
