// Faces thickened together that meet at a corner (issue 113): each is thickened by itself, so outside a corner a gap is left and
// inside a sharp one the slabs' ends stick out through the other's face. It warns, naming the corner (decision 83304).
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class ThickenCornerTests
{
    private static Part Box => new Box(20, 20, 20);

    private static List<Diagnostic> Warned(IEnumerable<Face> faces, double amount, bool both = false)
    {
        var thick = Thicken(faces, amount, new ModelThickenOptions { BothDirections = both });
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        return [.. thick.Diagnostics.Where(d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined)];
    }

    private static double Of(Diagnostic d, string name) => d.Values.Single(v => v.Name == name).Value;

    private static IEnumerable<Face> Around(Part part, params Vector3D[] ways) =>
        part.Faces().Where(f => ways.Any(w => (f.NormalAt() - w).Magnitude < 1e-9));

    private static readonly Vector3D X = new(1, 0, 0), Y = new(0, 1, 0), Z = new(0, 0, 1);

    // A prism 20 long whose cross-section is an isosceles triangle, the angle at its apex given
    private static Part Wedge(double degrees)
    {
        var half = Angle.FromDegrees(degrees / 2).Radians;
        Point3D[] p = [new(0, 0, 0), new(20 * Math.Cos(half), -20 * Math.Sin(half), 0), new(20 * Math.Cos(half), 20 * Math.Sin(half), 0)];
        var face = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon(p, closed: true).Value).Value;
        return Extrude(new Sketch([face]), 20).Value;
    }

    // Its two sides that meet at the apex
    private static IEnumerable<Face> Sides(Part wedge) => wedge.Faces().Where(f => f.DistanceTo(new Point3D(0, 0, 10)) < 1e-9);

    [Fact]
    public void Outside_a_box_corner_the_gap_is_named()
    {
        var two = Assert.Single(Warned(Around(Box, X, Z), 2));
        Assert.Equal(1, Of(two, "count"));
        Assert.Equal(2 * Math.Sqrt(2), Of(two, "gap"), 9);
        Assert.Equal((10, 0, 10), (Of(two, "x"), Math.Round(Of(two, "y"), 9), Of(two, "z")));
        Assert.DoesNotContain(two.Values, v => v.Name == "through");
        Assert.Equal(3, Of(Assert.Single(Warned(Around(Box, X, Y, Z), 2)), "count"));
    }

    [Fact]
    public void Inside_a_corner_sharper_than_square_the_ends_stick_out()
    {
        var sharp = Assert.Single(Warned(Sides(Wedge(60)), -2));
        Assert.Equal(1, Of(sharp, "through"), 9);      // 2 cos 60°
        Assert.DoesNotContain(sharp.Values, v => v.Name == "gap");
    }

    [Fact]
    public void Thickened_both_ways_a_corner_has_its_gap_outside()
    {
        Assert.Equal(2 * Math.Sqrt(2), Of(Assert.Single(Warned(Around(Box, X, Z), 2, both: true)), "gap"), 9);
    }

    [Fact]
    public void Corners_that_come_out_right_say_nothing()
    {
        Assert.Empty(Warned(Around(Box, X, Z), -2));                   // inside a square corner: the slabs lap
        Assert.Empty(Warned(Sides(Wedge(120)), -2));                   // and inside a blunt one
        Assert.Empty(Warned(Around(Box, X, new Vector3D(-1, 0, 0)), 2)); // apart
        Assert.Empty(Warned(Around(Box, Z), 2));                       // one face
        var round = new Cylinder(5, 10).Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.Empty(Warned(round, 1));                                // a seam is no corner
    }

    [Fact]
    public void Faces_that_run_on_smoothly_say_nothing()
    {
        // A rounded box edge and the flats either side
        Part box = Box;
        var edge = box.Edges().Single(e => (e.Center() - new Point3D(10, 0, 10)).Magnitude < 1e-9);
        var rounded = box.Fillet([edge], 3).Value;
        var faces = rounded.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder || (f.NormalAt() - X).Magnitude < 1e-9 || (f.NormalAt() - Z).Magnitude < 1e-9).ToList();
        Assert.Equal(3, faces.Count);
        Assert.Empty(Warned(faces, 2));
    }
}
