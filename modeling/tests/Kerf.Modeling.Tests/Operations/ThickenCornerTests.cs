// Faces thickened together that meet at a corner (issue 113): joined since decision 88801 (ThickenSheetTests). Where they can't be, each is
// thickened by itself, so a wedge is missing outside the corner, and it warns, naming the corner (decision 3669).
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
    public void Corners_are_joined_and_say_nothing()
    {
        Assert.Empty(Warned(Around(Box, X, Z), 2));
        Assert.Empty(Warned(Around(Box, X, Y, Z), 2));
        Assert.Empty(Warned(Around(Box, X, Z), 2, both: true));
        Assert.Empty(Warned(Sides(Wedge(60)), -2));
        // Inside a corner of 60° to its mitre: two sides of 20 x 20 x 2 less what the two would share or stick out
        Assert.Equal(1600 - 20 * 4 / Math.Tan(Math.PI / 6), Thicken(Sides(Wedge(60)), -2).Value.Volume, 1e-6);
    }

    // Three plates on one edge, thickened: a corner no sheet has
    private static Face Plate(double degrees, double from = 0, double to = 20)
    {
        double c = 20 * Math.Cos(Angle.FromDegrees(degrees).Radians), s = 20 * Math.Sin(Angle.FromDegrees(degrees).Radians);
        Point3D[] p = [new(0, 0, from), new(c, s, from), new(c, s, to), new(0, 0, to)];
        return global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon(p, closed: true).Value).Value;
    }

    [Fact]
    public void Where_three_faces_share_an_edge_the_wedge_missing_is_named()
    {
        // Two faces of a box, 90° apart outside, and a fin on their edge
        var two = Around(Box, X, Z).ToList();
        var edge = two[0].Edges().Single(e => two[1].Edges().Any(o => o.IsSame(e)));
        var fin = global::Kerf.Construction.Sweeps.Extrude((Shape)edge, new Vector3D(10, 0, 10)).Value.Shape.AllFaces()[0];
        var said = Warned([.. two, fin], 2);
        var warning = Assert.Single(said);
        Assert.Contains("a wedge is missing", warning.Message);
        Assert.Contains("share", warning.Message);
        Assert.True(Of(warning, "gap") > 0);
    }

    [Fact]
    public void Faces_edge_to_edge_for_part_of_their_edges_are_joined_or_the_wedge_missing_is_named()
    {
        // The second plate's edge is a part of the first's
        var thick = Thicken(new[] { (Face)Plate(180).Reversed(), Plate(60, 5, 15) }, 1);
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        bool said = thick.Diagnostics.Any(d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined);
        Assert.True(said || thick.Value.Solids().Count == 1);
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
        var rounded = box.Fillet([edge], 3);
        var faces = rounded.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder || (f.NormalAt() - X).Magnitude < 1e-9 || (f.NormalAt() - Z).Magnitude < 1e-9).ToList();
        Assert.Equal(3, faces.Count);
        Assert.Empty(Warned(faces, 2));
    }
}
