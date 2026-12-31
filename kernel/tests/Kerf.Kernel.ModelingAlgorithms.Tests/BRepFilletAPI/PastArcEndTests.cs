// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A blend of an arc that runs on straight past the arc's end, where it should go on round, says so (decision 195501), and where cuts alone end the arc it's
/// built right instead (decision 95502, <see cref="ArcCutTests"/>). What is right is worked out by blending the whole rim first, and making the cuts and
/// adding the walls afterwards.
/// </summary>
public class PastArcEndTests
{
    private static Shape Rod(double x, double y, double z, double radius, double height) =>
        Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    // The part with its whole rim, what is done to it afterwards, and the rim's radius; its top is at 20
    private static (Shape Blank, Func<Shape, Shape> Then, double Radius) Part(string name)
    {
        Shape rod = Rod(0, 0, 0, 10, 20);
        Shape Flat(double depth, double angle = 0) => Solid.Box(40, 40, 40,
            new Frame3D(new Point3D(((10 - depth) * Math.Cos(angle)) + (20 * Math.Sin(angle)), ((10 - depth) * Math.Sin(angle)) - (20 * Math.Cos(angle)), -5),
                Direction3D.UnitZ, new Direction3D(Math.Cos(angle), Math.Sin(angle), 0))).Value.Shape;
        return name switch
        {
            "flat 1" => (rod, b => Less(b, [Flat(1)]), 10),
            "flat 4" => (rod, b => Less(b, [Flat(4)]), 10),
            "six flats" => (rod, b => Less(b, [.. Enumerable.Range(0, 6).Select(k => Flat(1, k * Math.PI / 3))]), 10),
            "keyed bore" => (Rod(0, 0, 0, 20, 20).Cut(Rod(0, 0, -1, 4.2, 30)).Value.Shape, b => Less(b, [Block(0, -1.5, -1, 7, 1.5, 21)]), 4.2),
            "keyway" => (rod, b => Less(b, [Block(-3, 6.5, 8, 3, 20, 30)]), 10),
            "past the middle" => (rod, b => Less(b, [Flat(12)]), 10),
            "slot" => (rod, b => Less(b, [Block(-20, -1.5, 16, 20, 1.5, 30)]), 10),
            "wall" => (rod, static b => b.Fuse(Block(-15, -15, 0, 15, -9, 30)).Value.Shape, 10),
            "wall at the middle" => (rod, static b => b.Fuse(Block(-15, -15, 0, 15, 0, 30)).Value.Shape, 10),
            "leaning wall" => (rod, static b => b.Fuse(Solid.Box(60, 60, 30, new Frame3D(new Point3D(-30, -9 - (30 * 0.3 / Math.Sqrt(1.09)), 20 - (30 / Math.Sqrt(1.09))), new Direction3D(0, -1, 0.3), Direction3D.UnitX)).Value.Shape).Value.Shape, 10),
            _ => throw new ArgumentException(name),
        };
    }

    private static Edge[] Rim(Shape shape, double radius) => [.. shape.AllEdges().Where(e => new EdgeCurveAdaptor(e) is var curve && curve.GetType() == CurveKind.Circle
        && Math.Abs(curve.Circle().Radius - radius) < 1e-6 && e.AllVertices().All(static v => Math.Abs(v.Point.Z - 20) < 1e-6))];

    private static Shape Less(Shape shape, Shape[] cuts) => cuts.Aggregate(shape, static (s, c) => s.Cut(c).Value.Shape);

    private static Result<ShapeWithHistory<Shape>> Blend(Shape shape, double radius, double size, bool chamfer) =>
        chamfer ? shape.Chamfer(Rim(shape, radius), size) : shape.Fillet(Rim(shape, radius), size);

    private static (Diagnostic[] Said, double Took, double Right) Made(string name, double size, bool chamfer)
    {
        (Shape blank, Func<Shape, Shape> then, double radius) = Part(name);
        Shape part = then(blank);
        Result<ShapeWithHistory<Shape>> made = Blend(part, radius, size, chamfer);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : $"{made.Error!.Code}: {made.Error.Message}");
        return ([.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.PastArcEnd)], Volume(part) - Volume(made.Value.Shape),
            Volume(part) - Volume(then(Blend(blank, radius, size, chamfer).Value.Shape)));
    }

    [Theory]
    [InlineData("wall", 1.3, true)]
    [InlineData("wall", 1.3, false)]
    [InlineData("leaning wall", 2.2, false)]
    public void A_blend_that_leaves_an_arc_in_a_straight_line_says_so(string part, double size, bool chamfer)
    {
        (Diagnostic[] said, double took, double right) = Made(part, size, chamfer);
        Assert.True(took < right * 0.9995, $"took {took:F4} of {right:F4}");
        Diagnostic one = Assert.Single(said);
        Assert.Equal(Severity.Warning, one.Severity);
        Assert.Contains("runs on straight past the end of an arc, at (", one.Message);
        Assert.Contains("before adding the wall", one.Message);
        Assert.Equal(ShapeKind.Edge, Assert.Single(one.Shapes).Type);
    }

    // A round of a polynomial form isn't the circle's own, and is left as ChFi3d makes it
    [Fact]
    public void A_round_of_another_surface_form_at_a_flat_says_so()
    {
        Shape part = Part("flat 1").Then(Part("flat 1").Blank);
        Result<ShapeWithHistory<Shape>> made = part.Fillet(Rim(part, 10), 1.5, new FilletOptions { SurfaceForm = FilletSurfaceForm.Polynomial });
        Assert.True(made.IsSuccess);
        Assert.Contains("before the cut", Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastArcEnd).Message);
    }

    // One arc of the six, whose circle's tool would take the others too
    [Fact]
    public void One_arc_of_six_blended_alone_says_so()
    {
        Shape part = Part("six flats").Then(Part("six flats").Blank);
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([Rim(part, 10)[0]], 2.1);
        Assert.True(made.IsSuccess);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastArcEnd);
    }

    // From the size that is the cut's depth, or a little more on a bore, whose own walls lean in: up to 60 % short on six flats before decision 95502
    [Theory]
    [InlineData("flat 1", 1, true)]
    [InlineData("flat 1", 1.5, true)]
    [InlineData("flat 1", 1.5, false)]
    [InlineData("flat 4", 5, true)]
    [InlineData("flat 4", 5, false)]
    [InlineData("six flats", 1, true)]
    [InlineData("six flats", 2.1, true)]
    [InlineData("six flats", 2.1, false)]
    [InlineData("keyed bore", 3, true)]
    [InlineData("keyed bore", 3, false)]
    public void One_that_would_leave_an_arc_at_a_cut_goes_on_round(string part, double size, bool chamfer)
    {
        (Diagnostic[] said, double took, double right) = Made(part, size, chamfer);
        Assert.Equal(right, took, right * 5e-5);
        Assert.Empty(said);
    }

    // Below the cut's depth, which is what the message advises, and at cuts the arc meets steeply, the blend goes on round
    [Theory]
    [InlineData("flat 1", 0.9, true)]
    [InlineData("flat 1", 0.9, false)]
    [InlineData("flat 4", 3.9, true)]
    [InlineData("six flats", 0.9, true)]
    [InlineData("six flats", 0.9, false)]
    [InlineData("keyed bore", 2.7, true)]
    [InlineData("keyway", 3, true)]
    [InlineData("keyway", 3, false)]
    [InlineData("past the middle", 5, true)]
    [InlineData("past the middle", 5, false)]
    [InlineData("slot", 3, true)]
    [InlineData("slot", 3, false)]
    [InlineData("wall", 0.8, true)]
    [InlineData("wall at the middle", 3, true)]
    [InlineData("wall at the middle", 3, false)]
    [InlineData("leaning wall", 0.8, true)]
    [InlineData("leaning wall", 0.8, false)]
    public void One_that_goes_on_round_says_nothing(string part, double size, bool chamfer)
    {
        (Diagnostic[] said, double took, double right) = Made(part, size, chamfer);
        Assert.Equal(right, took, right * 5e-5);
        Assert.Empty(said);
    }

    // A radius that varies isn't judged, as its round isn't a surface turned about the axis
    [Fact]
    public void A_radius_that_varies_is_not_judged()
    {
        Shape part = Part("wall").Then(Part("wall").Blank);
        Result<ShapeWithHistory<Shape>> made = part.Fillet([.. Rim(part, 10).Select(static e => new EdgeFillet(e, 0.8, 0.96))]);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastArcEnd);
    }
}
