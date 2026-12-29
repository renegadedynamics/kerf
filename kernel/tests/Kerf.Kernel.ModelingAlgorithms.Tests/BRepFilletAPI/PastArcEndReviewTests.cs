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
/// What the first review of the warning <c>fillet.past-arc-end</c> found (decision 95501). The volumes expected were integrated apart from the kernel.
/// </summary>
public class PastArcEndReviewTests
{
    private static Shape Rod(double x, double radius) =>
        Solid.Cylinder(radius, 12, new Frame3D(new Point3D(x, 0, -12), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    // The edges in the plane z = 0, all of each
    private static Edge[] Top(Shape shape, bool arcsAlone = false) => [.. shape.AllEdges().Where(e => new EdgeCurveAdaptor(e) is var curve
        && new[] { 0, 0.5, 1 }.All(t => Math.Abs(curve.Value(curve.FirstParameter() + ((curve.LastParameter() - curve.FirstParameter()) * t)).Z) < 1e-9)
        && (!arcsAlone || curve.GetType() == CurveKind.Circle))];

    private static Result<ShapeWithHistory<Shape>> Blend(Shape shape, Edge[] edges, double size, bool chamfer) => chamfer ? shape.Chamfer(edges, size) : shape.Fillet(edges, size);

    private static double Took(Shape shape, Result<ShapeWithHistory<Shape>> made) => shape.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value;

    private static bool Says(Result<ShapeWithHistory<Shape>> made) => made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastArcEnd);

    // Two round lobes run together, both arcs rounded: past the size at which the two rounds meet across the neck, each leaves its arc in a straight line
    [Theory]
    [InlineData(15, 2, 77.167)]
    [InlineData(14, 1.6, 46.318)]
    public void Two_lobes_rounded_short_at_their_neck_say_so(double apart, double radius, double right)
    {
        Shape part = Rod(0, 10).Fuse(Rod(apart, 6)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blend(part, Top(part), radius, chamfer: false);
        Assert.True(made.IsSuccess);
        double took = Took(part, made);
        Assert.True(took < right * 0.999, $"took {took:F3} of {right:F3}");
        Assert.Contains("the next edge's meet all along the neck", Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastArcEnd).Message);
    }

    // Outlines whose blends meet at a corner of the top, as they should: a shaft with a flat, a bar with a rounded end, a lens
    [Theory]
    [InlineData("flat", 1.2)]
    [InlineData("flat", 2.6)]
    [InlineData("bar", 1.2)]
    [InlineData("lens", 1.2)]
    public void Blends_that_meet_at_a_corner_say_nothing(string name, double radius)
    {
        static Shape Slab(double x0, double y0, double x1, double y1) => Solid.Box(new Point3D(x0, y0, -12), new Point3D(x1, y1, 0)).Value.Shape;
        (Shape one, Shape two) = name switch
        {
            "flat" => (Rod(0, 10), Slab(-20, -20, 9, 20)),
            "bar" => (Rod(0, 7), Slab(-20, -6, 20, 6)),
            _ => (Rod(0, 10), Rod(8, 10)),
        };
        Shape part = one.Intersect(two).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blend(part, Top(part), radius, chamfer: false);
        Assert.True(made.IsSuccess);
        double right = part.IntegrateVolume().Value - Blend(one, Top(one), radius, chamfer: false).Value.Shape.Intersect(Blend(two, Top(two), radius, chamfer: false).Value.Shape).Value.Shape.IntegrateVolume().Value;
        Assert.Equal(right, Took(part, made), right * 5e-4);
        Assert.False(Says(made));
    }

    // A half ball of radius 12 with a flat 0.5 deep, its rim rounded
    [Fact]
    public void A_ball_s_rim_rounded_short_at_a_flat_says_so()
    {
        Shape ball = Solid.Sphere(12, new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape half = ball.Cut(Solid.Box(new Point3D(-20, -20, 0), new Point3D(20, 20, 20)).Value.Shape).Value.Shape;
        Shape part = half.Cut(Solid.Box(new Point3D(-20, -20, -20), new Point3D(20, -11.5, 20)).Value.Shape).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blend(part, Top(part, arcsAlone: true), 0.7, chamfer: false);
        Assert.True(made.IsSuccess);
        double took = Took(part, made);
        Assert.True(took > 7.9624 * 0.999 || Says(made), $"took {took:F4} of 7.9624, and nothing was said");
    }

    // The rim of a ball cut 6 below its middle, with a flat 0.5 deep, chamfered: one fitted surface goes all the way, so there is nothing to compare,
    // and 1.7 % too little is taken without a word. A warning here is welcome; this records that there is none
    [Fact]
    public void A_ball_s_rim_chamfered_is_not_judged()
    {
        Shape ball = Solid.Sphere(12, new Frame3D(new Point3D(0, 0, 6), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape half = ball.Cut(Solid.Box(new Point3D(-20, -20, 0), new Point3D(20, 20, 20)).Value.Shape).Value.Shape;
        Shape flat = Solid.Box(new Point3D(-20, -20, -20), new Point3D(0.5 - Math.Sqrt(108), 20, 20)).Value.Shape;
        Shape part = half.Cut(flat).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blend(part, Top(part, arcsAlone: true), 0.7, chamfer: true);
        Assert.True(made.IsSuccess);
        double right = part.IntegrateVolume().Value - Blend(half, Top(half), 0.7, chamfer: true).Value.Shape.Cut(flat).Value.Shape.IntegrateVolume().Value;
        Assert.InRange(Took(part, made), right * 0.98, right * 0.99);
        Assert.False(Says(made));
    }

    // A bar 12 wide whose end is an arc that meets its sides at 10 degrees: the arc's whole chamfer, carried on round as far as the middle of its circle,
    // is 14.858, and what was made takes 17.507. The text says it takes less
    [Fact]
    public void One_that_takes_more_than_the_arc_s_own_does_not_say_less()
    {
        double angle = 10 * Math.PI / 180, radius = 6 / Math.Cos(angle), x = radius * Math.Sin(angle);
        static Edge Line(double x0, double y0, double x1, double y1) => Edge.Line(new Point3D(x0, y0, 0), new Point3D(x1, y1, 0)).Value;
        Edge arc = Edge.Arc(new Circle3D(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ, Direction3D.UnitX), radius), Angle.FromRadians(angle - (Math.PI / 2)), Angle.FromRadians((Math.PI / 2) - angle)).Value;
        Wire outline = Wire.FromEdges([Line(-20, -6, x, -6), arc, Line(x, 6, -20, 6), Line(-20, 6, -20, -6)]).Value;
        Shape bar = Face.FromWire(outline, planarOnly: true).Value.Extrude(new Vector3D(0, 0, -10)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blend(bar, Top(bar, arcsAlone: true), 1.3, chamfer: true);
        Assert.True(made.IsSuccess);
        Assert.True(Took(bar, made) > 14.858 * 1.1);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastArcEnd && d.Message.Contains("takes less", StringComparison.Ordinal));
    }
}
