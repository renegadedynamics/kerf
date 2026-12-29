// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>An edge asked for that a blend's result still has (decision 95851): what a check of volumes can't see where a Boolean misses the same twice.</summary>
public class LeftSharpTests
{
    private static Shape Box(double x, double y, double z, double w, double d, double h) => Solid.Box(new Point3D(x, y, z), new Point3D(x + w, y + d, z + h)).Value.Shape;

    private static Shape Cylinder(double r, double h, double z = 0) => Solid.Cylinder(r, h, new Frame3D(new Point3D(0, 0, z), Direction3D.UnitZ)).Value.Shape;

    private static Edge At(Shape shape, Point3D middle) => shape.AllEdges().First(e => !Tool.Degenerated(e) && new EdgeCurveAdaptor(e) is var c && c.Value((c.FirstParameter() + c.LastParameter()) / 2).DistanceTo(middle) < 1e-6);

    private static Edge Rim(Shape shape, double z, double radius) => shape.AllEdges().First(e => !Tool.Degenerated(e) && new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle
        && Math.Abs(c.Circle().Radius - radius) < 1e-9 && Math.Abs(c.Circle().Origin.Z - z) < 1e-9);

    private static Shape Moved(Shape shape, Transform3D by) => shape.Transformed(by, copyGeometry: true).Value.Shape;

    private static readonly Transform3D Far = Transform3D.Translation(new Vector3D(150_000, -75_000, 30_000)) * Transform3D.Rotation(new Axis3D(Point3D.Origin, new Direction3D(1, 2, 3)), Angle.FromDegrees(67));

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void An_edge_that_is_still_there_is_found_and_one_that_is_blended_is_not(bool far)
    {
        Transform3D by = far ? Far : Transform3D.Identity;
        Shape box = Moved(Box(0, 0, 0, 30, 20, 10), by);
        Edge one = At(box, by * new Point3D(15, 0, 10)), other = At(box, by * new Point3D(15, 20, 10));
        Shape rounded = box.Fillet([one], 2).Value.Shape, chamfered = box.Chamfer([one], 2).Value.Shape;

        Assert.True(FilletLimits.LeftSharp(box, box, [one])!.Value.IsSame(one));
        Assert.Null(FilletLimits.LeftSharp(box, rounded, [one]));
        Assert.Null(FilletLimits.LeftSharp(box, chamfered, [one]));
        Assert.True(FilletLimits.LeftSharp(box, rounded, [one, other])!.Value.IsSame(other));
        Assert.True(FilletLimits.LeftSharp(box, chamfered, [one, other])!.Value.IsSame(other));

        // And where the edge there is another, as a Boolean makes one where a tool's face lies on it
        Shape again = Moved(Box(0, 0, 0, 30, 20, 10), by);
        Assert.True(FilletLimits.LeftSharp(box, again, [one])!.Value.IsSame(one));
    }

    [Fact]
    public void An_edge_left_in_part_is_not_one_left()
    {
        Shape box = Box(0, 0, 0, 30, 20, 10);
        Shape half = box.Cut(Box(12, -1, 8, 20, 3, 3)).Value.Shape;
        Assert.Null(FilletLimits.LeftSharp(box, half, [At(box, new Point3D(15, 0, 10))]));
    }

    [Fact]
    public void A_rim_split_in_two_is_still_there()
    {
        Shape rod = Cylinder(10, 5);
        Edge rim = Rim(rod, 5, 10);
        Shape notched = rod.Cut(Box(9, -0.5, 4, 3, 1, 3)).Value.Shape; // the rim's ends, about its seam, are gone
        Assert.True(FilletLimits.LeftSharp(rod, notched, [rim])!.Value.IsSame(rim));
        Assert.Null(FilletLimits.LeftSharp(rod, rod.Fillet([rim], 1).Value.Shape, [rim]));
    }

    [Theory]
    [InlineData(35, 8, 17)]
    [InlineData(50, 12, 25)]
    public void The_rounds_region_with_a_ring_missing_is_not_taken(double d, double t, double r)
    {
        // Both rims of a hub rounded to half its wall, 150 m off: the Booleans that cut the region and measure it both lost the bore's ring
        const double h = 20, wall = 3, round = 1.5;
        double area = round * round * (1 - Math.PI / 4), middle = round * (5.0 / 6 - Math.PI / 4) / (1 - Math.PI / 4);
        double volume = Math.PI * (d * d * t + r * r * h - (r - wall) * (r - wall) * (t + h)) - 2 * Math.PI * area * (r - middle + r - wall + middle);
        Shape hub = Cylinder(d, t).Fuse(Cylinder(r, h, t)).Value.Shape.Cut(Cylinder(r - wall, t + h)).Value.Shape;
        Edge outer = Rim(hub, t + h, r), bore = Rim(hub, t + h, r - wall);
        var placement = hub.Transformed(Far, copyGeometry: true).Value;
        EdgeFillet[] rims = [.. new[] { outer, bore }.Select(e => new EdgeFillet((Edge)placement.History.Modified(e)[0], round))];

        var cut = FilletLimits.RoundCut(placement.Shape, rims, FilletOptions.Default, out _, out _);
        if (cut is { IsDone: true } built)
        {
            Assert.Equal(volume, built.Shape().IntegrateVolume().Value, 1e-6 * volume);
        }
        Result<ShapeWithHistory<Shape>> made = placement.Shape.Fillet(rims);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : null);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, 1e-6 * volume);
        foreach (EdgeFillet rim in rims)
        {
            Assert.NotEmpty(made.Value.History.Generated(rim.Edge));
        }
    }
}
