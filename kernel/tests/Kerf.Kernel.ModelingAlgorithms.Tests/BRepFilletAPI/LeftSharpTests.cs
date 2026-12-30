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

    // within: how far off an edge may be and still be the one asked for, as FilletLimits takes it from a chamfer's lengths
    private static Edge? Left(Shape before, Shape made, Edge[] blended, double within = double.PositiveInfinity) => FilletLimits.LeftSharp(before, made, blended.Select(e => (e, within, (Func<Face, bool>?)null)));

    private static Shape Loose(Shape shape, double tolerance) => new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().ToleranceLimited(shape, tolerance, out _);

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void An_edge_that_is_still_there_is_found_and_one_that_is_blended_is_not(bool far)
    {
        Transform3D by = far ? Far : Transform3D.Identity;
        Shape box = Moved(Box(0, 0, 0, 30, 20, 10), by);
        Edge one = At(box, by * new Point3D(15, 0, 10)), other = At(box, by * new Point3D(15, 20, 10));
        Shape rounded = box.Fillet([one], 2).Value.Shape, chamfered = box.Chamfer([one], 2).Value.Shape;

        Assert.True(Left(box, box, [one])!.Value.IsSame(one));
        Assert.Null(Left(box, rounded, [one]));
        Assert.Null(Left(box, chamfered, [one]));
        Assert.True(Left(box, rounded, [one, other])!.Value.IsSame(other));
        Assert.True(Left(box, chamfered, [one, other])!.Value.IsSame(other));

        // And where the edge there is another, as a Boolean makes one where a tool's face lies on it
        Shape again = Moved(Box(0, 0, 0, 30, 20, 10), by);
        Assert.True(Left(box, again, [one])!.Value.IsSame(one));
    }

    [Fact]
    public void An_edge_left_in_part_is_not_one_left()
    {
        Shape box = Box(0, 0, 0, 30, 20, 10);
        Shape half = box.Cut(Box(12, -1, 8, 20, 3, 3)).Value.Shape;
        Assert.Null(Left(box, half, [At(box, new Point3D(15, 0, 10))]));
    }

    [Fact]
    public void A_rim_split_in_two_is_still_there()
    {
        Shape rod = Cylinder(10, 5);
        Edge rim = Rim(rod, 5, 10);
        Shape notched = rod.Cut(Box(9, -0.5, 4, 3, 1, 3)).Value.Shape; // the rim's ends, about its seam, are gone
        Assert.True(Left(rod, notched, [rim])!.Value.IsSame(rim));
        Assert.Null(Left(rod, rod.Fillet([rim], 1).Value.Shape, [rim]));
    }

    // The chamfer's own edge is within the edges' tolerance of the one it takes, and its face turns by a tenth or less from the face it's long on
    [Theory]
    [InlineData(1e-4, 0.3, 30)]
    [InlineData(1e-3, 0.9, 8)]
    [InlineData(1e-2, 0.3, 100)]
    [InlineData(5e-2, 0.3, 8)]
    [InlineData(5e-2, 0.9, 30)]
    public void A_chamfer_shorter_than_a_loose_edges_tolerance_is_made(double tolerance, double part, double ratio)
    {
        double s = part * tolerance, l = s * ratio;
        Shape box = Loose(Box(0, 0, 0, 30, 20, 10), tolerance), rod = Loose(Cylinder(10, 20), tolerance);
        Edge edge = At(box, new Point3D(15, 0, 10)), rim = Rim(rod, 20, 10);
        Face top = rod.AllFaces().First(f => Tool.Surface(f, out _) is Kerf.Geometry.PlaneSurface && f.AllEdges().Any(e => e.IsSame(rim)));
        foreach ((double one, double other) in new[] { (s, l), (l, s) })
        {
            Made(box, box.Chamfer([EdgeChamfer.Distances(edge, one, other)]), s * l * 15);
            Made(rod, rod.Chamfer([EdgeChamfer.Distances(rim, one, other, top)]), Math.PI * one * other * (10 - one / 3)); // Pappus: the triangle's middle is a third in from the rim
        }
        Made(box, box.Chamfer([EdgeChamfer.DistanceAngle(edge, l, Angle.FromRadians(Math.Atan2(s, l)))]), s * l * 15);

        static void Made(Shape before, Result<ShapeWithHistory<Shape>> made, double taken)
        {
            Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : null);
            Assert.Equal(taken, before.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-3 * taken + 1e-9);
        }
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-2)]
    [InlineData(5e-2)]
    public void A_loose_edge_left_sharp_is_found_however_small_the_blend(double tolerance)
    {
        // A hub with one rim blended by less than its tolerance and the bore's left as it was
        Shape hub = Loose(Cylinder(35, 8).Fuse(Cylinder(17, 20, 8)).Value.Shape.Cut(Cylinder(14, 28)).Value.Shape, tolerance);
        Edge outer = Rim(hub, 28, 17), bore = Rim(hub, 28, 14);
        double s = 0.9 * tolerance;
        foreach (Shape made in new[] { hub.Fillet([outer], s).Value.Shape, hub.Chamfer([outer], s).Value.Shape, hub.Chamfer([EdgeChamfer.Distances(outer, s, 8 * s)]).Value.Shape })
        {
            foreach (double within in new[] { double.PositiveInfinity, 0.5 * s })
            {
                Assert.True(Left(hub, made, [bore], within)!.Value.IsSame(bore));
            }
            Assert.Null(Left(hub, made, [outer], 0.5 * s));
        }
        // Made again by a Boolean, so no edge is the one it was
        Shape again = Cylinder(35, 8).Fuse(Cylinder(17, 20, 8)).Value.Shape.Cut(Cylinder(14, 28)).Value.Shape;
        Assert.True(Left(hub, again, [bore], 0.5 * s)!.Value.IsSame(bore));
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
