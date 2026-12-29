// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A blend of an arc that ends at cuts takes what blending the whole rim before making the cuts would (decision 95502). What is right is the integral of
/// the blend's section over the parts of the circle that are there, worked out here and not by the kernel.
/// </summary>
public class ArcCutTests
{
    private static Shape Rod(double x, double y, double z, double radius, double height) =>
        Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Less(Shape shape, params Shape[] cuts) => cuts.Aggregate(shape, static (s, c) => s.Cut(c).Value.Shape);

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    private static Edge[] Rim(Shape shape, double radius, double z) => [.. shape.AllEdges().Where(e => new EdgeCurveAdaptor(e) is var curve && curve.GetType() == CurveKind.Circle
        && Math.Abs(curve.Circle().Radius - radius) < 1e-6 && Math.Abs(curve.Circle().Origin.Z - z) < 1e-6 && Math.Abs(curve.Circle().Origin.X) < 1e-6 && Math.Abs(curve.Circle().Origin.Y) < 1e-6)];

    // Chamfered on along the end face and down the wall
    private static Result<ShapeWithHistory<Shape>> Chamfered(Shape shape, Edge[] rim, double on, double down) =>
        shape.Chamfer([.. rim.Select(e => EdgeChamfer.Distances(e, on, down, shape.AllFaces().First(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllEdges().Any(q => q.IsSame(e)))))]);

    // The section's depth at each radius, times the length of the circle of that radius that is inside the part
    private static double Taken(double radius, double on, Func<double, double> depth, Func<double, double, bool> inside)
    {
        const int Radii = 1500, Angles = 9000;
        double sum = 0;
        for (int i = 0; i < Radii; i++)
        {
            double r = radius - on + (on * (i + 0.5) / Radii);
            int there = 0;
            for (int j = 0; j < Angles; j++)
            {
                double angle = (j + 0.5) * 2 * Math.PI / Angles;
                there += inside(r * Math.Cos(angle), r * Math.Sin(angle)) ? 1 : 0;
            }
            sum += depth(r) * r * there;
        }
        return sum * (on / Radii) * (2 * Math.PI / Angles);
    }

    private static void IsRight(Shape part, Result<ShapeWithHistory<Shape>> made, double right, double within = 1e-3)
    {
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : $"{made.Error!.Code}: {made.Error.Message}");
        Assert.Equal(right, Volume(part) - Volume(made.Value.Shape), right * within);
        Assert.Empty(made.Diagnostics);
        Assert.True(made.Value.Shape.Validate().IsValid);
    }

    // The reported part: a disc of radius 34, 6 thick, with a hub and a bore, four holes and a flat at x = 31, one of the holes open through it.
    // The chamfer's contact, 26 out, never comes to the flat, and all along the flat's edge was left standing: 3108.156 taken for 3244.755
    [Theory]
    [InlineData(0, 4, 8, 3244.755)]
    [InlineData(0, 4, 7, 2507.125)]
    [InlineData(0, 4, 9, 4076.224)]
    [InlineData(0, 1, 8, 3379.824)]
    [InlineData(0, 0, 8, 3415.612)]
    [InlineData(1, 4, 8, 3280.542)]
    public void A_flange_s_rim_with_a_flat_and_holes(int from, int to, double size, double right)
    {
        Shape part = Less(Rod(0, 0, 0, 34, 6).Fuse(Rod(0, 0, 0, 9, 17)).Value.Shape, Rod(0, 0, -1, 2.5, 30));
        for (int k = from; k < to; k++)
        {
            part = Less(part, Rod(29.25 * Math.Cos(k * Math.PI / 2), 29.25 * Math.Sin(k * Math.PI / 2), -5, 2.75, 40));
        }
        part = Less(part, Block(31, -60, -5, 80, 60, 40));
        IsRight(part, Chamfered(part, Rim(part, 34, 0), size, size * Math.Tan(Math.PI / 6)), right, 1e-5);
    }

    // A disc of radius 16 with a bore, a flat at x = 15 and four holes the chamfer reaches at 3, where 140.269 was taken for 147.288; 3.1 failed
    [Theory]
    [InlineData(2.9, 137.761)]
    [InlineData(3, 147.288)]
    [InlineData(3.1, 157.108)]
    public void A_disc_s_rim_with_holes_at_the_chamfer_s_contact(double size, double right)
    {
        Shape part = Less(Rod(0, 0, 0, 16, 8), Rod(0, 0, -1, 6.5, 20), Rod(11.5, 0, -1, 1.5, 20), Rod(0, 11.5, -1, 1.5, 20), Rod(-11.5, 0, -1, 1.5, 20), Rod(0, -11.5, -1, 1.5, 20),
            Block(15, -50, -5, 60, 50, 50));
        IsRight(part, Chamfered(part, Rim(part, 16, 8), size, size * Math.Tan(Math.PI / 9)), right, 1e-5);
    }

    // A shaft of radius 9 on a disc of 19, with a flat 1.5 deep from just over the disc, chamfered 2.5 by 60 degrees: 197.5 was taken for 244.2.
    // With the flat 4 down only, the chamfer 4.33 down failed
    [Theory]
    [InlineData(5.25)]
    [InlineData(25)]
    public void A_shaft_s_end_with_a_flat(double from)
    {
        Shape part = Less(Rod(0, 0, 0, 19, 5).Fuse(Rod(0, 0, 4, 9, 25)).Value.Shape, Block(7.5, -50, from, 50, 50, 30));
        double down = 2.5 * Math.Sqrt(3);
        // Under the flat's floor the whole round is there
        double right = Taken(9, 2.5, r => (r - 6.5) * Math.Sqrt(3), static (x, _) => x < 7.5)
            + (from < 25 ? 0 : Taken(9, 2.5, r => Math.Max(0, ((r - 6.5) * Math.Sqrt(3)) - 4), static (x, _) => x >= 7.5));
        IsRight(part, Chamfered(part, Rim(part, 9, 29), 2.5, down), right);
    }

    // Angles from 15 to 75 degrees, and flats of unequal depth, one each side
    [Theory]
    [InlineData(1.7, 15)]
    [InlineData(1.7, 45)]
    [InlineData(1.7, 75)]
    [InlineData(3.2, 30)]
    [InlineData(3.2, 60)]
    [InlineData(5, 45)]
    public void A_shaft_with_flats_of_two_depths(double size, double degrees)
    {
        Shape part = Less(Rod(0, 0, 0, 10, 40), Block(9.4, -20, -5, 40, 20, 50), Block(-40, -20, -5, -7, 20, 50));
        double slope = Math.Tan(degrees * Math.PI / 180);
        IsRight(part, Chamfered(part, Rim(part, 10, 40), size, size * slope), Taken(10, size, r => (r - 10 + size) * slope, static (x, _) => x is < 9.4 and > -7));
    }

    // The cone's face cut across by four holes and a flat, where a volume at fixed points is 0.08 out and the right cut was turned down for it
    [Fact]
    public void A_thick_disc_s_rim_with_a_flat_and_holes()
    {
        Shape part = Rod(0, 0, 0, 34, 40);
        Point2D[] holes = [new(29.25, 0), new(0, 29.25), new(-29.25, 0), new(0, -29.25)];
        foreach (Point2D hole in holes)
        {
            part = Less(part, Rod(hole.X, hole.Y, -5, 2.75, 60));
        }
        part = Less(part, Block(31, -60, -5, 80, 60, 60));
        IsRight(part, Chamfered(part, Rim(part, 34, 40), 8, 8), Taken(34, 8, static r => r - 26, (x, y) => x < 31 && holes.All(h => h.DistanceTo(new Point2D(x, y)) > 2.75)), 5e-4);
    }

    // Both ends of the shaft in one call
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Both_ends_of_a_shaft(bool chamfer)
    {
        Shape part = Less(Rod(0, 0, 0, 10, 20), Block(9, -20, -5, 40, 20, 50));
        Edge[] both = [.. Rim(part, 10, 0), .. Rim(part, 10, 20)];
        double right = 2 * Taken(10, 2, r => chamfer ? r - 8 : 2 - Math.Sqrt(4 - ((r - 8) * (r - 8))), static (x, _) => x < 9);
        IsRight(part, chamfer ? part.Chamfer(both, 2) : part.Fillet(both, 2), right);
    }

    // The history leads from each arc to its own part of the new face, and the end face and the wall are the old ones, less
    [Fact]
    public void The_history_is_that_of_a_chamfer()
    {
        Shape part = Less(Rod(0, 0, 0, 10, 20), Block(9, -20, -5, 40, 20, 50), Block(-40, -20, -5, -8.5, 20, 50));
        Edge[] rim = Rim(part, 10, 20);
        ShapeWithHistory<Shape> made = part.Chamfer(rim, 3).Value;
        Assert.True(rim.Length >= 2);
        Assert.All(rim, e => Assert.Contains(made.History.Generated(e), static g => g.Type == ShapeKind.Face));
        Assert.All(rim, e => Assert.True(made.History.IsRemoved(e)));
        Assert.All(part.AllFaces(), f => Assert.False(made.History.IsRemoved(f)));
    }

    // A size refused where the most that fits was found to be more: every size up to the largest builds
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Every_size_below_the_largest_builds(bool chamfer)
    {
        Shape part = Less(Rod(0, 0, 0, 10, 20), Block(9, -20, -5, 40, 20, 50));
        Edge[] rim = Rim(part, 10, 20);
        for (double size = 0.7; size < 4; size += 0.3)
        {
            double s = size;
            IsRight(part, chamfer ? part.Chamfer(rim, s) : part.Fillet(rim, s),
                Taken(10, s, r => chamfer ? r - 10 + s : s - Math.Sqrt((s * s) - ((r - 10 + s) * (r - 10 + s))), static (x, _) => x < 9), 2e-3);
        }
    }
}
