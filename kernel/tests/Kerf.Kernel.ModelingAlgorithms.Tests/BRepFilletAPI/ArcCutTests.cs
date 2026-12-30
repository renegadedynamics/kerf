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

    // A rib on the flat, or a key left in a bore's keyway, flush with the end face, has a corner of its own that wasn't asked for: with it the whole circle's tool took
    // 516.310 and 257.256. Without a word it may not; below the cut's depth the rib is left alone
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_rib_on_the_cut_keeps_its_corner(bool chamfer)
    {
        Shape rod = Less(Rod(0, 0, -20, 10, 20), Block(6, -30, -60, 70, 30, 60)), ribbed = rod.Fuse(Block(5, -1.5, -20, 8.5, 1.5, 0)).Value.Shape;
        Shape bore = Less(Block(-20, -20, -20, 20, 20, 0), Rod(0, 0, -30, 6, 40), Block(0, -2, -30, 9, 2, 10)), keyed = bore.Fuse(Block(7, -1, -20, 9.5, 1, 0)).Value.Shape;
        foreach ((Shape part, double radius, double size) in new[] { (ribbed, 10.0, 5.0), (ribbed, 10, 7), (keyed, 6, 3.5), (keyed, 6, 5) })
        {
            Edge[] rim = Rim(part, radius, 0);
            Result<ShapeWithHistory<Shape>> made = chamfer ? part.Chamfer(rim, size) : part.Fillet(rim, size);
            Assert.True(made.IsFailure || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastArcEnd), $"{radius}, {size}");
        }
        Edge[] shallow = Rim(ribbed, 10, 0), bare = Rim(rod, 10, 0);
        double kept = chamfer ? Volume(rod) - Volume(rod.Chamfer(bare, 3.5).Value.Shape) : Volume(rod) - Volume(rod.Fillet(bare, 3.5).Value.Shape);
        IsRight(ribbed, chamfer ? ribbed.Chamfer(shallow, 3.5) : ribbed.Fillet(shallow, 3.5), kept, 1e-5);
    }

    // Three holes through a flat leave pieces of it standing between them, with no arc's end on them. They are the flat's own and no ribs, and the blend goes over them
    [Theory]
    [InlineData(true, 0.5, 1.5)]
    [InlineData(false, 0.5, 7)]
    [InlineData(true, 1, 1.5)]
    [InlineData(false, 1, 1.5)]
    [InlineData(true, 2, 5)]
    [InlineData(false, 4, 5)]
    public void What_holes_leave_of_a_flat_is_no_rib(bool chamfer, double deep, double size)
    {
        Shape rod = Rod(0, 0, -20, 10, 20);
        Shape[] cuts = [Block(10 - deep, -30, -60, 70, 30, 60), .. new[] { -2.0, 0, 2 }.Select(y => Rod(10 - deep, y, -30, 0.5, 40))];
        Shape Blended(Shape shape) => (chamfer ? shape.Chamfer(Rim(shape, 10, 0), size) : shape.Fillet(Rim(shape, 10, 0), size)).Value.Shape;
        Shape part = Less(rod, cuts);
        IsRight(part, chamfer ? part.Chamfer(Rim(part, 10, 0), size) : part.Fillet(Rim(part, 10, 0), size), Volume(part) - Volume(Less(Blended(rod), cuts)), 1e-4);
    }

    // A flange with the same flat and nine holes in its rim has ten arcs, past the most that is asked of: it is refused or warned of, and never short without a word
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void What_holes_leave_of_a_flat_among_many_arcs_is_right_or_said(bool chamfer)
    {
        Shape rod = Rod(0, 0, -12, 34, 12);
        Shape[] cuts = [Block(32, -50, -60, 90, 50, 60), .. new[] { -4.0, 0, 4 }.Select(y => Rod(32, y, -30, 1, 40)),
            .. Enumerable.Range(1, 9).Select(k => Rod(34 * Math.Cos(k * Math.PI / 5), 34 * Math.Sin(k * Math.PI / 5), -30, 2.5, 40))];
        Shape part = Less(rod, cuts);
        Assert.Equal(10, Rim(part, 34, 0).Length);
        foreach (double size in new[] { 3.5, 6 })
        {
            Shape whole = (chamfer ? rod.Chamfer(Rim(rod, 34, 0), size) : rod.Fillet(Rim(rod, 34, 0), size)).Value.Shape;
            double right = Volume(part) - Volume(Less(whole, cuts));
            Result<ShapeWithHistory<Shape>> made = chamfer ? part.Chamfer(Rim(part, 34, 0), size) : part.Fillet(Rim(part, 34, 0), size);
            Assert.True(made.IsFailure || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastArcEnd) || Math.Abs(Volume(part) - Volume(made.Value.Shape) - right) <= 1e-3 * right, $"{size}");
        }
    }

    // A flat 3 deep that is only 3 long: the blend takes from its floor too, as if the flat had been made after. A rib on that floor, flush with the end face, isn't its to take
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_short_flat_s_floor_goes_with_the_blend(bool chamfer)
    {
        Shape rod = Less(Rod(0, 0, -20, 10, 20), Block(7, -20, -3, 20, 20, 5)), ribbed = rod.Fuse(Block(6, -1, -5, 8.8, 1, 0)).Value.Shape;
        foreach (double size in new[] { 3.5, 5, 7 })
        {
            double Deep(double r) => chamfer ? r - 10 + size : size - Math.Sqrt((size * size) - ((r - 10 + size) * (r - 10 + size)));
            IsRight(rod, chamfer ? rod.Chamfer(Rim(rod, 10, 0), size) : rod.Fillet(Rim(rod, 10, 0), size),
                Taken(10, size, Deep, static (x, _) => x < 7) + Taken(10, size, r => Math.Max(0, Deep(r) - 3), static (x, _) => x >= 7), 1e-3);
            Result<ShapeWithHistory<Shape>> made = chamfer ? ribbed.Chamfer(Rim(ribbed, 10, 0), size) : ribbed.Fillet(Rim(ribbed, 10, 0), size);
            Assert.True(made.IsFailure || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastArcEnd), $"{size}");
        }
    }

    // A pocket in the end face goes with the chamfer, as one made after it
    [Fact]
    public void A_pocket_within_reach_is_as_one_made_after()
    {
        Shape part = Less(Rod(0, 0, -20, 10, 20), Block(9, -30, -60, 70, 30, 60), Block(-7.5, -2, -1.2, 0, 2, 5));
        static bool Inside(double x, double y) => x < 9;
        static bool OverThePocket(double x, double y) => x is > -7.5 and < 0 && Math.Abs(y) < 2;
        foreach (double size in new[] { 1.5, 3.5 })
        {
            double right = Taken(10, size, r => r - 10 + size, Inside) - Taken(10, size, r => Math.Min(1.2, r - 10 + size), OverThePocket);
            IsRight(part, part.Chamfer(Rim(part, 10, 0), size), right);
        }
    }

    // Turned and 50 to 300 m out, with the wall under the rim all but used up: what builds is right, and one that takes nothing, or not all, isn't given
    [Theory]
    [InlineData(50e3, 37)]
    [InlineData(150e3, 122)]
    [InlineData(300e3, 251)]
    public void Far_out_and_turned(double far, double degrees)
    {
        Shape near = Less(Rod(0, 0, -3, 20, 3).Fuse(Rod(0, 0, -20, 5, 25)).Value.Shape, Block(18.5, -40, -60, 90, 40, 60), Block(-90, -40, -60, -19, 40, 60));
        Edge[] own = [.. near.AllEdges()];
        int[] rim = [.. Rim(near, 20, 0).Select(e => Array.FindIndex(own, o => o.IsSame(e)))];
        Transform3D place = Transform3D.Translation(new Vector3D(new Direction3D(3, -2, 1)) * far) * Transform3D.Rotation(new Axis3D(new Point3D(3, 4, 5), new Direction3D(1, 2, 3)), Angle.FromDegrees(degrees));
        Shape part = near.Transformed(place, true).Value.Shape;
        Edge[] edges = [.. part.AllEdges()];
        Assert.Equal(2, rim.Length);
        foreach (double size in new[] { 2.9, 2.999 })
        {
            IsRight(part, part.Chamfer([.. rim.Select(i => edges[i])], size), Taken(20, size, r => r - 20 + size, static (x, _) => x is < 18.5 and > -19), 2e-3);
        }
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

    // A shaft's pocket has side walls 0.05 wide at the arc's ends and is 0.7 deep: ChFi3d finds its floor, and what it makes has no seam. A bore with a keyway deeper than the
    // blend and one that isn't has the region's face, whose seam is in the deep one
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_cut_deeper_than_the_blend_ends_it_without_a_seam(bool chamfer)
    {
        Shape bore = Less(Block(-20, -20, -20, 20, 20, 0), Rod(0, 0, -30, 8, 40), Block(0, -1.5, -30, 8.8, 1.5, 10), Block(-10, -2, -30, 0, 2, 10));
        Shape shaft = Less(Rod(0, 0, -20, 10, 20), Block(9.3, -2.78, -2.43, 30, 3.55, 5));
        foreach ((Shape part, double radius, double size) in new[] { (bore, 8.0, 1.6), (shaft, 10, 0.4) })
        {
            Edge[] rim = Rim(part, radius, 0);
            ShapeWithHistory<Shape> made = (chamfer ? part.Chamfer(rim, size) : part.Fillet(rim, size)).Value;
            Face[] faces = [.. rim.SelectMany(e => made.History.Generated(e)).Where(static g => g.Type == ShapeKind.Face).Distinct().Select(static g => (Face)g)];
            Assert.Equal(1 + part.AllFaces().Length, made.Shape.AllFaces().Length);
            Assert.All(faces.SelectMany(static f => f.AllEdges()), e => Assert.Equal(2, made.Shape.AllFaces().Count(o => o.AllEdges().Any(q => q.IsSame(e)))));
        }
    }

    // What is done to the part next works on the region's face: a round and a chamfer of its edges, a hole through it, and half of it cut away along its seam
    [Theory]
    [InlineData(1.5)]
    [InlineData(4)]
    public void What_comes_after_the_blend_builds(double size)
    {
        Shape rod = Rod(0, 0, -20, 10, 20), flat = Block(9, -30, -60, 70, 30, 60);
        Shape part = Less(rod, flat), made = part.Chamfer(Rim(part, 10, 0), size).Value.Shape, right = Less(rod.Chamfer(Rim(rod, 10, 0), size).Value.Shape, flat);
        Edge[] Inner(Shape shape) => Rim(shape, 10 - size, 0);
        Edge first = part.AllEdges().First(static e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle);
        Point3D seam = first.AllVertices()[0].Point;
        Shape half = Solid.Box(80, 80, 80, new Frame3D(Point3D.Origin.Translated(new Vector3D(0, 0, -50)), Direction3D.UnitZ, new Direction3D(seam.X, seam.Y, 0))).Value.Shape;
        Func<Shape, Shape>[] next =
        [
            s => s.Fillet(Inner(s), 0.3).Value.Shape,
            s => s.Chamfer(Inner(s), 0.12).Value.Shape,
            s => Less(s, Rod(-10 + (size / 2), 0, -60, 0.3, 90)),
            s => Less(s, Rod((10 - (size / 2)) * seam.X / 10, (10 - (size / 2)) * seam.Y / 10, -60, 0.3, 90)),
            s => Less(s, half),
        ];
        Assert.All(next, step =>
        {
            Shape one = step(made), other = step(right);
            Assert.True(one.Validate().IsValid);
            Assert.Equal(Volume(right) - Volume(other), Volume(made) - Volume(one), 1e-3);
        });
    }

    // As wide as the wall of the bore is thick, nothing of its end is left to stand on. Turned and 200 m out, the tool's edge along the wall's own took over 20 s to find that
    [Fact]
    public void A_round_as_wide_as_the_wall_is_refused_at_once()
    {
        Shape near = Less(Rod(0, 0, -30, 16.3, 30), Rod(0, 0, -40, 10.3, 50), Block(0, -2, -40, 12.4, 2, 10));
        Edge[] own = [.. near.AllEdges()];
        int[] rim = [.. Rim(near, 10.3, 0).Select(e => Array.FindIndex(own, o => o.IsSame(e)))];
        Transform3D place = Transform3D.Translation(new Vector3D(new Direction3D(3, -2, 1)) * 200e3) * Transform3D.Rotation(new Axis3D(new Point3D(3, 4, 5), new Direction3D(1, 2, 3)), Angle.FromDegrees(77));
        Shape part = near.Transformed(place, true).Value.Shape;
        Edge[] edges = [.. part.AllEdges()];
        using var limit = new CancellationTokenSource(TimeSpan.FromSeconds(15));
        Assert.True(part.Fillet([.. rim.Select(i => new EdgeFillet(edges[i], 6))], cancellationToken: limit.Token).IsFailure);
    }
}
