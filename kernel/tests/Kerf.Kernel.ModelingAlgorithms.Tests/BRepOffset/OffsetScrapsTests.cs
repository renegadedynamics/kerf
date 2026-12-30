// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>The scraps an offset inwards leaves beside what it should make, dropped only where that is proved (decision 96152).</summary>
public class OffsetScrapsTests
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static readonly OffsetOptions All = new() { IntersectAllFaces = true };

    // A bar with seven slots round it: a rod of radius 12, 18.5 high, less seven slots 2.5 wide down to 7.5 of its middle
    private static Solid Castle()
    {
        Shape bar = Solid.Cylinder(12, 18.5).Value.Shape;
        for (int i = 0; i < 7; i++)
        {
            bar = bar.Cut(Box(7.5, -1.25, -1, 27.5, 1.25, 20).Moved(new Placement(new Transform3D().WithRotation(new Axis3D(new Point3D(), new Direction3D(0, 0, 1)), (11 + 360.0 * i / 7) * Math.PI / 180)))).Value.Shape;
        }
        return bar.AllSolids().Single();
    }

    // What is left is a prism on seven sides, 7.5 less the distance from its middle. The offset of the rounds between the slots left seven slivers beside it
    [Fact]
    public void The_slivers_of_a_slotted_bar_are_dropped()
    {
        Solid castle = Castle();
        const double t = 7.124;
        double left = 7 * (7.5 - t) * (7.5 - t) * Math.Tan(Math.PI / 7) * (18.5 - 2 * t);
        foreach (var made in new[] { castle.AsShape().Offset(-t, All), castle.AsShape().ThickSolid([], -t, All) })
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
            Solid one = Assert.Single(made.Value.Shape.AllSolids());
            Assert.Equal(left, one.AsShape().IntegrateVolume().Value, 1e-8);
            Assert.Empty(made.Diagnostics);
            // What the history gives is in what was made
            var held = new HashSet<Shape>(made.Value.Shape.AllFaces().Select(static f => (Shape)f), ShapeComparer.Same);
            Shape[] images = [.. castle.AsShape().AllFaces().SelectMany(f => made.Value.History.Generated(f).Concat(made.Value.History.Modified(f))).Where(static s => s.Type == ShapeKind.Face)];
            Assert.Equal(held.Count, images.Distinct(ShapeComparer.Same).Count());
            Assert.All(images, i => Assert.Contains(i, held));
        }
    }

    // Two boxes joined by a bar thinner than two walls: a room in each. The second is only just wider than two walls, by the amount given
    [Theory]
    [InlineData(1)]
    [InlineData(0.1)]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void A_room_only_just_deeper_than_the_wall_is_kept_or_the_solid_refused(double over)
    {
        const double t = 2.5;
        double b = 2 * t + over;
        Shape part = Box(0, 0, 0, 20, 20, 20).Fuse(Box(20, 8, 8, 40, 12, 12)).Value.Shape.Fuse(Box(40, 10 - b / 2, 10 - b / 2, 40 + b, 10 + b / 2, 10 + b / 2)).Value.Shape;
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Shape one = part.AllSolids().Single();
            // What the engine made, unchecked: what it made of the small room is what is given, or nothing is
            if (!one.Offset(-t, All with { Join = join, CheckResult = false }).TryGetValue(out ShapeWithHistory<Shape>? unchecked1))
            {
                // Round joins make nothing of a neck, as they never did
                Assert.Equal(JoinKind.Arc, join);
                continue;
            }
            Shape raw = unchecked1.Shape;
            Assert.Empty(OffsetScraps.Find(one, -t, raw, default));
            Assert.Equal(over > 1e-4 ? 2 : raw.AllSolids().Length, raw.AllSolids().Length);
            var made = one.Offset(-t, All with { Join = join });
            if (made.TryGetValue(out ShapeWithHistory<Shape>? offset))
            {
                Assert.Equal(raw.AllSolids().Length, offset.Shape.AllSolids().Length);
                Assert.Equal(15 * 15 * 15 + (raw.AllSolids().Length - 1) * over * over * over, offset.Shape.IntegrateVolume().Value, 1e-8);
            }
            else
            {
                Assert.True(over < 0.1, made.Error!.Message);
            }
        }
    }

    private static List<Solid> Found(params Shape[] beside) =>
        OffsetScraps.Find(Box(0, 0, 0, 20, 20, 20), -2, Compound.Create([Box(2, 2, 2, 18, 18, 18), .. beside]), default);

    [Fact]
    public void Only_what_is_nearer_than_the_distance_all_through_is_a_scrap()
    {
        Assert.Single(Found(Box(0.1, 3, 3, 1.9, 17, 17)));
        Assert.Equal(2, Found(Box(0.1, 3, 3, 1.9, 17, 17), Box(5, 5, 0.5, 6, 6, 1)).Count);
        // As deep as the wall, or within a thousandth of it
        Assert.Empty(Found(Box(0.1, 3, 3, 2, 17, 17)));
        Assert.Empty(Found(Box(0.1, 3, 3, 1.9985, 17, 17)));
        Assert.Empty(Found(Box(0.1, 3, 3, 2.0001, 17, 17)));
    }

    // Its corners, edges and faces all lie in the wall, and its middle is a room
    [Fact]
    public void A_solid_whose_skin_is_in_the_wall_and_whose_middle_is_not_is_kept()
    {
        Shape round = Solid.Sphere(9).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(10, 10, 10))));
        Assert.Empty(Found(Box(1, 1, 1, 19, 19, 19)));
        Assert.Empty(Found(round));
    }

    // Where the boxes are too many to look at, nothing is proved
    [Fact]
    public void What_would_take_too_long_to_prove_is_kept()
    {
        Assert.Empty(Found(Box(0.1, 0.1, 0.1, 19.9, 19.9, 19.9).Cut(Box(1.9975, 1.9975, 1.9975, 18.0025, 18.0025, 18.0025)).Value.Shape));
        Assert.InRange(OffsetScraps.s_boxes, 1, 20_001);
    }

    // A comb whose moved faces cross so far that its piece holds a point just as deep as a scrap may be. No box that holds that point is ever
    // decided, and all 20,000 went on halving the one about it
    [Fact]
    public void A_piece_with_a_point_just_as_deep_as_a_scrap_may_be_is_given_up_at_once()
    {
        const double t = 5.6377;
        Shape comb = Box(0, 0, 0, 37.56, 22.7, 17.7);
        foreach (var (x, y, turned) in new[] { (6.1807, 22.5252, 0.0), (11.7390, 22.5950, -6.3660), (18.8674, 23.7483, 0), (25.8047, 23.5640, 0), (30.5468, 22.5245, 4.8361) })
        {
            comb = comb.Cut(Box(-0.8, -11.55, -1, 0.8, 11.55, 19).Moved(new Placement(new Transform3D().WithRotation(new Axis3D(new Point3D(), new Direction3D(0, 0, 1)), turned * Math.PI / 180)))
                                                                .Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, 0))))).Value.Shape;
        }
        Shape one = comb.AllSolids().Single(), raw = one.Offset(-t, All with { CheckResult = false }).Value.Shape;
        Assert.Empty(OffsetScraps.Find(one, -t, raw, default));
        Assert.InRange(OffsetScraps.s_boxes, 20, 2_000);
    }

    [Fact]
    public void Outwards_and_alone_there_is_no_scrap()
    {
        Shape box = Box(0, 0, 0, 20, 20, 20), scrap = Box(0.1, 3, 3, 1.9, 17, 17);
        Assert.Empty(OffsetScraps.Find(box, 2, Compound.Create([box, scrap]), default));
        Assert.Empty(OffsetScraps.Find(box, -2, scrap, default));
    }
}
