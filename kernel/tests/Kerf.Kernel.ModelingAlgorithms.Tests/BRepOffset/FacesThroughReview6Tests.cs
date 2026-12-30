// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// What review 6 of the drafts past what is beside them found: a countersink drafted steeper was refused where it runs on down its hole past its own
/// cone's apex (0.13.1 makes it); a pin drafted past its point came as two cones touching at it (in 0.13.1 too); and a pocket's ceiling carried on
/// past the pocket's own wall cut the top of a hole beside it off flat. Volumes by hand.
/// </summary>
public class FacesThroughReview6Tests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Cylinder(double r, double height, Point3D at, Direction3D along) => Solid.Cylinder(r, height, new Frame3D(at, along)).Value.Shape;

    private static Shape Cone(double r0, double r1, double z0, double z1) => Solid.Cone(r0, r1, z1 - z0, new Frame3D(new Point3D(0, 0, z0), Direction3D.UnitZ)).Value.Shape;

    private static Shape Cut(Shape s, Shape tool) => s.Cut(tool).Value.Shape;

    private static Shape One(Shape s) => s.Simplify().Value.Shape.AllSolids().Single();

    private static Face[] On<TSurface>(Shape s) where TSurface : Surface => [.. s.AllFaces().Where(static f => f.TryGetSurface(out Surface? own) && own is TSurface)];

    private static Result<ShapeWithHistory<Shape>> Drafted(Shape s, Face[] faces, double degrees, double z) =>
        s.Draft(faces, Direction3D.UnitZ, Angle.FromDegrees(degrees), new Plane3D(new Point3D(0, 0, z), Direction3D.UnitZ));

    // A block 40 by 30 by 20 with a hole of radius r right through it, and a countersink that widens from it at z = 20 - depth to r + wide at the top,
    // so its cone's apex is r depth / wide below that. Drafted about z, the cone goes through the circle it has there at the new angle, and meets
    // the hole where it is r in radius: lower down than its own apex was in each of these
    [Theory]
    [InlineData(3, 4, 4, 10, 18)]
    [InlineData(2, 3, 3, 15, 20)]
    [InlineData(4, 3, 5, 15, 20)]
    public void A_countersink_drafted_steeper_runs_on_down_its_hole_past_its_own_apex(double r, double depth, double wide, double degrees, double z)
    {
        double mouth = 20 - depth, slope = wide / depth, apex = mouth - r / slope, tan = Math.Tan(degrees * Math.PI / 180);
        Shape part = One(Cut(Cut(Box(-20, -15, 0, 20, 15, 20), Cylinder(r, 40, new Point3D(0, 0, -10), Direction3D.UnitZ)), Cone(r, r + wide + 3 * slope, mouth, 23)));
        double circle = (z - apex) * slope, end = z - (circle - r) / tan, top = circle + tan * (20 - z);
        Assert.InRange(end, 0.1, apex - 0.1);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<ConicalSurface>(part), degrees, z);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Empty(made.Diagnostics);
        Assert.Equal(24000 - Math.PI * r * r * end - Math.PI * (20 - end) / 3 * (r * r + r * top + top * top), Volume(made.Value.Shape), 5);
    }

    // A pin 2 in radius and 20 high, by itself and on a block, drafted 20 degrees about its foot: it comes to a point 5.49 up, and the cone's other
    // half went on from there to 5.28 in radius at the top, 446 of volume for the point's 23, valid and with nothing said. Drafted 5 degrees it
    // is a frustum
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_pin_drafted_past_its_point_is_refused_and_not_opened_again_past_it(bool onBlock)
    {
        Shape pin = Cylinder(2, 20, new Point3D(0, 0, 0), Direction3D.UnitZ);
        Shape part = onBlock ? One(Box(-10, -10, -5, 10, 10, 0).Fuse(pin).Value.Shape) : pin;
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<CylindricalSurface>(part), 20, 0);
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}");
        Assert.Equal(FeatureDiagnostics.DraftFaceFailed, made.Error!.Code);
        Assert.Contains("comes to a point before its end", made.Error!.Message, StringComparison.Ordinal);
        made = Drafted(part, On<CylindricalSurface>(part), 5, 0);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        double top = 2 - 20 * Math.Tan(5 * Math.PI / 180);
        Assert.Equal((onBlock ? 2000 : 0) + Math.PI * 20 / 3 * (4 + 2 * top + top * top), Volume(made.Value.Shape), 5);
    }

    // A boss 2 in radius from 20 to 40, drafted 10 degrees about a plane 20 below its foot: it would come to a point 11.3 up, below its foot, and came
    // widening upwards instead, 1.5 in radius at the foot and 5.1 at the top, with nothing said
    [Fact]
    public void A_boss_drafted_about_a_plane_from_which_it_ends_below_its_foot_is_refused_and_not_turned_the_other_way()
    {
        Shape part = One(Box(-10, -10, 0, 10, 10, 20).Fuse(Cylinder(2, 25, new Point3D(0, 0, 15), Direction3D.UnitZ)).Value.Shape);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<CylindricalSurface>(part), 10, 0);
        Assert.True(made.IsFailure, made.IsFailure ? "" : $"made {Volume(made.Value.Shape)}");
        Assert.Contains("comes to a point before its end", made.Error!.Message, StringComparison.Ordinal);
    }

    // The sweeps' near nb 601.5, its own dimensions: a drum that narrows upwards, a pocket in its side 12.792 from the axis with its wall at
    // y = 5.553 and its ceiling at z = 7.588, and beside it a round hole along x, 1.731 in radius about y = 6.967, z = 6.156, which breaks into the
    // pocket's wall. The side drafted 1.321 degrees about the foot moves out, and the hole goes on out with it, its top at 7.887. It came
    // with its top cut off flat at 7.588, the pocket's ceiling carried on past the pocket's own wall: 0.0424 of 12734, with nothing said. Refused; a
    // hole that is round all the way would be right too
    [Fact]
    public void A_pockets_ceiling_isnt_carried_on_past_the_pockets_wall_into_a_hole_beside_it()
    {
        const double h = 9.721811789889733, r = 14.173368665470448, lean = 0.06385959219832885, ceiling = 7.58765128676373;
        Shape part = Cone(r + lean * h, r - lean * h, -h, h);
        part = Cut(part, Box(12.791620328832241, -1.3148875517839982, 1.4472791984728057, 44.17336866547045, 5.55340192120215, ceiling));
        part = Cut(part, Cylinder(2.054367930672303, 57.45792307237736, new Point3D(8.872709405735467, 8.41991536105979, 2.5420769276226354), Direction3D.UnitZ));
        part = Cut(part, Cylinder(1.7308001521466303, 47.42550838525663, new Point3D(12.574491614743366, 6.967228783279298, 6.1564563636073695), Direction3D.UnitX));
        part = One(Cut(part, Cylinder(1.0710242696297467, 120, new Point3D(9.604758106942642, -60, -0.11722265710518887), Direction3D.UnitY)));
        // (atan 0.0230606162600936)
        Result<ShapeWithHistory<Shape>> made = Drafted(part, On<ConicalSurface>(part), Math.Atan(0.0230606162600936) * 180 / Math.PI, -h);
        Assert.True(made.IsFailure || !made.Value.Shape.AllFaces().Any(static f => f.TryGetSurface(out Surface? own) && own is PlaneSurface
                                                                                && f.AllVertices().All(static v => Math.Abs(v.Point.Z - ceiling) < 1e-6 && v.Point.Y > 5.6)),
                    "the hole's top is cut off flat in the plane of the pocket's ceiling");
    }
    // The sweeps' near nb 403.1, to three figures: a tapered drum cut off aslant by a plane at 45 degrees, x + z = 17.738, with a tapered post near its
    // edge that stands across the slant and out past the drum's side. The side moved 5.06 out: the slant goes on out behind the post, in a
    // piece apart from the rest of it. What is in the way between the two stood there before, so the piece is right. 0.13.1 refuses it; against
    // the same part built anew
    [Fact]
    public void A_slant_goes_on_out_behind_a_post_that_stands_across_it()
    {
        static Shape Part(double r)
        {
            Shape drum = Cone(r + 0.145 * 9.185, r - 0.145 * 9.185, -9.185, 9.185);
            Shape half = Cylinder(200, 200, new Point3D(17.738 / 2, 0, 17.738 / 2), new Direction3D(1, 0, 1));
            Shape post = Solid.Cone(4.570 + 0.150 * 8.885, 4.570 - 0.150 * 15.6, 24.485, new Frame3D(new Point3D(11.516, -0.355, -8.885), Direction3D.UnitZ)).Value.Shape;
            return One(Cut(drum, half).Fuse(post).Value.Shape);
        }
        Shape part = Part(12.284);
        Face side = On<ConicalSurface>(part).MaxBy(static f => f.AllVertices().Max(static v => -v.Point.X))!;
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([side], 5.06);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(Volume(Part(12.284 + 5.06 * Math.Sqrt(1 + 0.145 * 0.145))), Volume(made.Value.Shape), 4);
    }
}
