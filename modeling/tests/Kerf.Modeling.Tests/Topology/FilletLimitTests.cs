using Kerf.Fillets;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Fillets and chamfers where the geometry just fits, compared with the true answer by volume and area (decision 1847;
/// the kernel's docs/fillet-design.md). Radius 10 on a 10 mm cube used to fail where 9.999999 worked.
/// </summary>
public class FilletLimitTests
{
    private const double QuarterLoss = 1 - Math.PI / 4;

    private static Edge At(Shape shape, double x, double y, double z) =>
        shape.Edges().OrderBy(e => Math.Sqrt(Math.Pow(e.Center().X - x, 2) + Math.Pow(e.Center().Y - y, 2) + Math.Pow(e.Center().Z - z, 2))).First();

    private static void Same(Part part, double volume, double? area = null, int? faces = null)
    {
        Assert.True(part.IsValid);
        Assert.Equal(volume, part.Volume, 1e-6 * volume);
        if (area is { } a)
        {
            Assert.Equal(a, part.Area, 1e-6 * a);
        }
        if (faces is { } f)
        {
            Assert.Equal(f, part.Faces().Count);
        }
    }

    [Fact]
    public void The_radius_of_a_whole_cube_side_works_as_the_one_just_below_does()
    {
        var box = new Box(10, 10, 10);
        // A quarter of a cylinder: 785.398, with its two end faces, the two faces it doesn't touch and the fillet
        Same(Fillet(box, [At(box, 5, 5, 0)], 10).Value, Math.PI / 4 * 1000, faces: 5);
        Assert.True(Math.Abs(Fillet(box, [At(box, 5, 5, 0)], 10 - 1e-6).Value.Volume - Math.PI / 4 * 1000) < 1e-3);
    }

    [Fact]
    public void A_hair_past_the_limit_is_the_limit()
    {
        var box = new Box(10, 10, 10);
        Same(Fillet(box, [At(box, 5, 5, 0)], 10 + 1e-8).Value, Math.PI / 4 * 1000, faces: 5);
    }

    [Theory]
    [InlineData(5, 10, 0, 10, 30)] // along Z: the 10 wide face goes, and the 20 wide one is cut back
    [InlineData(0, 10, 15, 20, 10)] // along X: the 20 wide face goes, the 30 wide one is cut back
    [InlineData(5, 0, 15, 10, 20)] // along Y
    public void A_radius_equal_to_the_narrower_face(double x, double y, double z, double radius, double length)
    {
        var box = new Box(10, 20, 30);
        Same(Fillet(box, [At(box, x, y, z)], radius).Value, 6000 - QuarterLoss * radius * radius * length, faces: 6);
    }

    [Fact]
    public void Two_fillets_meet_on_the_middle_of_a_face()
    {
        var box = new Box(10, 10, 10);
        Same(Fillet(box, [At(box, 5, 0, 5), At(box, -5, 0, 5)], 5).Value, 1000 - 2 * QuarterLoss * 25 * 10, faces: 7);
    }

    [Fact]
    public void A_plates_end_rounded_right_through_its_thickness()
    {
        var plate = new Box(40, 30, 4);
        Same(Fillet(plate, [At(plate, 20, 0, 2), At(plate, 20, 0, -2)], 2).Value, 4800 - 2 * QuarterLoss * 4 * 30, faces: 7);
    }

    [Fact]
    public void Four_long_edges_make_a_cylinder()
    {
        var bar = new Box(10, 10, 40);
        Same(Fillet(bar, bar.Edges().Where(e => Math.Abs(e.Center().Z) < 1e-9), 5).Value, Math.PI * 25 * 40, 2 * Math.PI * 25 + 2 * Math.PI * 5 * 40);
    }

    [Fact]
    public void Faces_at_any_angle_have_their_limit_too()
    {
        // The edges of a hexagon and a triangle at the radius of the circle inside them
        var hexagon = Extrude(new RegularPolygon(10, 6), 20).Value;
        double apothem = 10 * Math.Cos(Math.PI / 6);
        var hexEdges = hexagon.Edges().Where(e => e.Length > 15);
        Assert.Equal(apothem, ((Shape)hexagon).FilletRadiusBound(hexEdges).Value!.Value.Value, 1e-9);
        Same(Fillet(hexagon, hexEdges, apothem).Value, Math.PI * apothem * apothem * 20);

        var triangle = Extrude(new RegularPolygon(10, 3), 30).Value;
        var triEdges = triangle.Edges().Where(e => e.Length > 25);
        Same(Fillet(triangle, triEdges, 5).Value, Math.PI * 25 * 30);
    }

    [Fact]
    public void A_box_moved_turned_or_mirrored_is_the_same()
    {
        var box = new Box(10, 10, 10);
        Part moved = (Part)(Placement.Translation(3, 4, 5) * Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)) * (Shape)box);
        Edge edge = moved.Edges().First();
        Same(Fillet(moved, [edge], 10).Value, Math.PI / 4 * 1000, faces: 5);

        Part mirrored = (Part)Mirror([(Shape)box], Frame3D.YZ);
        Same(Fillet(mirrored, [At(mirrored, -5, 5, 0)], 10).Value, Math.PI / 4 * 1000, faces: 5);
        Same(Chamfer(mirrored, [At(mirrored, -5, 5, 0)], 10).Value, 500, faces: 5);
    }

    [Fact]
    public void A_concave_edge_fills_up_to_the_limit()
    {
        // An L: a ledge 20 wide and a wall 20 high
        Part l = (Part)(new Box(30, 30, 10) + Placement.Translation(-10, 0, 15) * new Box(10, 30, 20));
        Edge inside = At(l, -5, 0, 5);
        Same(Fillet(l, [inside], 20).Value, l.Volume + QuarterLoss * 400 * 30);
    }

    [Fact]
    public void Chamfers_of_the_whole_width()
    {
        var box = new Box(10, 10, 10);
        Same(Chamfer(box, [At(box, 5, 5, 0)], 10).Value, 500, 300 + 100 * Math.Sqrt(2), 5);
        Same(Chamfer(box, [At(box, 5, 0, 5), At(box, -5, 0, 5)], 5).Value, 750);
        var four = box.Edges().Where(e => Math.Abs(e.Center().Z) < 1e-9);
        Same(Chamfer(box, four, 5).Value, 500);

        // Two lengths: the whole of the 10 wide face and half of the 20 wide one, and the whole of both
        var wide = new Box(10, 20, 30);
        Edge edge = At(wide, 5, 10, 0);
        Face onNarrow = wide.Faces().First(f => Math.Abs(f.Center().Y - 10) < 1e-9);
        Same(Chamfer(wide, [edge], 10, 10, onNarrow).Value, 6000 - 50 * 30);
        Same(Chamfer(wide, [edge], 20, 10, wide.Faces().First(f => Math.Abs(f.Center().X - 5) < 1e-9)).Value, 3000);
    }

    [Fact]
    public void What_works_below_a_limit_is_left_to_the_fillet_algorithm()
    {
        // The sliver ChFi3d leaves just below is as it was, as nothing here runs unless it has failed
        var box = new Box(10, 10, 10);
        Assert.Equal(7, Fillet(box, [At(box, 5, 5, 0)], 10 - 1e-6).Value.Faces().Count);
        Assert.Equal(7, Fillet(box, [At(box, 5, 5, 0)], 5).Value.Faces().Count);
        Assert.Equal(7, Chamfer(box, [At(box, 5, 5, 0)], 10 - 1e-6).Value.Faces().Count);
    }

    [Fact]
    public void A_shape_made_this_way_can_be_used_further()
    {
        var box = new Box(20, 10, 10);
        Part once = Fillet(box, [At(box, 0, 5, 5)], 10).Value; // the edge along X
        Assert.True(((Shape)(once - new Cylinder(1, 40))).IsValid);
        Assert.True(once.Tessellate(0.1).Value.Triangles.Count > 0);
        Edge curved = once.Edges().First(e => e.GeometryKind == GeometryKind.Circle);
        Assert.True(Fillet(once, [curved], 0.5).Value.IsValid);
    }

    [Fact]
    public void A_radius_just_above_the_limit_fails_and_says_what_the_limit_is()
    {
        var box = new Box(10, 10, 10);
        var failed = Fillet(box, [At(box, 5, 5, 0)], 10.001);
        Assert.True(failed.IsFailure);
        Assert.Equal(ModelingDiagnostics.FilletFailed, failed.Error!.Code);
        Assert.Contains("the most that fits is 10,", failed.Error.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(11)]
    [InlineData(15)]
    public void A_radius_above_the_limit_goes_past_both_faces_and_says_what_the_limit_is(double radius)
    {
        // The box within the round's circle, a depth at a time (kernel decision 88714)
        var box = new Box(10, 10, 10);
        var made = Fillet(box, [At(box, 5, 5, 0)], radius).Value;
        const int steps = 200000;
        double took = Enumerable.Range(0, steps).Sum(i => (i + 0.5) * 10 / steps is var depth
            ? Math.Min(10, radius - Math.Sqrt(radius * radius - (radius - depth) * (radius - depth))) : 0) * 10 / steps * 10;
        Assert.Equal(1000 - took, made.Volume, 1e-4);
        var warned = Fillet(box, [At(box, 5, 5, 0)], radius).Diagnostics.Single(d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.True(warned.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(10, limit, 1e-8);
    }

    [Fact]
    public void Too_large_counts_the_edge_opposite()
    {
        var box = new Box(10, 10, 10);
        var failed = Fillet(box, [At(box, 5, 0, 5), At(box, -5, 0, 5)], 6);
        Assert.Contains("the most that fits is 5,", failed.Error!.Message, StringComparison.Ordinal);
        var chamfer = Chamfer(box, [At(box, 5, 5, 0)], 11);
        Assert.Equal(ModelingDiagnostics.ChamferFailed, chamfer.Error!.Code);
        Assert.Contains("the most that fits is 10,", chamfer.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_limit_with_corners_is_built()
    {
        // A sphere's worth of edges: one exact face (decision 1908)
        var box = new Box(10, 10, 10);
        var made = Fillet(box, box.Edges(), 5);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(GeometryKind.Sphere, Assert.Single(made.Value.Faces()).GeometryKind);
        Assert.True(Fillet(box, box.Edges(), 4.99).IsSuccess);
    }

    [Fact]
    public void MaxFillet_finds_the_limit_itself()
    {
        var box = new Box(10, 10, 10);
        Assert.Equal(10, box.FindMaximumFilletRadius([At(box, 5, 5, 0)]).Value);
        Assert.Equal(5, box.FindMaximumFilletRadius([At(box, 5, 0, 5), At(box, -5, 0, 5)]).Value);
        // Below it, for what can't yet be built, by the search as it was
        double all = box.FindMaximumFilletRadius(box.Edges()).Value;
        Assert.InRange(all, 4.9, 5);
    }

    [Fact]
    public void MaxFillet_returns_what_worked_when_its_last_try_fails()
    {
        // It used to throw, having found radii that work, because the last of its ten tries didn't
        var cylinder = new Cylinder(5, 20);
        var rim = cylinder.Edges().Where(e => Math.Abs(e.Center().Z - 10) < 1e-9 && e.GeometryKind == GeometryKind.Circle);
        Assert.InRange(cylinder.FindMaximumFilletRadius(rim).Value, 4.9, 5);
    }

    [Fact]
    public void A_hole_through_the_face_cut_back_is_drilled_through_the_round()
    {
        // A hole in the face used up at the limit: ChFi3d fails, and the round cut through builds it (kernel decision 3188), the
        // rounded block drilled, as rounding and drilling commute. The hole, along y about x = 3, z = 12, runs from y = -10 to the
        // round (x + 5)^2 + y^2 = 100: over its disc, 10 + sqrt(100 - (8 + u)^2), 50.0768642665139 by scipy's dblquad
        Part holed = (Part)(new Box(10, 20, 30) - Placement.Translation(3, 0, 12) * Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * new Cylinder(1, 40));
        var made = Fillet(holed, [At(holed, 5, 10, 0)], 10);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(30 * (200 - 100 * (1 - Math.PI / 4)) - 50.0768642665139, made.Value.Volume, 1e-6);
    }

    [Theory]
    [InlineData(1, false)]
    [InlineData(5.7, false)]
    [InlineData(5.74, true)] // just past 0.1 radians, what the fillet algorithm calls tangent
    [InlineData(45, true)]
    public void A_far_edge_the_algorithm_calls_tangent_is_no_limit(double degrees, bool limits)
    {
        // The top runs from (0,0) to (5,0) and then falls away by this angle; the side at x = 0 is well over 5 deep
        double fall = 20 * Math.Tan(degrees * Math.PI / 180), bottom = -fall - 10;
        Part shape = Extrude(new Polygon(new Point3D(0, 0, 0), new Point3D(0, bottom, 0), new Point3D(25, bottom, 0), new Point3D(25, -fall, 0), new Point3D(5, 0, 0)), 30).Value;
        double? limit = ((Shape)shape).FilletRadiusBound([At(shape, 0, 0, 15)]).Value?.Value;
        Assert.NotNull(limit);
        Assert.Equal(limits, Math.Abs(limit.Value - 5) < 1e-9);
    }

    [Fact]
    public void A_slanted_end_that_runs_out_through_two_faces_is_built_at_the_limit()
    {
        // A prism cut on the slant: its top is the slant for y < 2.679 and flat at z = 20 past it, so the fillet of 10 on the edge
        // at x = -5, y = 5, which uses up both its faces, ends on the flat top near the edge and on the slant further in. ChFi3d
        // fails at 10; it's built now (unit 18D), the length along the edge at each point of the section the least of the two
        Part cut = (Part)(new Box(10, 10, 40) - Placement.Translation(0, 0, 30) * Placement.Rotation(Angle.FromDegrees(30), Angle.FromDegrees(0), Angle.FromDegrees(0)) * new Box(40, 40, 20));
        Edge longest = cut.Edges().OrderByDescending(e => e.Length).First();
        double slope = Math.Tan(Math.PI / 6), low = cut.Vertices().Where(v => v.Y < -4.9).Max(v => v.Z); // the slant's z at y = -5
        double Top(double y) => Math.Min(20, low + slope * (y + 5));

        // The spandrel by depth v = 5 - y from the edge's face y = 5: x runs from -5 to -5 + 10 - sqrt(100 - (10 - v)^2); in the
        // angle, v = 10 (1 - cos phi), smooth, split where the top turns
        double turns = 5 - ((20 - low) / slope - 5), taken = 0; // the depth where the slant reaches the flat top
        double[] nodes = [-0.9739065285171717, -0.8650633666889845, -0.6794095682990244, -0.4333953941292472, -0.1488743389816312, 0.1488743389816312, 0.4333953941292472, 0.6794095682990244, 0.8650633666889845, 0.9739065285171717];
        double[] weights = [0.0666713443086881, 0.1494513491505806, 0.2190863625159820, 0.2692667193099963, 0.2955242247147529, 0.2955242247147529, 0.2692667193099963, 0.2190863625159820, 0.1494513491505806, 0.0666713443086881];
        double[] cuts = [0, Math.Acos(1 - turns / 10), Math.PI / 2];
        for (int k = 0; k < 2; k++)
        {
            for (int sub = 0; sub < 40; sub++)
            {
                double a = cuts[k] + (cuts[k + 1] - cuts[k]) * sub / 40, b = cuts[k] + (cuts[k + 1] - cuts[k]) * (sub + 1) / 40;
                for (int g = 0; g < 10; g++)
                {
                    double phi = (a + b) / 2 + (b - a) / 2 * nodes[g], v = 10 * (1 - Math.Cos(phi));
                    taken += (b - a) / 2 * weights[g] * (10 - 10 * Math.Sin(phi)) * (Top(5 - v) + 20) * 10 * Math.Sin(phi);
                }
            }
        }
        Part made = Fillet(cut, [longest], 10).Value;
        Assert.True(made.IsValid);
        Assert.Equal(cut.Volume - taken, made.Volume, 1e-6 * made.Volume);
        Assert.Equal(made.Volume, Fillet(cut, [longest], 10 - 1e-9).Value.Volume, 1e-9);

        // MaxFillet gives the limit, which builds, where it gave the width less twice the shape's tolerance (decision 2047)
        SizeBound limit = cut.Shape.FilletRadiusBound([longest]).Value!.Value;
        Assert.Equal(10, limit.Value);
        Assert.Equal(1e-7, limit.Tolerance, 1e-20);
        Assert.Equal(10, cut.FindMaximumFilletRadius([longest]).Value);
        Assert.True(Fillet(cut, [longest], limit.SafeMaximum).IsSuccess);
    }

    [Fact]
    public void History_names_the_new_face_and_what_went()
    {
        var box = new Box(10, 10, 10);
        Edge edge = At(box, 5, 5, 0);
        Part made = Fillet(box, [edge], 10).Value;
        var history = made.History!.ToHistory();
        Assert.Single(history.Generated(edge));
        Assert.True(history.IsRemoved(edge));
        Face fillet = (Face)history.Generated(edge)[0];
        Assert.Equal(GeometryKind.Cylinder, fillet.GeometryKind);
        Assert.Contains(made.Faces(), f => f.IsSame(fillet));

        // The two faces it used up are gone, the two it doesn't touch are as they were, and the two ends are cut
        Face used = box.Faces().First(f => Math.Abs(f.Center().X - 5) < 1e-9);
        Assert.True(history.IsRemoved(used));
        Face untouched = box.Faces().First(f => Math.Abs(f.Center().X + 5) < 1e-9);
        Assert.False(history.IsRemoved(untouched));
        Face end = box.Faces().First(f => Math.Abs(f.Center().Z - 5) < 1e-9);
        Assert.False(history.IsRemoved(end));
        Assert.Single(history.Modified(end));
    }
}
