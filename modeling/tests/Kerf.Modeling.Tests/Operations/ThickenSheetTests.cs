// Faces that meet at bends, thickened as one sheet (decisions 88801 to 88804), against volumes worked out by hand: each was thickened by
// itself, so a wedge was missing outside a bend, and inside one the slabs' ends could stick out.
using Kerf.Construction;
using Kerf.Modeling.Tests.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class ThickenSheetTests
{
    private static Face Flat(params Point3D[] corners) => ShapeFactory.FromWire(ShapeFactory.Polygon(corners, closed: true).Value).Value;

    private static Sketch Sheet(params Face[] faces) => Sew(faces.Select(f => (IShape)f), new SheetOptions { MergeCoplanar = false }).Value;

    // Two flats 20 x 30, the second turned up from the first by an angle; the second starting at a height along the bend
    private static Face[] Flats(double degrees, double from = 0, double to = 30)
    {
        double c = 20 + 20 * Math.Cos(degrees * Math.PI / 180), s = 20 * Math.Sin(degrees * Math.PI / 180);
        return [Flat(new(0, 0, 0), new(20, 0, 0), new(20, 0, 30), new(0, 0, 30)), Flat(new(20, 0, from), new(c, s, from), new(c, s, to), new(20, 0, to))];
    }

    private static Part Right(Result<Part> thick, double volume, double within = 1e-8)
    {
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        Assert.DoesNotContain(thick.Diagnostics, d => d.Severity != Severity.Info);
        Assert.True(thick.Value.IsValid);
        Assert.Single(thick.Value.Solids());
        Assert.Equal(volume, thick.Value.Volume, within * volume);
        return thick.Value;
    }

    [Theory]
    [InlineData(1e-4)]
    [InlineData(1)]
    [InlineData(5)]
    [InlineData(45)]
    [InlineData(90)]
    [InlineData(120)]
    [InlineData(150)]
    public void Two_flats_are_one_sheet_mitred_at_the_bend(double degrees)
    {
        var sheet = Sheet(Flats(degrees));
        double wedge = 30 * Math.Tan(degrees * Math.PI / 360);
        // The normals look along -y, outside the bend
        Right(Thicken(sheet, 1), 1200 + wedge);
        Right(Thicken(sheet, -1), 1200 - wedge);
        // A bend under the tolerance is left as slabs, whose wedge outside, 2.6e-5, is within it
        Right(Thicken(sheet, 1, new() { BothDirections = true }), 2400, degrees < 0.01 ? 2e-8 : 1e-8);
        // The faces as a list, and with their normals disagreeing but one side up
        var faces = sheet.Faces();
        Right(Thicken(faces, 1), 1200 + wedge);
        if (degrees < 90)
            Right(Thicken(new[] { faces[0], (Face)faces[1].Reversed() }, 1, new() { NormalOverride = new(0, -1, 0) }), 1200 + wedge);
    }

    [Fact]
    public void Three_faces_at_a_corner_meet_at_their_planes_point()
    {
        var box = new Box(20, 30, 10);
        var tray = box.Faces().Where(f => f.Center().Z < 1).ToList();
        Right(Thicken(tray, 1), 22 * 32 * 11 - 6000);
        Right(Thicken(tray, -1), 6000 - 18 * 28 * 9);
        Right(Thicken(tray, 1, new() { BothDirections = true }), 22 * 32 * 11 - 18 * 28 * 9);
        Right(Thicken(box.Faces(), 1), 22 * 32 * 12 - 6000);
        Right(Thicken(box.Faces(), -1), 6000 - 18 * 28 * 8);
    }

    [Fact]
    public void Inside_a_bend_askew_to_the_sheets_edge_nothing_sticks_out()
    {
        // A pyramid's four sides on a base of 20 √2 square, 15 high: a face's plane is √200 from the axis, so moved in by 1 the inner
        // pyramid's base is less by √(1 + 200 / 225) each side, and its sides end square to themselves. Slabs gave 1107.7068
        Point3D[] foot = [new(20, 0, 0), new(0, 20, 0), new(-20, 0, 0), new(0, -20, 0)];
        var top = new Point3D(0, 0, 15);
        var sheet = Sheet([.. Enumerable.Range(0, 4).Select(i => Flat(top, foot[i], foot[(i + 1) % 4]))]);
        double side = foot[0].DistanceTo(foot[1]), slope = Math.Sqrt(200 + 225);
        // Each side: a triangle, and 1 in from it one whose two bends have moved in along the face by the tangent of half the turn
        double turn = Math.Acos(200.0 / 425), move = Math.Tan(turn / 2), bend = Math.Sqrt(400 + 225);
        double Area(double moved)
        {
            // Both bends moved in, the foot not: the triangle scales about its foot's middle by its height over the foot
            double lost = moved * bend / (side / 2);
            return side * slope / 2 * Math.Pow((slope - lost) / slope, 2);
        }
        double inward = 4 * (Area(0) + 4 * Area(move / 2) + Area(move)) / 6, outward = 4 * (Area(0) + 4 * Area(-move / 2) + Area(-move)) / 6;
        Right(Thicken(sheet, 1), outward);
        Right(Thicken(sheet, -1), inward);
    }

    [Fact]
    public void Curved_faces_are_carried_on_straight_at_a_bend()
    {
        Part cup = new Cylinder(10, 20);
        var open = cup.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder || f.Center().Z < 0).ToList();
        Right(Thicken(open, 1), Math.PI * (121 * 21 - 100 * 20));
        Right(Thicken(open, -1), Math.PI * (100 * 20 - 81 * 19));
        // A dome and its floor, 1 in: the ball of 9 above the floor's inside. Slabs gave 822.05
        Part dome = new Sphere(10) - Placement.Translation(0, 0, -10) * new Box(40, 40, 20);
        double hemisphere = 2000 * Math.PI / 3;
        Right(Thicken(dome.Faces(), 1), 2 * Math.PI * 1331 / 3 + 121 * Math.PI - hemisphere);
        Right(Thicken(dome.Faces(), -1), hemisphere - Math.PI * (81 * 8 - (729 - 1) / 3.0));
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(5)]
    public void A_slight_bend_beside_a_curved_face_is_mitred_not_closed_by_a_tolerance(double degrees)
    {
        // A quarter of a cylinder of 10 and a flat that leaves its top turned down by the angle: under 5.7° the kernel took them for smooth
        double angle = degrees * Math.PI / 180;
        var arc = new ThreePointArc(new Point3D(0, 10, 0), new Point3D(-10 * Math.Sin(Math.PI / 4), 10 * Math.Cos(Math.PI / 4), 0), new Point3D(-10, 0, 0));
        var line = new Line(new Point3D(20 * Math.Cos(angle), 10 - 20 * Math.Sin(angle), 0), new Point3D(0, 10, 0));
        Face Up(IShape curve) => Sweeps.Extrude((Shape)curve.AsShape().Edges()[0], new Vector3D(0, 0, 30)).Value.Shape.AllFaces()[0];
        var sheet = Sheet(Up(line), Up(arc));
        double mitre = Math.Tan(angle / 2), outer = 30 * (Math.PI * (121 - 100) / 4 + 20 + mitre);
        var sides = new[] { 1, -1 }.Select(t => Thicken(sheet, t).Value).OrderBy(p => p.Volume).ToList();
        Assert.All(sides, p => Assert.Single(p.Solids()));
        Assert.All(sides, p => Assert.InRange(p.Edges().Max(e => e.Tolerance), 0, 1e-4));
        Assert.Equal(outer, sides[1].Volume, 1e-7 * outer);
        // Inside, the flat's far side, y = 10 - x tan a - 1 / cos a, meets the circle of 9 at H: the outline's corners, then the two arcs' caps
        double t = Math.Tan(angle), c = 10 - 1 / Math.Cos(angle), x = (t * c - Math.Sqrt(81 * (1 + t * t) - c * c)) / (1 + t * t);
        x = Math.Abs(x) < 1 ? x : (t * c + Math.Sqrt(81 * (1 + t * t) - c * c)) / (1 + t * t);
        (double X, double Y) h = (x, c - x * t), end = (20 * Math.Cos(angle), 10 - 20 * Math.Sin(angle));
        (double X, double Y)[] corners = [end, (0, 10), (-10, 0), (-9, 0), h, (end.X - Math.Sin(angle), end.Y - Math.Cos(angle))];
        double area = 0.5 * Math.Abs(corners.Select((p, k) => p.X * corners[(k + 1) % 6].Y - p.Y * corners[(k + 1) % 6].X).Sum());
        static double Cap(double r, double turn) => 0.5 * r * r * (turn - Math.Sin(turn));
        double inner = 30 * (area + Cap(10, Math.PI / 2) - Cap(9, Math.PI / 2 - Math.Atan2(-h.X, h.Y)));
        Assert.Equal(inner, sides[0].Volume, 1e-7 * inner);
    }

    [Fact]
    public void Where_no_mitre_can_be_built_the_bend_is_round_and_said()
    {
        // Two crossing pipes, thickened inwards: outside the bend where they meet, neither runs on straight along its own lines
        Part pipes = new Cylinder(10, 30) + Placement.Rotation(x: Angle.RightAngle) * new Cylinder(6, 40);
        var thick = Thicken(pipes.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder), -1);
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        Assert.Single(thick.Value.Solids());
        var said = Assert.Single(thick.Diagnostics, d => d.Severity == Severity.Warning);
        Assert.Equal(ModelingDiagnostics.ThickenCornerRounded, said.Code);
        Assert.Equal(2, said.Values.Single(v => v.Name == "count").Value);
        // The slabs alone hold 2322.88, and a mitre would hold more than the round
        Assert.InRange(thick.Value.Volume, 2360, 2375);
        // A lid with its edges rounded by 2, 1 outwards: the rounds meet at corners that run out to nothing at the top. Its slabs hold
        // 416 + 2.5 (42 pi + 16), and each corner a fan of radius 1 about its edge, integrated along it: 2.2532 each
        var box = new Box(20, 30, 10);
        Part lid = box.Fillet(box.Edges().Where(e => e.Center().Z > 4), 2);
        var rounded = Thicken(lid.Faces().Where(f => f.Center().Z > 2.9), 1);
        Assert.Equal(ModelingDiagnostics.ThickenCornerRounded, Assert.Single(rounded.Diagnostics, d => d.Severity == Severity.Warning).Code);
        Assert.Equal(794.87999345954, rounded.Value.Volume, 1e-6);
    }

    [Theory]
    [InlineData(5)]
    [InlineData(90)]
    public void Faces_that_lie_edge_to_edge_are_joined_though_they_share_no_edge(double degrees)
    {
        double wedge = 30 * Math.Tan(degrees * Math.PI / 360);
        var flats = Flats(degrees);
        Right(Thicken(flats, 1), 1200 + wedge);
        Right(Thicken(flats, -1), 1200 - wedge);
        Right(Thicken(flats, 1, new() { BothDirections = true }), 2400);
        // A sheet of coplanar faces side by side is as it was
        Right(Thicken(Flats(0), 1), 1200);
    }

    [Fact]
    public void The_faces_edges_and_tags_are_followed_through_a_bend()
    {
        foreach (var flats in new[] { Sheet(Flats(30)), new Sketch(Flats(30).Select(f => (Shape)f)) })
            foreach (var amount in new[] { 1, -1 })
            {
                var tagged = TagCorpusTests.Tagged("s", flats);
                var part = Thicken(tagged, amount).Value;
                Assert.All(tagged.Tags, t => Assert.True(part.Tagged(t).IsSuccess, t));
            }
        var sheet = Sheet(Flats(30));
        var thick = Thicken(sheet, 1).Value;
        // Each face's far side
        Assert.All(sheet.Faces(), f => Assert.Single(thick.FacesDerivedFrom([f], sheet, directly: true).Value));
        // A free edge's wall, and none from the bend
        Assert.All(sheet.Edges(), e => Assert.Equal(Math.Abs(e.Center().X - 20) > 1e-6 ? 1 : 0, thick.FacesDerivedFrom([e], sheet, directly: true).Value.Count()));
    }

    [Theory]
    [InlineData(1e4)]
    [InlineData(1e6)]
    public void Far_from_the_origin_the_sheet_is_the_same(double far)
    {
        var tray = ((Part)new Box(20, 30, 10)).Faces().Where(f => f.Center().Z < 1).Select(f => (Shape)f);
        var moved = Placement.Translation(far, -far, far) * new Sketch(tray);
        Right(Thicken(moved.Faces(), 1), 22 * 32 * 11 - 6000, 1e-7);
        Right(Thicken(moved.Faces(), -1), 6000 - 18 * 28 * 9, 1e-7);
    }

    [Fact]
    public void A_sheet_whose_far_sides_share_no_point_at_a_corner_is_warned_of_and_kept_as_slabs()
    {
        Point3D top = new(0, 0, 0), east = new(10, 0, 2), north = new(0, 10, -2), west = new(-10, 0, 3), south = new(0, -10, -1);
        var sheet = Sheet(Flat(top, east, north), Flat(top, north, west), Flat(top, west, south), Flat(top, south, east));
        foreach (var both in new[] { false, true })
        {
            var thick = Thicken(sheet, 0.5, new() { BothDirections = both });
            Assert.True(thick.IsSuccess);
            var warning = Assert.Single(thick.Diagnostics, d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined);
            Assert.Contains("no one point", warning.Message, StringComparison.Ordinal);
            Assert.Contains("a gap", warning.Message, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void An_open_fan_is_warned_of_outside_its_bends_and_joined_inside()
    {
        Point3D top = new(0, 0, 15), east = new(20, 0, 0), north = new(0, 20, 0), west = new(-20, 0, 0), south = new(0, -20, 0);
        var fan = Sheet(Flat(top, east, north), Flat(top, north, west), Flat(top, west, south));
        var outside = Thicken(fan, 1);
        Assert.True(outside.IsSuccess);
        var warning = Assert.Single(outside.Diagnostics, d => d.Code == ModelingDiagnostics.ThickenCornerNotJoined);
        Assert.Contains("where the sheet ends", warning.Message, StringComparison.Ordinal);
        Assert.Empty(Thicken(fan, -1).Diagnostics.Where(d => d.Severity != Severity.Info));
    }
}
