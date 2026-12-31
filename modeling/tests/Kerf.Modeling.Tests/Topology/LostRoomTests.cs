using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// Hollows and offsets that lost a room, valid and with nothing said, until the kernel's decision 4088. The right volumes are worked out here from the
/// sizes; points inside and outside the walls, near corners too, are asked as well, as a right volume alone doesn't show the shape is.
/// </summary>
public class LostRoomTests
{
    private static Part Box(double x0, double y0, double z0, double x1, double y1, double z1) => Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0);

    private static readonly ModelOffsetOptions Mitred = new() { Join = JoinKind.Intersection };

    // Each point a little to one side of a face of the room: whether it is in the room
    private static void Rooms(Part made, bool isHollow, params (double X, double Y, double Z, bool Room)[] points)
    {
        foreach (var (x, y, z, room) in points)
            Assert.True(made.Solids().Any(s => s.IsInside(new Point3D(x, y, z))) == (room != isHollow), $"({x}, {y}, {z})");
    }

    // A flat bar of 20 x 60 x 6.06 with a hole of radius 1.8 across it, walls of 3: a room 0.06 deep at each end. One of the two was lost
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_flat_bar_keeps_both_its_shallow_rooms(bool isHollow)
    {
        var part = Box(-10, -30, 0, 10, 30, 6.06) - Placement.Translation(0, 0, 3.03) * Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(1.8, 80);
        // Each room runs from the end's wall to the hole's lining, of radius 4.8, 14 wide
        double lining = 0.03 * Math.Sqrt(4.8 * 4.8 - 0.03 * 0.03) + 4.8 * 4.8 * Math.Asin(0.03 / 4.8);
        double rooms = 2 * 14 * (27 * 0.06 - lining);
        Assert.Equal(37.29605, rooms, 1e-4);

        var made = (isHollow ? Operations.Hollow(part, -3, Mitred) : Operations.Offset(part, -3, Mitred)).Value;

        Assert.Equal(isHollow ? 1200 * 6.06 - Math.PI * 1.8 * 1.8 * 20 - rooms : rooms, made.Volume, 1e-3);
        foreach (int s in new[] { -1, 1 })
            Rooms(made, isHollow, (0, s * 10, 3.03, true), (6.98, s * 26.98, 3.05, true), (-6.98, s * 26.98, 3.01, true), (6.98, s * 4.82, 3.03, true), (-6.98, s * 4.82, 3.05, true),
                (7.02, s * 26.98, 3.05, false), (6.98, s * 27.02, 3.05, false), (6.98, s * 26.98, 3.07, false), (-6.98, s * 26.98, 2.99, false), (6.98, s * 4.78, 3.03, false), (0, s * 10, 3.07, false), (0, s * 10, 2.99, false));
    }

    // Blocks with holes along x and z that pass beside each other: each lost part of its room with mitred joins, and is made right by round ones, the same
    // solid where no edge is hollow. The rooms' volumes are sums over sections
    [Theory]
    [InlineData(32, 44.5, 19, 3.5, 4.5, 1.5, 7.9, 24675.68)]
    [InlineData(67, 56.5, 24.5, 3.5, 4.5, 2, 9.9, 86818.3267)]
    [InlineData(27.5, 34.5, 14.5, 3, 2.5, 1.5, 5.7, 12506.2565)]
    [InlineData(44.5, 53.5, 24, 1.5, 1.5, 1, 9.3, 54812.8549)]
    [InlineData(45.5, 33.5, 17.5, 2, 5, 1, 6.7, 24631.4866)]
    public void A_cross_drilled_block_keeps_its_room(double w, double l, double h, double acrossRadius, double upRadius, double beside, double t, double right)
    {
        var part = Box(0, 0, 0, w, l, h) - Placement.Translation(0, l / 2, h / 2) * Placement.Rotation(y: Angle.FromDegrees(90)) * new Cylinder(acrossRadius, 200)
            - Placement.Translation(w / 2, l / 2 + beside, 0) * new Cylinder(upRadius, 200);

        var made = Operations.Hollow(part, -t, Mitred).Value;

        Assert.Equal(right, made.Volume, 0.05);
        // Beside every face of the room and either side of it, where the other walls leave it
        bool Room(double x, double y, double z) => x > t && x < w - t && y > t && y < l - t && z > t && z < h - t
            && Math.Sqrt(Math.Pow(y - l / 2, 2) + Math.Pow(z - h / 2, 2)) > acrossRadius + t && Math.Sqrt(Math.Pow(x - w / 2, 2) + Math.Pow(y - l / 2 - beside, 2)) > upRadius + t;
        const double off = 0.02;
        double middle = h / 2, lining = acrossRadius + t;
        var points = new List<(double X, double Y, double Z)>();
        foreach (double s in new[] { -off, off })
            foreach (double x in new[] { t + s, w - t - s })
                foreach (double z in new[] { t + off, middle, h - t - off, t - off, h - t + off })
                    points.AddRange([(x, t + s, z), (x, l - t - s, z), (x, t + off, z), (x, l - t - off, z), (x, l / 2 - lining - s, middle), (x, l / 2 + lining + s, middle)]);
        Assert.Contains(points, p => Room(p.X, p.Y, p.Z));
        Rooms(made, true, [.. points.Select(p => (p.X, p.Y, p.Z, Room(p.X, p.Y, p.Z)))]);
    }

    // A box with a half-round notch of radius 4, 4 deep, in the front of its top, the notch's rim rounded by 1.5: moved outwards it came out as the
    // plain box moved, the notch filled in. Refused now; made, it would have to be about right (between the bounds, by hand)
    [Theory]
    [InlineData(2.1, 36100.053, 36010, 36017)]
    [InlineData(2.6, 39845.223, 39759, 39773)]
    public void A_notch_with_a_rounded_rim_isnt_filled_in(double distance, double plain, double least, double most)
    {
        Assert.Equal(plain, (57.5 + 2 * distance) * (15.5 + 2 * distance) * (25.5 + 2 * distance), 1e-6);
        var part = Box(0, 0, 0, 57.5, 15.5, 25.5) - Placement.Translation(25.5, 0, 23.5) * new Cylinder(4, 4);
        part = Operations.Fillet(part, part.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && new[] { 0, 0.3, 0.6, 1 }.All(u => Math.Abs(e.PositionAt(u).Z - 25.5) < 1e-6)), 1.5).Value;

        var made = Operations.Offset(part, distance, new ModelOffsetOptions { Join = JoinKind.Intersection });

        if (made.IsSuccess)
            Assert.InRange(made.Value.Volume, least, most);
        else // Linux refuses 2.6 as an invalid result
            Assert.Contains(made.Diagnostics, d => d.Code == OffsetDiagnostics.FaceLeftOut || (!OperatingSystem.IsWindows() && d.Code == DiagnosticCode.InvalidResult));
    }

    // The part, its planar face with that middle opened if one is given, walls of t: right, or refused as a lost room, or by the other code given
    private static void RightOrRefused(Part part, double t, JoinKind join, (double X, double Z)? opened, double right, string? other = null)
    {
        Face[] openings = opened is { } at ? [part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && f.Center() is var c && Math.Abs(c.X - at.X) < 1e-6 && Math.Abs(c.Y) < 1e-6 && Math.Abs(c.Z - at.Z) < 1e-6)] : [];

        var made = Operations.Hollow(part, -t, new ModelOffsetOptions { Openings = [.. openings], Join = join });

        if (made.IsSuccess)
            Assert.Equal(right, made.Value.Volume, 0.02);
        else
            Assert.True(made.Diagnostics.Any(d => d.Code == OffsetDiagnostics.FaceLeftOut || d.Code.ToString() == other), made.ToString());
    }

    private static Part Across(double x0, double z0, double x1, double z1) => Box(x0, -100, z0, x1, 100, z1);

    // Slots and bores with lips, opened at a face inside them or shut: each came out with rooms filled in. The right volumes are sums over the section. The
    // three keyholes left shut are made right, by round joins, as no edge of them is hollow; the others are refused now
    [Fact]
    public void Hollows_about_lips_and_undercuts_are_right_or_refused()
    {
        var tree = Box(-21.75, -25.25, 0, 21.75, 25.25, 27) - Across(-2.5, 25.5, 2.5, 28) - Across(-4, 21.5, 4, 25.5) - Across(-3, 17.5, 3, 21.5) - Across(-4.5, 12, 4.5, 17.5);
        RightOrRefused(tree, 8.4, JoinKind.Intersection, (3.25, 25.5), 53296.3839);
        var tee = Box(-30.25, -23, 0, 30.25, 23, 25) - Across(-1.5, 21.5, 1.5, 26) - Across(-3, 16, 3, 21.5);
        RightOrRefused(tee, 8.9, JoinKind.Intersection, (1.5, 23.25), 63736.5433);
        var keyhole = Box(-27.25, -28, 0, 27.25, 28, 24.5) - Across(-3, 10.175, 3, 26) - Placement.Translation(0, 0, 16.5 - Math.Sqrt(40)) * Placement.Rotation(x: Angle.FromDegrees(90)) * new Cylinder(7, 200);
        RightOrRefused(keyhole, 8.7, JoinKind.Intersection, (3, 20.5), 61904.7448);
        var shut = Box(-20.5, -20.75, 0, 20.5, 20.75, 20) - Across(-1.5, 8.2303, 1.5, 21) - Placement.Translation(0, 0, 13 - Math.Sqrt(22.75)) * Placement.Rotation(x: Angle.FromDegrees(90)) * new Cylinder(5, 200);
        RightOrRefused(shut, 6.7, JoinKind.Intersection, null, 29029.0245);
        var wider = Box(-25.75, -25.5, 0, 25.75, 25.5, 27.5) - Across(-3, 12.804, 3, 29) - Placement.Translation(0, 0, 18 - Math.Sqrt(27)) * Placement.Rotation(x: Angle.FromDegrees(90)) * new Cylinder(6, 200);
        RightOrRefused(wider, 8.8, JoinKind.Intersection, null, 62091.3444);
        var thick = Box(-29.75, -19, 0, 29.75, 19, 24) - Across(-1.5, 16.838, 1.5, 25) - Placement.Translation(0, 0, 20 - Math.Sqrt(10)) * Placement.Rotation(x: Angle.FromDegrees(90)) * new Cylinder(3.5, 200);
        RightOrRefused(thick, 9.9, JoinKind.Intersection, null, 51236.8555);
        var ring = Box(-20, -16.5, 0, 20, 16.5, 20) - Placement.Translation(0, 0, 18.5) * new Cylinder(3.5, 5) - Placement.Translation(0, 0, 13.75) * new Cylinder(6.5, 4.5);
        RightOrRefused(ring, 8.1, JoinKind.Arc, null, 25647.3943);
    }

    // Three bosses that run into one another on a plate, walls of 4.9: rooms between them were filled in, or a wall left out. In the row
    // the result that lost a room is given up for another way of making it, and as none succeeds the failure is that of the offset itself
    [Fact]
    public void Three_bosses_in_a_ring_or_a_row_are_right_or_refused()
    {
        Part Up(double x, double y) => Placement.Translation(x, y, 60) * new Cylinder(10, 20);
        var plate = Box(-50, -50, 0, 50, 50, 50);
        RightOrRefused(plate + Up(-9, 0) + Up(9, 0) + Up(0, 9 * Math.Sqrt(3)), 4.9, JoinKind.Intersection, null, 186069.3478);
        RightOrRefused(plate + Up(-19.2, 0) + Up(0, 0) + Up(19.2, 0), 4.9, JoinKind.Intersection, null, 186741.6433, "modeling.offset-failed");
    }

    // A box with rounded edges hollowed to walls of 1.5, then opened at a side, the walls hollowed to 0.225: right, by the definition, at both of two sides
    // that mirror each other. One was refused on the way here, as the kernel's classifier takes a point outside, (47.18121707712963, 3.824263748205572,
    // 1.7596187702207549), to be inside
    [Theory]
    [InlineData(48.5)]
    [InlineData(0)]
    public void A_thin_wall_beside_rounded_edges_is_no_lost_room(double openedAt)
    {
        var box = Box(0, 0, 0, 48.5, 43.5, 32.5);
        box = Operations.Fillet(box, box.Edges().Where(e => Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 1), 4).Value;
        box = Operations.Fillet(box, box.Edges().Where(e => Math.Abs(e.PositionAt(0.5).Z) < 1e-6), 2).Value;
        Face FaceAt(Part of, Func<Point3D, double> along, double at) => of.Faces().First(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(along(f.Center()) - at) < 1e-6);
        var thin = Operations.Hollow(box, -1.5, new ModelOffsetOptions { Openings = [FaceAt(box, p => p.Z, 32.5)] }).Value;

        var made = Operations.Hollow(thin, -0.225, new ModelOffsetOptions { Openings = [FaceAt(thin, p => p.X, openedAt)], Join = JoinKind.Intersection });

        Assert.True(made.IsSuccess, made.ToString());
        Assert.Equal(3105.8097, made.Value.Volume, 0.001);
    }
}
