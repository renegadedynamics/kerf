// Right hollows that the checks of kernel decisions 87904 to 87909 refused once, and wrong ones that passed them. Each volume is
// worked out by hand.
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class HollowWallReviewTests
{
    private static Part Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * new Box(x1 - x0, y1 - y0, z1 - z0);

    private static Result<Part> Made(Part part, double thickness, JoinKind join, params Face[] openings) =>
        Hollow(part, thickness, new ModelOffsetOptions { Openings = [.. openings], Join = join });

    private static Face At(Part part, char axis, double at) => part.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(axis == 'x' ? f.NormalAt().X : axis == 'y' ? f.NormalAt().Y : f.NormalAt().Z) > 0.9
        && f.Vertices().All(v => Math.Abs((axis == 'x' ? v.Center().X : axis == 'y' ? v.Center().Y : v.Center().Z) - at) < 1e-6));

    // ---- right ones, which decision 87904's measure of the wall's edges must let through ----

    // The area of a circle of radius r cut off at x = a
    private static double Cut(double r, double a) => Math.PI * r * r - (r * r * Math.Acos(a / r) - a * Math.Sqrt(r * r - a * a));

    // A rod 30 long with a flat, open at the flat, with the default join: the round wall is carried on to the opening round the
    // rod's axis, not along the normal at its edge, so its edge there is further along that normal than the thickness
    [Theory]
    [InlineData(9, 4.05, 1.35)]
    [InlineData(9, 5.4, 0.9)]
    [InlineData(9, 7.2, 0.45)]
    [InlineData(20, 6, 6)]
    [InlineData(20, 12, 2)]
    [InlineData(20, 16, 1)]
    public void A_rod_open_at_its_flat_is_hollowed(double r, double flat, double t)
    {
        var rod = new Cylinder(r, 30) - Block(flat, -30, -20, 30, 30, 20);
        var made = Made(rod, -t, JoinKind.Arc, At(rod, 'x', flat));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(30 * Cut(r, flat) - (30 - 2 * t) * Cut(r - t, flat), made.Value.Volume, 1e-4);
    }

    // A block with a square boss, open at one side of the boss: the wall under the block's top ends at the opening's surface
    // (decision 87907), so the room at the boss's foot reaches the opening nearer that top's edge than the thickness
    [Theory]
    [InlineData(4.5, 6, 2.0)]
    [InlineData(6, 8, 2.2)]
    [InlineData(6, 8, 2.5)]
    public void A_block_open_at_the_side_of_its_boss_is_hollowed(double w, double h, double t)
    {
        var part = Block(-20, -15, 0, 20, 15, 15) + Block(-w / 2, -w / 2, 14, w / 2, w / 2, 15 + h);
        var made = Made(part, -t, JoinKind.Arc, At(part, 'x', w / 2));
        Assert.True(made.IsSuccess, made.Error?.Message);
        // The block's room, the boss's, and between them the integral of (w - 2s)(w - s), s = sqrt(t^2 - u^2), u from 0 to t
        double foot = w * w * t - 3 * w * Math.PI / 4 * t * t + 2 * (t * t * t - t * t * t / 3);
        double room = (40 - 2 * t) * (30 - 2 * t) * (15 - 2 * t) + (w - 2 * t) * (w - t) * (h - t) + foot;
        Assert.Equal(40 * 30 * 15 + w * w * h - room, made.Value.Volume, 1e-4);
    }

    // The volume between planes n.x <= d, by clipping a large square on each by the others
    private static double Volume((Vector3D N, double D)[] planes)
    {
        double volume = 0;
        foreach (var (n, d) in planes)
        {
            var a = (Math.Abs(n.X) < 0.8 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Cross(n).Normalized();
            var b = n.Cross(a);
            List<Vector3D> side = [n * d + a * 500 + b * 500, n * d - a * 500 + b * 500, n * d - a * 500 - b * 500, n * d + a * 500 - b * 500];
            foreach (var (m, e) in planes.Where(p => p.N != n))
            {
                var cut = new List<Vector3D>();
                for (int i = 0; i < side.Count; i++)
                {
                    Vector3D p = side[i], q = side[(i + 1) % side.Count];
                    double over = p.Dot(m) - e, next = q.Dot(m) - e;
                    if (over <= 0) cut.Add(p);
                    if (over <= 0 != next <= 0) cut.Add(p + (q - p) * (over / (over - next)));
                }
                side = cut;
            }
            for (int i = 1; i + 1 < side.Count; i++)
                volume += (side[i] - side[0]).Cross(side[i + 1] - side[0]).Dot(n) / 2 * d / 3;
        }
        return volume;
    }

    // A flat-sided solid open at two sides that meet: mitred joins and round ones make the same solid
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_flat_sided_solid_open_at_two_sides_is_hollowed(JoinKind join)
    {
        (Vector3D N, double D)[] planes = [.. new (double X, double Y, double Z, double D)[] { (0, 0, 1, 24), (-1, 3, -1, 11.2), (0, 0, -1, 6.5), (-3, 1, 0, 11.6), (-4, 3, -1, 12.6), (3, 1, -3, 17.8), (-4, -2, 1, 10.1), (1, -3, 0, 10.7) }
            .Select(p => (new Vector3D(p.X, p.Y, p.Z).Normalized(), p.D))];
        Part part = new Box(300, 300, 300);
        foreach (var (n, d) in planes)
        {
            var side = (Math.Abs(n.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Cross(n);
            part -= (Part)(Placement.FromFrame(Frame3D.At(new Point3D(n.X * d, n.Y * d, n.Z * d), new Direction3D(side.X, side.Y, side.Z), new Direction3D(n.X, n.Y, n.Z)))
                           * (Part)new Box(900, 900, 900, align: new Alignment(Align.Center, Align.Center, Align.Minimum)));
        }
        Face On(int i) => part.Faces().Single(f => f.Vertices().All(v => Math.Abs(new Vector3D(v.Center().X, v.Center().Y, v.Center().Z).Dot(planes[i].N) - planes[i].D) < 1e-6));
        var made = Made(part, -4.8, join, On(0), On(1));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Volume(planes) - Volume([.. planes.Select((p, i) => i < 2 ? p : (p.N, p.D - 4.8))]), made.Value.Volume, 1e-3);
    }

    // ---- wrong ones, which passed with nothing said ----

    // A block with two pockets, hollowed inwards with nothing open: its room comes out inside out, so the hollow has more
    // material than the solid, 25782.32 of 24479.5. Decision 87909
    [Fact]
    public void A_closed_hollow_has_less_material_than_its_solid()
    {
        var part = Block(0, 0, 0, 44, 30, 20) - Block(10, -1, 13.5, 15.5, 22, 21) - Block(21.5, 6, 11, 30.5, 20, 21);
        Assert.Equal(24479.5, part.Volume, 1e-6);
        var made = Made(part, -5.5, JoinKind.Arc);
        if (made.IsSuccess)
            Assert.InRange(made.Value.Volume, 0, part.Volume);
    }

    // The same with a cone and a hole sunk side by side
    [Fact]
    public void A_closed_hollow_about_a_countersink_has_less_material_than_its_solid()
    {
        var part = Block(-26, -20, 0, 30, 20, 26) - Placement.Translation(0, 0, 17) * new Cone(7, 9, 18) - Placement.Translation(5.5, 3, 17.5) * new Cylinder(4, 19);
        var made = Made(part, -4, JoinKind.Arc);
        if (made.IsSuccess)
            Assert.InRange(made.Value.Volume, 0, part.Volume);
    }

    // A block with a boss whose ends are round, walled outwards, open at a flat side of the boss: the boss gets no wall at all
    [Fact]
    public void A_boss_open_at_its_side_has_a_wall_round_the_rest_or_is_refused()
    {
        var part = Block(-20, -20, 0, 26, 20, 12) + Placement.Translation(0, 0, 17) * new Cylinder(5.5, 14) + Block(0, -5.5, 10, 5.5, 5.5, 24) + Placement.Translation(5.5, 0, 17) * new Cylinder(5.5, 14);
        var made = Made(part, 2.6, JoinKind.Intersection, At(part, 'y', -5.5));
        if (made.IsSuccess)
            // Half the thickness out from the boss's round end, halfway up, and from its far side
            Assert.All(new[] { new Point3D(-6.8, 0, 18), new Point3D(2.75, 6.8, 18) }, p => Assert.True(made.Value.IsInside(p), $"no wall at {p}"));
    }

    // Outwards: a room whose way in, 1 high, a wall of 1 closes. The room left, 10 x 5 x 8, was filled in: 5922 for 5522
    [Fact]
    public void A_room_a_wall_outwards_closes_is_kept_or_refused()
    {
        var part = Block(0, 0, 0, 33, 32, 14) + Block(-3, 19, 8, 4, 39, 21) + Block(1, -1, 0, 17, 6, 6) - Block(16, 6, 2, 28, 13, 12) - Block(17, -6, 11, 23, 6, 16);
        var made = Made(part, 1, JoinKind.Intersection);
        if (made.IsSuccess)
            Assert.Equal(5522, made.Value.Volume, 1e-4);
    }

    // A round boss with a rib on a block, open at the block's side: the boss's room is filled in, 12026.93. By hand, 10872.7441: the
    // block's room is 48 x 38 x 6, the boss's 8.5 high and in plan a circle of radius 6 with an arm 3 wide to x = 13.5. With the
    // cylinder's seam elsewhere it gave 11220.08, wrong too
    [Theory]
    [InlineData(0)]
    [InlineData(90)]
    public void The_room_in_a_boss_with_a_rib_is_kept_or_refused(double seam)
    {
        var part = Block(-26, -20, 0, 26, 20, 10) + Placement.Translation(0, 0, 13.25) * Placement.Rotation(z: Angle.FromDegrees(seam)) * new Cylinder(8, 10.5) + Block(0, -3.5, 8, 15.5, 3.5, 18.5);
        var made = Made(part, -2, JoinKind.Intersection, At(part, 'y', -20));
        if (made.IsSuccess)
            Assert.Equal(10872.7441, made.Value.Volume, 0.1);
    }

    // Two plates 16 high crossing at 45 degrees, 6 and 4.5 thick. A wall of 3.5 leaves two rooms 9 high where they cross, 0.584 in
    // plan each (by a grid of points, 0.004 apart) and up to 1.09 of the wall deep: 10.52 together. Opening two sides of one arm, too thin for a
    // room, changes nothing; but it filled one room in, 2875.80, with nothing said. Closed, integration 7822a3388 filled it in too
    [Theory]
    [InlineData(3.4, false)]
    [InlineData(3.4, true)]
    [InlineData(3.5, false)]
    [InlineData(3.5, true)]
    public void Both_rooms_where_two_plates_cross_are_kept_or_refused(double t, bool open)
    {
        var part = Block(-10.5, -3, 0, 10.5, 3, 16) + Placement.Translation(0.5, 0, 0) * Placement.Rotation(z: Angle.FromDegrees(45)) * Block(-10.25, -2.25, 0, 10.25, 2.25, 16);
        var arm = part.Faces().Where(f => f.Center() is var c && f.GeometryKind == GeometryKind.Plane && Math.Abs(f.NormalAt().Z) < 0.1
            && ((c.X < -6 && c.Y < -7) || (f.NormalAt().X < -0.5 && c.Y is < -3.5 and > -5))).ToArray();
        Assert.Equal(2, arm.Length);
        var made = Made(part, -t, JoinKind.Arc, open ? arm : []);
        if (made.IsSuccess)
            Assert.Equal(t == 3.4 ? 18.71 : 10.53, part.Volume - made.Value.Volume, 0.1);
    }

    // A rod with a square hole 7 wide through it, turned to stand on its edge: mitred, a wall of 4.7 leaves four rooms alike, above and
    // below the hole on either side. By hand, over y from the hole's wall to the round one's: 225.4954 together. Two were filled in, with nothing said
    [Fact]
    public void All_four_rooms_about_a_square_hole_through_a_rod_are_kept_or_refused()
    {
        var part = Placement.Translation(0, 0, 14) * new Cylinder(11, 28) - Placement.Translation(0, 0, 14) * Placement.Rotation(x: Angle.FromDegrees(45)) * Block(-30, -3.5, -3.5, 30, 3.5, 3.5);
        var made = Made(part, -4.7, JoinKind.Intersection);
        if (made.IsSuccess)
            Assert.Equal(225.4954, part.Volume - made.Value.Volume, 0.05);
    }
}
