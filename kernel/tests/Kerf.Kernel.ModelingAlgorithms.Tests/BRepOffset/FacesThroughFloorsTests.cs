// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>A wall drafted or moved across the floor of a slot, or the top of a rib, of any shape: nothing of it is left on the wrong side of the wall (decision 88308).</summary>
public class FacesThroughFloorsTests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Prism(params (double X, double Z)[] corners) =>
        Face.FromWire(Wire.Polygon([.. corners.Select(static c => new Point3D(c.X, -50, c.Z))], closed: true).Value).Value.Extrude(new Vector3D(0, 100, 0)).Value.Shape;

    private static Shape Round(Point3D foot, Direction3D along, double radius) => Solid.Cylinder(radius, 100, new Frame3D(foot, along)).Value.Shape;

    // What lies behind a floor, and where the floor is
    private static (Shape Behind, Func<double, double, double> At) Floor(string kind)
    {
        switch (kind)
        {
            // Straight up and down the wall, its middle nearer the old wall than its sides are
            case "bulging along":
                return (Round(new Point3D(8, 0, -50), Direction3D.UnitZ, 10), static (y, _) => 8 + Math.Sqrt(100 - y * y));
            case "bulging across":
                return (Round(new Point3D(8, -50, 0), Direction3D.UnitY, 10), static (_, z) => 8 + Math.Sqrt(100 - z * z));
            case "conical":
                return (Solid.Cone(8, 12, 40, new Frame3D(new Point3D(8, 0, -20), Direction3D.UnitZ)).Value.Shape, static (y, z) => 8 + Math.Sqrt((10 + z / 10) * (10 + z / 10) - y * y));
            // Two slopes that meet in a ridge
            case "roofed":
                return (Prism((-50, -40), (18 - 0.3 * 40, -40), (18, 0), (18 - 0.2 * 40, 40), (-50, 40)), static (_, z) => 18 + (z < 0 ? 0.3 : -0.2) * z);
            case "sloping across":
                return (Prism((-50, -40), (18 - 0.25 * 40, -40), (18 + 0.25 * 40, 40), (-50, 40)), static (_, z) => 18 + 0.25 * z);
            case "all but level":
                return (Prism((-50, -40), (18 - 1e-6 * 40, -40), (18 + 1e-6 * 40, 40), (-50, 40)), static (_, z) => 18 + 1e-6 * z);
            case "sloping along":
                return (Face.FromWire(Wire.Polygon([new(18 - 0.1 * 50, -50, -50), new(18 + 0.1 * 50, 50, -50), new(18 + 0.1 * 50, 50, 50), new(18 - 0.1 * 50, -50, 50)], closed: true).Value).Value
                            .Extrude(new Vector3D(-40, 0, 0)).Value.Shape, static (y, _) => 18 + 0.1 * y);
            default:
                return (Prism((-50, -40), (17, -40), (17, 0.5), (18.5, 0.5), (18.5, 40), (-50, 40)), static (_, z) => z < 0.5 ? 17 : 18.5);
        }
    }

    // A block, 20 out to its wall, with a slot in the wall (along it, upright, or a pocket), drafted about the bottom or the top edge so far that it
    // crosses the floor. By an integral of what lies behind both the wall and the floor
    [Theory]
    [InlineData("bulging along", "upright", 6, false)]
    [InlineData("bulging along", "pocket", 8, true)]
    [InlineData("bulging across", "along", 9, true)]
    [InlineData("bulging across", "pocket", 11, false)]
    [InlineData("conical", "pocket", 9, false)]
    [InlineData("conical", "upright", 6, true)]
    [InlineData("roofed", "along", 11, true)]
    [InlineData("roofed", "pocket", 9, false)]
    [InlineData("sloping across", "along", 11, false)]
    [InlineData("sloping across", "pocket", 11, true)]
    [InlineData("all but level", "along", 11, true)]
    [InlineData("sloping along", "along", 11, true)]
    [InlineData("sloping along", "upright", 6, false)]
    [InlineData("stepped", "along", 11, true)]
    [InlineData("stepped", "pocket", 11, false)]
    public void A_wall_drafted_across_the_floor_of_a_slot_takes_what_is_in_front_of_it(string floor, string way, double degrees, bool top)
    {
        (Shape behind, Func<double, double, double> at) = Floor(floor);
        (double y0, double y1, double z0, double z1) = Slot(way);
        Shape part = Box(-20, -15, -10, 20, 15, 10).Cut(Box(5, y0, z0, 40, y1, z1).Cut(behind).Value.Shape).Value.Shape.Simplify().Value.Shape;
        double lean = Math.Tan(degrees * Math.PI / 180);
        double Wall(double z) => 20 - lean * (top ? 10 - z : z + 10);
        double Out(double y, double z) => y > y0 && y < y1 && z > z0 && z < z1 ? at(y, z) : double.PositiveInfinity;
        Result<ShapeWithHistory<Shape>> made = part.Draft(Walls(part), Direction3D.UnitZ, Angle.FromDegrees(top ? -degrees : degrees), new Plane3D(new Point3D(0, 0, top ? 10 : -10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.Error?.Message);
        // (a stepped floor whose upper step is cut level says so: decision 88309; nothing else is said)
        Assert.Empty(made.Diagnostics.Where(static d => d.Code != OffsetDiagnostics.CutLevel));
        Assert.True(floor == "stepped" || !made.Diagnostics.Any());
        Assert.Equal(Volume(made.Value.Shape), Behind((y, z) => Math.Min(Wall(z), Out(y, z)), z0, z1, y0, y1), 0.02);
    }

    // The same for a rib on the wall, moved or drafted out past the lowest of its top: no pit is left in the wall
    [Theory]
    [InlineData("bulging along", "upright")]
    [InlineData("roofed", "along")]
    [InlineData("sloping across", "along")]
    [InlineData("sloping along", "along")]
    [InlineData("stepped", "pocket")]
    public void A_wall_drafted_out_across_the_top_of_a_rib_leaves_no_pit(string floor, string way)
    {
        (Shape behind, Func<double, double, double> at) = Floor(floor);
        (double y0, double y1, double z0, double z1) = Slot(way);
        // (the wall at 16, and the rib's top at 17 to 19)
        Shape part = Box(-20, -15, -10, 15.5, 15, 10).Fuse(Box(5, Math.Max(y0, -15), Math.Max(z0, -10), 40, Math.Min(y1, 15), Math.Min(z1, 10)).Intersect(behind).Value.Shape).Value.Shape.Simplify().Value.Shape;
        double lean = Math.Tan(8 * Math.PI / 180);
        double Wall(double z) => 15.5 + lean * (z + 10);
        double Out(double y, double z) => y > y0 && y < y1 && z > z0 && z < z1 ? at(y, z) : double.NegativeInfinity;
        Result<ShapeWithHistory<Shape>> made = part.Draft(Walls(part, 15.5), Direction3D.UnitZ, Angle.FromDegrees(-8), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ));
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Behind((y, z) => Math.Max(Wall(z), Out(y, z)), z0, z1, y0, y1)) < 0.02, "wrong");
    }

    // Moved straight in, a floor that bulges out between the new wall's two pieces was left standing out of it, valid and with no warning
    [Theory]
    [InlineData("bulging along", "upright", 2.2)]
    [InlineData("bulging across", "along", 2.1)]
    [InlineData("roofed", "along", 2.2)]
    [InlineData("conical", "upright", 2.0)]
    public void A_wall_moved_in_to_a_bulging_floor_leaves_nothing_standing_out(string floor, string way, double by)
    {
        (Shape behind, Func<double, double, double> at) = Floor(floor);
        (double y0, double y1, double z0, double z1) = Slot(way);
        Shape part = Box(-20, -15, -10, 20, 15, 10).Cut(Box(5, y0, z0, 40, y1, z1).Cut(behind).Value.Shape).Value.Shape.Simplify().Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Walls(part), -by);
        double want = Behind((y, z) => Math.Min(20 - by, y > y0 && y < y1 && z > z0 && z < z1 ? at(y, z) : 20), z0, z1, y0, y1);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - want) < 0.02, "wrong");
    }

    // A shaft drafted past a groove round it, its floor level or sloping, which was refused (the ring behind the floor couldn't be read)
    [Theory]
    [InlineData(0, 6)]
    [InlineData(0.1, 6)]
    [InlineData(-0.2, 7)]
    public void A_shaft_drafted_past_a_groove_round_it(double slope, double degrees)
    {
        double lean = Math.Tan(degrees * Math.PI / 180);
        Frame3D At(double z) => new(new Point3D(0, 0, z), Direction3D.UnitZ);
        Shape groove = Solid.Cylinder(30, 4, At(-1)).Value.Shape.Cut((slope == 0 ? Solid.Cylinder(14.8, 4, At(-1)) : Solid.Cone(14.8 - 2 * slope, 14.8 + 2 * slope, 4, At(-1))).Value.Shape).Value.Shape;
        Shape part = Solid.Cylinder(16, 20, At(-10)).Value.Shape.Cut(groove).Value.Shape.AllSolids().Single();
        double volume = 0;
        const int steps = 400000;
        for (int i = 0; i < steps; i++)
        {
            double z = -10 + 20 * (i + 0.5) / steps, r = 16 - lean * (z + 10);
            r = z is > -1 and < 3 ? Math.Min(r, 14.8 + (z - 1) * slope) : r;
            volume += Math.PI * r * r * 20 / steps;
        }
        IEnumerable<Face> side = part.AllFaces().Where(static f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Math.Abs(a.Cylinder().Radius - 16) < 1e-6);
        Result<ShapeWithHistory<Shape>> made = part.Draft([.. side], Direction3D.UnitZ, Angle.FromDegrees(degrees), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume, Volume(made.Value.Shape), 0.02);
    }

    // A rib on a slot's floor that comes out at the end of the block, and the end moved or drafted with the wall: the rib was left standing out of
    // the wall, with nothing said, as its top is beside a face that moves
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_wall_and_the_end_beside_it_leave_no_rib_standing_out(bool draft)
    {
        Shape part = Box(-20, -15, -10, 20, 15, 10).Cut(Box(17, -20, -4, 30, 20, 4).Cut(Box(10, -20, -1, 18.5, 20, 1)).Value.Shape).Value.Shape.AllSolids().Single();
        Face[] faces = [.. Walls(part), .. part.AllFaces().Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Y - 15) < 1e-6))];
        Result<ShapeWithHistory<Shape>> made = draft
            ? part.Draft(faces, Direction3D.UnitZ, Angle.FromRadians(Math.Atan(0.17)), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ))
            : part.OffsetFaces(faces, -1.75);
        double want = 0;
        const int steps = 20000;
        for (int i = 0; i < steps; i++)
        {
            double z = -10 + 20 * (i + 0.5) / steps, inwards = draft ? 0.17 * (z + 10) : 1.75;
            want += (20 + Math.Min(20 - inwards, Math.Abs(z) < 1 ? 18.5 : Math.Abs(z) < 4 ? 17 : 20)) * (30 - inwards) * 20 / steps;
        }
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - want) < 0.02, "wrong");
    }

    // A wide slot with a narrow land either side of it: the wall drafted past all of its floor took the lands alone, and left the floor
    [Theory]
    [InlineData(20, 0.2)]
    [InlineData(60, 2)]
    [InlineData(200, 1)]
    [InlineData(200, 10)]
    public void A_wall_with_narrow_lands_drafted_past_a_wide_slot(double length, double land)
    {
        const double drop = 1.5, x = 10;
        Shape part = Box(-10, -8, 0, x, 8, length).Cut(Box(9.5, -20, land, 30, 20, length - land)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.Draft(Walls(part, x), Direction3D.UnitZ, Angle.FromRadians(Math.Atan(drop / length)), new Plane3D(Point3D.Origin, Direction3D.UnitZ));
        double want = 0;
        const int steps = 200000;
        for (int i = 0; i < steps; i++)
        {
            double z = length * (i + 0.5) / steps;
            want += (10 + Math.Min(x - drop / length * z, z > land && z < length - land ? 9.5 : x)) * 16 * length / steps;
        }
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - want) < 0.02, "wrong");
    }

    // Round a shaft: a waist of two cones between narrow lands, the lands moved in to less than the waist's middle. The waist meets the lands' ends at
    // its foot, far inside where the lands go to, so the lands don't reach it and it stays whole, its middle 0.2 proud of them (decision 88309; cut off
    // flush with the lands under 88308, as a slot's floor still is that comes out at a face beside the wall). Two lands and two whole cones
    [Theory]
    [InlineData(60, 1)]
    [InlineData(120, 3)]
    public void A_shaft_with_narrow_lands_moved_in_past_the_middle_of_its_waist_keeps_the_waist(double length, double land)
    {
        Frame3D At(double z) => new(new Point3D(0, 0, z), Direction3D.UnitZ);
        double half = length / 2 - land, now = 10 - 1.7;
        Shape Cone(double from, double to, double z) => Solid.Cone(from, to, half, At(z)).Value.Shape;
        Shape part = Solid.Cylinder(10, land, At(0)).Value.Shape.Fuse(Cone(7, 8.5, land)).Value.Shape.Fuse(Cone(8.5, 7, length / 2)).Value.Shape.Fuse(Solid.Cylinder(10, land, At(length - land)).Value.Shape).Value.Shape.AllSolids().Single();
        Face[] side = [.. part.AllFaces().Where(static f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder)];
        Assert.Equal(2, side.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(side, -1.7);
        double want = 2 * Math.PI * (now * now * land + half / 3 * (49 + 7 * 8.5 + 8.5 * 8.5));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(want, Volume(made.Value.Shape), 0.02);
    }

    // What stands on the block's top, past the wall's end, is beside the wall and not in it: it stays, hanging over the drafted wall
    [Fact]
    public void A_pad_on_the_top_hangs_over_a_wall_drafted_in_under_it()
    {
        Shape part = Box(-20, -15, -10, 20, 15, 10).Fuse(Box(15, -4, 5, 19.98, 3, 12)).Value.Shape.AllSolids().Single();
        double lean = Math.Tan(9.72 * Math.PI / 180);
        Result<ShapeWithHistory<Shape>> made = part.Draft(Walls(part), Direction3D.UnitZ, Angle.FromDegrees(9.72), new Plane3D(new Point3D(0, 0, -10), Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal((40 * 20 - lean * 200) * 30 + 4.98 * 7 * 2, Volume(made.Value.Shape), 0.001);
    }

    // Three feet round a pin in their middle. The pin isn't picked and the feet's ends don't reach it: it stays as long as it was, as a post in a tray
    // does when the rim goes down past its top (decision 88309, which withdraws 88308's ruling that the pin counts as between the feet and is cut
    // flush with them, 22282.60288). The feet lose 3 * 16 * 1.5 and nothing else changes
    [Theory]
    [InlineData(0, 0)]
    [InlineData(0, 3)]
    [InlineData(4, -3)]
    public void A_pin_with_three_feet_round_it_stays_when_the_feet_are_shortened(double y, double z)
    {
        Shape floor = Box(-20, -15, -10, 17, 15, 10), pin = Round(new Point3D(10, y, z), Direction3D.UnitX, 1.5);
        pin = pin.Intersect(Box(10, -15, -10, 18.9, 15, 10)).Value.Shape;
        Shape part = new[] { Box(10, -15, -10, 20, -11, -6), Box(10, 11, -10, 20, 15, -6), Box(10, -2, 6, 20, 2, 10), pin }
            .Aggregate(floor, static (s, foot) => s.Fuse(foot).Value.Shape).AllSolids().Single();
        Assert.Equal(22357.43031, Volume(part), 0.001);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(Walls(part), -1.5);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(22357.43031 - 3 * 16 * 1.5, Volume(made.Value.Shape), 0.001);
    }

    // A shaft's two lands, on one cone, drafted out about its foot. The groove between them widens as it goes up, and carried on it comes out at
    // the top inside the new wall: the top land closes up, by the same rule as a land between two slots, and the history has it gone
    [Fact]
    public void A_land_that_the_groove_beside_it_closes_up_is_gone()
    {
        Shape Cone(double from, double to, double z0, double z1) => Solid.Cone(from, to, z1 - z0, new Frame3D(new Point3D(0, 0, z0), Direction3D.UnitZ)).Value.Shape;
        double Frustum(double a, double b, double h) => Math.PI * h * (a * a + a * b + b * b) / 3;
        Shape part = Cone(21.5, 21.47, 0, 0.2).Fuse(Cone(16.888, 19.1, 0.2, 16)).Value.Shape.Fuse(Cone(19.1, 18.5, 16, 20)).Value.Shape.AllSolids().Single();
        Face[] lands = [.. part.AllFaces().Where(static f => f.AllVertices().Select(static v => Math.Round(v.Point.Z, 6)).Distinct().Order().ToArray() is [0, 0.2] or [16, 20])];
        Assert.Equal(2, lands.Length);
        Result<ShapeWithHistory<Shape>> made = part.Draft(lands, -Direction3D.UnitZ, Angle.FromDegrees(-1), new Plane3D(Point3D.Origin, Direction3D.UnitZ));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Frustum(21.5, 21.5 - 0.2 * Math.Tan(Math.PI / 180), 0.2) + Frustum(16.888, 19.66, 19.8), Volume(made.Value.Shape), 0.001);
        Assert.Equal(OffsetDiagnostics.FaceGone, Assert.Single(made.Diagnostics).Code);
        Assert.Equal([false, true], lands.OrderBy(static f => f.AllVertices().Max(static v => v.Point.Z)).Select(f => made.Value.History.IsRemoved(f)));
    }

    // A block with its corners rounded and a hole along it, three sides moved out. The rounds are taken off first, and the faces then came from the
    // history without the way they face: one whose surface faces in was judged as moved in, and the hole's side as left standing in its way
    [Fact]
    public void A_block_with_rounded_corners_moves_out_past_no_hole()
    {
        Shape box = Box(-15, -17, -6, 15, 17, 6);
        Shape part = box.Fillet([.. box.AllEdges().Where(static e => e.AllVertices().Select(static v => (v.Point.X, v.Point.Y)).Distinct().Count() == 1)], 3.4).Value.Shape
            .Cut(Round(new Point3D(-50, 6.6, -1.7), Direction3D.UnitX, 1)).Value.Shape.AllSolids().Single();
        Face[] sides = [.. part.AllFaces().Where(static f => f.AllVertices() is var all && (all.All(static v => v.Point.X < -14.9999) || all.All(static v => v.Point.Y < -16.9999) || all.All(static v => v.Point.Z < -5.9999)))];
        Assert.Equal(3, sides.Length);
        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(sides, 5.8);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal((35.8 * 39.8 - (4 - Math.PI) * 3.4 * 3.4) * 17.8 - Math.PI * 35.8, Volume(made.Value.Shape), 0.001);
    }

    private static (double Y0, double Y1, double Z0, double Z1) Slot(string way) => way switch
    {
        "along" => (-60, 60, -2.5, 3),
        "upright" => (-3, 4, -60, 60),
        _ => (-3.5, 3, -2, 3.5),
    };

    private static Face[] Walls(Shape part, double x = 20) => [.. part.AllFaces().Where(f => f.AllVertices().All(v => Math.Abs(v.Point.X - x) < 1e-6))];

    // The volume behind a height over the wall, 20 behind its middle: in strips that end at the slot's sides
    private static double Behind(Func<double, double, double> height, double z0, double z1, double y0, double y1)
    {
        double[] Ends(double from, double to, double most) => [.. new[] { -most, from, 0.5, to, most }.Where(v => Math.Abs(v) <= most).Distinct().Order()];
        const int parts = 400;
        double volume = 0;
        double[] ys = Ends(y0, y1, 15), zs = Ends(z0, z1, 10);
        for (int a = 0; a + 1 < ys.Length; a++)
        {
            for (int b = 0; b + 1 < zs.Length; b++)
            {
                double dy = (ys[a + 1] - ys[a]) / parts, dz = (zs[b + 1] - zs[b]) / parts;
                for (int i = 0; i < parts * parts; i++)
                {
                    volume += (20 + height(ys[a] + dy * (i / parts + 0.5), zs[b] + dz * (i % parts + 0.5))) * dy * dz;
                }
            }
        }
        return volume;
    }
}
