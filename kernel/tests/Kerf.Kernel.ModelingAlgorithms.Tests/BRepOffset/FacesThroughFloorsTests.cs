// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>A wall drafted or moved across the floor of a slot, or the top of a rib, of any shape: nothing of it is left on the wrong side of the wall (decision 88304).</summary>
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
        Assert.Empty(made.Diagnostics);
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
