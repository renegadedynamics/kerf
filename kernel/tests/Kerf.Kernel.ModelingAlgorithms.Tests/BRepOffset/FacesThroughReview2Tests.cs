// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>Review 2 of the drafts that go past what is beside them (decision 88302): what it found wrong at 1e7522163.</summary>
public class FacesThroughReview2Tests
{
    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Upright(double z0, double z1, double r) => Solid.Cylinder(r, z1 - z0, new Frame3D(new Point3D(0, 0, z0), Direction3D.UnitZ)).Value.Shape;

    private static Shape Along(double x, double z, double r) => Solid.Cylinder(r, 120, new Frame3D(new Point3D(x, -60, z), Direction3D.UnitY)).Value.Shape;

    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static bool Is(double a, double b) => Math.Abs(a - b) < 1e-6;

    private static Result<ShapeWithHistory<Shape>> Drafted(Shape part, IEnumerable<Face> faces, double degrees, double height) =>
        part.Draft([.. faces], Direction3D.UnitZ, Angle.FromDegrees(degrees), new Plane3D(new Point3D(0, 0, height), Direction3D.UnitZ));

    // A slot in a wall, both parts of the wall drafted in, past the slot's floor at a height between the slot's sides (z -4 to 2): below there the slot
    // is still there, and above it the wall is flat. A slot that stops short of the wall's ends is given so; one that runs right along it was given
    // with its floor standing out of the wall as a ledge, valid and with no warning. (The base refuses both.)
    [Theory]
    [InlineData(4, 0.5, 60)]
    [InlineData(8, 1, 60)]
    [InlineData(12, 2, 60)]
    [InlineData(4, 0.5, 4)]
    [InlineData(8, 1, 4)]
    [InlineData(12, 2, 4)]
    public void A_wall_drafted_past_the_floor_of_a_slot_along_it_leaves_no_ledge(double degrees, double deep, double end)
    {
        Shape part = Box(-20, -15, -10, 20, 15, 10).Cut(Box(20 - deep, -end, -4, 60, end, 2)).Value.Shape.AllSolids().Single();
        IEnumerable<Face> wall = part.AllFaces().Where(static f => f.AllVertices().All(static v => Is(v.Point.X, 20)));
        double slope = Math.Tan(degrees * Math.PI / 180), left = deep - slope * 6, over = Math.Min(left / slope, 6);
        double slot = 2 * Math.Min(end, 15) * (left * over - slope * over * over / 2);
        Result<ShapeWithHistory<Shape>> made = Drafted(part, wall, degrees, -10);
        Assert.True(made.IsFailure || Is(Volume(made.Value.Shape), 24000 - 30 * slope * 200 - slot), $"{Volume(made.Value.Shape)} for {24000 - 30 * slope * 200 - slot}");
    }

    // The same round a shaft with a ring groove
    [Theory]
    [InlineData(4, 0.5)]
    [InlineData(8, 1)]
    public void A_shaft_drafted_past_the_floor_of_a_groove_round_it_leaves_no_ledge(double degrees, double deep)
    {
        Shape part = Upright(-10, 10, 16).Cut(Upright(-4, 2, 30).Cut(Upright(-20, 20, 16 - deep)).Value.Shape).Value.Shape.AllSolids().Single();
        IEnumerable<Face> side = part.AllFaces().Where(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Is(a.Cylinder().Radius, 16));
        double slope = Math.Tan(degrees * Math.PI / 180), volume = 0;
        const int steps = 200000;
        for (int i = 0; i < steps; i++)
        {
            double z = -10 + 20 * (i + 0.5) / steps, r = 16 - slope * (z + 10);
            r = z is > -4 and < 2 ? Math.Min(r, 16 - deep) : r;
            volume += Math.PI * r * r * 20 / steps;
        }
        Result<ShapeWithHistory<Shape>> made = Drafted(part, side, degrees, -10);
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - volume) < 1e-3, $"{Volume(made.Value.Shape)} for {volume}");
    }

    // A draft OCCT makes, and always made, in a few hundredths of a second: the check after it, whether two faces meet, runs for 10 s and more by no clock,
    // and comes to no answer, which isn't told
    [Fact]
    public void A_draft_that_was_made_at_once_still_is()
    {
        Shape boss = Solid.Cone(3.843 + 0.15 * 6.694, 3.843 - 0.15 * 12.08, 18.774, new Frame3D(new Point3D(16.565, -1.604, -6.694), Direction3D.UnitZ)).Value.Shape;
        Shape part = Box(-17.316, -14.07, -6.994, 17.316, 14.07, 6.994).Cut(Along(17.2, 5.462, 1.107)).Value.Shape.Fuse(boss).Value.Shape.Cut(Along(15.382, 4.663, 0.577)).Value.Shape.AllSolids().Single();
        IEnumerable<Face> wall = part.AllFaces().Where(static f => f.AllVertices().All(static v => Is(v.Point.Y, 14.07)));
        using (Cancellation.Within(TimeSpan.FromSeconds(5)))
        {
            Assert.True(Drafted(part, wall, 3.059, -6.994).IsSuccess);
        }
    }
}
