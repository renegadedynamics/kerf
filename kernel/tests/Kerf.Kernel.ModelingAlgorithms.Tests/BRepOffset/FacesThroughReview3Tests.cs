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

/// <summary>Review 3 of the drafts that go past what is beside them (decisions 88302 and 88304): what it found wrong at 24742f95e.</summary>
public class FacesThroughReview3Tests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    private static Frame3D At(double z) => new(new Point3D(0, 0, z), Direction3D.UnitZ);

    // A slot right along a wall, or a groove round a shaft, whose floor slopes. The drafted wall crosses the floor between the slot's sides: on one side of
    // there the slot is still there, on the other nothing of it is. The floor was given standing out of the wall as a ledge, up to 0.7 wide, valid and with
    // no warning; with a floor that doesn't slope it isn't. (The base refuses all of these.)
    [Theory]
    [InlineData(false, -5.73, 2.24, 2.49, -0.33, -7.82, 10)]
    [InlineData(false, -3.2, 1.66, 0.76, 0.13, 6.44, -10)]
    [InlineData(true, -1.02, 2.48, 0.75, 0.08, -3.7, 10)]
    [InlineData(true, 1.89, 2.38, 1.68, -0.29, -11.47, 10)]
    [InlineData(true, -5.39, 0.84, 0.76, 0.28, 10.08, -10)]
    [InlineData(true, -2.08, 1.22, 2.34, 0.13, -11.12, 10)]
    public void A_wall_drafted_past_a_sloping_floor_leaves_no_ledge(bool shaft, double middle, double half, double deep, double slope, double degrees, double height)
    {
        double outside = shaft ? 16 : 20, low = middle - half, high = middle + half, atLow = outside - deep + half * slope, atHigh = outside - deep - half * slope;
        Shape part, slot;
        if (shaft)
        {
            part = Solid.Cylinder(16, 20, At(-10)).Value.Shape;
            slot = Solid.Cylinder(30, high - low, At(low)).Value.Shape.Cut(Solid.Cone(atLow, atHigh, high - low, At(low)).Value.Shape).Value.Shape;
        }
        else
        {
            part = Solid.Box(new Point3D(-20, -15, -10), new Point3D(20, 15, 10)).Value.Shape;
            Point3D[] around = [new(atLow, -15, low), new(30, -15, low), new(30, -15, high), new(atHigh, -15, high)];
            slot = Face.FromWire(Wire.Polygon(around, closed: true).Value).Value.Extrude(new Vector3D(0, 30, 0)).Value.Shape;
        }
        part = part.Cut(slot).Value.Shape.AllSolids().Single();
        IEnumerable<Face> wall = part.AllFaces().Where(f => shaft
            ? new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Cylinder && Math.Abs(a.Cylinder().Radius - 16) < 1e-6
            : f.AllVertices().All(static v => Math.Abs(v.Point.X - 20) < 1e-6));

        double volume = 0, lean = Math.Tan(degrees * Math.PI / 180);
        const int steps = 1000000;
        for (int i = 0; i < steps; i++)
        {
            double z = -10 + 20 * (i + 0.5) / steps, x = outside - lean * (z - height);
            x = z > low && z < high ? Math.Min(x, outside - deep - (z - middle) * slope) : x;
            volume += (shaft ? Math.PI * x * x : 30 * (20 + x)) * 20 / steps;
        }
        Result<ShapeWithHistory<Shape>> made = part.Draft([.. wall], Direction3D.UnitZ, Angle.FromDegrees(degrees), new Plane3D(new Point3D(0, 0, height), Direction3D.UnitZ));
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - volume) < 0.05, $"{Volume(made.Value.Shape)} for {volume}");
    }
}
