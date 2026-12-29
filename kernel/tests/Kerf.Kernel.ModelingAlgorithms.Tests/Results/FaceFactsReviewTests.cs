// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Results;

/// <summary>What the general checks keep of a face (decision 88208): what they cost on a face with many corners.</summary>
public class FaceFactsReviewTests
{
    private static Shape Plate(int across, int along)
    {
        var up = new Direction3D(0, 0, 1);
        var plate = new MakeFace(new Plane3D(new Point3D(0, 0, 0), up), 0, 10 * across, 0, 10 * along);
        for (int i = 0; i < across * along; i++)
        {
            var hole = new Circle3D(new Frame3D(new Point3D(10 * (i % across) + 5, 10 * (i / across) + 5, 0), up), 3);
            plate.Add((Wire)new MakeWire(new MakeEdge(hole).Edge()).Wire().Reversed());
        }
        return new ApiMakePrism(plate.Face(), new Vector3D(0, 0, 5)).Shape();
    }

    private static double Allocated(Shape shape)
    {
        // What is kept of each face, first; then the least of a few
        Assert.All(ResultChecks.CheckResult(shape, []), static c => Assert.Equal(CheckOutcome.Passed, c.Outcome));
        long least = long.MaxValue;
        for (int i = 0; i < 3; i++)
        {
            long before = GC.GetAllocatedBytesForCurrentThread();
            ResultChecks.CheckResult(shape, []);
            least = Math.Min(least, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        return least;
    }

    // Counted by what is allocated, which a busy machine doesn't change. The set of a face's corners was made again for every other face its box meets
    [Fact]
    public void The_checks_of_a_plate_of_twice_the_holes_cost_about_twice_as_much()
    {
        double few = Allocated(Plate(30, 30)), many = Allocated(Plate(60, 30));
        Assert.True(many < 2.6 * few, $"900 holes: {few / 1e6:F1} MB; 1800 holes: {many / 1e6:F1} MB");
    }
}
