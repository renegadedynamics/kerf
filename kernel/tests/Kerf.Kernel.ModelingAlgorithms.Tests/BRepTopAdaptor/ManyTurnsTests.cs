// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Issue 247: a face whose curves run 1e13 round a ball's pole is refused by the classifier that steps through the turns, and one
/// of many turns isn't (decision 86702).
/// </summary>
public class ManyTurnsTests
{
    private static readonly CoordinateSystem World = new(new Point3D(), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));

    [Fact]
    public void A_face_over_many_turns_is_classified_and_over_too_many_refused()
    {
        var cylinder = new CylindricalSurface(World, 2);
        var many = new FClass2d(TestShapes.Frozen(KnotOverhangBoxTests.FaceOver(cylinder, 0, 2000 * Math.PI + 1, 0, 1)), 1e-7);
        Assert.Equal(Containment.In, many.Perform(new Point2D(700 * Math.PI + 1, 0.5)));
        Assert.Equal(Containment.Out, many.Perform(new Point2D(1, 5)));
        var tooMany = new FClass2d(TestShapes.Frozen(KnotOverhangBoxTests.FaceOver(cylinder, 0, 4e6 * Math.PI + 1, 0, 1)), 1e-7);
        Assert.Throws<ConstructionErrorException>(() => tooMany.Perform(new Point2D(1, 5)));
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        using (Cancellation.Use(cancelled.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => tooMany.Perform(new Point2D(1, 5)));
        }
    }
}
