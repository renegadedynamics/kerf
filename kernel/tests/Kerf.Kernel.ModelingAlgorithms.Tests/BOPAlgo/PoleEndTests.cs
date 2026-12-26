// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Issue 247: an edge's end moved beside a sphere's pole goes to the point asked for, not 1e13 turns round it, and a face whose
/// curves do run that far is refused by the classifier that steps through the turns (decisions 86701 and 86702).
/// </summary>
public class PoleEndTests
{
    private static readonly CoordinateSystem World = new(new Point3D(), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));

    // The two ends of issue 247's section, a rounding from the pole of a ball of 2
    [Theory]
    [InlineData(2.419667982838315)]
    [InlineData(4.030347573791222)]
    public void An_end_beside_a_pole_moves_to_the_nearest_point(double u)
    {
        var sphere = new SphericalSurface(World, 2);
        var to = new Point3D(-0.0035670947984094425, 0.0016372298468994018, -1.9991813953823403);
        Point2D at = PaveFiller.Nearest(sphere, new Point2D(u, -1.5707963267948966), to);
        Assert.InRange(at.X, 0, 2 * Math.PI);
        Assert.Equal(Math.Abs(2 - to.DistanceTo(new Point3D())), sphere.Value(at.X, at.Y).DistanceTo(to), 1e-9);
    }

    [Fact]
    public void Away_from_a_pole_the_steps_are_as_they_were()
    {
        var sphere = new SphericalSurface(World, 2);
        Point2D at = PaveFiller.Nearest(sphere, new Point2D(1, 0.5), sphere.Value(1.001, 0.502));
        Assert.Equal(1.001, at.X, 1e-12);
        Assert.Equal(0.502, at.Y, 1e-12);
    }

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
