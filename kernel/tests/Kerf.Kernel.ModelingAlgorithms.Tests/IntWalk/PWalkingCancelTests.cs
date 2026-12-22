// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Intersection.Walking;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 2900: the walking line hears Cancel. A walk the crossing check ran without end (review 1's MUST 3) was deaf to the
/// operation's token; its marching loop now reads the token in force, so a walk cancelled while it marches stops.
/// </summary>
public class PWalkingCancelTests
{
    [Fact]
    public void A_walk_cancelled_while_it_marches_stops()
    {
        // a cylinder r 1 about z met by the plane z = 0.3: a circle, walked from (cos 0.3, sin 0.3, 0.3)
        var aCylinder = new TrimmedSurface(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 1.0),
                                           0.0, 2.0 * Math.PI, -2.0, 2.0);
        var aPlane = new PlaneSurface(new Point3D(0, 0, 0.3), new Direction3D(0, 0, 1));
        var aWalk = new PWalking(new SurfaceAdaptor(aCylinder), new SurfaceAdaptor(aPlane), 1.0e-8, 1.0e-8, 0.01, 0.05);
        using var aCancel = new CancellationTokenSource();
        int aSteps = 0;
        // cancelled after the walk's first steps, from inside it
        aWalk._stepTrace = (_, _) =>
        {
            if (++aSteps == 3)
            {
                aCancel.Cancel();
            }
        };
        var aStart = new NCollection_Array1<double>(1, 4);
        aStart[1] = 0.3;
        aStart[2] = 0.3;
        aStart[3] = Math.Cos(0.3);
        aStart[4] = Math.Sin(0.3);

        using (Cancellation.Use(aCancel.Token))
        {
            Assert.Throws<OperationCanceledException>(() => aWalk.Perform(aStart));
        }
        Assert.True(aSteps >= 3, $"the walk took {aSteps} steps");

        // the same walk, not cancelled, goes round the circle
        var anOther = new PWalking(new SurfaceAdaptor(aCylinder), new SurfaceAdaptor(aPlane), 1.0e-8, 1.0e-8, 0.01, 0.05);
        anOther.Perform(aStart);
        Assert.True(anOther.IsDone);
    }
}
