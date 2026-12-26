// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using static Kerf.Modeling.Operations;

/// <summary>
/// What <c>Clean</c> and a Boolean's own clean-up give where some faces can't be merged rightly (decision 86907): a valid
/// solid of the same volume with those left unmerged, and a warning.
/// </summary>
public class CleanLeavesFacesTests
{
    private static readonly BooleanOptions AsMade = new() { Simplify = false, CheckResult = false };

    private static void IsKept(Part made, Part cleaned)
    {
        Assert.True(cleaned.Shape.Validate().IsValid);
        Assert.Equal(made.Volume, cleaned.Volume, 5);
        Assert.Contains(cleaned.Warnings, w => w.Code == HealingDiagnostics.SimplifyFailed);
    }

    // The cut lost a crossing (volume 5571) until lane BUX (decision 84802), and its clean-up came back invalid, without a word.
    // The right one's two pieces of the bar's side merge, with nothing to say
    [Fact]
    public void AnOvalBarLessATiltedRing()
    {
        Part bar = Extrude(new Ellipse(15, 10), 12).Value;
        Shape ring = Kerf.Topology.Solid.Torus(10, 2, new Frame3D(new Point3D(4.5, 0.25, 6), new Direction3D(1, 0.5, 0.2), new Direction3D(-0.4599, 0.8833, 0.0914))).Value.Shape;
        var made = new Part(BooleanOperations.Cut([bar.Solids()[0]], [ring], AsMade).Value.Shape.AllSolids()[0]);
        Assert.Equal(5428.65174, made.Volume, 4);
        Part cleaned = made.Clean();
        Assert.True(cleaned.Shape.Validate().IsValid);
        Assert.Equal(made.Volume, cleaned.Volume, 4);
        Assert.Equal((8, 7), (made.Faces().Count(), cleaned.Faces().Count()));
        Assert.Empty(cleaned.Warnings);
    }

    // Three quarters of a ring across its seam: merged, its faces didn't close
    [Fact]
    public void ThreeQuartersOfARing()
    {
        Part Quarter(int x, int y) => (Part)(new Torus(10, 2) & Placement.Translation(25 * x, 25 * y, 0) * new Box(50, 50, 50));
        Part[] quarters = [Quarter(-1, -1), Quarter(1, -1), Quarter(1, 1)];
        var made = new Part(BooleanOperations.Fuse([quarters[0].Solids()[0]], [quarters[1].Solids()[0], quarters[2].Solids()[0]], AsMade).Value.Shape.AllSolids()[0]);
        Assert.Equal(60 * Math.PI * Math.PI, made.Volume, 5);
        IsKept(made, made.Clean());
        // Joined in the other order, the half ring merges with the last quarter, and there is nothing to say
        IsKept(made, (Part)(quarters[1] + quarters[2] + quarters[0]));
    }
}
