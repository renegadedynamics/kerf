// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The tolerance census's offsets whose edges grew far past the 1e-4 asked, at the site the 0.83 shell's did
/// (<c>MakeOffset.UpdateTolerance</c>; decisions 3145 and 3146): each is now as tight as asked, or says it isn't with
/// <c>offset.tolerance-grown</c>.
/// </summary>
public class OffsetToleranceCensusTests
{
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // The largest tolerance of the result's edges (not degenerate) and vertices, as offset.tolerance-grown measures it
    private static double Largest(Shape shape) =>
        Math.Max(shape.AllEdges().Where(static e => !e.IsDegenerate).Select(static e => e.Tolerance).DefaultIfEmpty(0).Max(),
                 shape.AllVertices().Select(static v => v.Tolerance).DefaultIfEmpty(0).Max());

    private static bool SaysGrown(Result<ShapeWithHistory<Shape>> made) =>
        made.Diagnostics.Any(static d => d.Code == OffsetDiagnostics.ToleranceGrown);

    // The tea cup's bowl shelled 3: its wall carried on past the rim with its parameters moved made an edge 1.17 loose
    [Fact]
    public void The_tea_cups_bowl_shelled_keeps_the_tolerance_asked()
    {
        Solid bowl = OffsetSizeTests.Bowl();
        Face[] planes = [.. bowl.AllFaces().Where(static f => f.TryGetSurface(out Surface? s) && s is PlaneSurface)];
        Result<ShapeWithHistory<Shape>> shell = bowl.ThickSolid(planes, -3);
        Assert.True(shell.IsSuccess, shell.Error?.Message);
        Assert.True(Largest(shell.Value.Shape) <= 1.01e-4, $"the shell is {Largest(shell.Value.Shape):G3} loose");
        Assert.False(SaysGrown(shell));
    }

    // The inverted cone's thick solids inwards: 0.404 on the way, the results as tight as asked (their volumes those of
    // SilentResultTests, worked out apart)
    [Fact]
    public void The_inverted_cones_thick_solids_keep_the_tolerance_asked()
    {
        Solid cone = Solid.Cone(0, 5, 12).Value.Shape;
        Face top = cone.AllFaces().First(static f => f.TryGetSurface(out Surface? s) && s is PlaneSurface);
        foreach ((Result<ShapeWithHistory<Shape>> made, double volume) in new[]
                 {
                     (cone.ThickSolid([], -1), Math.PI * 3.5 * 3.5 * 8.4 / 3),
                     (cone.ThickSolid([top], -1), 100 * Math.PI - Math.PI * 25.0 / 144 * 9.4 * 9.4 * 9.4 / 3),
                 })
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(volume, made.Value.Shape.IntegrateVolume(Measured).Value, 1e-6);
            Assert.True(Largest(made.Value.Shape) <= 1.01e-4, $"the thick solid is {Largest(made.Value.Shape):G3} loose");
            Assert.False(SaysGrown(made));
        }
    }

    // The prism on a closed B-spline with a corner at its seam, offset 0.3 (and its side face either way), periodic or
    // clamped: still 0.4455 loose, a B-spline carried on as before (not decision 3145's cause), and said. No join is made at the corner, so
    // each is refused where it is checked (decision 189901)
    [Fact]
    public void The_seam_cornered_prisms_offsets_say_they_are_loose()
    {
        foreach (BSplineCurve3D curve in new[] { PeriodicSeamCornerTests.Periodic(), PeriodicSeamCornerTests.Periodic().WithNonPeriodic() })
        {
            Shape prism = PeriodicSeamCornerTests.FaceOf(curve).Extrude(new Vector3D(0, 0, 3)).Value.Shape;
            Face side = prism.AllFaces().Single(static f => f.ToSurface().Value.Kind != SurfaceKind.Plane);
            OffsetOptions asMade = OffsetOptions.Default with { CheckResult = false };
            foreach ((Shape input, double distance) in new[] { (prism, 0.3), ((Shape)side, 0.3), ((Shape)side, -0.3) })
            {
                Diagnostic refused = Assert.Single(input.Offset(distance).Diagnostics, static d => d.Code == DiagnosticCode.InvalidResult);
                Assert.True(refused.TryGetValue("tolerance", out double loose));
                Result<ShapeWithHistory<Shape>> made = input.Offset(distance, asMade);
                Assert.True(made.IsSuccess, made.Error?.Message);
                double largest = Largest(made.Value.Shape);
                Assert.True(largest > 1e-2, $"the offset is {largest:G3} loose");
                Diagnostic grown = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.ToleranceGrown);
                Assert.True(grown.TryGetValue("largest", out double said));
                Assert.Equal(largest, said, 1e-12);
                Assert.Equal(largest, loose, 1e-3);
            }
        }
    }
}
