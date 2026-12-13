// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 3091: an arc of a face's boundary is held to no less than the face's own size at the precision asked, taken
/// only where an arc would be split. The straight mitre's lofted cup (decision 2898's cup, shelled +1) has a bottom edge
/// whose pcurve lies along an isoline, its v' noise and its part about 1e-10: met first, OCCT's loop split it to the limit
/// (256 intervals, 95% of the cup's measure). Counted, not timed.
/// </summary>
public class IsolineArcMeasureTests
{
    private static readonly MassOptions Unkept = new() { Tolerance = 1e-6, ParallelVolumes = false };

    // The counters are kept only while this is set; set once, for every test that reads them (they're the thread's own)
    static IsolineArcMeasureTests() => MeasurementGauss.s_counting = true;

    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };

    private static Shape Ring(double r, double z) =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value.AsShape();

    private static (Shape Cup, Shape Shell) CupAndShell()
    {
        Shape loft = Sweeps.Loft([Ring(8, 0), Ring(9, 6), Ring(11, 12)], LoftOptions.Default with { MakeSolid = true }).Value.Shape;
        Shape cup = loft.AllSolids()[0].AsShape();
        if (cup.IntegrateVolume(Unkept).Value < 0)
        {
            cup = cup.Reversed();
        }

        Face top = cup.AllFaces().Where(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface)
            .OrderByDescending(f => f.Measure(Dimension.Area).Value.CenterOfMass.Z).First();
        return (cup, cup.ThickSolid([top], 1, Mitred).Value.Shape);
    }

    private static Face OffsetFace(Shape shell) => shell.AllFaces().Single(f => f.TryGetSurface(out Surface? s) && s is OffsetSurface);

    [Fact]
    public void An_arc_along_an_isoline_met_first_is_not_split_to_the_limit()
    {
        (_, Shape shell) = CupAndShell();
        Face face = OffsetFace(shell);
        MeasurementGauss.s_arcIntervals = 0;
        MeasurementGauss.s_seeds = 0;
        double area = face.IntegrateArea(Unkept).Value;
        // Base: 256 + 3 + 8 + 3 intervals at 1e-6 and again at its confirmation (decision 2456), 540 in all
        Assert.True(MeasurementGauss.s_arcIntervals <= 60, $"{MeasurementGauss.s_arcIntervals} intervals");
        Assert.True(MeasurementGauss.s_seeds >= 1);
        // The same face at 1e-10 (its arcs held far finer than the default's seed) agrees to the default's precision
        double fine = face.IntegrateArea(new MassOptions { Tolerance = 1e-10, ParallelVolumes = false }).Value;
        Assert.True(Math.Abs(area - fine) <= 1e-6 * fine, $"{area:R} against {fine:R}");
    }

    [Fact]
    public void The_cups_volume_is_Pappus_s_to_the_tolerance()
    {
        (_, Shape shell) = CupAndShell();
        double volume = shell.IntegrateVolume(Unkept).Value;
        // decision 2898's figure by Pappus
        Assert.True(Math.Abs(volume - 1010.1861797) <= 1e-6 * 1010.1861797, volume.ToString("R"));
    }

    [Fact]
    public void Only_the_offset_face_has_its_target_raised()
    {
        // A face whose target isn't raised is integrated with OCCT's arithmetic as before, to the bit. The loft's and the
        // shell's planes have arcs that would be split, but their figures are near nought, so their seed is below the
        // target asked; of all the cup's faces only the shell's offset face, whose arc along an isoline was split to the
        // limit, is raised (decision 3091 lists its figures that moved)
        (Shape cup, Shape shell) = CupAndShell();
        foreach ((string which, Shape shape) in new[] { ("loft", cup), ("shell", shell) })
        {
            foreach (Face face in shape.AllFaces())
            {
                MeasurementGauss.s_seeds = 0;
                _ = face.IntegrateArea(Unkept).Value;
                _ = face.IntegrateVolume(Unkept); // a lone face doesn't close: its volume now fails, after its faces are integrated (decision 90403)
                face.TryGetSurface(out Surface? surface);
                bool offset = surface is OffsetSurface;
                Assert.True(offset ? MeasurementGauss.s_seeds > 0 : MeasurementGauss.s_seeds == 0,
                    $"{which}'s {surface?.Kind} raised {MeasurementGauss.s_seeds}");
            }
        }
    }

    [Theory]
    [InlineData(1e-4, 38.42664784530496)]
    [InlineData(1e-6, 38.42651065994532)]
    [InlineData(1e-9, 38.42650891461649)]
    public void A_fixed_figure_the_face_does_not_bear_out_leaves_the_face_unseeded(double tolerance, double baseArea)
    {
        // Review 1, R1-1: a B-spline face whose weight passes through nought (Kerf.Modeling's fixture). OCCT's fixed points
        // give it 1252475.98, 32,600 times its area; seeded with that, its arcs stopped far short and every area from 1e-4
        // down failed unconfirmed. The figure found doesn't bear the seed out, so the face is integrated again unseeded:
        // base's figure, to the bit, confirmed
        using Stream stream = typeof(IsolineArcMeasureTests).Assembly.GetManifestResourceStream("BRepGProp.Issues.past-a-zero-weight.brep")
                              ?? throw new InvalidOperationException("past-a-zero-weight.brep");
        Kerf.Engine.Topology.Tools.BrepTools.Read(out Shape shape, new StreamReader(stream));
        Face face = shape.AllFaces()[0];
        MeasurementGauss.s_unseeded = 0;
        Result<double> area = face.IntegrateArea(new MassOptions { Tolerance = tolerance, ParallelVolumes = false });
        Assert.True(area.IsSuccess, area.Error?.Message);
        Assert.Equal(BitConverter.DoubleToInt64Bits(baseArea), BitConverter.DoubleToInt64Bits(area.Value));
        Assert.True(MeasurementGauss.s_unseeded >= 1, "not integrated again");
    }
}
