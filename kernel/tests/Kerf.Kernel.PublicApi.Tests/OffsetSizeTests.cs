using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The offset's size check (decisions 1918 and 2826): a result is refused as reaching too far only by a box that encloses
/// it, refined past its loose box where that is proved, so a right shell whose loose box is loose passes and one that truly
/// reaches too far is refused, however its box was found.
/// </summary>
public class OffsetSizeTests
{
    private static readonly Point3D Origin = new(0, 0, 0);

    // The tea cup's bowl of build123d's gallery: the spline from (30, 10) to (69, 105), its tangents (1, 0.5) by 1.75 and
    // (0.7, 1) by 1 (one cubic span on the chord's length, a third of the chord along each tangent), closed through (40, 0),
    // (0, 0) and (0, 105) in XZ, turned about Z
    internal static Solid Bowl()
    {
        double chord = Math.Sqrt(39 * 39 + 95 * 95), third = chord / 3, m0 = 1.75 / Math.Sqrt(1.25), m1 = 1 / Math.Sqrt(1.49);
        Point3D[] poles = [new(30, 0, 10), new(30 + third * m0, 0, 10 + third * 0.5 * m0), new(69 - third * 0.7 * m1, 0, 105 - third * m1), new(69, 0, 105)];
        var spline = new BSplineCurve3D(poles, [0, chord], [4, 4], 3);
        Edge[] edges =
        [
            Edge.FromCurve(spline).Value,
            Edge.Line(new Point3D(69, 0, 105), new Point3D(0, 0, 105)).Value,
            Edge.Line(new Point3D(0, 0, 105), Origin).Value,
            Edge.Line(Origin, new Point3D(40, 0, 0)).Value,
            Edge.Line(new Point3D(40, 0, 0), new Point3D(30, 0, 10)).Value,
        ];
        Face section = Face.FromWire(Wire.FromEdges(edges).Value).Value;
        return section.Revolve(Axis3D.ZAxis).Value.Shape.AllSolids()[0];
    }

    private static Face[] Planes(Solid solid) => [.. solid.AllFaces().Where(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface)];

    // The kernel's shell of the bowl is right (its walls 3 from the bowl, checked in Kerf.Modeling's gallery tests), but its
    // inner wall's loose box reaches twice its radius out: the size check refines it and passes it
    [Fact]
    public void The_tea_cups_bowl_shelled_passes_the_size_check()
    {
        Solid bowl = Bowl();
        Result<ShapeWithHistory<Shape>> shell = bowl.ThickSolid(Planes(bowl), -3);
        Assert.True(shell.IsSuccess, shell.Error?.Message);
        Assert.Null(OffsetVolumes.Check(bowl, -3, JoinKind.Arc, shell.Value.Shape, "The thick solid", isWall: true));
    }

    // The same shell against the bowl moved 300 along X: every face of it is far from that input, its turned and offset faces
    // past their loose boxes too, and the refined boxes say so
    [Fact]
    public void A_shell_far_from_its_input_is_refused_by_the_refined_box()
    {
        Solid bowl = Bowl();
        Shape shell = bowl.ThickSolid(Planes(bowl), -3).Value.Shape;
        Shape moved = bowl.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(300, 0, 0))));
        Diagnostic? wrong = OffsetVolumes.Check(moved, -3, JoinKind.Arc, shell, "The thick solid", isWall: true);
        Assert.NotNull(wrong);
        Assert.Equal(DiagnosticCode.InvalidResult, wrong.Code);
        Assert.Contains("reaches past its input's box", wrong.Message, StringComparison.Ordinal);
    }

    // Calibrated: moved up, the shell passes while its loose box (-3 to 114.3 high, 160.2 across) lies within the bowl's grown
    // by a quarter of its diagonal and the thickness, so nothing is refined, and is refused half a unit past that, where the
    // refined box finds its foot far below the bowl's. Before decision 81001 its loose box reached twice the radius out (the
    // wall carried on past the rim the exact conversion's, its circles three rational arcs), so it was refined at any move,
    // and the case was calibrated at the allowance, refused half a unit past it; that move now passes, as the first case
    [Theory]
    [InlineData(-0.5, true)]
    [InlineData(0.5, false)]
    public void The_shell_against_the_bowl_moved_by_about_the_loose_boxs_reach(double past, bool passes)
    {
        Solid bowl = Bowl();
        Shape shell = bowl.ThickSolid(Planes(bowl), -3).Value.Shape;
        BoundingBox loose = bowl.Bounds(optimal: false).Value, shellLoose = shell.Bounds(optimal: false).Value;
        double reach = 0.25 * loose.Minimum.DistanceTo(loose.Maximum) + 3;
        // The move at which the shell's loose box leaves the bowl's grown by that reach, at its foot
        double edge = reach - (loose.Minimum.Z - shellLoose.Minimum.Z);
        Shape moved = bowl.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, edge + past))));
        Diagnostic? wrong = OffsetVolumes.Check(moved, -3, JoinKind.Arc, shell, "The thick solid", isWall: true);
        if (passes)
        {
            Assert.Null(wrong);
        }
        else
        {
            Assert.NotNull(wrong);
            Assert.Contains("reaches past its input's box", wrong.Message, StringComparison.Ordinal);
        }
    }

    // Moved up by the allowance and half a unit more, where it was refused before decision 81001, it passes: within the
    // loose box's reach nothing is refined (the case above)
    [Fact]
    public void The_shell_against_the_bowl_moved_past_the_allowance_passes()
    {
        Solid bowl = Bowl();
        Shape shell = bowl.ThickSolid(Planes(bowl), -3).Value.Shape;
        BoundingBox tight = bowl.Bounds(optimal: true).Value;
        double allowance = 0.01 * tight.Minimum.DistanceTo(tight.Maximum) + 3;
        Shape moved = bowl.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, allowance + 0.5))));
        Assert.Null(OffsetVolumes.Check(moved, -3, JoinKind.Arc, shell, "The thick solid", isWall: true));
    }

    // The review's spike: an 8-high prism of a face bounded by a degree-1 B-spline through (5.00005, −100), a point the tight
    // box's sampling steps over, against a box it lies in but for the spike: the spike is real, and is refused
    [Fact]
    public void A_spike_the_sampled_box_misses_is_refused()
    {
        Shape input = Solid.Box(12, 10, 10).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(-1, -1, -1))));
        var spike = new BSplineCurve3D([new(0, 0, 0), new(5, 0, 0), new(5.00005, -100, 0), new(5.0001, 0, 0), new(10, 0, 0)],
                                       [0, 0.5, 0.500005, 0.50001, 1], [2, 1, 1, 1, 2], 1);
        Edge[] edges =
        [
            Edge.FromCurve(spike).Value,
            Edge.Line(new Point3D(10, 0, 0), new Point3D(10, 8, 0)).Value,
            Edge.Line(new Point3D(10, 8, 0), new Point3D(0, 8, 0)).Value,
            Edge.Line(new Point3D(0, 8, 0), Origin).Value,
        ];
        Face face = Face.FromWire(Wire.FromEdges(edges).Value).Value;
        Shape prism = face.Extrude(new Vector3D(0, 0, 8)).Value.Shape;
        Diagnostic? wrong = OffsetVolumes.Check(input, -1, JoinKind.Arc, prism, "probe");
        Assert.NotNull(wrong);
        Assert.Equal(DiagnosticCode.InvalidResult, wrong.Code);
        Assert.Contains("reaches past its input's box", wrong.Message, StringComparison.Ordinal);
    }
}
