using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>Fillets past tight corners through <see cref="Operations.Fillet(IShape, IEnumerable{Edge}, double, ModelFilletOptions?)"/>
/// (the kernel's docs/fillet-corners.md), against closed forms worked out here.</summary>
public class FilletTightCornersTests
{
    private static readonly ModelFilletOptions Collapse = new() { TightCorners = Kerf.Fillets.TightCorners.Collapse };

    private static Part Rounded(double w, double h, double height, double r)
    {
        var box = new Box(w, h, height);
        return Fillet(box, box.Edges().ParallelTo(Axis3D.ZAxis), r).Value;
    }

    private static double Prism(double w, double h, double height, double r) => (w * h - (4 - Math.PI) * r * r) * height;

    // Round a rectangle whose corners of r are used up: the walls between the feet of the four points, and the corners
    private static double Rounds(double w, double h, double r, double big) =>
        (1 - Math.PI / 4) * big * big * 2 * (w + h - 4 * big) + 4 * big / 3 * (big * big - (1 - Math.PI / 4) * r * r);

    [Fact]
    public void The_guides_box_rounded_past_its_corners()
    {
        Part body = Rounded(40, 30, 30, 1.7);
        var end = body.Edges().GroupBy(Axis3D.ZAxis).Last();
        Result<Part> refused = Fillet(body, end, 3);
        Assert.False(refused.IsSuccess);
        Assert.Contains("the most that fits is 1.7", refused.Error!.Message, StringComparison.Ordinal);
        Assert.Contains("With TightCorners set to Collapse", refused.Error.Message, StringComparison.Ordinal);
        Part made = Fillet(body, end, 3, Collapse).Value;
        Assert.True(made.IsValid);
        double expected = Prism(40, 30, 30, 1.7) - Rounds(40, 30, 1.7, 3);
        Assert.Equal(expected, made.Volume, 1e-9 * expected);
        Assert.Equal(35668.013, made.Volume, 5e-4);
        Assert.Equal(18, made.Faces().Count);
        // The largest is the default's
        Assert.Equal(1.7, body.FindMaximumFilletRadius(end).Value, 1e-9);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1e6)]
    public void A_pockets_floor_placed_anywhere_out_to_step_and_back(double far)
    {
        Part tray = new Box(60, 50, 20) - Placement.Translation(0, 0, 8) * Rounded(40, 30, 20, 2);
        Placement at = Placement.Translation(far, -far / 2, 3) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(130), Angle.FromDegrees(-40));
        Part placed = at * tray;
        var all = tray.Edges().ToArray();
        var floor = placed.Edges().ToArray().Where((_, i) => Enumerable.Range(0, 3).All(k => Math.Abs(all[i].PositionAt(k / 2.0).Z + 2) < 1e-9)).ToArray();
        Assert.Equal(8, floor.Length);
        Part made = Fillet(placed, floor, 6, Collapse).Value;
        Assert.True(made.IsValid);
        double expected = tray.Volume + Rounds(40, 30, 2, 6);
        Assert.Equal(expected, made.Volume, 1e-9 * expected);
        string file = Path.Combine(Path.GetTempPath(), $"kerf-tight-{Guid.NewGuid():N}.step");
        try
        {
            Exporters3D.ExportStep(made, file);
            var back = Importers.ImportStep(file).Value;
            Assert.True(back.IsValid);
            Assert.Equal(expected, back.Volume, 1e-8 * expected);
        }
        finally
        {
            File.Delete(file);
        }
    }

    [Fact]
    public void Holes_beside_the_loop_are_kept_as_they_were()
    {
        // Clear of the rounds, and through one: the round takes only what's there, the disk's part of it gone already
        Part body = Rounded(40, 30, 20, 2);
        foreach ((double x, double overlap) in new[] { (-11.0, 0.0), (-16, 5.596025386922148) })
        {
            Part drilled = body - Placement.Translation(x, 0, 0) * new Cylinder(2, 60);
            var loop = drilled.Edges().Where(static e => Enumerable.Range(0, 3).All(k => Math.Abs(e.PositionAt(k / 2.0).Z - 10) < 1e-9)
                                                         && (Math.Abs(e.PositionAt(0.5).X) > 18 || Math.Abs(e.PositionAt(0.5).Y) > 13));
            Part made = Fillet(drilled, loop, 6, Collapse).Value;
            Assert.True(made.IsValid);
            double expected = drilled.Volume - Rounds(40, 30, 2, 6) + overlap;
            Assert.Equal(expected, made.Volume, 1e-8 * expected);
        }
    }

    [Fact]
    public void Tags_stay_on_the_faces_beside_the_rounds()
    {
        Part body = Rounded(40, 30, 20, 2);
        body = body.WithTag("lid", body.Faces().OrderBy(static f => f.Center().Z).Last())
                   .WithTag("side", body.Faces().OrderBy(static f => f.Center().X).Last());
        Part made = Fillet(body, body.Edges().GroupBy(Axis3D.ZAxis).Last(), 5, Collapse).Value;
        Assert.Equal(30.0 * 20, made.TaggedFace("lid").Value.Area, 1e-9);
        Assert.Equal((30.0 - 4) * 15, made.TaggedFace("side").Value.Area, 1e-9);
    }
}
