using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public partial class QuietWarningTests
{
    private static Sketch Leaning(double degrees) => (Sketch)(Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(degrees)) * new Sketch([new Rectangle(4, 4)]));

    [Theory]
    [InlineData(5)]
    [InlineData(60)]
    [InlineData(120)]
    public void A_sweep_says_a_section_that_starts_off_square(double degrees)
    {
        var made = Sweep(Leaning(degrees), new Line(P(0, 0), P(0, 0, 20)));
        Says(ModelingDiagnostics.SweepTilted, made);
        Assert.True(made.Diagnostics.Single(d => d.Code == ModelingDiagnostics.SweepTilted).TryGetValue("degrees", out double said));
        Assert.Equal(degrees > 90 ? 180 - degrees : degrees, said, 9);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(0.5)]
    [InlineData(180)]
    public void A_sweep_of_a_square_section_says_nothing(double degrees) => Quiet(Sweep(Leaning(degrees), new Line(P(0, 0), P(0, 0, 20))));

    [Fact]
    public void A_coil_drawn_through_its_axis_says_nothing_and_one_drawn_across_it_does()
    {
        var helix = new Helix(10, 30, 10);
        var start = helix.PositionAt(0);
        var disc = new Sketch([new Circle(1)]);
        // The lead angle is atan(10 / 2π·10) = 9°, so the axial plane leans by it all the way
        Quiet(Sweep((Sketch)(Placement.FromFrame(Frame3D.At(start, new Vector3D(1, 0, 0), new Vector3D(0, 1, 0))) * disc), helix));
        Says(ModelingDiagnostics.SweepTilted, Sweep((Sketch)(Placement.FromFrame(Frame3D.At(start, new Vector3D(1, 0, 0), new Vector3D(0, 1, 1))) * disc), helix));
    }

    [Theory]
    [InlineData(5, 20, 10, 0)]
    [InlineData(5, 20, 10, 15)]
    [InlineData(5, 20, 10, 45)]
    [InlineData(5, 20, 10, -15)]
    [InlineData(3, 15, 20, 45)]
    [InlineData(2, 10, 5, 30)]
    [InlineData(10, 20, 8, 30)]
    [InlineData(5, 5, 10, 80)]
    public void A_spring_on_a_cone_drawn_through_its_axis_says_nothing(double pitch, double height, double radius, double cone)
    {
        var spring = new Helix(pitch, height, radius, coneAngle: Angle.FromDegrees(cone));
        var start = spring.PositionAt(0);
        var disc = new Sketch([new Circle(0.5)]);
        Quiet(Sweep((Sketch)(Placement.FromFrame(Frame3D.At(start, new Vector3D(1, 0, 0), new Vector3D(0, 1, 0))) * disc), spring));
        // The same section leaning 30° is off square
        Says(ModelingDiagnostics.SweepTilted, Sweep((Sketch)(Placement.FromFrame(Frame3D.At(start, new Vector3D(1, 0, 0), new Vector3D(0, 1, 0.8))) * disc), spring));
    }

    [Fact]
    public void A_plumb_section_kept_by_Up_says_nothing_of_its_start()
    {
        var plumb = (Sketch)(Placement.FromFrame(Frame3D.At(P(0, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))) * new Sketch([new Rectangle(2, 2)]));
        var slope = new Line(P(0, 0), P(20, 0, 10));
        Quiet(Sweep(plumb, slope, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) }));
        Says(ModelingDiagnostics.SweepTilted, Sweep(plumb, slope));
    }

    [Fact]
    public void A_section_drawn_part_way_along_the_path_is_judged_there()
    {
        // Square to the ring where it is, a quarter of the way round, and along the path at the ring's start
        var ring = new CenterArc(P(0, 0), 20, Angle.FromDegrees(0), Angle.FromDegrees(360));
        var there = (Sketch)(Placement.FromFrame(Frame3D.At(P(0, 20), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))) * new Sketch([new Circle(2)]));
        var made = Sweep(there, ring);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.SweepTilted);
    }

    // A rectangle, 140 round, its path started at a corner, or part-way along a side
    private static Polyline Round(bool fromACorner) => new(fromACorner ? [P(0, 0), P(40, 0), P(40, 30), P(0, 30)] : [P(20, 0), P(40, 0), P(40, 30), P(0, 30), P(0, 0)], close: true);

    // At a corner a section square to either side is square, whichever the path takes first there, on the corner or to one side of
    // it: what it sweeps is its area times the way its centre goes round (decision 89211)
    [Theory]
    [InlineData(true, 0.0)]
    [InlineData(true, 1.5)]
    [InlineData(true, -3.0)]
    [InlineData(false, 0.0)]
    [InlineData(false, 0.4)]
    public void A_section_square_to_either_side_of_a_closed_paths_corner_says_nothing(bool fromACorner, double inside)
    {
        var path = Round(fromACorner);
        foreach (var side in path.Edges())
        {
            foreach (double at in new[] { 0.0, 0.5, 1.0 })
            {
                var along = side.TangentAt(at);
                var place = side.PositionAt(at) + new Vector3D(0, 0, 1).Cross(along) * inside;
                var made = Sweep((Sketch)(Placement.FromFrame(Frame3D.At(place, new Vector3D(0, 0, 1), along)) * new Sketch([new Rectangle(1, 1)])), path,
                                 new ModelSweepOptions { Corners = SweepCorners.Mitered });
                Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.SweepTilted);
                Assert.Equal(140 - 8 * inside, made.Value.Shape.Volume, 6);
            }
        }
    }

    [Theory]
    [InlineData(5, 0.0)]
    [InlineData(45, 0.0)]
    [InlineData(45, 1.5)]
    public void A_section_that_leans_from_both_sides_of_a_corner_still_says_so(double degrees, double inside)
    {
        var path = Round(true);
        double lean = degrees * Math.PI / 180;
        var made = Sweep((Sketch)(Placement.FromFrame(Frame3D.At(P(0, inside), new Vector3D(0, 0, 1), new Vector3D(Math.Cos(lean), Math.Sin(lean), 0))) * new Sketch([new Rectangle(1, 1)])), path,
                         new ModelSweepOptions { Corners = SweepCorners.Mitered });
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.SweepTilted);
    }
}
