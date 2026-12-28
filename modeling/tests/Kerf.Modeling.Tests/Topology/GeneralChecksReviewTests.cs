// What a review of the general checks found (kernel decisions 88201 to 88207): right results they refuse, faults of an input they lay to
// the operation, and checks said to be passed, or not needed, that weren't so.
using Kerf.Construction;
using Kerf.Healing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class GeneralChecksReviewTests
{
    private const string Outline = "kerf.invalid-result", Cross = "kerf.faces-cross";

    private static readonly double Reach = 3 * Math.Sqrt(2);

    // A bar on its edge along Y, its middle at a height
    private static Part Bar(double z, double length) =>
        new Box(6, length, 6).Rotated(Axis3D.YAxis, Angle.FromDegrees(45)).Moved(Placement.Translation(new Vector3D(0, 0, z)));

    // A void whose top edge comes to the block's top from inside and a boss that stands on the same line outside: the two meet along the
    // line and nothing goes through the top, so the volume is the sum
    [Theory]
    [InlineData(false, false, 10)]
    [InlineData(false, true, 10)]
    [InlineData(false, false, 16)]
    [InlineData(true, false, 10)]
    [InlineData(true, true, 10)]
    public void A_void_and_a_boss_that_meet_along_a_line_of_a_face_are_right(bool round, bool bossFirst, double length)
    {
        Part block = round ? new Cylinder(10, 20).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)) : new Box(20, 20, 20);
        Part cavity = Bar(10 - Reach, 10), boss = Bar(10 + Reach, length);
        var made = bossFirst ? block.Add(boss).Value.Subtract(cavity) : block.Subtract(cavity).Value.Add(boss);
        Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        Assert.Equal((round ? 2000 * Math.PI : 8000) - 360 + 36 * length, made.Value.Volume, 1e-3);
    }

    // A block with a round void that comes a little out of its top, as a file may hold it
    private static Part WithVoidOut(double size, double radius, double past)
    {
        Shape block = new Box(size, size, 200).Shape;
        Shape ball = new Sphere(radius, placement: Placement.Translation(new Vector3D(0, 0, 100 - radius + past))
                                                * Placement.Rotation(Angle.FromDegrees(80), Angle.FromDegrees(30), Angle.FromDegrees(0))).Shape;
        var made = ShapeFactory.FromShells([block.Shells().Single(), (Shell)((Shape)ball.Shells().Single()).Reversed()], checkResult: false).Value;
        string path = Path.Combine(Path.GetTempPath(), $"kerf-chk-{Guid.NewGuid():N}.step");
        try
        {
            Assert.True(Exporters3D.ExportStep((Shape)made, path).IsSuccess);
            return new Part(Importers.ImportStep(path).Value.Shape.Solids().Single());
        }
        finally
        {
            File.Delete(path);
        }
    }

    // The input is asked with a mesh as coarse as its own size, so what is too shallow to see there is laid to the operation that
    // cuts a small piece out of it (88203: a fault an input already had is never the operation's failure)
    [Fact]
    public void A_fault_of_a_big_input_seen_only_in_a_small_piece_isnt_the_operations()
    {
        Part big = WithVoidOut(1000, 20, 0.02);
        var piece = big.Intersect(new Box(6, 6, 30).Moved(Placement.Translation(new Vector3D(0, 0, 90))));
        Assert.True(piece.IsSuccess, piece.IsFailure ? piece.Error!.Message : "");
        Assert.Contains(piece.Diagnostics, d => d.Code.Value == Cross && d.Severity == Severity.Warning);
    }

    // Two walls that share an edge and cross beside it aren't asked, so nothing is proved of them
    [Fact]
    public void A_pair_not_asked_as_it_shares_a_corner_isnt_said_to_be_proved()
    {
        var straight = new Line(new Point3D(0, 0, 0), new Point3D(20, 0, 0));
        var bent = new ThreePointArc(new Point3D(20, 0, 0), new Point3D(14, 8, 0), new Point3D(10, -3, 0));
        Wire outline = ShapeFactory.FromEdgesInAnyOrder([.. straight.Shape.Edges(), .. bent.Shape.Edges()]).Value;
        var check = ResultChecks.CheckResult(TopoUtil.Extrude(outline, new Vector3D(0, 0, 5)), []).Single(c => c.Code.Value == Cross);
        Assert.False(check.Outcome == CheckOutcome.Passed && check.Basis == FigureBasis.Proved);
    }

    // The argument for a skip holds from 1e-3 to 1e5 (88207), which a scale can leave; an extrusion of the scaled profile is asked
    [Theory]
    [InlineData(1e-7)]
    [InlineData(1e8)]
    public void A_plain_shape_scaled_past_the_sizes_its_argument_holds_at_isnt_said_to_need_no_check(double factor) =>
        Assert.Null(GeneralChecks.ByConstruction(new Box(1, 2, 3).Scaled(factor).Assurance));

    [Fact]
    public void A_mesh_isnt_said_to_have_outlines_proved_to_close()
    {
        string path = Path.Combine(Path.GetTempPath(), $"kerf-chk-{Guid.NewGuid():N}.stl");
        try
        {
            Assert.True(Exporters3D.ExportStl(new Box(10, 20, 30), path).IsSuccess);
            var mesh = Importers.ImportStl(path).Value;
            Assert.False(mesh.Shape.Validate().IsValid);
            Assert.DoesNotContain(mesh.Assurance.Checks, c => c.Code == Outline);
        }
        finally
        {
            File.Delete(path);
        }
    }

    // "A check in neither list, and not warned of, is one this version of Kerf doesn't have"
    [Fact]
    public void An_assembly_and_a_lofted_surface_say_what_became_of_each_check()
    {
        var box = new Box(10, 20, 30);
        var top = new Circle(3).Moved(Placement.Translation(new Vector3D(0, 0, 9)));
        var lofted = SurfaceLoft(new[] { new Circle(5).Shape, top.Shape }.Select(s => (Shape)s.Faces()[0].OuterWire()!.Value), new ModelLoftOptions()).Value.Surface;
        // An operation of Kerf's made it
        Assert.DoesNotContain(lofted.Assurance.NotChecked, c => c.Reason.Contains("no operation of Kerf's", StringComparison.Ordinal));
        Assert.NotEmpty(new Assembly([box, new Sphere(3)]).Assurance.NotChecked);
    }
}
