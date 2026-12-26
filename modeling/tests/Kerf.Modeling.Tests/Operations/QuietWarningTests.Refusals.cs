using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public partial class QuietWarningTests
{
    [Fact]
    public void A_tangent_join_is_refused_as_a_result()
    {
        var tangent = new ModelOffsetOptions { Join = JoinKind.Tangent };
        Fails(OffsetDiagnostics.JoinRefused, Offset(new Rectangle(10, 10), 1, tangent));
        Fails(OffsetDiagnostics.JoinRefused, Offset(new Box(10, 10, 10), 1, tangent));
        Fails(OffsetDiagnostics.JoinRefused, Hollow(new Box(10, 10, 10), -1, tangent));
    }

    [Fact]
    public void An_extrusion_along_the_profiles_own_plane_is_refused_as_a_result()
    {
        ModelExtrudeOptions Along(double x, double y, double z) => new() { Direction = new Vector3D(x, y, z) };
        foreach (var (x, y) in new[] { (1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (1.0, 1.0) })
            Fails(ConstructionDiagnostics.NoVolume, Extrude(new Rectangle(10, 10), 5, Along(x, y, 0)));
        Assert.Equal(100 * 5 * Math.Sin(Math.Atan(0.01)), Quiet(Extrude(new Rectangle(10, 10), 5, Along(1, 0, 0.01))).Volume, 6);
        Assert.Equal(500, Quiet(Extrude(new Rectangle(10, 10), 5, Along(0, 0, 1))).Volume, 9);
    }

    [Fact]
    public void A_chamfer_leaves_a_circles_seam_as_a_fillet_does()
    {
        var disc = new Circle(5);
        Assert.Equal(disc.Area, Quiet(Chamfer(disc, disc.Vertices(), 1)).Area, 9);
        var holed = (Sketch)(new Rectangle(20, 20) - new Circle(5));
        Assert.Equal(holed.Area - 4 * 0.5, Quiet(Chamfer(holed, holed.Vertices(), 1)).Area, 6);
    }

    [Fact]
    public void A_chamfer_says_a_smooth_joint_it_cuts_flat()
    {
        var slot = new SlotOverall(30, 10);
        var made = Chamfer(slot, slot.Vertices(), 1);
        Says(ModelingDiagnostics.ChamferSmoothJoint, made);
        Assert.True(made.Value.Area < slot.Area);
        var square = new Rectangle(10, 10);
        Quiet(Chamfer(square, square.Vertices(), 1));
    }

    [Fact]
    public void A_missing_font_file_is_a_failure()
    {
        var options = new ModelTextOptions { FontPath = Path.Combine(Path.GetTempPath(), "kerf-no-such-font.ttf") };
        Fails(ModelingDiagnostics.TextFailed, Text.Make("a", 10, options));
        Assert.IsType<FileNotFoundException>(Assert.Throws<ModelingException>(() => new Text("a", 10, options)).InnerException);
    }
}
