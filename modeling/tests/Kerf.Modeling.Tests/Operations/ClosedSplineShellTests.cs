// Shells of solids whose side is one closed B-spline face with a seam (decision 95501). The lofts are lane LOC's: the
// joined faces (its joined loops, made with ControlledLoft.BSplineJoinsOn, which this branch doesn't have) and the same lofts
// split as decision 2712 cuts them, written as BREP so the kernel's shell is tested on exactly those faces. A joined face's
// surface is a rational B-spline whose end rows' poles meet but whose weights are in another ratio, so the surface doesn't
// read closed (IsUClosed) though its face closes across its seam: the offset carried it on past its seam, round on itself,
// and the shell failed ("Intersecting wires") or, outwards, made the wrong solid.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class ClosedSplineShellTests
{
    private static Part Read(string name)
    {
        using Stream stream = typeof(ClosedSplineShellTests).Assembly.GetManifestResourceStream($"Topology.Issues.loft-{name}.brep")!;
        return new Part([.. Importers.ImportBrep(stream).Value.Solids()]);
    }

    private static Face End(Part part, bool top)
    {
        var planes = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane);
        return top ? planes.MaxBy(f => f.Center().Z)! : planes.MinBy(f => f.Center().Z)!;
    }

    private static double Shelled(Part part, double thickness, bool top)
    {
        var made = Hollow(part, thickness, new ModelOffsetOptions { Openings = [End(part, top)] });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        return made.Value.Volume;
    }

    // The joined face shells as the split faces do. The two shells are offset and cut apart on intersections made separately
    // on each, so their volumes agree to the shell's accuracy, not to the last place: measured 2.5e-9 to 6.2e-7 of the
    // volume here (seven ellipses, the most spans, the most), and where the joined face shelled before this fix too they
    // differed alike (seven ellipses closed all round 4.2e-7, an ellipse, a circle and an ellipse with free ends open at the
    // top 1.3e-8). The split loft's volume is pinned as lane LOC's review measured it, where it gave one; the ellipse with
    // square ends opened at the top since kernel decision 97002 at 564.8195729 (LOC's 564.8195736, 1.15e-9 of it apart):
    // a curve on a face of the offset, fitted above the tolerance asked, is now fitted by pieces cut at its kinks and kept
    // because it lies closer, well inside the 1e-6 the two shells agree to
    [Theory]
    [InlineData("ellipse-square-ends", -0.3, true, 564.8195729)]
    [InlineData("ellipse-square-ends", -0.3, false, double.NaN)]
    [InlineData("ellipse-square-ends", 0.3, true, double.NaN)]
    [InlineData("seven-ellipses", -0.3, true, 814.0887566)]
    [InlineData("seven-ellipses", -0.3, false, double.NaN)]
    [InlineData("seven-ellipses-square", -0.3, true, double.NaN)]
    [InlineData("seven-ellipses-square", -0.3, false, double.NaN)]
    [InlineData("seven-ellipses-square", 0.3, true, double.NaN)]
    public void A_joined_loft_shells_as_the_split_one(string name, double thickness, bool top, double measured)
    {
        var joined = Read(name + "-joined");
        var split = Read(name + "-split");
        Assert.Single(joined.Faces(), f => f.GeometryKind == GeometryKind.BSpline);
        Assert.Equal(joined.Volume, split.Volume, 1e-9 * split.Volume);
        var (a, b) = (Shelled(joined, thickness, top), Shelled(split, thickness, top));
        Assert.InRange(Math.Abs(a - b) / b, 0, 1e-6);
        if (!double.IsNaN(measured))
            Assert.Equal(measured, b, 1e-9 * measured);
    }

    // Outwards, seven ellipses with square ends opened at the top: before, the kernel's result wasn't valid, and the repair
    // made a solid of 7891 (the loft's own 7820 and more), returned as the shell; now the wall, about 850 as split
    [Fact]
    public void Outwards_the_shell_is_the_wall_not_the_solid()
    {
        var joined = Read("seven-ellipses-square-joined");
        var shell = Shelled(joined, 0.3, true);
        Assert.InRange(shell, 845, 855);
    }

    // An extrusion of a periodic B-spline curve (convex, its tightest bend far wider than the wall), opened at the top: the
    // wall's inside is the outline offset inwards by t, of area A − L t + π t² (Steiner, for a convex curve), so the shell
    // is A h − (A − L t + π t²)(h − t), with A and L the outline's area and length as integrated
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_periodic_spline_extrusion_shells_to_Steiners_volume(bool rational)
    {
        const int n = 8;
        var poles = new Point3D[n];
        var weights = new double[n];
        for (int i = 0; i < n; i++)
        {
            var t = 2 * Math.PI * i / n;
            poles[i] = new Point3D(12 * Math.Cos(t), 7 * Math.Sin(t), 0);
            weights[i] = rational ? 1 + 0.25 * (i % 2) : 1;
        }
        var curve = new BSplineCurve3D(poles, [.. Enumerable.Range(0, n + 1).Select(i => (double)i)], [.. Enumerable.Repeat(1, n + 1)], 3,
                                       periodic: true, weights: rational ? weights : default);
        var outline = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(curve).Value]).Value;
        var face = ShapeFactory.FromWire(outline).Value;
        const double h = 20, d = 0.3;
        var part = Extrude([face], h).Value;
        var (area, length) = (face.Area, outline.Length);
        var expected = area * h - (area - length * d + Math.PI * d * d) * (h - d);
        var shell = Shelled(part, -d, true);
        Assert.Equal(expected, shell, 1e-6 * expected);
    }
}
