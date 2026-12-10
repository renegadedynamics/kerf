// Solids turned from a spline shelled inwards by the kernel's offset, which its size check refused until decision 2826 (it
// read the inner wall's loose box, which reaches twice the radius out). Each volume is checked against Pappus on the wall's
// section, worked out apart from Kerf (Independent.TurnedBowlShell: the Bézier side and its offset curve integrated by
// Gauss–Legendre, where the offset crosses the floor moved up or the opening's plane found by bisection), and the wall's
// thickness by Kerf's distances from the inside's faces to the solid's surface, and by the independent distance to the
// meridian.
using Kerf.Modeling.Tests.Examples.Build123d;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;
using Meridian = Kerf.Modeling.Tests.Examples.Build123d.Independent.Meridian;
using Point2 = Kerf.Modeling.Tests.Examples.Build123d.Independent.Point2;

public class RevolvedShellTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    // A bowl leaning out from a floor of radius 20 to a rim of 40, 60 high: closed at the floor, opened at the top
    private static readonly Point2[] Leaning = [new(20, 0), new(35, 10), new(30, 40), new(40, 60)];

    // A bowl leaning in from its foot of radius 30, then out to a rim of 40, 60 high: opened at both ends
    private static readonly Point2[] Waisted = [new(30, 0), new(20, 15), new(25, 40), new(40, 60)];

    private static Part Bowl(Point2[] side)
    {
        var curve = new Bezier(side.Select(p => P(p.X, p.Y)));
        var (foot, rim) = (P(side[0].X, side[0].Y), P(side[^1].X, side[^1].Y));
        Curve outline = new Curve().Add([curve, new Polyline(rim, P(0, rim.Y), P(0, 0), foot)]).Value;
        return Revolve(Frame3D.XZ * FillOutline(outline).Value, Axis3D.ZAxis).Value;
    }

    private static List<Face> Ends(Part bowl, bool both)
    {
        var planes = bowl.Faces().Where(GeometryKind.Plane).OrderBy(Axis3D.ZAxis);
        return both ? [.. planes] : [planes[^1]];
    }

    private static Meridian Of(Point2[] side) => new(side[0], side[1], side[2], side[3]);

    /// <summary>
    /// The volume integrated to 1e-10: <c>Volume</c>'s default of 1e-6 integrates an offset face only to a few parts in 10^8 of a
    /// shell's volume (the bowl open at the top shelled 0.5: 7.4e-8 more than the reference, 1.2e-9 integrated so).
    /// </summary>
    internal static double Measured(Part part) =>
        Kerf.Measurement.MeasureOperations.IntegrateVolume(((Shape)part).AsShape(), new Kerf.Measurement.MassOptions { Tolerance = 1e-10 }).Value;

    /// <summary>
    /// The wall's thickness: each face of the shell that doesn't lie on the solid (its inside: offset faces, the arc join's
    /// pipe, a floor moved up) at a 3 × 3 grid of points, measured to the solid's walls by Kerf's proved distances, and those on
    /// the side's offset surface to the meridian <paramref name="side"/> in (r, z) as well, independently; each within
    /// <paramref name="tolerance"/> of <paramref name="t"/>.
    /// </summary>
    internal static void WallThickness(ITestOutputHelper output, Part solid, Part shell, List<Face> openings, Meridian side, double t, double tolerance)
    {
        var walls = solid.Faces().Where(f => !openings.Any(o => o.IsSame(f))).ToList();
        double worstKerf = 0, worstMeridian = 0;
        int measured = 0, onMeridian = 0;
        foreach (var face in shell.Faces())
        {
            // A wall kept, or a rim in an opening's plane
            if (walls.Any(w => w.DistanceTo(face.Center()) < 1e-6) || openings.Any(o => o.DistanceTo(face.Center()) < 1e-6))
                continue;
            for (int i = 1; i < 4; i++)
                for (int j = 1; j < 4; j++)
                {
                    var p = TopoUtil.FacePosition(face, i / 4.0, j / 4.0);
                    var off = Math.Abs(walls.Min(w => w.DistanceTo(p)) - t);
                    worstKerf = Math.Max(worstKerf, off);
                    measured++;
                    if (face.GeometryKind == GeometryKind.Offset)
                    {
                        worstMeridian = Math.Max(worstMeridian, Math.Abs(side.DistanceTo(new Point2(Math.Sqrt(p.X * p.X + p.Y * p.Y), p.Z)) - t));
                        onMeridian++;
                    }
                }
        }
        output.WriteLine($"   wall: {measured} points, Kerf's distances off {t} by {worstKerf:E2} at most; {onMeridian} on the side's offset, "
                         + $"the meridian's distance off by {worstMeridian:E2}");
        Assert.True(measured > 0 && onMeridian > 0);
        Assert.True(worstKerf <= tolerance, $"Kerf's distance is off the thickness by {worstKerf}");
        Assert.True(worstMeridian <= tolerance, $"the independent distance is off the thickness by {worstMeridian}");
    }

    [Theory]
    [InlineData(false, 0.5)]
    [InlineData(false, 2)]
    [InlineData(false, 5)]
    [InlineData(true, 0.5)]
    [InlineData(true, 2)]
    [InlineData(true, 5)]
    public void A_revolved_spline_bowl_is_shelled_exactly(bool bothEnds, double t)
    {
        var sideCurve = bothEnds ? Waisted : Leaning;
        var bowl = Bowl(sideCurve);
        var openings = Ends(bowl, bothEnds);
        var shell = Offset(bowl, -t, new ModelOffsetOptions { Openings = [.. openings] });
        Assert.True(shell.IsSuccess, shell.Error?.Message);
        var expected = Independent.TurnedBowlShell(Of(sideCurve), 60, t, bothEnds);
        var volume = Measured(shell.Value);
        output.WriteLine($"{(bothEnds ? "open both ends" : "open at the top")}, {t}: Kerf {volume:R}, independent {expected:R}, "
                         + $"relative {(volume - expected) / expected:E2}");
        Assert.True(shell.Value.IsValid);
        Assert.Single(shell.Value.Solids());
        Assert.InRange(volume, expected * (1 - 1e-8), expected * (1 + 1e-8));
        WallThickness(output, bowl, shell.Value, openings, Of(sideCurve), t, 1e-6);
    }

    // Where no corner is concave for the solid the intersection join shells it the same
    [Fact]
    public void The_intersection_join_is_the_same_where_no_corner_is_concave()
    {
        var bowl = Bowl(Leaning);
        var shell = Offset(bowl, -2, new ModelOffsetOptions { Openings = [.. Ends(bowl, false)], Join = JoinKind.Intersection });
        Assert.True(shell.IsSuccess, shell.Error?.Message);
        var expected = Independent.TurnedBowlShell(Of(Leaning), 60, 2, false);
        Assert.InRange(Measured(shell.Value), expected * (1 - 1e-8), expected * (1 + 1e-8));
    }

    // Hollow, the shell's other way in, builds the same
    [Fact]
    public void Hollow_builds_the_same_shell()
    {
        var bowl = Bowl(Leaning);
        var hollow = Hollow(bowl, -2, new ModelOffsetOptions { Openings = [.. Ends(bowl, false)] });
        Assert.True(hollow.IsSuccess, hollow.Error?.Message);
        var expected = Independent.TurnedBowlShell(Of(Leaning), 60, 2, false);
        Assert.InRange(Measured(hollow.Value), expected * (1 - 1e-8), expected * (1 + 1e-8));
    }

    // Too thick: inside the bowl open at the top no point is 40 from its walls, and the kernel's check of its offset finds a
    // face's offset left out; the waisted one's walls 25 in meet across its waist, and the shell's referee finds a point of
    // the inside nearer the walls than the thickness. Each is refused, saying why
    [Theory]
    [InlineData(false, 40, "offset.face-left-out", "nearer than its thickness of 40, so that face's offset was left out")]
    [InlineData(true, 25, "modeling.offset-failed", "nearer to the solid's surface than the thickness")]
    public void A_shell_too_thick_for_the_bowl_is_refused(bool bothEnds, double t, string code, string why)
    {
        var bowl = Bowl(bothEnds ? Waisted : Leaning);
        var shell = Offset(bowl, -t, new ModelOffsetOptions { Openings = [.. Ends(bowl, bothEnds)] });
        output.WriteLine(shell.IsSuccess ? $"built: {shell.Value.Volume}" : shell.Error!.ToString());
        Assert.True(shell.IsFailure);
        Assert.Equal(code, shell.Error!.Code.Value);
        Assert.Contains(why, shell.Error.Message, StringComparison.Ordinal);
    }

    // Its record: the walls the shell keeps are the bowl's, so Select.New names the inside's faces alone
    [Fact]
    public void The_shell_keeps_the_bowls_walls()
    {
        var bowl = Bowl(Leaning);
        var walls = bowl.Faces().Where(f => f.GeometryKind != GeometryKind.Plane || f.Center().Z < 1).ToList();
        var shell = Offset(bowl, -2, new ModelOffsetOptions { Openings = [.. Ends(bowl, false)] }).Value;
        foreach (var wall in walls)
            Assert.Contains(shell.Faces(), f => f.GeometryKind == wall.GeometryKind && Math.Abs(f.Area - wall.Area) < 1e-6 * wall.Area);
        var made = shell.Faces(Select.New);
        Assert.True(made.IsSuccess, made.Error?.Message);
        output.WriteLine($"new faces: {string.Join(", ", made.Value.Select(f => f.GeometryKind))}");
        Assert.NotEmpty(made.Value);
        Assert.DoesNotContain(made.Value, f => walls.Any(w => Math.Abs(f.Area - w.Area) < 1e-6 * w.Area && f.GeometryKind == w.GeometryKind));
    }
}
