// A loft whose two sections' knots nearly coincide (decision 3422): the merged knot vector across the loft has a span
// a billionth of the face wide there, and the patches either side of it lie a ten-millionth of a millimetre apart, so
// the crossing search's boxes could never part them and a loft with no way to run into itself was refused as
// modeling.loft-not-proved. The face is now proved one-to-one over a rectangle of its parameters holding both. The
// sections are a user's road surface (0.12.0): a height profile, points 4 mm apart, closed down to a flat bottom.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftSliverSpanTests
{
    // The profiles' heights at x = -160, -156, ..., 160, at y = -144.27 (A) and y = -150.6 (B), as the user's report gave them
    private static readonly double[] ZA =
    [
        -6.655888333151705, -6.643375661482655, -6.626046154646976, -6.603950686563854, -6.57708925723329, -6.545461866655283,
        -6.509068514829832, -6.467909201756939, -6.421983927436601, -6.371237193047893, -6.31570368535389, -6.2554042164124475,
        -6.190486783079376, -6.1238881979622715, -6.057289612845168, -5.990744373254661, -5.924557928673154, -5.858795982664295,
        -5.793460594900924, -5.728318280869722, -5.662866768751543, -5.597071208881908, -5.530928264590816, -5.4644457214416065,
        -5.397623579434279, -5.3304618385688345, -5.262965236092808, -5.195131094431505, -5.127073395879981, -5.059266977415126,
        -4.991510938547977, -4.923754899680825, -4.856001456001456, -4.788530887790147, -4.721801431060691, -4.655836071761998,
        -4.59063480989407, -4.526197645456905, -4.462524578450504, -4.399168438210192, -4.332901741530322, -4.262879903581336,
        -4.188944549051992, -4.110589495280271, -4.027738740338322, -3.9403922842261423, -3.8485501269437323, -3.752212268491094,
        -3.6513959483299105, -3.5463953585939954, -3.437456871518715, -3.3245957563462794, -3.2079006572764426, -3.0884491793034767,
        -2.9695757088325214, -2.8519663357923313, -2.735625397853909, -2.6205452206762474, -2.5067258042593465, -2.3941671486032066,
        -2.282875092880334, -2.172857515339345, -2.064261377756835, -1.9568051578697976, -1.850307396441218, -1.7447647568010942,
        -1.6400714479732645, -1.5357356262621813, -1.4316672386518645, -1.3278662851423155, -1.2243327657335341, -1.12106668042552,
        -1.0180680292182738, -0.9153368121117944, -0.8164110474905373, -0.7250151931886732, -0.6409992862560995, -0.5642923483070231,
        -0.4948943793414441, -0.43280537935936236, -0.3780253483607777,
    ];

    private static readonly double[] ZB =
    [
        -6.651310401310399, -6.637510237510236, -6.619369369369369, -6.596928746928745, -6.57002457002457, -6.538779688779691,
        -6.50323505323505, -6.463226863226863, -6.41887796887797, -6.3702293202293205, -6.317117117117113, -6.25966420966421,
        -6.197911547911549, -6.132678132678132, -6.067158067158065, -6.001638001638002, -5.936117936117936, -5.870597870597868,
        -5.805077805077804, -5.739557739557742, -5.674037674037675, -5.608517608517605, -5.5429975429975435, -5.477477477477478,
        -5.411957411957411, -5.3464373464373445, -5.280917280917281, -5.215397215397217, -5.149877149877148, -5.084357084357082,
        -5.01883701883702, -4.953316953316954, -4.887796887796885, -4.822276822276821, -4.756756756756758, -4.691236691236691,
        -4.625716625716623, -4.560196560196561, -4.494676494676496, -4.427756906530492, -4.357926311322537, -4.285100737695078,
        -4.209252195195593, -4.130464655181635, -4.048682136748173, -3.9638766494426876, -3.8761321646227302, -3.785392701383267,
        -3.6916302692717786, -3.59492883964582, -3.4952324316003556, -3.3925130546828655, -3.2868546802509058, -3.178201327399441,
        -3.0679245283018868, -2.9576197387518137, -2.847314949201741, -2.7370101596516685, -2.626705370101596, -2.516400580551524,
        -2.4060957910014507, -2.2957910014513785, -2.1854862119013068, -2.075181422351234, -1.9648766328011615, -1.8545718432510885,
        -1.7442670537010159, -1.6339622641509437, -1.5236574746008709, -1.4133526850507983, -1.3030478955007259, -1.1927431059506532,
        -1.0824383164005806, -0.9731676342525402, -0.8701015965166914, -0.7746190130624092, -0.6863751814223511, -0.6053701015965166,
        -0.5319484760522495, -0.46576560232220593, -0.4068214804063858,
    ];

    private const double YA = -144.26666666666668, YB = -150.60000000000002, Bottom = -10.666666666666666;

    // The profile at y, between (or beyond) A's and B's, linearly in y, and along x between the given heights, at points
    // `step` apart
    private static double[] Heights(double y, double step)
    {
        var s = (y - YA) / (YB - YA);
        var n = (int)Math.Round(320 / step);
        var heights = new double[n + 1];
        for (int k = 0; k <= n; k++)
        {
            var f = k * step / 4;
            var i = Math.Min((int)Math.Floor(f), 79);
            var t = f - i;
            heights[k] = (ZA[i] + t * (ZA[i + 1] - ZA[i])) * (1 - s) + (ZB[i] + t * (ZB[i + 1] - ZB[i])) * s;
        }
        return heights;
    }

    private static Point3D[] Top(double y, double step) => [.. Heights(y, step).Select((z, k) => new Point3D(-160 + k * step, y, z))];

    // A section: a spline through the profile, closed by a polyline down to the bottom and back
    private static Sketch Section(Point3D[] top) =>
        FillOutline([new Spline(top), new Polyline([top[^1], new Point3D(top[^1].X, top[0].Y, Bottom), new Point3D(top[0].X, top[0].Y, Bottom), top[0]])]).Value;

    // An independent figure for a section's area: Simpson's rule over its profile's points, above the bottom
    private static double Area(double y, double step)
    {
        var f = Heights(y, step).Select(z => z - Bottom).ToArray();
        double sum = f[0] + f[^1];
        for (int k = 1; k < f.Length - 1; k++)
            sum += (k % 2 == 1 ? 4 : 2) * f[k];
        return step / 3 * sum;
    }

    // Between sections, each cut a blend of profiles that differ by under 0.15 mm, so the area between them goes linearly to
    // well within the tolerance: the trapezoid rule along the loft
    private static double Volume(double[] ys, double step)
    {
        double volume = 0;
        for (int k = 0; k + 1 < ys.Length; k++)
            volume += (Area(ys[k], step) + Area(ys[k + 1], step)) / 2 * Math.Abs(ys[k] - ys[k + 1]);
        return volume;
    }

    [Theory]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void The_reported_loft_builds_with_its_volume(LoftInterpolation interpolation)
    {
        // Refused before as "two parts of it come within 0.12 mm of each other" near (19.97, -150.55, -3.96), where the
        // sections' knots at x = 20 lie 5.2e-10 apart in the merged knot vector
        var made = Loft([Section(Top(YA, 4)), Section(Top(YB, 4))], new ModelLoftOptions { Interpolation = interpolation });
        Assert.True(made.IsSuccess, made.Error?.ToString());
        var part = made.Value!.Part;
        Assert.True(part.IsValid);
        // Simpson's figure is 13,522.9016; the spline through the points differs from Simpson's parabolas by about 0.002
        Assert.InRange(part.Volume, Volume([YA, YB], 4) - 0.01, Volume([YA, YB], 4) + 0.01);
    }

    [Theory]
    [InlineData(2.0)]
    [InlineData(16.0)]
    public void The_loft_builds_with_points_closer_or_further_apart(double step)
    {
        // At 2 mm the sliver is at x = 20 again (refused before, within 0.08 mm); 16 mm built before, and still does
        var made = Loft([Section(Top(YA, step)), Section(Top(YB, step))], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot });
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Assert.True(made.Value!.Part.IsValid);
        var expected = Volume([YA, YB], step);
        Assert.InRange(made.Value.Part.Volume, expected * (1 - 1e-5), expected * (1 + 1e-5));
    }

    [Theory]
    [InlineData(8.0)]
    [InlineData(2.0)]
    public void Eight_sections_build(double step)
    {
        // As the user's full model: eight sections from y = -109.6 to -150.6, NoOvershoot, points 8 mm apart. Its merged
        // knot vector has slivers 2.6e-9 wide; refused before (within 0.039 mm). At 2 mm its top face is 1,272 spans across
        // and 7 along, and parting its patches takes 109,822 halvings: refused before as not proved ("within 2.9 mm"), the
        // crossing search's 100,000 spent; its budget is now 32 halvings a patch (285,600 here; decision 95601)
        double[] ys = [.. Enumerable.Range(0, 8).Select(k => -109.6 - k * (150.6 - 109.6) / 7)];
        var made = Loft([.. ys.Select(y => Section(Top(y, step)))], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot });
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Assert.True(made.Value!.Part.IsValid);
        var expected = Volume(ys, step);
        Assert.InRange(made.Value.Part.Volume, expected * (1 - 1e-5), expected * (1 + 1e-5));
    }

    [Theory]
    [InlineData(0.4)]
    [InlineData(0.1)]
    public void A_loft_that_folds_onto_itself_beside_the_sliver_is_still_refused(double rise)
    {
        // The same sections, each with a zig at x = 20 (where the sliver is): forward to 20.2, then back to 19.8, rising
        // in A and falling in B by a fraction of a millimetre. Halfway along, the cut runs back over itself there, so the
        // surface folds onto itself: never built
        Point3D[] Zig(Point3D[] top, double by)
        {
            var points = new List<Point3D>();
            foreach (var p in top)
                if (Math.Abs(p.X - 20) < 1e-9)
                {
                    points.Add(new Point3D(20.2, p.Y, p.Z));
                    points.Add(new Point3D(19.8, p.Y, p.Z + by));
                }
                else
                    points.Add(p.X > 20 ? new Point3D(p.X, p.Y, p.Z + Math.Max(by, 0)) : p);
            return [.. points];
        }
        var made = Loft([Section(Zig(Top(YA, 4), rise)), Section(Zig(Top(YB, 4), -rise))]);
        Assert.True(made.IsFailure);
        Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.LoftNotProved, Kerf.Construction.ConstructionDiagnostics.LoftFolds });
    }
}
