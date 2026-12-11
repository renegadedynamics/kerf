// A section that reaches past the centre of a bend folds the sweep back through itself, and came back valid at the Pappus
// volume (silently wrong); the bend is now measured before the sweep is built, exactly, not sampled (kernel decision 86004).
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepCurvatureTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    public static TheoryData<string> Paths() => ["line-arc-line", "spline", "steep helix", "inflection"];

    private static IShape1D PathOf(string name) => name switch
    {
        // A bend of radius 5 between straight runs
        "line-arc-line" => new FilletPolyline([P(0, 0), P(30, 0), P(30, 30)], 5),
        "spline" => new Spline(P(0, 0, 0), P(10, 10, 5), P(20, -10, 10), P(30, 10, 0), P(40, 0, 20)),
        "steep helix" => new Helix(40, 80, 8),
        // A planar spline through an inflection, with a narrow peak of curvature
        "inflection" => new Spline(P(0, 0), P(10, 10), P(20, -10), P(30, 10), P(40, 0)),
        _ => throw new ArgumentException(name),
    };

    // The path's smallest radius of curvature, as the report of a small disc's sweep gives it (a disc reaches the same every
    // way); its reach is an upper bound, from its curves' control points refined to a millionth of it, so the ratio is the
    // disc's radius over the bend's within that
    private static double SmallestRadius(IShape1D path) => Sweep(path.PlacementAt(0) * new Circle(0.01), path).Value.Report.TightestRadius;

    [Theory]
    [MemberData(nameof(Paths))]
    public void A_disc_just_inside_the_tightest_bend_builds_and_just_past_it_is_refused(string name)
    {
        var path = PathOf(name);
        double rho = SmallestRadius(path);
        var start = path.PlacementAt(0);

        var inside = Sweep(start * new Circle(0.999 * rho), path);
        Assert.True(inside.IsSuccess, inside.Error?.Message);
        Assert.Equal(0.999, inside.Value.Report.TightestRatio, 1e-6);
        Assert.Equal(rho, inside.Value.Report.TightestRadius, rho * 1e-9);

        var past = Sweep(start * new Circle(1.001 * rho), path);
        Assert.Equal(ModelingDiagnostics.SweepTooTight, past.Error!.Code);
        Assert.True(past.Error.TryGetValue("radius", out double radius));
        Assert.True(past.Error.TryGetValue("extent", out double extent));
        Assert.True(extent / radius >= 1);
    }

    [Theory]
    [InlineData(1.02)]
    [InlineData(1.1)]
    public void A_disc_past_the_bend_was_silently_wrong_and_is_refused(double times)
    {
        // A planar spline and a 3D one, where the disc came back valid at the Pappus volume
        foreach (var path in new[] { PathOf("inflection"), PathOf("spline") })
        {
            double rho = SmallestRadius(path);
            var swept = Sweep(path.PlacementAt(0) * new Circle(times * rho), path);
            Assert.Equal(ModelingDiagnostics.SweepTooTight, swept.Error!.Code);
        }
    }

    [Fact]
    public void The_smallest_radius_is_the_bend_s()
    {
        Assert.Equal(5, SmallestRadius(PathOf("line-arc-line")), 1e-9);
        // A helix of radius a and pitch p: a (1 + (p / 2πa)²)
        double c = 40 / (2 * Math.PI * 8);
        Assert.Equal(8 * (1 + c * c), SmallestRadius(PathOf("steep helix")), 1e-6);
    }

    [Theory]
    [InlineData(0.5, 10, true)]
    [InlineData(3.9, 0.5, true)]
    [InlineData(4.1, 0.5, false)]
    public void A_ribbon_bent_the_easy_way_builds(double towardsCentre, double across, bool builds)
    {
        // A bend of radius 2: the ribbon's width towards the centre is what must fit, not its width across the bend's plane
        var bend = new ThreePointArc(P(0, 0), P(2, 2), P(4, 0));
        // At its start (the origin, going along y): x along the curvature normal, in the bend's plane; y across it
        var ribbon = Frame3D.At(P(0, 0), xDirection: new Vector3D(1, 0, 0), zDirection: new Vector3D(0, 1, 0)) * new Rectangle(towardsCentre, across);
        var swept = Sweep(ribbon, bend);
        if (builds)
        {
            Assert.True(swept.IsSuccess, swept.Error?.Message);
            Assert.Equal(towardsCentre / 2 / 2, swept.Value.Report.TightestRatio, 1e-6);
            Assert.Equal(towardsCentre * across * Math.PI * 2, swept.Value.Shape.Volume, towardsCentre * across * Math.PI * 2 * 1e-4);
        }
        else
        {
            Assert.Equal(ModelingDiagnostics.SweepTooTight, swept.Error!.Code);
        }
    }
}
