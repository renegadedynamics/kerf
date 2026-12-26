// Placements along curves (lane PFA, decision 81209)
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class CurvePlacementsTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static void Near(Point3D expected, Point3D actual, double within) =>
        Assert.True(expected.DistanceTo(actual) <= within, $"expected {expected.Describe()}, was {actual.Describe()}");

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Round_a_circle_the_first_is_not_repeated(string world)
    {
        var (s, at) = Of(world);
        var circle = at * new CenterArc(P(0, 0), 10 * s, Angle.Zero, Angle.FromDegrees(360));
        var six = CurvePlacements.ByCount(circle, 6).Value;
        Assert.Equal(6, six.Count);
        Assert.Equal(20 * Math.PI * s / 6, six.Spacing, 1e-9 * s);
        for (int i = 0; i < 6; i++)
        {
            var angle = i * Math.PI / 3;
            var frame = Local(at, six[i].Frame);
            Near(P(10 * s * Math.Cos(angle), 10 * s * Math.Sin(angle)), frame.Origin, 1e-9 * s + 5e-11);
            Assert.True((frame.XDirection.ToVector() - new Vector3D(-Math.Sin(angle), Math.Cos(angle), 0)).Magnitude < 1e-7);
            Assert.True((frame.ZDirection.ToVector() - new Vector3D(0, 0, 1)).Magnitude < 1e-7);
        }
        // No two at one place, the last and first included
        Assert.All(Enumerable.Range(0, 6), i => Assert.Equal(10 * s, six[i].Frame.Origin.DistanceTo(six[(i + 1) % 6].Frame.Origin), 1e-8 * s + 1e-10));
        Assert.All(CurvePlacements.ByCount(circle, 6, rotate: false).Value, p => Assert.True((p.Frame.XDirection.ToVector() - new Vector3D(1, 0, 0)).Magnitude < 1e-12));
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Along_a_bent_line_distances_go_round_the_corner(string world)
    {
        var (s, at) = Of(world);
        var line = at * new Polyline([P(0, 0), P(30 * s, 0), P(30 * s, 20 * s)]);
        Point3D[] Origins(CurvePlacements made) => [.. made.Select(p => at.Frame.ToLocalCoordinates(p.Frame.Origin))];
        void Are(CurvePlacements made, params (double X, double Y)[] expected)
        {
            Assert.Equal(expected.Length, made.Count);
            foreach (var (e, a) in expected.Zip(Origins(made)))
                Near(P(e.X * s, e.Y * s), a, 1e-9 * s + 5e-11);
        }
        Are(CurvePlacements.ByCount(line, 3).Value, (0, 0), (25, 0), (30, 20));
        Are(CurvePlacements.ByCount(line, 2, endpoint: false).Value, (0, 0), (25, 0));
        Are(CurvePlacements.ByCount(line, 1).Value, (0, 0));
        // As many as fit: 50 / 12.5 is exactly 4 steps, 50 / 12.6 only 3
        Are(CurvePlacements.BySpacing(line, 12.5 * s).Value, (0, 0), (12.5, 0), (25, 0), (30, 7.5), (30, 20));
        Assert.Equal(4, CurvePlacements.BySpacing(line, 12.6 * s).Value.Count);
        Are(CurvePlacements.BySpacing(line, 20 * s, 2).Value, (0, 0), (20, 0));
        Are(CurvePlacements.BySpacing(line, 60 * s).Value, (0, 0));
        var refused = CurvePlacements.BySpacing(line, 12.6 * s, 5);
        Assert.Equal(ModelingDiagnostics.PatternFailed, refused.Error!.Code);
        Assert.True(refused.Error.TryGetValue(DiagnosticValue.Limit, out double largest));
        Assert.Equal(12.5 * s, largest, 1e-9 * s);
        Assert.True(CurvePlacements.BySpacing(line, largest, 5).IsSuccess);
    }

    [Fact]
    public void Round_a_closed_curve_the_last_keeps_its_distance_from_the_first()
    {
        var square = new Polyline([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], close: true);
        Assert.Equal(4, CurvePlacements.BySpacing(square, 10).Value.Count);     // a fifth would be the first again
        Assert.Equal(3, CurvePlacements.BySpacing(square, 10.1).Value.Count);   // a fourth is 9.7 from the first
        Assert.True(CurvePlacements.BySpacing(square, 10.1, 4).IsFailure);
        // A curve that comes back to its start without sharing a vertex there
        var open = new Polyline([P(0, 0), P(10, 0), P(10, 10), P(0, 10), P(0, 0)]);
        Assert.Equal(4, CurvePlacements.ByCount(open, 4).Value.Select(p => p.Frame.Origin).Distinct().Count());
        Assert.Equal(10, CurvePlacements.ByCount(open, 4).Value.Spacing, 9);
    }

    [Fact]
    public void A_free_curves_placements_are_evenly_spaced_along_it()
    {
        var spline = new Spline([P(0, 0), P(10, 6), P(22, -3), P(35, 4)]);
        var made = CurvePlacements.ByCount(spline, 9).Value;
        var edge = spline.Edges()[0];
        for (int i = 0; i < 9; i++)
        {
            Assert.Equal(0, edge.DistanceTo(made[i].Frame.Origin), 8);
            // The length up to it, measured apart
            if (i > 0)
                Assert.Equal(i * made.Length / 8, edge.Trim(0, i / 8.0).Length, 6);
        }
        Near(P(35, 4), made[8].Frame.Origin, 1e-9);
    }

    [Fact]
    public void Which_way_they_turn_must_be_told_off_a_plane()
    {
        var bent = new Polyline([P(0, 0), P(10, 0), P(10, 10), P(10, 10, 10)]);
        Assert.Equal(ModelingDiagnostics.PatternFailed, CurvePlacements.ByCount(bent, 4).Error!.Code);
        Assert.True(CurvePlacements.ByCount(bent, 4, rotate: false).IsSuccess);
        // Up along Z works until the curve climbs along it
        Assert.Contains("runs along the up", CurvePlacements.ByCount(bent, 4, up: new Vector3D(0, 0, 1)).Error!.Message, StringComparison.Ordinal);
        Assert.All(CurvePlacements.ByCount(bent, 4, up: new Vector3D(-1, 0.5, 0.5)).Value, p => Assert.True(p.Frame.ZDirection.ToVector().Dot(new Vector3D(-1, 0.5, 0.5)) > 0));
        // A straight line, whichever way
        foreach (var end in new[] { P(10, 0), P(0, 0, 10), P(3, 4, 5) })
            Assert.Equal(3, CurvePlacements.ByCount(new Line(P(0, 0), end), 3).Value.Count);
    }

    [Fact]
    public void A_pattern_is_its_placements_and_one_boolean()
    {
        // Six holes round a plate, against six cut by hand
        var plate = new Cylinder(20, 5);
        var circle = new CenterArc(P(0, 0), 12, Angle.Zero, Angle.FromDegrees(360));
        var made = plate.Subtract(CurvePlacements.ByCount(circle, 6).Value.Select(p => p * new Cylinder(2, 10))).Value;
        Assert.Equal((400 - 24) * 5 * Math.PI, made.Volume, 1e-7 * 6000);
    }

    [Fact]
    public void Misuse()
    {
        var line = new Line(P(0, 0), P(10, 0));
        Assert.ThrowsAny<ArgumentException>(() => CurvePlacements.ByCount(line, 0));
        Assert.ThrowsAny<ArgumentException>(() => CurvePlacements.ByCount(line, PlacementList.MaxCount + 1));
        Assert.ThrowsAny<ArgumentException>(() => CurvePlacements.BySpacing(line, 1e-9));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => CurvePlacements.BySpacing(line, 0));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => CurvePlacements.BySpacing(line, double.NaN));
    }
}
