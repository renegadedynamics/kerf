// Sweeps along wires and curves, held to what they must be (kernel decisions 86001 to 86007): the section's area times the
// path's length (Pappus) where the section is constant, its centroid on the path and the path without corners or with
// mitred ones; a valid solid; the frame's twist as the report measures it; corners refused unless a rule is chosen, and
// refused where no rule can turn them.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepWireTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    public static TheoryData<string, string> Variants()
    {
        var data = new TheoryData<string, string>();
        foreach (var path in new[] { "line", "spline", "helix", "loop", "runs" })
            foreach (var profile in new[] { "circle", "rectangle", "L", "tube" })
                data.Add(path, profile);
        return data;
    }

    internal static IShape1D Path(string name) => name switch
    {
        "line" => new Line(P(0, 0, 0), P(0, 0, 50)),
        // A 3D spline with an inflection; at half this size its tightest bend (radius 1.34) is too tight for the L, which
        // reaches 1.42 towards it, and is refused (modeling.sweep-too-tight)
        "spline" => new Spline(P(0, 0, 0), P(20, 20, 10), P(40, -20, 20), P(60, 20, 0), P(80, 0, 40)),
        "helix" => new Helix(5, 20, 8),
        // A closed spline loop, out of a plane: its rotation-minimizing frame comes back turned by 44.9°
        "loop" => new Spline([P(20, 0, 0), P(0, 10, 8), P(-20, 0, 3), P(0, -10, -6), P(5, -3, 10)], periodic: true),
        // Straight runs between arcs
        "runs" => new FilletPolyline([P(0, 0), P(30, 0), P(30, 30, 10), P(0, 30, 20), P(0, 0, 30)], 5),
        _ => throw new ArgumentException(name),
    };

    // Each profile's centroid at its origin, so Pappus holds on any path
    internal static (Sketch Profile, double Area) Profile(string name) => name switch
    {
        "circle" => (new Circle(1), Math.PI),
        "rectangle" => (new Rectangle(2, 1), 2),
        "L" => (Placement.Translation(1.0 / 6, 1.0 / 6) * (new Rectangle(2, 2) - Placement.Translation(0.5, 0.5) * new Rectangle(1, 1)), 3),
        "tube" => (new Circle(1) - new Circle(0.6), Math.PI * (1 - 0.36)),
        _ => throw new ArgumentException(name),
    };

    private static double LengthOf(IShape1D path) => path.AsShape().Edges().Sum(e => e.Length);

    [Theory]
    [MemberData(nameof(Variants))]
    public void A_constant_section_holds_its_area_times_the_path_s_length(string pathName, string profileName)
    {
        var path = Path(pathName);
        var (profile, area) = Profile(profileName);
        var swept = Sweep(path.PlacementAt(0) * profile, path);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var part = swept.Value.Shape;
        Assert.True(part.IsValid);
        double expected = area * LengthOf(path);
        Assert.True(Math.Abs(part.Volume - expected) <= 1e-4 * expected, $"{pathName} {profileName}: {part.Volume} against {expected}");
        var report = swept.Value.Report;
        Assert.True(report.TightestRatio < 1);
        Assert.Empty(report.Corners);
        if (pathName == "loop")
        {
            // The closing twist spread along the loop: the frame drifts from the rotation-minimizing one by its share
            Assert.Equal(44.888, report.ClosingTwist!.Value.Degrees, 0.01);
            Assert.True(report.LargestTwist.Degrees <= 44.9);
        }
        else
        {
            Assert.Null(report.ClosingTwist);
            Assert.True(report.LargestTwist.Degrees < 1e-3, report.ToString());
        }
    }

    [Fact]
    public void An_up_direction_on_a_helix_is_its_frenet_frame()
    {
        var helix = new Helix(5, 20, 8);
        var profile = helix.PlacementAt(0) * new Rectangle(2, 1);
        var up = Sweep(profile, helix, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) }).Value;
        var twisting = Sweep(profile, helix).Value;
        Assert.Equal(2 * helix.Length, up.Shape.Volume, 1e-4 * 2 * helix.Length);
        Assert.Equal(2 * helix.Length, twisting.Shape.Volume, 1e-4 * 2 * helix.Length);
        // Two turns of a helix of pitch 5 and radius 8: the Frenet frame turns by the torsion's integral, 142.5°, against
        // the rotation-minimizing one
        Assert.Equal(142.536, up.Report.LargestTwist.Degrees, 0.05);
    }

    private static Polyline Corner(double degrees)
    {
        double a = degrees * Math.PI / 180;
        return new Polyline(P(0, 0), P(20, 0), P(20 + 20 * Math.Cos(a), 20 * Math.Sin(a)));
    }

    [Theory]
    [InlineData(30.0)]
    [InlineData(90.0)]
    [InlineData(150.0)]
    [InlineData(0.5)]
    [InlineData(0.1)]
    [InlineData(0.001)]
    public void A_corner_is_refused_by_default_and_mitred_exactly(double degrees)
    {
        var path = Corner(degrees);
        var profile = path.PlacementAt(0) * new Rectangle(2, 1);
        var refused = Sweep(profile, path);
        Assert.Equal(ModelingDiagnostics.SweepCorner, refused.Error!.Code);
        Assert.True(refused.Error.TryGetValue("angle", out double angle));
        Assert.True(refused.Error.TryGetValue("join", out double join));
        Assert.Equal(degrees, angle, degrees * 1e-6);
        Assert.Equal(0, join);

        var mitred = Sweep(profile, path, new ModelSweepOptions { Corners = SweepCorners.Mitred }).Value;
        Assert.True(mitred.Shape.IsValid);
        Assert.Equal(2 * 40, mitred.Shape.Volume, 2 * 40 * 1e-6);
        var corner = Assert.Single(mitred.Report.Corners);
        Assert.Equal(degrees, corner.Angle.Degrees, degrees * 1e-6);
        Assert.Equal(SweepCorners.Mitred, corner.Treatment);
    }

    [Theory]
    [InlineData(30.0)]
    [InlineData(90.0)]
    [InlineData(150.0)]
    public void A_round_corner_is_valid_and_loses_only_the_inside_overlap(double degrees)
    {
        var path = Corner(degrees);
        var round = Sweep(path.PlacementAt(0) * new Rectangle(2, 1), path, new ModelSweepOptions { Corners = SweepCorners.Round }).Value;
        Assert.True(round.Shape.IsValid);
        Assert.InRange(round.Shape.Volume, 2 * 40 * 0.9, 2 * 40);
    }

    [Fact]
    public void A_near_reversal_is_too_tight_and_a_reversal_is_refused()
    {
        var near = Corner(179);
        var tight = Sweep(near.PlacementAt(0) * new Rectangle(2, 1), near, new ModelSweepOptions { Corners = SweepCorners.Mitred });
        Assert.Equal(ModelingDiagnostics.SweepCornerTooTight, tight.Error!.Code);
        var back = new Polyline(P(0, 0), P(20, 0), P(10, 0));
        var reversed = Sweep(back.PlacementAt(0) * new Rectangle(2, 1), back, new ModelSweepOptions { Corners = SweepCorners.Round });
        Assert.Equal(ModelingDiagnostics.SweepCorner, reversed.Error!.Code);
    }

    [Fact]
    public void A_closed_square_with_mitred_corners_holds_its_area_times_its_length()
    {
        var square = new Polyline([P(0, 0), P(20, 0), P(20, 20), P(0, 20)], close: true);
        var swept = Sweep(square.PlacementAt(0) * new Circle(1), square, new ModelSweepOptions { Corners = SweepCorners.Mitred }).Value;
        Assert.True(swept.Shape.IsValid);
        Assert.Equal(Math.PI * 80, swept.Shape.Volume, Math.PI * 80 * 1e-6);
        Assert.Equal(4, swept.Report.Corners.Length);
    }

    [Fact]
    public void A_reversed_path_sweeps_from_its_own_start()
    {
        // The path's start and direction are its edges' order as the wire runs (lane W1's note): a reversed edge sweeps
        // from what was its end
        Edge forward = new Spline(P(0, 0, 0), P(10, 10, 5), P(20, -10, 10), P(30, 10, 0)).Edge;
        var backward = (Edge)forward.AsShape().Reversed();
        var profile = Frame3D.At(backward.PositionAt(0), zDirection: backward.TangentAt(0)) * new Circle(1);
        var swept = Sweep(profile, backward).Value.Shape;
        Assert.True(swept.IsValid);
        Assert.Equal(Math.PI * forward.Length, swept.Volume, Math.PI * forward.Length * 1e-4);
    }

    [Theory]
    [InlineData(2.2, true)]
    [InlineData(1.8, false)]
    public void A_spring_whose_coils_cross_is_refused(double pitch, bool clear)
    {
        var helix = new Helix(pitch, 4 * pitch, 5);
        var swept = Sweep(helix.PlacementAt(0) * new Circle(1), helix, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        if (clear)
            Assert.Equal(Math.PI * helix.Length, swept.Value.Shape.Volume, Math.PI * helix.Length * 1e-4);
        else
            Assert.Equal("construction.sweep-folds", swept.Error!.Code.Value);
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void Tiny_and_huge_sweeps_scale(double scale)
    {
        var path = new Spline(P(0, 0, 0), P(10 * scale, 10 * scale, 5 * scale), P(20 * scale, -10 * scale, 10 * scale), P(30 * scale, 10 * scale, 0));
        var swept = Sweep(path.PlacementAt(0) * new Circle(scale), path);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        // The sweep's surfaces are fitted to an absolute 1e-4 (the kernel's SweepOptions.Tolerance, which the layer doesn't
        // scale): a section of radius r may stand off by that all round, 2e-4 / r of the volume, 0.2 at r = 1e-3 (it is
        // 1.8e-3 off there); at 1e3, 1e-4 of the volume
        double expected = Math.PI * scale * scale * path.Length;
        Assert.Equal(expected, swept.Value.Shape.Volume, expected * Math.Max(1e-4, 2e-4 / scale));
    }
}
