// Mitred hollows of parts with a low riser, where the wall and the round at the riser's foot use up its flat (kernel decision 96153). The flat's
// offset has no width, and couldn't be meshed to be measured, so the hollow was refused though right.
using Kerf.Construction;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Geometry;
using Kerf.Modeling;

public class HollowLowStepTests
{
    // The wall and the round, and what a corner of an outline has more than the round in it: each part is 30 long
    private const double Wall = 3, Round = 3;
    private static double Corner(double radius) => radius * radius * (1 - Math.PI / 4);

    private static Point3D P(double x, double y) => new(x, y, 0);

    // A concave round about a centre right of a riser (side 1) or left of it (-1), below it
    private static IShape Foot(double x, double y, int side, bool up)
    {
        var (cx, cy, q) = (x + side * Round, y + Round, Round * Math.Sqrt(0.5));
        Point3D low = P(cx, y), high = P(x, cy), middle = P(cx - side * q, cy - q);
        return up ? new ThreePointArc(low, middle, high) : new ThreePointArc(high, middle, low);
    }

    private static Part Of(params IShape[] outline) => Extrude(FindRegions(outline).Value, 30).Value;

    private static Part Step(double rise) => Of(new Polyline([P(0, 20 + rise), P(0, 0), P(44, 0), P(44, 20), P(19 + Round, 20)]), Foot(19, 20, 1, up: true),
        new Polyline([P(19, 20 + Round), P(19, 20 + rise), P(0, 20 + rise)]));

    private static Part Rib(double rise) => Of(new Polyline([P(20.5 - Round, 20), P(0, 20), P(0, 0), P(56, 0), P(56, 20), P(35.5 + Round, 20)]), Foot(35.5, 20, 1, up: true),
        new Polyline([P(35.5, 20 + Round), P(35.5, 20 + rise), P(20.5, 20 + rise), P(20.5, 20 + Round)]), Foot(20.5, 20, -1, up: false));

    private static Part Slot(double width) => Of(new Polyline([P(28 - width / 2, 14 + Round), P(28 - width / 2, 20), P(0, 20), P(0, 0), P(56, 0), P(56, 20), P(28 + width / 2, 20), P(28 + width / 2, 14 + Round)]),
        Foot(28 + width / 2, 14, -1, up: false), new Line(P(28 + width / 2 - Round, 14), P(28 - width / 2 + Round, 14)), Foot(28 - width / 2, 14, 1, up: true));

    private static void Hollowed(Part part, double outline, double room, string? opened)
    {
        Assert.Equal(30 * outline, part.Volume, 1e-6);
        bool At(Point3D c, double x, double y) => Math.Abs(c.X - x) < 1e-6 && Math.Abs(c.Y - y) < 1e-6;
        var faces = part.Faces().Where(f => opened switch
        {
            "base" => Math.Abs(f.Center().Y) < 1e-6,
            "side" => At(f.Center(), part.Faces().Max(g => g.Center().X), 10),
            "top" => Math.Abs(f.Center().Y - 20) < 1e-6 && f.Center().X > 28,
            _ => false,
        }).ToList();
        Assert.Equal(opened is null ? 0 : 1, faces.Count);
        // As it stands, and turned and moved off the axes
        foreach (var place in new[] { Placement.Identity, Placement.Translation(310, -120, 75) * Placement.Rotation(x: Angle.FromDegrees(33), y: Angle.FromDegrees(50), z: Angle.FromDegrees(71)) })
        {
            var made = Hollow((Part)(place * part), -Wall, new ModelOffsetOptions { Openings = [.. faces.Select(f => (Face)(place * f))], Join = JoinKind.Intersection });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.IsValid);
            Assert.Equal(30 * outline - 24 * room, made.Value.Volume, 1e-5);
            // Turned, the face of no width may leave a check that meshes undecided, which it says; and a flat a ten thousandth long is made to a wider tolerance, said too
            Assert.DoesNotContain(made.Diagnostics, d => d.Severity >= Severity.Warning
                && !(place != Placement.Identity && d.Code.ToString() == "kerf.crossing-undecided") && d.Code != OffsetDiagnostics.ToleranceGrown);
        }
    }

    // The room's outline: the part's moved in, the riser's flat as long as the rise less the round and the wall
    [Theory]
    [InlineData(6, null)]
    [InlineData(6, "base")]
    [InlineData(6, "side")]
    [InlineData(5.99, null)]
    [InlineData(6.0001, null)]
    [InlineData(6.01, null)]
    [InlineData(6.01, "base")]
    public void A_step_whose_risers_flat_the_wall_uses_up_is_hollowed(double rise, string? opened) =>
        Hollowed(Step(rise), 44 * 20 + 19 * rise + Corner(Round),
            opened switch { "base" => 38 * 3, "side" => 14 * 3, _ => 0 } + 38 * 14 + (rise >= 6 ? 13 * rise + Corner(Round + Wall) : 13 * rise + Sunk(rise)), opened);

    // What the moved round leaves of its corner under the step's moved top, where the riser is lower than the round and the wall
    private static double Sunk(double rise)
    {
        const double r = Round + Wall;
        double Under(double u) => r * u - (u * Math.Sqrt(r * r - u * u) + r * r * Math.Asin(u / r)) / 2;
        return Under(r) - Under(r - rise);
    }

    [Theory]
    [InlineData("base", 50 * 3)]
    [InlineData("side", 14 * 3)]
    public void A_rib_whose_flats_the_wall_uses_up_is_hollowed(string opened, double open) =>
        Hollowed(Rib(6), 56 * 20 + 15 * 6 + 2 * Corner(Round), open + 50 * 14 + 9 * 6 + 2 * Corner(Round + Wall), opened);

    [Theory]
    [InlineData(10.2, "base")]
    [InlineData(10.2, "side")]
    [InlineData(10.2, "top")]
    [InlineData(21, "base")]
    [InlineData(21, "side")]
    [InlineData(21, "top")]
    public void A_slot_whose_flats_the_wall_uses_up_is_hollowed(double width, string opened) =>
        Hollowed(Slot(width), 56 * 20 - width * 6 + 2 * Corner(Round),
            opened switch { "base" => 50 * 3, "side" => 14 * 3, _ => (22 - width / 2) * 3 } + 50 * 14 - (width + 6) * 6 + 2 * Corner(Round + Wall), opened);

    // Only the face of no width may go without a mesh: any other of the same hollow that has none is refused
    [Fact]
    public void Another_face_of_the_step_that_cannot_be_meshed_is_still_refused()
    {
        var step = Step(6);
        var shell = Hollow(step, -Wall, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value;
        Assert.Null(ShellReferee.Check(step.Shape, shell, -Wall, JoinKind.Intersection, [], 1e-4));
        foreach (var face in shell.Faces().Where(f => f.Area > 1).Where(f => !step.Faces().Any(g => (g.Center() - f.Center()).Magnitude < 1e-6)))
        {
            ShellReferee.Seams.Value = new ShellReferee.TestSeams(MeshFails: f => (f.Center() - face.Center()).Magnitude < 1e-9);
            try
            {
                var refused = ShellReferee.Check(step.Shape, shell, -Wall, JoinKind.Intersection, [], 1e-4);
                Assert.Contains("1 face it made couldn't be meshed", refused?.Error.Message);
            }
            finally
            {
                ShellReferee.Seams.Value = null;
            }
        }
    }

    private static Face Flat(params Point3D[] corners) =>
        Face.FromWire(new Polyline([.. corners, corners[0]]).Wire, checkResult: false).Value;

    // What has a width, however small, or an area of nothing only because its halves cancel, isn't taken for a face of no width
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(2.1e-5)]
    public void A_sliver_with_a_width_is_not_measured_by_its_edges(double width) =>
        Assert.Null(ShellReferee.OfNoWidth(Flat(P(0, 0), P(30, 0), P(30, width), P(0, width)), 1e-4));

    [Fact]
    public void A_bow_whose_halves_cancel_is_not_measured_by_its_edges() =>
        Assert.Null(ShellReferee.OfNoWidth(Flat(P(0, 0), P(10, 5), P(10, 0), P(0, 5)), 1e-4));
}
