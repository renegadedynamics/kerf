// Lane RH1 (0.13.0): the boss lost in silence that SolidCore's rig found (its repro S1). A plate with a pocket, a boss on
// the pocket's floor, and the floor's loop and the boss's foot rounded together: where the two rounds touch at one point
// the result came back valid with the boss gone, 242 less than it should hold, and no word. The cause is the kernel's
// decision 89403 (a hole whose edge's middle is on the face's boundary was "not inside", so it was dropped and the boss
// went with it); decision 89404 is the guard for the class (the check by volume now knows these rounds only add). Where
// the rounds touch the fillet is now refused: what ChFi3d builds there has the two contact lines touching with no vertex,
// which isn't valid. Building it right is open, in the lane's hand-over.
//
// Every volume is held against the closed form: the plate 90 x 90 x 8 less the pocket 40 x 24 x 5 plus the boss, and
// what the rounds add, by their sections and Pappus.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class PocketBossRoundsTests
{
    private static readonly Alignment Low = new(Align.Minimum, Align.Minimum, Align.Minimum), Standing = new(Align.Center, Align.Center, Align.Minimum);

    private static Part Box(double s, Vector3D at, double x0, double y0, double z0, double x1, double y1, double z1) =>
        Placement.Translation(at + new Vector3D(x0 * s, y0 * s, z0 * s)) * (Part)new Box((x1 - x0) * s, (y1 - y0) * s, (z1 - z0) * s, align: Low);

    // The plate, its pocket's floor at z = 3, and the boss of radius 5 and height 3 standing on the floor at (cx, cy)
    private static Part Plate(double s, Vector3D at, double cx, double cy) =>
        Box(s, at, -45, -45, 0, 45, 45, 8) - Box(s, at, -20, -12, 3, 20, 12, 11)
        + Placement.Translation(at + new Vector3D(cx * s, cy * s, 3 * s)) * (Part)new Cylinder(5 * s, 3 * s, align: Standing);

    private static Edge At(Part part, double s, Vector3D at, double x, double y, double z) =>
        part.Edges().OrderBy(e => e.DistanceTo(new Point3D(x * s, y * s, z * s) + at)).First();

    // The four edges of the floor's loop and the boss's foot
    private static List<Edge> Edges(Part part, double s, Vector3D at, double cx, double cy) =>
        [At(part, s, at, 0, 12, 3), At(part, s, at, 0, -12, 3), At(part, s, at, 20, 0, 3), At(part, s, at, -20, 0, 3),
         part.Edges().Where(e => e.GeometryKind == GeometryKind.Circle).OrderBy(e => Math.Abs(e.PositionAt(0.3).Z - (3 * s + at.Z))).First()];

    // The closed forms at s = 1. A round of radius 1 in a square corner adds 1 - pi/4 a unit of length: along the loop's
    // 128, less what the four corners' two rounds share; and round the foot, by Pappus
    private const double Q = 1 - Math.PI / 4;
    private static readonly double Before = 90 * 90 * 8 - 40 * 24 * 5 + 75 * Math.PI;
    private static readonly double FloorAdds = 128 * Q - 4 * (5.0 / 3 - Math.PI / 2);
    private static readonly double FootAdds = 2 * Math.PI * (5 * Q + 5.0 / 6 - Math.PI / 4);

    private enum Rounds { Apart, Touching, Overlapping }

    // Right, or refused: never a valid result without the boss. Where the rounds are apart, right; where they touch, right
    // or refused; where they overlap, right to within the sliver they share, or refused
    private static void Round(double s, Vector3D at, double cx, double cy, Rounds rounds)
    {
        Part part = Plate(s, at, cx, cy);
        double cube = s * s * s;
        Assert.Equal(Before * cube, part.Volume, 1e-9 * Before * cube);
        Result<Part> made = Fillet(part, Edges(part, s, at, cx, cy), 1 * s);
        if (rounds == Rounds.Apart)
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
        }
        if (made.IsFailure)
        {
            // Refused: it says which edge and what to try
            Assert.Contains("failed", made.Error!.Message, StringComparison.Ordinal);
            Assert.Contains("radius", made.Error!.Message, StringComparison.Ordinal);
            return;
        }
        Assert.True(made.Value.IsValid);
        Assert.Single(made.Value.Solids());
        double want = (Before + FloorAdds + FootAdds) * cube;
        if (rounds != Rounds.Overlapping)
        {
            Assert.Equal(want, made.Value.Volume, 1e-8 * want);
        }
        else
        {
            // The rounds overlap by a sliver: what the two hold together is at most the sum, and less by under a hundredth
            Assert.InRange(made.Value.Volume, want - 0.01 * cube, want + 1e-8 * want);
        }
    }

    // The rig's case, the rounds touching at (-19, 0, 3), which is the middle of the foot's one edge; the boss against the
    // other walls' rounds, where the point of touching isn't; and in a corner, touching two rounds at once
    [Theory]
    [InlineData(-13.0, 0.0)]
    [InlineData(13.0, 0.0)]
    [InlineData(0.0, 5.0)]
    [InlineData(0.0, -5.0)]
    [InlineData(-13.0, 5.0)]
    [InlineData(13.0, -5.0)]
    public void Rounds_that_touch_keep_the_boss_or_are_refused(double cx, double cy) => Round(1, default, cx, cy, Rounds.Touching);

    // The near misses apart: by a thousandth, a tenth, one, and well apart
    [Theory]
    [InlineData(-12.999, 0.0)]
    [InlineData(-12.9, 0.0)]
    [InlineData(-12.0, 0.0)]
    [InlineData(0.0, 0.0)]
    [InlineData(0.0, 4.999)]
    [InlineData(12.9, -4.9)]
    public void Rounds_that_are_apart_keep_the_boss(double cx, double cy) => Round(1, default, cx, cy, Rounds.Apart);

    // The near misses the other way, the rounds overlapping by a thousandth and a tenth: one fillet of both isn't either
    // round alone there
    [Theory]
    [InlineData(-13.001, 0.0)]
    [InlineData(-13.1, 0.0)]
    [InlineData(0.0, 5.1)]
    public void Rounds_that_overlap_are_right_or_refused(double cx, double cy) => Round(1, default, cx, cy, Rounds.Overlapping);

    // At a thousandth and a thousand times the size, and far from the origin: touching, and a tenth of the radius apart
    [Theory]
    [InlineData(1e-3, 0, 0, 0)]
    [InlineData(1e3, 0, 0, 0)]
    [InlineData(1, 12345, -6789, 4321)]
    [InlineData(1e3, 1.2e6, -3.4e6, 5.6e5)]
    [InlineData(1e-3, 12.5, -7.25, 3.5)]
    public void The_touching_rounds_at_other_sizes_and_places(double s, double x, double y, double z)
    {
        Round(s, new Vector3D(x, y, z), -13, 0, Rounds.Touching);
        Round(s, new Vector3D(x, y, z), -12.9, 0, Rounds.Apart);
    }
}
