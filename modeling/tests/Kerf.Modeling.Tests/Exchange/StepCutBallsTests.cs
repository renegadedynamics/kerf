// A ball with a corner, a box, a hole or another ball cut out of it, written to STEP and read back (decisions 83701 to
// 83703). The reader gave the sphere's seam its two curves the wrong way round, and in half of all orientations the part
// came back with the sphere's other region: 791.7 as 1,696.5, valid, with no diagnostic. Each cut is tried in 40 to 200
// random turns, one in four of them mirrored and one in four scaled; the volume is checked against the part's own, and the
// part's against its closed form where it has one.
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Exchange;
using Kerf.Measurement;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class StepCutBallsTests(ITestOutputHelper output)
{
    private const double R = 6;
    private static readonly double Ball = 4.0 / 3 * Math.PI * R * R * R;

    private static Placement T(double x, double y, double z) => Placement.Translation(x, y, z);

    private static double Cap(double r, double height) => Math.PI * height * height * (3 * r - height) / 3;

    // The common part of balls of radii a and b whose centres are d apart
    private static double Lens(double a, double b, double d) =>
        Math.PI * Math.Pow(a + b - d, 2) * (d * d + 2 * d * (a + b) - 3 * (a - b) * (a - b)) / (12 * d);

    private static Part Egg()
    {
        var side = new Spline([new Point3D(0, 0, -6), new Point3D(4, 0, -3), new Point3D(5, 0, 2), new Point3D(0, 0, 6)]);
        var axis = new Line(new Point3D(0, 0, 6), new Point3D(0, 0, -6));
        return Revolve(FillOutline(new Curve(side.Edge) + new Curve(axis.Edge)).Value, Axis3D.ZAxis).Value;
    }

    private static (Part Part, double? Volume) Make(string name)
    {
        var ball = new Sphere(R);
        return name switch
        {
            // the seam and both poles' sides: loops through the poles along the seam
            "corner" => (ball - T(5, 5, 5) * new Box(10, 10, 10), Ball * 7 / 8),
            "cap" => (ball - T(14, 0, 0) * new Box(20, 30, 30), Ball - Cap(R, 2)),
            "box" => (ball - T(4, 0, 0) * new Box(6, 7, 20), null),
            "drilled aside" => (ball - T(3, 0, 0) * new Cylinder(1, 30), null),
            "drilled aslant" => (ball - T(1, 1, 0) * Placement.Rotation(Angle.FromDegrees(30), Angle.FromDegrees(50), Angle.FromDegrees(0)) * new Cylinder(1.5, 30), null),
            "ball" => (ball - T(5, 1, 2) * new Sphere(4), Ball - Lens(R, 4, Math.Sqrt(30))),
            // round a pole, through a pole, touching a pole, through both
            "drilled through" => (ball - new Cylinder(1, 30), 4.0 / 3 * Math.PI * Math.Pow(R * R - 1, 1.5)),
            "round a pole" => (ball - T(0.5, 0.3, 5) * new Sphere(3), Ball - Lens(R, 3, Math.Sqrt(25.34))),
            "through a pole" => (ball - T(3, 0, Math.Sqrt(27)) * new Sphere(3), Ball - Lens(R, 3, R)),
            "corner at a pole" => (ball - T(3, 3, 7) * new Box(6, 6, 4), null),
            "over a pole" => (ball - T(1, 1, 8) * new Box(6, 7, 8), null),
            "both poles" => (ball - T(5, 0, 0) * new Box(10, 6, 20), null),
            "quarter" => (ball - T(5, 5, 0) * new Box(10, 10, 20), Ball * 3 / 4),
            // the seam cut twice, or not at all
            "two boxes" => (ball - T(6, 0, 0) * new Box(4, 4, 4) - T(-6, 1, 0) * new Box(4, 4, 4), null),
            "octant" => (ball & T(5, 5, 5) * new Box(10, 10, 10), Ball / 8),
            // the sphere's face reversed: the cut ball as a hollow
            "hollow" => (new Box(20, 20, 20) - (ball - T(5, 5, 5) * new Box(10, 10, 10)), 8000 - Ball * 7 / 8),
            // the same on a surface turned from a spline that meets its axis, on a B-spline and on a cone
            "turned box" => (Egg() - T(4, 0, 0) * new Box(6, 7, 20), null),
            "turned cap" => (Egg() - T(12, 0, 0) * new Box(20, 30, 30), null),
            "turned drilled" => (Egg() - T(2, 0, 0) * new Cylinder(1, 30), null),
            "ellipsoid box" => (new Part(Scale(ball, new Vector3D(1, 1.2, 0.8)).Shape) - T(4, 0, 0) * new Box(6, 7, 20), null),
            "cone cap" => (new Cone(6, 0, 12) - T(12, 0, 0) * new Box(20, 30, 30), null),
            // the corpus's trj6_k1-ec-214.stp in small: a pin's round end, whose rim is short enough to be taken for a pole
            "round pin" => (new Cylinder(0.15, 1) + T(0, 0, 0.5) * new Sphere(0.15), Math.PI * 0.0225 * (1 + 0.1)),
            "dimple" => (new Box(20, 20, 6) - T(2, 2, 5) * new Sphere(3), 2400 - Cap(3, 1)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    public static TheoryData<string, bool> Cuts()
    {
        var cuts = new TheoryData<string, bool>();
        foreach (string name in new[]
        {
            "corner", "cap", "box", "drilled aside", "drilled aslant", "ball",
            "drilled through", "round a pole", "through a pole", "corner at a pole", "over a pole", "both poles",
            "quarter", "two boxes", "octant", "hollow", "dimple", "turned box",
            "turned cap", "turned drilled", "ellipsoid box", "cone cap", "round pin",
        })
        {
            cuts.Add(name, true);
            cuts.Add(name, false);
        }
        return cuts;
    }

    // with the faces' 2D curves in the file, as Kerf and OCCT write it, and with the 3D ones only, as some systems do
    // (decision 83703)
    [Theory]
    [MemberData(nameof(Cuts))]
    public void A_cut_ball_comes_back_from_step_as_it_was(string name, bool curves2D)
    {
        (Part part, double? closed) = Make(name);
        double volume = part.Volume;
        if (closed is { } known)
        {
            Assert.Equal(known, volume, 1e-6 * known);
        }

        var random = new Random(837);
        double worst = 0;
        // a turn changes only the file's rounding, which decided whether the part came back right: 200 for each kind of
        // tool, and 40 for the rest (200 of each were run when this was written)
        int turns = curves2D && name is ("corner" or "box" or "drilled aside" or "ball") ? 200 : 40;
        for (int i = 0; i < turns; i++)
        {
            (Transform3D turn, double scale) = Turned(random, i);
            double right = volume * scale * scale * scale;
            Shape back = RoundTrip(ShapeTransforms.Apply(part.Shape, turn).Shape, curves2D);
            double off = Math.Abs(back.IntegrateVolume().Value / right - 1);
            Assert.True(off < 1e-5, $"{name}, turn {i}: {back.IntegrateVolume().Value:G9} for {right:G9}");
            Assert.True(back.IsValid, $"{name}, turn {i}: not valid");
            worst = Math.Max(worst, off);
        }
        output.WriteLine($"{name}, 2D curves {curves2D}: {volume:G9}, worst {worst:E1} of it");
    }

    // Cuts at whole numbers about the ball's centre, where loops run along the seam, through the poles and touch both
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void A_ball_cut_anywhere_on_the_grid_comes_back_as_it_was(int kind)
    {
        var random = new Random(8370 + kind);
        int tried = 0;
        for (int i = 0; tried < 200; i++)
        {
            int Of(int low, int high) => random.Next(low, high + 1);
            Placement at = T(Of(-6, 6), Of(-6, 6), Of(-6, 6));
            Part tool = kind switch
            {
                0 => at * T(10, 10, 10) * new Box(20, 20, 20),
                1 => at * new Box(2 * Of(1, 5), 2 * Of(1, 5), 2 * Of(1, 8)),
                2 => at * Placement.Rotation(Angle.FromDegrees(90 * Of(0, 1)), Angle.FromDegrees(90 * Of(0, 1)), Angle.FromDegrees(0)) * new Cylinder(Of(1, 4), 4 * Of(1, 8)),
                _ => at * new Sphere(Of(2, 5)),
            };
            (Transform3D turn, double scale) = Turned(random, i);
            Result<Part> cut = new Part(new Sphere(R).Shape).Subtract(tool);
            // a cut that misses the ball, leaves nothing of it or only touches it says nothing here
            if (!cut.IsSuccess || !cut.Value.Shape.IsValid || cut.Value.Volume < 1 || Math.Abs(cut.Value.Volume - Ball) < 1e-3)
            {
                continue;
            }

            tried++;
            double right = cut.Value.Volume * scale * scale * scale;
            Shape back = RoundTrip(ShapeTransforms.Apply(cut.Value.Shape, turn).Shape, i % 2 == 0);
            Assert.True(Math.Abs(back.IntegrateVolume().Value / right - 1) < 1e-5, $"cut {i}: {back.IntegrateVolume().Value:G9} for {right:G9}");
            Assert.True(back.IsValid, $"cut {i}: not valid");
        }
    }

    private static (Transform3D Turn, double Scale) Turned(Random random, int i)
    {
        double In(double low, double high) => low + (high - low) * random.NextDouble();
        Transform3D turn = (T(In(-9, 9), In(-9, 9), In(-9, 9))
            * Placement.Rotation(Angle.FromDegrees(In(0, 360)), Angle.FromDegrees(In(0, 360)), Angle.FromDegrees(In(0, 360)))).Transform;
        double scale = (i % 8) switch { 2 => 0.1, 6 => 25, _ => 1 };
        return i % 4 == 1 ? (Transform3D.Mirror(new Frame3D(new Point3D(1, 2, 3), new Direction3D(1, 0.4, -0.3))) * turn, 1)
            : (Transform3D.Scale(new Point3D(0, 0, 0), scale) * turn, scale);
    }

    private static Shape RoundTrip(Shape shape, bool curves2D)
    {
        var stream = new MemoryStream();
        Assert.True(Step.Write(ModelNode.Part(shape), stream).IsSuccess);
        string text = Encoding.Latin1.GetString(stream.ToArray());
        return Step.Read(new MemoryStream(Encoding.Latin1.GetBytes(curves2D ? text : Without2D(text)))).Value.ToShape().Value;
    }

    // The file with each edge's surface curve or seam curve replaced by the 3D curve it holds
    private static string Without2D(string text)
    {
        text = Regex.Replace(text, @"\r?\n(?!#|ENDSEC|DATA|HEADER|END-|FILE)\s*", "");
        var curves = Regex.Matches(text, @"(#\d+) ?= ?(?:SEAM|SURFACE)_CURVE\('[^']*',(#\d+),").ToDictionary(m => m.Groups[1].Value, m => m.Groups[2].Value);
        return Regex.Replace(text, @"(EDGE_CURVE\('[^']*',#\d+,#\d+,)(#\d+)", m => m.Groups[1].Value + curves.GetValueOrDefault(m.Groups[2].Value, m.Groups[2].Value));
    }
}
