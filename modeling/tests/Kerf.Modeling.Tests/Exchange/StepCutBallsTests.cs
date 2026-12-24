// A ball with a corner, a box, a hole or another ball cut out of it, written to STEP and read back (decisions 3639 to
// 3642). The reader gave the sphere's seam its two curves the wrong way round, and in half of all orientations the part
// came back with the sphere's other region: 791.7 as 1,696.5, valid, with no diagnostic. Each cut is tried in 40 to 200
// random turns, one in four of them mirrored and one in four scaled; the volume is checked against the part's own, and the
// part's against its closed form where it has one.
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Exchange;
using Kerf.Healing;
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

    private static Part Ellipsoid() => new(Scale(new Sphere(R), new Vector3D(1, 1.1, 0.9)).Shape);

    // Less a ball of radius 1 about each point 5 from the axis at the angles, a little above the middle
    private static Part Holed(Part part, params double[] angles)
    {
        foreach (double angle in angles)
        {
            part -= Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(angle)) * T(5, 0, 0) * new Sphere(1);
        }
        return part;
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
            // holes away from the seam: the rest of the boundary is the seam alone, a vertex loop in the file (3642)
            "egg back box" => (Egg() - T(-4, 0.5, 0) * new Box(6, 7, 20), null),
            "egg one hole" => (Holed(Egg(), 100), null),
            "egg two holes" => (Holed(Egg(), 100, 200), null),
            "egg three holes" => (Holed(Egg(), 60, 150, 240), null),
            "egg hollow" => (new Box(20, 20, 20) - Holed(Egg(), 100, 200), null),
            "ellipsoid one hole" => (Holed(Ellipsoid(), 100), null),
            "ellipsoid two holes" => (Holed(Ellipsoid(), 100, 200), null),
            "ellipsoid three holes" => (Holed(Ellipsoid(), 60, 150, 240), null),
            "ball two holes" => (Holed(ball, 100, 200), Ball - 2 * Lens(R, 1, 5)),
            // one pole and a rim: no vertex loop
            "half egg two holes" => (Holed(Egg() - T(0, 0, -10) * new Box(20, 20, 20), 100, 200), null),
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
            "egg back box", "egg one hole", "egg two holes", "egg three holes", "egg hollow",
            "ellipsoid one hole", "ellipsoid two holes", "ellipsoid three holes", "ball two holes", "half egg two holes",
        })
        {
            cuts.Add(name, true);
            cuts.Add(name, false);
        }
        return cuts;
    }

    // with the faces' 2D curves in the file, as Kerf and OCCT write it, and with the 3D ones only, as some systems do
    // (decision 3641)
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

    // Loops through both poles with no seam edge: a wedge of the ball between two of its meridians, bitten along one or both
    // of them, so that a run from pole to pole is of several edges and may lie by the surface's origin. The runs were placed
    // by the ends of edges not joined up yet, a turn off for some, and the face was the rest of the sphere (decision 78001:
    // OCCT's trj5_s1-in-214.stp, a part of 23,631 read as 881,147)
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_bitten_wedge_of_a_ball_comes_back_as_it_was(bool curves2D)
    {
        var random = new Random(78001);
        double In(double low, double high) => low + (high - low) * random.NextDouble();
        Placement About(double angle) => Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(angle));
        for (int i = 0; i < 120; i++)
        {
            // the wedge from `from` to `from + width`, one side often on the sphere's own seam
            double width = i % 3 == 0 ? 90 : In(20, 175), from = (i % 4) switch { 0 => 0, 1 => -width, _ => In(0, 360) };
            Part part = new Part(new Sphere(R).Shape) & About(from) * T(0, 10, 0) * new Box(20, 20, 20) & About(from + width - 180) * T(0, 10, 0) * new Box(20, 20, 20);
            double wedge = Ball * width / 360;
            Assert.Equal(wedge, part.Volume, 1e-6 * wedge);
            foreach (double side in i % 2 == 0 ? new[] { from } : [from, from + width])
            {
                Placement at = About(side) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(In(-50, 50)), Angle.FromDegrees(0));
                part -= at * T(R, 0, 0) * new Sphere(In(0.5, 1.5));
            }

            (Transform3D turn, double scale) = Turned(random, i);
            double right = part.Volume * scale * scale * scale;
            Shape back = RoundTrip(ShapeTransforms.Apply(part.Shape, turn).Shape, curves2D);
            Assert.True(Math.Abs(back.IntegrateVolume().Value / right - 1) < 1e-5, $"wedge {i}: {back.IntegrateVolume().Value:G9} for {right:G9}");
            Assert.True(back.IsValid, $"wedge {i}: not valid");
        }
    }

    // Another system may close a surface in V, with its poles at the ends of U: the stretched ball's surface with U and V
    // changed over, and so its normal and the face's sense, in a file with 3D curves only (decision 3641)
    [Theory]
    [InlineData("corner")]
    [InlineData("box")]
    [InlineData("box at a pole")]
    [InlineData("two holes")]
    public void A_cut_ellipsoid_closed_in_v_comes_back_as_it_was(string name)
    {
        Part part = name switch
        {
            "corner" => Ellipsoid() - T(5, 5, 5) * new Box(10, 10, 10),
            "box" => Ellipsoid() - T(4, 0, 0) * new Box(6, 7, 20),
            "box at a pole" => Ellipsoid() - T(3, 3, 7) * new Box(6, 6, 9),
            _ => Holed(Ellipsoid(), 100, 200),
        };
        double volume = part.Volume;
        var random = new Random(8379);
        for (int i = 0; i < 24; i++)
        {
            (Transform3D turn, double scale) = Turned(random, i);
            double right = volume * scale * scale * scale;
            var stream = new MemoryStream();
            Assert.True(Step.Write(ModelNode.Part(ShapeTransforms.Apply(part.Shape, turn).Shape), stream).IsSuccess);
            string text = ClosedInV(Without2D(Encoding.Latin1.GetString(stream.ToArray())));
            Shape back = Step.Read(new MemoryStream(Encoding.Latin1.GetBytes(text))).Value.ToShape().Value;
            Assert.True(Math.Abs(back.IntegrateVolume().Value / right - 1) < 1e-5, $"{name}, turn {i}: {back.IntegrateVolume().Value:G9} for {right:G9}");
            Assert.True(back.IsValid, $"{name}, turn {i}: not valid");
        }
    }

    // A loop round a turned part's tip with a vertex loop at the tip, as some systems write it: the rim is the outer bound
    // still, and the face isn't taken for the whole surface (decision 3642)
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_vertex_loop_at_a_tip_leaves_the_rim_the_outer_bound(bool holed)
    {
        Part part = Egg() - T(0, 0, -10) * new Box(20, 20, 20);
        if (holed)
        {
            part = Holed(part, 100, 200);
        }
        var stream = new MemoryStream();
        Assert.True(Step.Write(ModelNode.Part(part.Shape), stream).IsSuccess);
        string text = Without2D(Encoding.Latin1.GetString(stream.ToArray()));
        // the turned face's loop holds the seam twice, there and back: the edges left are the rim
        string face = Regex.Matches(text, @"ADVANCED_FACE\s*\('[^']*',\s*\((?:#\d+,?)+\),\s*(#\d+)").Single(m => text.Contains($"{m.Groups[1].Value} = SURFACE_OF_REVOLUTION", StringComparison.Ordinal)
            || text.Contains($"{m.Groups[1].Value}=SURFACE_OF_REVOLUTION", StringComparison.Ordinal)).Value;
        string Entity(string id) => Regex.Match(text, $@"(?<!\d){id}\s*=\s*((?:[^;'(]|'[^']*'|\()*?);").Groups[1].Value;
        int stripped = 0;
        foreach (Match bound in Regex.Matches(Regex.Match(face, @"\((?:#\d+,?)+\)").Value, @"#\d+"))
        {
            string loop = Regex.Match(Entity(bound.Value), @"#\d+").Value;
            List<(string Oriented, string Edge)> uses = [.. Regex.Matches(Entity(loop), @"#\d+").Select(m => (m.Value, Regex.Matches(Entity(m.Value), @"#\d+")[^1].Value))];
            List<string> rim = [.. uses.Where(u => uses.Count(v => v.Edge == u.Edge) == 1).Select(u => u.Oriented)];
            if (rim.Count < uses.Count)
            {
                stripped++;
                text = text.Replace(Entity(loop), $"EDGE_LOOP('',({string.Join(',', rim)}))", StringComparison.Ordinal);
            }
        }
        Assert.Equal(1, stripped);
        string tipped = Regex.Replace(face, @"\(((?:#\d+,?)+)\)", "($1,#9000001)");
        text = text.Replace(face, tipped, StringComparison.Ordinal);
        int end = text.LastIndexOf("ENDSEC;", StringComparison.Ordinal);
        text = text.Insert(end, "#9000001=FACE_BOUND('',#9000002,.T.);\n#9000002=VERTEX_LOOP('',#9000003);\n#9000003=VERTEX_POINT('',#9000004);\n#9000004=CARTESIAN_POINT('',(0.,0.,6.));\n");

        Shape back = Step.Read(new MemoryStream(Encoding.Latin1.GetBytes(text))).Value.ToShape().Value;
        Assert.Equal(part.Volume, back.IntegrateVolume().Value, 1e-5 * part.Volume);
        Assert.True(back.IsValid);
    }

    // Vertex loops where Kerf writes none, as other systems may: at a pole the face doesn't reach, at one its boundary
    // already passes through, at a point inside it. None of them makes the face the whole surface (decision 3642)
    [Theory]
    [InlineData("ellipsoid patch", "S", false, false)] // 35.3, once read as 860.4
    [InlineData("ellipsoid patch", "S", true, false)] // backwards, which the faces beside it tell
    [InlineData("egg patch", "N", true, false)]
    [InlineData("ball seam", "N", true, false)]
    [InlineData("egg half", "N", true, false)] // its one neighbor can't tell which of the two is wrong
    [InlineData("egg seam", "NS", true, false)]
    [InlineData("ellipsoid tip", "S", false, false)]
    [InlineData("ellipsoid tip", "N", false, false)]
    [InlineData("egg patch", "N", false, false)]
    [InlineData("egg patch", "N", true, true)] // wound backwards, but called the outer bound: 21.8, once read as 611.3
    [InlineData("egg patch", "I", true, false)]
    [InlineData("egg patch", "I", true, true)]
    [InlineData("ellipsoid patch", "S", true, true)]
    [InlineData("ball seam", "N", false, false)] // a hole over the seam: 874.4, once read as 30.4
    [InlineData("ball seam", "NS", false, false)]
    [InlineData("ball tip", "S", true, false)]
    [InlineData("egg seam", "NS", false, false)]
    [InlineData("egg wedge", "NS", false, false)]
    public void A_vertex_loop_beside_the_outer_bound_changes_nothing(string name, string loops, bool backwards, bool outer)
    {
        double turned = Math.Sqrt(1 / (Math.Pow(Math.Cos(Math.PI * 100 / 180) / 6, 2) + Math.Pow(Math.Sin(Math.PI * 100 / 180) / 6.6, 2)));
        Placement side = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(100));
        bool egg = name.StartsWith("egg", StringComparison.Ordinal);
        Part whole = egg ? Egg() : name.StartsWith("ball", StringComparison.Ordinal) ? new Part(new Sphere(R).Shape) : Ellipsoid();
        Part part = name[(name.IndexOf(' ') + 1)..] switch
        {
            "patch" => whole & side * T(egg ? 5 : 6, 0, 0) * new Box(5, 3, 3),
            "seam" => whole - T(egg ? 5 : 6, 0, 0) * new Box(5, 3, 3),
            "half" => whole & T(-10.3, 0, 0) * new Box(20, 40, 40),
            "tip" => whole - T(0, 0, 13) * new Box(40, 40, 20),
            _ => whole - Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(30)) * T(10, 10, 0) * new Box(20, 20, 40),
        };
        double pole = name.StartsWith("ellipsoid", StringComparison.Ordinal) ? 5.4 : 6;
        Point3D inside = side.Transform * (egg ? new Point3D(5, 0, 2) : new Point3D(turned, 0, 0));
        Point3D[] points = [.. loops.Select(c => c switch { 'N' => new Point3D(0, 0, pole), 'S' => new Point3D(0, 0, -pole), _ => inside })];

        var stream = new MemoryStream();
        Assert.True(Step.Write(ModelNode.Part(part.Shape), stream).IsSuccess);
        string text = Unfolded(Encoding.Latin1.GetString(stream.ToArray()));
        Match face = Regex.Matches(text, @"ADVANCED_FACE\s*\('[^']*',\s*\(((?:#\d+,?)+)\),\s*(#\d+)").Single(m =>
            Regex.IsMatch(text, $@"\n{m.Groups[2].Value} ?= ?(?:SPHERICAL_SURFACE|SURFACE_OF_REVOLUTION|\((?:[^;'(]|'[^']*'|\()*?B_SPLINE_SURFACE|B_SPLINE_SURFACE)"));
        foreach (string bound in face.Groups[1].Value.Split(','))
        {
            text = Regex.Replace(text, $@"(\n{bound} ?= ?)FACE_(?:OUTER_)?BOUND( ?\('[^']*',#\d+,)\.([TF])\.", m =>
                $"{m.Groups[1].Value}FACE_{(outer ? "OUTER_" : "")}BOUND{m.Groups[2].Value}.{(m.Groups[3].Value == "T" != backwards ? 'T' : 'F')}.");
        }
        var added = new StringBuilder();
        string bounds = "";
        for (int i = 0; i < points.Length; i++)
        {
            int id = 9000000 + 10 * i;
            bounds += $"#{id},";
            added.Append(FormattableString.Invariant($"#{id}=FACE_BOUND('',#{id + 1},.T.);\n#{id + 1}=VERTEX_LOOP('',#{id + 2});\n#{id + 2}=VERTEX_POINT('',#{id + 3});\n"))
                .Append(FormattableString.Invariant($"#{id + 3}=CARTESIAN_POINT('',({points[i].X:F15},{points[i].Y:F15},{points[i].Z:F15}));\n"));
        }
        text = text.Replace(face.Value, face.Value.Replace($"({face.Groups[1].Value})", $"({bounds}{face.Groups[1].Value})", StringComparison.Ordinal), StringComparison.Ordinal);
        text = text.Insert(text.LastIndexOf("ENDSEC;", StringComparison.Ordinal), added.ToString());

        Shape back = Step.Read(new MemoryStream(Encoding.Latin1.GetBytes(text))).Value.ToShape().Value;
        Assert.Equal(part.Volume, back.IntegrateVolume().Value, 1e-5 * part.Volume);
        Assert.True(back.IsValid);
    }

    // A dent's face read without healing has no edges at the poles yet; mended on its own it is the dent, not the rest of
    // its sphere (decision 3642)
    [Theory]
    [InlineData(false, 1)]
    [InlineData(false, 2)]
    [InlineData(true, 1)]
    [InlineData(true, 2)]
    public void A_dent_read_without_healing_is_mended_by_FixFace(bool egg, int holes)
    {
        Part part = egg ? Egg() : Ellipsoid();
        for (int i = 0; i < holes; i++)
        {
            part -= Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(100 + 73 * i)) * T(egg ? 5 : 6, 0, 0.4) * new Sphere(1);
        }
        var stream = new MemoryStream();
        Assert.True(Step.Write(ModelNode.Part(part.Shape), stream).IsSuccess);
        Shape raw = Step.Read(new MemoryStream(stream.ToArray()), new StepReadOptions { Heal = false }).Value.ToShape().Value;
        double[] Dents(Shape shape, Func<Face, double> area) => [.. shape.Faces().Where(f => f.GeometryKind == GeometryKind.Sphere).Select(area).Order()];
        double[] right = Dents(part.Shape, f => f.Area);
        double[] mended = Dents(raw, f => f.FixFace().Value.Shape.Area);
        Assert.Equal(holes, right.Length);
        Assert.All(right.Zip(mended), pair => Assert.Equal(pair.First, pair.Second, 1e-4 * pair.First));
    }

    // A face whose outer boundary is a vertex loop, read without healing: mended on its own it is the face or refused, not
    // the inside of a hole (decision 3642). The ellipsoid's was once 6.4 for 445.4
    [Theory]
    [InlineData("ellipsoid drilled")]
    [InlineData("ellipsoid side box")]
    [InlineData("egg side box")]
    [InlineData("egg two holes")]
    public void A_holed_face_read_without_healing_is_not_mended_into_its_hole(string name)
    {
        static Placement About(double x, double z) => Placement.Rotation(Angle.FromDegrees(x), Angle.FromDegrees(0), Angle.FromDegrees(z));
        Part part = name switch
        {
            "ellipsoid drilled" => Ellipsoid() - About(90, 30) * new Cylinder(1, 20),
            "ellipsoid side box" => Ellipsoid() - About(0, 100) * T(6, 0, 0) * new Box(5, 3, 3),
            "egg side box" => Egg() - About(0, 100) * T(5, 0, 0) * new Box(5, 3, 3),
            _ => Make(name).Part,
        };
        var stream = new MemoryStream();
        Assert.True(Step.Write(ModelNode.Part(part.Shape), stream).IsSuccess);
        Shape raw = Step.Read(new MemoryStream(stream.ToArray()), new StepReadOptions { Heal = false }).Value.ToShape().Value;
        Face[] faces = [.. raw.Faces()], right = [.. Step.Read(new MemoryStream(stream.ToArray())).Value.ToShape().Value.Faces()];
        Assert.Equal(right.Length, faces.Length);
        for (int i = 0; i < faces.Length; i++)
        {
            var mended = faces[i].FixFace();
            if (mended.IsSuccess)
            {
                Assert.Equal(right[i].Area, mended.Value.Shape.Area, 1e-4 * right[i].Area);
            }
        }
    }

    // Some systems turn a face whole, its own sense and its bounds' flags both: the same region of the same surface, going
    // along its edges as its neighbors do. It isn't a loop wound backwards (decision 3642): a ball less a corner, 791.7,
    // was once read as 1,017.9
    [Theory]
    [InlineData("corner", true)]
    [InlineData("corner", false)] // the flat faces turned instead
    [InlineData("box", true)]
    [InlineData("box", false)]
    [InlineData("octant", true)]
    [InlineData("octant", false)]
    [InlineData("hollow", true)]
    [InlineData("hollow", false)]
    [InlineData("ellipsoid box", true)]
    [InlineData("ellipsoid box", false)]
    [InlineData("turned box", true)]
    [InlineData("turned box", false)]
    public void A_face_turned_whole_is_the_same_face(string name, bool curved)
    {
        Part part = Make(name).Part;
        var random = new Random(8371);
        for (int i = 0; i < 12; i++)
        {
            (Transform3D turn, double scale) = Turned(random, i);
            double right = part.Volume * scale * scale * scale;
            var stream = new MemoryStream();
            Assert.True(Step.Write(ModelNode.Part(ShapeTransforms.Apply(part.Shape, turn).Shape), stream).IsSuccess);
            string text = Encoding.Latin1.GetString(stream.ToArray());
            text = TurnedWhole(i % 2 == 0 ? Unfolded(text) : Without2D(text), curved);
            Shape back = Step.Read(new MemoryStream(Encoding.Latin1.GetBytes(text))).Value.ToShape().Value;
            Assert.True(Math.Abs(back.IntegrateVolume().Value / right - 1) < 1e-5, $"{name}, turn {i}: {back.IntegrateVolume().Value:G9} for {right:G9}");
            Assert.True(back.IsValid, $"{name}, turn {i}: not valid");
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

    // The file with each entity on a line of its own
    private static string Unfolded(string text) => Regex.Replace(text, @"\r?\n(?!#|ENDSEC|DATA|HEADER|END-|FILE)\s*", "");

    // The file with the faces on planes, or the others, turned: their own sense, and each of their bounds'
    private static string TurnedWhole(string text, bool curved)
    {
        static string Other(string flag) => flag == "T" ? "F" : "T";
        var planes = Regex.Matches(text, @"\n(#\d+) ?= ?PLANE\b").Select(m => m.Groups[1].Value).ToHashSet();
        var bounds = new HashSet<string>();
        text = Regex.Replace(text, @"(ADVANCED_FACE\s*\('[^']*',\s*\(([^)]*)\),\s*(#\d+),\s*)\.([TF])\.", m =>
        {
            if (planes.Contains(m.Groups[3].Value) == curved)
            {
                return m.Value;
            }
            bounds.UnionWith(m.Groups[2].Value.Split(',').Select(b => b.Trim()));
            return $"{m.Groups[1].Value}.{Other(m.Groups[4].Value)}.";
        });
        Assert.NotEmpty(bounds);
        return Regex.Replace(text, @"\n(#\d+)( ?= ?FACE_(?:OUTER_)?BOUND ?\('[^']*',#\d+,)\.([TF])\.", m =>
            bounds.Contains(m.Groups[1].Value) ? $"\n{m.Groups[1].Value}{m.Groups[2].Value}.{Other(m.Groups[3].Value)}." : m.Value);
    }

    // The file with each edge's surface curve or seam curve replaced by the 3D curve it holds
    private static string Without2D(string text)
    {
        text = Unfolded(text);
        var curves = Regex.Matches(text, @"(#\d+) ?= ?(?:SEAM|SURFACE)_CURVE\('[^']*',(#\d+),").ToDictionary(m => m.Groups[1].Value, m => m.Groups[2].Value);
        return Regex.Replace(text, @"(EDGE_CURVE\('[^']*',#\d+,#\d+,)(#\d+)", m => m.Groups[1].Value + curves.GetValueOrDefault(m.Groups[2].Value, m.Groups[2].Value));
    }

    // The file with U and V changed over in its B-spline surfaces, written as complex entities, and their faces' sense
    // turned. Only for a file with 3D curves only
    private static string ClosedInV(string text)
    {
        var surfaces = new HashSet<string>();
        text = Regex.Replace(text, @"(#\d+)( ?= ?\()((?:[^;'(]|'[^']*'|\()*?B_SPLINE_SURFACE_WITH_KNOTS(?:[^;'(]|'[^']*'|\()*?);", m =>
        {
            surfaces.Add(m.Groups[1].Value);
            string entity = Change(m.Groups[3].Value, "B_SPLINE_SURFACE", a => [a[1], a[0], Transposed(a[2]), a[3], a[5], a[4], a[6]]);
            entity = Change(entity, "B_SPLINE_SURFACE_WITH_KNOTS", a => [a[1], a[0], a[3], a[2], a[4]]);
            return m.Groups[1].Value + m.Groups[2].Value + Change(entity, "RATIONAL_B_SPLINE_SURFACE", a => [Transposed(a[0])]) + ";";
        });
        Assert.NotEmpty(surfaces);
        return Regex.Replace(text, @"(ADVANCED_FACE\s*\('[^']*',\s*\([^)]*\),\s*(#\d+),\s*)\.([TF])\.", m =>
            m.Groups[1].Value + (surfaces.Contains(m.Groups[2].Value) == (m.Groups[3].Value == "F") ? ".T." : ".F."));
    }

    private static string Change(string entity, string name, Func<List<string>, IEnumerable<string>> change)
    {
        Match start = Regex.Match(entity, $@"(?<![A-Z_]){name}\s*\(");
        Assert.True(start.Success, name);
        int open = start.Index + start.Length - 1;
        List<string> arguments = Arguments(entity[open..]);
        int length = arguments.Sum(a => a.Length) + arguments.Count - 1;
        return entity[..(open + 1)] + string.Join(',', change(arguments)) + entity[(open + 1 + length)..];
    }

    private static string Transposed(string grid)
    {
        List<List<string>> rows = [.. Arguments(grid.Trim()).Select(row => Arguments(row.Trim()))];
        return $"({string.Join(',', rows[0].Select((_, j) => $"({string.Join(',', rows.Select(row => row[j]))})"))})";
    }

    // What stands between the commas of a list in brackets, which the text begins with
    private static List<string> Arguments(string text)
    {
        List<string> arguments = [];
        for (int i = 0, depth = 0, start = 1; i < text.Length; i++)
        {
            depth += text[i] switch { '(' => 1, ')' => -1, _ => 0 };
            if (depth == 0 || (depth == 1 && text[i] == ','))
            {
                arguments.Add(text[start..i]);
                start = i + 1;
            }
            if (depth == 0)
            {
                break;
            }
        }
        return arguments;
    }
}
