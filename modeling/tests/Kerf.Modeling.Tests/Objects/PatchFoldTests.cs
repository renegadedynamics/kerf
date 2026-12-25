// Coons patches that fold, pass through themselves or turn back over themselves (issue 135), patches of wide arcs (issue
// 137), tangency along part of a face's edge (issue 164) and edges whose speed jumps (issue 166); decisions 84301 to 84305.
using Kerf.Construction;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Objects;

public class PatchFoldTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    private static IShape[] Polygon(params Point3D[] p) => [.. p.Select((q, i) => (IShape)Line(q, p[(i + 1) % p.Length]))];

    private static Edge Curve(Func<double, Point3D> at, double to) =>
        new Spline([.. Enumerable.Range(0, 129).Select(k => at(to * k / 128))]).Edges()[0];

    // A wall wound `degrees` round, its lower rim's radius going from 20 to 24 and its upper rim's from 24 to 20
    private static IShape[] Ribbon(double degrees)
    {
        double a = degrees * Math.PI / 180;
        Point3D Low(double t) => P((20 + 4 * t / a) * Math.Cos(t), (20 + 4 * t / a) * Math.Sin(t), 0);
        Point3D High(double t) => P((24 - 4 * t / a) * Math.Cos(t), (24 - 4 * t / a) * Math.Sin(t), 20);
        return [Curve(Low, a), Line(Low(a), High(a)), Curve(High, a), Line(Low(0), High(0))];
    }

    private static Diagnostic? Folds(Result<Patch> made) => made.Diagnostics.FirstOrDefault(d => d.Code == ModelingDiagnostics.PatchFolds);

    private static double Value(Diagnostic said, string name)
    {
        Assert.True(said.TryGetValue(name, out double value), name);
        return value;
    }

    [Fact]
    public void A_ribbon_wound_more_than_once_round_through_itself_is_refused()
    {
        var made = Patch.Make(Ribbon(390));
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.PatchFolds, made.Error!.Code);
        // Where its ends pass through each other: at the middle of the wall's height, 22 from the axis, near the loop's start
        Assert.InRange(Math.Sqrt(Math.Pow(Value(made.Error, "x"), 2) + Math.Pow(Value(made.Error, "y"), 2)), 19.9, 24.1);
        Assert.InRange(Value(made.Error, "z"), 0, 20);
    }

    [Theory]
    [InlineData(200)]
    [InlineData(350)]
    public void A_ribbon_short_of_once_round_is_made_without_a_word(double degrees)
    {
        var made = Patch.Make(Ribbon(degrees));
        Assert.Equal(PatchConstruction.Coons, made.Value.Report.Construction);
        Assert.Null(Folds(made));
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void A_patch_past_a_corner_turned_in_is_made_and_said_to_turn_back_over_itself(double height)
    {
        var made = Patch.Make(Polygon(P(0, 0, 0), P(20, 0, 0), P(5, 5, height), P(0, 20, 0)));
        Assert.Equal(PatchConstruction.Coons, made.Value.Report.Construction);
        var said = Folds(made);
        Assert.NotNull(said);
        Assert.False(said.IsError);
        Assert.InRange(Value(said, "angle"), 100, 180);
        Assert.InRange(Value(said, "distance"), 0, height);
    }

    [Fact]
    public void Sound_patches_that_turn_far_are_made_without_a_word()
    {
        // A saddle, a half pipe, a bowl of revolution slit down one side, a strip twisted through 160 degrees
        Edge Arc(Point3D a, Point3D b, Point3D c) => new ThreePointArc(a, b, c).Edges()[0];
        double w = 160 * Math.PI / 180;
        IShape[][] loops =
        [
            Polygon(P(0, 0, 0), P(20, 0, 8), P(20, 20, 0), P(0, 20, 8)),
            [Arc(P(10, 0, 0), P(0, 0, 10), P(-10, 0, 0)), Line(P(-10, 0, 0), P(-10, 30, 0)), Arc(P(-10, 30, 0), P(0, 30, 10), P(10, 30, 0)), Line(P(10, 30, 0), P(10, 0, 0))],
            SlitBowl(40, 30),
            [Curve(t => P(40 * t, 4 * Math.Cos(w * t), 4 * Math.Sin(w * t)), 1), Line(P(40, 4 * Math.Cos(w), 4 * Math.Sin(w)), P(40, -4 * Math.Cos(w), -4 * Math.Sin(w))),
             Curve(t => P(40 * t, -4 * Math.Cos(w * t), -4 * Math.Sin(w * t)), 1), Line(P(0, -4, 0), P(0, 4, 0))],
        ];
        foreach (var loop in loops)
        {
            var made = Patch.Make(loop);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Null(Folds(made));
        }
    }

    // A bowl of revolution, 20 across and 17 deep, from 80 degrees down to `hole`, open over `slit` degrees
    private static IShape[] SlitBowl(double slit, double hole)
    {
        static Point3D At(double down, double round)
        {
            double d = down * Math.PI / 180, r = round * Math.PI / 180;
            return P(20 * Math.Sin(d) * Math.Cos(r), 20 * Math.Sin(d) * Math.Sin(r), -17 * Math.Cos(d));
        }
        Edge Rim(double down) => new ThreePointArc(At(down, slit / 2), At(down, 180), At(down, 360 - slit / 2)).Edges()[0];
        Edge Side(double round) => new ThreePointArc(At(80, round), At((80 + hole) / 2, round), At(hole, round)).Edges()[0];
        return [Rim(80), Side(slit / 2), Rim(hole), Side(-slit / 2)];
    }

    [Theory]
    [InlineData(210, 30)]
    [InlineData(210, 60)]
    [InlineData(60, 60)]
    public void A_slit_bowls_patch_goes_on_smoothly_as_its_slit_widens(double slit, double hole)
    {
        // The exact patch of arcs, off until its change of shape is agreed (decision 84301)
        RationalCoons.Enabled.Value = true;
        try
        {
            double before = Patch.Make(SlitBowl(slit, hole)).Value.Area, after = Patch.Make(SlitBowl(slit + 0.001, hole)).Value.Area;
            Assert.InRange(Math.Abs(after - before), 0, 1e-4 * before);
        }
        finally
        {
            RationalCoons.Enabled.Value = false;
        }
    }

    // A half cylinder's side of radius 8 and its upper rim
    private static (Face Side, Edge Rim) HalfRod()
    {
        Part half = new Cylinder(8, 12).Intersect([(IShape)(Placement.Translation(10, 0, 0) * new Box(20, 40, 40))]).Value;
        Face side = half.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        return (side, side.Edges().Where(e => e.GeometryKind == GeometryKind.Circle).MaxBy(e => e.PositionAt(0.5).Z));
    }

    private static IShape[] Above(Edge edge, double height)
    {
        var up = new Vector3D(0, 0, height);
        Point3D p = edge.PositionAt(0), q = edge.PositionAt(1);
        return [edge, Line(q, q + up), edge.Moved(Placement.Translation(0, 0, height)), Line(p + up, p)];
    }

    [Theory]
    [InlineData(0, 0.5, 0.015)]
    [InlineData(0, 0.6, 0.01)]
    [InlineData(0.2, 0.7, 0.015)]
    [InlineData(0.3, 1, 0.01)]
    public void A_patch_is_tangent_along_part_of_a_faces_edge(double from, double to, double angle)
    {
        var (side, rim) = HalfRod();
        var patch = Patch.Make(Above(rim.Trim(from, to), 3), new PatchOptions { TangentTo = [side], AngularTolerance = Angle.FromDegrees(angle) }).Value;
        Assert.Equal(PatchTangentMatch.Coincident, patch.Report.Edges[0].Match);
        Assert.True(patch.Report.Edges[0].TangentTo!.Value.IsSame(side));
        Assert.InRange(patch.Report.TangentAngle!.Value.Degrees, 0, angle);
        // Close to the cylinder going on, 3 high over that part (the least bent surface isn't quite the cylinder)
        double cylinder = Math.PI * 8 * (to - from) * 3;
        Assert.InRange(patch.Area, 0.999 * cylinder, 1.001 * cylinder);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_plate_is_tangent_along_part_of_a_faces_edge(bool moved)
    {
        var (side, rim) = HalfRod();
        var part = rim.Trim(0.2, 0.7);
        if (moved)
            (side, part) = ((Face)side.Moved(Placement.Translation(1, 2, 3)), (Edge)part.Moved(Placement.Translation(1, 2, 3)));
        var options = new PatchOptions { TangentTo = [side], VariationalFirst = false, Tolerance = 0.01, AngularTolerance = Angle.FromDegrees(0.5) };
        var patch = Patch.Make(Above(part, 3), options).Value;
        Assert.Equal(PatchConstruction.Plate, patch.Report.Construction);
        Assert.InRange(patch.Report.TangentAngle!.Value.Degrees, 0, 0.5);
        Assert.InRange(patch.Area, 0.998 * Math.PI * 8 * 0.5 * 3, 1.002 * Math.PI * 8 * 0.5 * 3);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_patch_is_tangent_along_part_of_a_closed_edge_across_its_vertex(bool fill)
    {
        Face tube = new Cylinder(8, 12).Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        double c = 8 * Math.Cos(0.5), s = 8 * Math.Sin(0.5);
        Edge across = new ThreePointArc(P(c, -s, 6), P(8, 0, 6), P(c, s, 6)).Edges()[0];
        var options = new PatchOptions { TangentTo = [tube], VariationalFirst = fill, Tolerance = 0.01, AngularTolerance = Angle.FromDegrees(0.5) };
        var patch = Patch.Make(Above(across, 3), options).Value;
        Assert.InRange(patch.Report.TangentAngle!.Value.Degrees, 0, 0.5);
        Assert.InRange(patch.Area, 23.9, 24.1);
    }

    // A curve smooth in space whose speed jumps threefold a third of the way along its parameter, as a network's exact
    // edge's does at its knots
    private static Edge Jumping()
    {
        Point3D[] poles = [P(0, 0, 0), P(2, 1, 0.5), P(4, 2, 1), P(6, 2.5, 1.2), P(12, 4, 1.8), P(16, 2, 1), P(20, 0, 0)];
        return ShapeFactory.FromCurve(new BSplineCurve3D(poles, [0, 1.0 / 3, 1], [4, 3, 4], 3)).Value;
    }

    [Fact]
    public void A_fill_takes_an_edge_whose_speed_jumps()
    {
        var made = Patch.Make([Jumping(), new Spline(P(20, 0, 0), P(16, 10, 2), P(10, 17, 0)), new Spline(P(10, 17, 0), P(4, 10, 2), P(0, 0, 0))]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
    }

    [Fact]
    public void A_fill_refused_for_its_accuracy_says_the_settings_that_would_do()
    {
        var (side, rim) = HalfRod();
        var loop = Above(rim.Trim(0.2, 0.7), 3);
        var refused = Patch.Make(loop, new PatchOptions { TangentTo = [side] });
        Assert.True(refused.IsFailure);
        Assert.Contains(refused.Diagnostics, d => d.Message.Contains("AngularTolerance 0.015°"));
        Assert.True(Patch.Make(loop, new PatchOptions { TangentTo = [side], AngularTolerance = Angle.FromDegrees(0.015) }).IsSuccess);
    }

    [Fact]
    public void A_plate_refused_for_its_accuracy_says_a_tolerance_that_would_do()
    {
        IShape[] square = [.. new Edge[] { new Line(P(-10, -10, 0), P(10, -10, 0)), new Line(P(10, -10, 0), P(10, 10, 0)), new Line(P(10, 10, 0), P(-10, 10, 0)), new Line(P(-10, 10, 0), P(-10, -10, 0)) }];
        var refused = Patch.Make(square, new PatchOptions { Points = [P(0, 0, 1)] });
        Assert.Equal(ModelingDiagnostics.PatchInexact, refused.Error!.Code);
        var said = System.Text.RegularExpressions.Regex.Match(refused.Error.Message, @"Try a Tolerance of (\S+) mm if that will do");
        Assert.True(said.Success, refused.Error.Message);
        double tolerance = double.Parse(said.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
        var made = Patch.Make(square, new PatchOptions { Points = [P(0, 0, 1)], Tolerance = tolerance });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.InRange(made.Value.Report.Deviation!.Value, 0, tolerance);
    }

    [Fact]
    public void An_edge_beside_a_faces_edge_is_still_refused()
    {
        var (side, rim) = HalfRod();
        var made = Patch.Make(Above(rim.Trim(0, 0.5).Moved(Placement.Translation(0, 0, 0.01)), 3), new PatchOptions { TangentTo = [side] });
        Assert.Equal(ModelingDiagnostics.PatchTangentFace, made.Error!.Code);
    }
}
