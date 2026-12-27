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

    // Beside the bow at which it comes to fold, this loop's sharp turn lies within a cell of the grid the check looks over.
    // The point there was found to lie 4e-15 mm over the very triangles that meet at it
    [Theory]
    [InlineData(1.819)]
    [InlineData(1.823)]
    public void A_patch_is_not_said_to_lie_over_itself_by_rounding(double bow)
    {
        var made = Patch.Make(Bowed(Arcs(21), bow).Cast<IShape>());
        Assert.Equal(PatchConstruction.Coons, made.Value.Report.Construction);
        Assert.Null(Folds(made));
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
        double before = Patch.Make(SlitBowl(slit, hole)).Value.Area, after = Patch.Make(SlitBowl(slit + 0.001, hole)).Value.Area;
        Assert.InRange(Math.Abs(after - before), 0, 1e-4 * before);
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

    // A flat L with a notch, its longer side twice the loop's, and a loop filling the notch's corner and rising away from it:
    // one edge is the notch's own, the next lies along half of the longer side
    private static (Face Around, IShape[] Loop) Notch()
    {
        Point3D[] corners = [P(-10, -10, 0), P(10, -10, 0), P(10, 0, 0), P(0, 0, 0), P(0, 20, 0), P(-10, 20, 0)];
        Face around = Patch.Make(corners.Select((p, i) => (IShape)new Line(p, corners[(i + 1) % 6]).Edges()[0])).Value.Faces()[0];
        Edge whole = around.Edges().Single(e => e.PositionAt(0.5).DistanceTo(P(5, 0, 0)) < 1e-9);
        Edge half = new Line(P(0, 0, 0), P(0, 10, 0)).Edges()[0];
        Edge right = new Spline([new SplinePoint(P(10, 0, 0)).With(new SplineTangent.Along(new Vector3D(0, 1, 0))), P(10, 10, 2)]).Edges()[0];
        Edge back = new Spline([new SplinePoint(P(0, 10, 0)).With(new SplineTangent.Along(new Vector3D(1, 0, 0))), P(10, 10, 2)]).Edges()[0];
        return (around, [whole, right, back, half]);
    }

    // The part of the L below the notch's whole edge, as a face of its own: a loop asked tangent to it has no edge along part
    // of one of its edges
    private static Face Below() => Patch.Make([Line(P(0, -10, 0), P(10, -10, 0)), Line(P(10, -10, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(0, 0, 0)), Line(P(0, 0, 0), P(0, -10, 0))]).Value.Faces()[0];

    [Fact]
    public void An_edge_along_part_of_an_edge_is_held_beside_a_whole_one()
    {
        var (around, loop) = Notch();
        var both = Patch.Make(loop, new PatchOptions { TangentTo = [around] }).Value;
        Assert.Equal(2, both.Report.Edges.Count(e => e.TangentTo is not null));
        Assert.InRange(both.Report.TangentAngle!.Value.Degrees, 0, 0.01);
        // Asked tangent along the whole edge alone, the patch is another
        var one = Patch.Make(loop, new PatchOptions { TangentTo = [Below()] }).Value;
        Assert.Equal(1, one.Report.Edges.Count(e => e.TangentTo is not null));
        Assert.NotEqual(one.Area, both.Area, 1e-4);
    }

    // A network surface's fill passes such an edge over, as before, and is the same surface as one asked tangent along the
    // whole edge alone: only patches' change was agreed (decision 84303)
    [Fact]
    public void A_network_holds_only_the_whole_edge_as_before()
    {
        var (around, loop) = Notch();
        Result<NetworkSurface> Net(Face to) => NetworkSurface.Make([loop[0], loop[2]], [loop[3], loop[1]], new NetworkSurfaceOptions { TangentTo = [to] });
        Result<NetworkSurface> made = Net(around), whole = Net(Below());
        Assert.True(made.IsSuccess && whole.IsSuccess);
        Assert.Equal(1, made.Value.Report.Sections.Concat(made.Value.Report.Rails).Count(c => c.TangentAngle is not null));
        var (a, b) = (made.Value.Faces()[0].ToSurface().Value, whole.Value.Faces()[0].ToSurface().Value);
        var (u, v) = a.Bounds;
        for (int i = 0; i <= 8; i++)
            for (int j = 0; j <= 8; j++)
            {
                double s = u.Minimum + (u.Maximum - u.Minimum) * i / 8, t = v.Minimum + (v.Maximum - v.Minimum) * j / 8;
                Assert.InRange(a.Evaluate(s, t).DistanceTo(b.Evaluate(s, t)), 0, 1e-9);
            }
    }

    // Where the loop leaves the face at the end of the partial edge, no surface can be held there: the patch is made as if
    // the whole edge alone were asked tangent, and that is said, never refused
    [Theory]
    [InlineData(0.1)]
    [InlineData(2)]
    public void An_edge_along_part_of_an_edge_that_cannot_be_held_is_passed_over_and_said(double rise)
    {
        var (around, loop) = Notch();
        var options = new PatchOptions { Tolerance = 0.005, AngularTolerance = Angle.FromDegrees(0.05) };
        Edge right = new Spline([new SplinePoint(P(10, 0, 0)).With(new SplineTangent.Along(new Vector3D(0, 1, 0))), P(10, 10, rise)]).Edges()[0];
        IShape[] leaving = [loop[0], right, Line(P(10, 10, rise), P(0, 10, 0)), loop[3]];
        var one = Patch.Make(leaving, options with { TangentTo = [Below()] });
        Assert.True(one.IsSuccess, one.Error?.Message);
        var made = Patch.Make(leaving, options with { TangentTo = [around] });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(one.Value.Area, made.Value.Area, 1e-9);
        Assert.Equal(1, made.Value.Report.Edges.Count(e => e.TangentTo is not null));
        var said = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchTangentFace);
        Assert.False(said.IsError);
        Assert.Equal(4, Value(said, "edge"));
        // How far it leaves, to compare with the angular tolerance
        Assert.Equal(Math.Atan(rise / 10) * 180 / Math.PI, Value(said, "angle"), 1e-6);
        Assert.Contains("the loop's next edge, 3, leaves the face", said.Message);
    }

    // A flat U and a loop between its walls: its floor whole, a part of each wall, and an edge raised between them
    private static (Face Around, IShape[] Loop) RaisedU()
    {
        const double W = 11.53, Right = 5.88, Left = 3.61, Top = 15.56;
        Point3D[] corners = [P(-9, -9, 0), P(W + 9, -9, 0), P(W + 9, Top, 0), P(W, Top, 0), P(W, 0, 0), P(0, 0, 0), P(0, Top, 0), P(-9, Top, 0)];
        Face around = Patch.Make(corners.Select((p, i) => (IShape)new Line(p, corners[(i + 1) % 8]).Edges()[0])).Value.Faces()[0];
        Edge floor = around.Edges().Single(e => e.PositionAt(0.5).DistanceTo(P(W / 2, 0, 0)) < 1e-9);
        Edge over = ShapeFactory.FromCurve(new BSplineCurve3D([P(W, Right, 0), P(0.8 * W, 6.33, 0), P(W / 2, (Right + Left) / 2, -10.8), P(0.2 * W, 3.55, 0), P(0, Left, 0)], [0, 1], [5, 5], 4)).Value;
        return (around, [floor, Line(P(W, 0, 0), P(W, Right, 0)), over, Line(P(0, Left, 0), P(0, 0, 0))]);
    }

    // Two walls of a U in part beside its whole floor, the loop's far edge raised so that no patch is made with both held:
    // both are passed over, and each warning says that they couldn't be held together, not that either couldn't be alone (the
    // left one could), with the crease left
    [Fact]
    public void Two_edges_along_parts_of_edges_that_cannot_both_be_held_are_said_together()
    {
        var (around, loop) = RaisedU();
        var made = Patch.Make(loop, new PatchOptions { TangentTo = [around], Tolerance = 0.005, AngularTolerance = Angle.FromDegrees(0.05) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(1, made.Value.Report.Edges.Count(e => e.TangentTo is not null));
        var said = made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.PatchTangentFace).ToDictionary(d => (int)Value(d, "edge"));
        Assert.Equal([2, 4], said.Keys.Order());
        Assert.Contains("with it and edge 4 held together the patch couldn't be made", said[2].Message);
        Assert.Contains("with it and edge 2 held together the patch couldn't be made", said[4].Message);
        Assert.InRange(Value(said[2], "angle"), 25, 32);
        Assert.InRange(Value(said[4], "angle"), 18, 25);
    }

    // Asked curvature continuous, an edge is passed over where the next only bends otherwise than the face at the corner:
    // it doesn't leave the face, and is held asked tangent, as the warning says
    [Fact]
    public void An_edge_passed_over_for_the_next_edges_bend_says_so_and_is_held_asked_tangent()
    {
        var (around, loop) = Notch();
        // The far edge leaves along x in the L's plane, bending up at once; the right one leaves straight, bending only later
        loop[1] = ShapeFactory.FromCurve(new BSplineCurve3D([P(10, 0, 0), P(10, 2.5, 0), P(10, 5, 0), P(10, 7.5, 2), P(10, 10, 2)], [0, 1], [5, 5], 4)).Value;
        loop[2] = ShapeFactory.FromCurve(new BSplineCurve3D([P(0, 10, 0), P(3, 10, 0), P(7, 10, 2), P(10, 10, 2)], [0, 1], [4, 4], 3)).Value;
        var options = new PatchOptions { Tolerance = 0.005, AngularTolerance = Angle.FromDegrees(0.05), CurvatureTolerance = 0.05 };
        var curved = Patch.Make(loop, options with { CurvatureTo = [around] });
        Assert.True(curved.IsSuccess, curved.Error?.Message);
        Assert.Null(curved.Value.Report.Edges[3].TangentTo);
        var said = Assert.Single(curved.Diagnostics, d => d.Code == ModelingDiagnostics.PatchTangentFace);
        Assert.Contains("the loop's next edge, 3, bends differently from the face", said.Message);
        Assert.Contains("TangentTo in place of CurvatureTo", said.Message);
        Assert.DoesNotContain("leaves", said.Message);
        Assert.True(Value(said, "error") > 0.05);
        var tangent = Patch.Make(loop, options with { TangentTo = [around] });
        Assert.True(tangent.IsSuccess, tangent.Error?.Message);
        Assert.InRange(tangent.Value.Report.Edges[3].TangentAngle!.Value.Degrees, 0, 0.05);
        Assert.DoesNotContain(tangent.Diagnostics, d => d.Code == ModelingDiagnostics.PatchTangentFace);
    }

    // A notch in a tube's wall, its arc whole and part of the upright beside it, asked as a plate, which can't be made with
    // both held: it is made with the arc alone held, as beside the tube below the notch, and that is said
    [Fact]
    public void A_plate_that_cannot_hold_an_edge_along_part_of_an_edge_is_made_without_it_and_says_so()
    {
        const double Radius = 8, Up = 6;
        var rod = new Cylinder(Radius, 20).Cut([(IShape)(Placement.Translation(Radius, Radius, 10) * new Box(2 * Radius, 2 * Radius, 20))]);
        Face side = rod.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).MaxBy(f => f.Area);
        Edge arc = side.Edges().Where(e => e.GeometryKind == GeometryKind.Circle).MinBy(e => e.PositionAt(0.5).DistanceTo(P(5.6, 5.6, 0)));
        Edge over = Curve(x =>
        {
            double r = Radius + 0.5 * x * x * (1 - x);
            return P(r * Math.Cos(x * Math.PI / 2), r * Math.Sin(x * Math.PI / 2), Up);
        }, 1);
        IShape[] loop = [arc, Line(P(Radius, 0, 0), P(Radius, 0, Up)), over, Line(P(0, Radius, Up), P(0, Radius, 0))];
        Face below = new Cylinder(Radius, 20).Intersect([(IShape)(Placement.Translation(50, 50, -50) * new Box(100, 100, 100))]).Value.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        var options = new PatchOptions { Tolerance = 0.005, AngularTolerance = Angle.FromDegrees(0.05), VariationalFirst = false };
        var one = Patch.Make(loop, options with { TangentTo = [below] });
        Assert.True(one.IsSuccess, one.Error?.Message);
        var made = Patch.Make(loop, options with { TangentTo = [side] });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(one.Value.Area, made.Value.Area, 1e-3);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchTangentFace && !d.IsError && d.Message.Contains("with it held the patch couldn't be made"));
    }

    // A wall like Ribbon's, its two ends bent out in the middle by 3 mm, which makes six sides: a fill
    private static IShape[] BentRibbon(double degrees)
    {
        double a = degrees * Math.PI / 180;
        Point3D Low(double t) => P((20 + 4 * t / a) * Math.Cos(t), (20 + 4 * t / a) * Math.Sin(t), 0);
        Point3D High(double t) => P((24 - 4 * t / a) * Math.Cos(t), (24 - 4 * t / a) * Math.Sin(t), 10);
        Edge Rim(Func<double, Point3D> at) => new Spline([.. Enumerable.Range(0, 49).Select(k => at(a * k / 48))]).Edges()[0];
        Point3D Bent(double t, double way) => P(22 * Math.Cos(t) - 3 * way * Math.Sin(t), 22 * Math.Sin(t) + 3 * way * Math.Cos(t), 5);
        Point3D first = Bent(0, -1), last = Bent(a, 1);
        return [Rim(Low), Line(Low(a), last), Line(last, High(a)), Rim(High), Line(High(0), first), Line(first, Low(0))];
    }

    // Its two ends meet at 344 degrees. From 336 to 354 the fill doesn't take the loop, for its corners or as touching
    // itself; 355 is the first it would make past that, and its mesh crossed itself while it was made (decision 84306)
    [Theory]
    [InlineData(355)]
    [InlineData(390)]
    public void A_fill_that_passes_through_itself_is_not_made(double degrees)
    {
        var made = Patch.Make(BentRibbon(degrees), new PatchOptions { Tolerance = 0.05 });
        Assert.True(made.IsFailure);
        // The reason first, and no looser tolerance suggested, which wouldn't mend it
        Assert.Equal(ModelingDiagnostics.PatchFolds, made.Error!.Code);
        Assert.DoesNotContain(made.Diagnostics, d => d.Message.Contains("Tolerance of"));
    }

    // 335 degrees is the last whole degree the fill takes before the ends meet; the surface past the loop crosses itself in
    // both of these, the patch doesn't
    [Theory]
    [InlineData(120)]
    [InlineData(335)]
    public void A_wound_fill_that_does_not_reach_itself_is_made(double degrees)
    {
        var made = Patch.Make(BentRibbon(degrees), new PatchOptions { Tolerance = 0.05 });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, Surfaces.Folds(made.Value.Faces()[0]).Value.Outcome);
        Assert.Null(Folds(made));
    }

    // A strip 10 high that runs straight for 20, turns 270 degrees round a radius of 10 and comes back down onto its own
    // straight part, its pointed end `poke` past it (short of it where negative)
    private static IShape[] Loopback(double poke)
    {
        const double Straight = 20, Radius = 10, Tip = 4, Height = 10;
        double turn = 1.5 * Math.PI * Radius, total = Straight + turn + Radius + poke - Tip;
        Point3D At(double s, double z)
        {
            if (s < Straight)
                return P(s - Straight, 0, z);
            if (s < Straight + turn)
                return P(Radius * Math.Sin((s - Straight) / Radius), Radius - Radius * Math.Cos((s - Straight) / Radius), z);
            return P(-Radius, Radius - (s - Straight - turn), z);
        }
        Edge Rim(double z) => new Spline([.. Enumerable.Range(0, 97).Select(k => At(total * k / 96, z))]).Edges()[0];
        return [Rim(0), Line(At(total, 0), At(total + Tip, Height / 2)), Line(At(total + Tip, Height / 2), At(total, Height)), Rim(Height),
            Line(At(0, Height), P(-Straight - 4, 0, Height / 2)), Line(P(-Straight - 4, 0, Height / 2), At(0, 0))];
    }

    // The crossing is far shorter than a cell of the grid it is looked for on, about 1.2 mm
    [Theory]
    [InlineData(0.04, 0.05)]
    [InlineData(0.08, 0.05)]
    [InlineData(0.3, 0.05)]
    [InlineData(0.3, 0.5)]
    public void A_fill_whose_pointed_end_pokes_through_its_own_middle_is_not_made(double poke, double tolerance)
    {
        var made = Patch.Make(Loopback(poke), new PatchOptions { Tolerance = tolerance });
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.PatchFolds, made.Error!.Code);
        Assert.DoesNotContain(made.Diagnostics, d => d.Message.Contains("Tolerance of"));
    }

    // Its end stops short of its middle: sound, and made. Within its tolerance of itself, that is said (decision 84306)
    [Theory]
    [InlineData(-0.3, 0.05, false)]
    [InlineData(0, 0.05, true)]
    [InlineData(-0.1, 0.2, true)]
    [InlineData(-0.3, 0.5, true)]
    public void A_fill_whose_pointed_end_stops_short_of_its_middle_is_made(double poke, double tolerance, bool said)
    {
        var made = Patch.Make(Loopback(poke), new PatchOptions { Tolerance = tolerance });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        var warned = Folds(made);
        Assert.Equal(said, warned is not null);
        if (warned is { } near)
        {
            Assert.False(near.IsError);
            Assert.InRange(Value(near, "distance"), 0.3 * -poke, tolerance);
        }
    }

    // Asked with a token of its own, so that nothing else in it is told to stop
    [Fact]
    public void The_search_for_a_fills_crossing_can_be_cancelled()
    {
        var fill = Patch.Make(BentRibbon(335), new PatchOptions { Tolerance = 0.05 }).Value.Faces()[0];
        Assert.Null(PatchBuilder.CrossingIn(fill, 0, CancellationToken.None));
        Assert.ThrowsAny<OperationCanceledException>(() => PatchBuilder.CrossingIn(fill, 0, new CancellationToken(true)));
    }

    // The fill's surface crosses itself beyond a corner, outside the loop: the patch is sound, and is made
    [Fact]
    public void A_fill_whose_surface_crosses_itself_only_outside_the_loop_is_made()
    {
        Point3D[] p = [P(8.2, 2.7, 0.2), P(5.5, 6.4, -0.6), P(0.3, 9.3, -1.7), P(-3.9, 6.5, -0.7), P(-8.1, 2.2, -0.8), P(-5.5, -3.4, 1),
            P(-4.1, -7.2, 1.7), P(1.4, -9, 1), P(6.1, -7.8, 0.1), P(5.6, -1.9, -0.4)];
        var made = Patch.Make([.. Enumerable.Range(0, 5).Select(k => (IShape)new Spline(p[2 * k], p[2 * k + 1], p[(2 * k + 2) % 10]).Edges()[0])]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(PatchConstruction.Variational, made.Value.Report.Construction);
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, Surfaces.Folds(made.Value.Faces()[0]).Value.Outcome);
        Assert.Null(Folds(made));
    }

    // A rim given in pieces, one of them across the closed edge's vertex, is the same cap as the whole rim's
    [Theory]
    [InlineData(0, 0.5, 1)]
    [InlineData(0.25, 0.75, 1.25)]
    public void A_sphere_rim_in_two_pieces_is_capped_as_the_whole_rim_is(double a, double b, double c)
    {
        var ball = new Sphere(9, Angle.FromDegrees(-60), Angle.FromDegrees(20)).Faces().Single(f => f.GeometryKind == GeometryKind.Sphere);
        Edge rim = ball.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && !e.IsDegenerate).MaxBy(e => e.PositionAt(0.3).Z);
        Edge Piece(double from, double to) => new ThreePointArc(rim.PositionAt(from % 1), rim.PositionAt((from + to) / 2 % 1), rim.PositionAt(to % 1)).Edges()[0];
        var options = new PatchOptions { TangentTo = [ball], Tolerance = 0.01, AngularTolerance = Angle.FromDegrees(0.5) };
        var pieces = Patch.Make([Piece(a, b), Piece(b, c)], options).Value;
        Assert.Equal(PatchConstruction.Quadric, pieces.Report.Construction);
        Assert.Equal(2, pieces.Report.Edges.Count(e => e.TangentTo is not null));
        Assert.InRange(pieces.Area / Patch.Make([rim], options).Value.Area, 1 - 1e-9, 1 + 1e-9);
    }

    // The exact patch of elliptical rims just below and above 150 and 300 degrees, where the older one jumps, against the
    // Coons formula worked out from the surface's own four sides
    [Theory]
    [InlineData(149.999)]
    [InlineData(150.001)]
    [InlineData(299.999)]
    [InlineData(300.001)]
    [InlineData(359)]
    public void The_exact_patch_of_elliptical_rims_is_the_Coons_formula(double degrees)
    {
        Edge Rim(double a, double b, double z) => ShapeFactory.FromCurve(new EllipseCurve3D(new Frame3D(P(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), a, b),
            new Interval(0.3, 0.3 + degrees * Math.PI / 180)).Value;
        Edge End(Point3D a, Point3D b) => new ThreePointArc(a, P(0.55 * (a.X + b.X), 0.55 * (a.Y + b.Y), (a.Z + b.Z) / 2), b).Edges()[0];
        Edge low = Rim(15, 7, 0), high = Rim(12, 5, 9);
        var s = ShapeFactory.FromSurface(RationalCoons.Make([low, End(low.PositionAt(1), high.PositionAt(1)), high, End(high.PositionAt(0), low.PositionAt(0))])!, checkResult: true).Value.ToSurface().Value;
        var (bu, bv) = s.Bounds;
        Vector3D At(double x, double y) => s.Evaluate(bu.Minimum + (bu.Maximum - bu.Minimum) * x, bv.Minimum + (bv.Maximum - bv.Minimum) * y) - P(0, 0, 0);
        for (int i = 0; i <= 20; i++)
            for (int j = 0; j <= 20; j++)
            {
                double x = i / 20.0, y = j / 20.0;
                var formula = At(x, 0) * (1 - y) + At(x, 1) * y + At(0, y) * (1 - x) + At(1, y) * x
                    - (At(0, 0) * ((1 - x) * (1 - y)) + At(1, 0) * (x * (1 - y)) + At(1, 1) * (x * y) + At(0, 1) * ((1 - x) * y));
                Assert.InRange((formula - At(x, y)).Magnitude, 0, 1e-11);
            }
    }

    // Loops of four strongly curved arcs, and of lines, arcs and splines, their corners and bows random
    private static Edge[] Arcs(int seed)
    {
        var random = new Random(seed * 1013 + 4 * 77 + 'a');
        double U(double a, double b) => a + (b - a) * random.NextDouble();
        double z = U(0, 8), s = U(1, 9);
        var c = Enumerable.Range(0, 4).Select(i => P((i is 1 or 2 ? 20 : 0) + U(-4, 4), (i > 1 ? 20 : 0) + U(-4, 4), U(-z, z))).ToArray();
        return [.. Enumerable.Range(0, 4).Select(i =>
        {
            Point3D a = c[i], b = c[(i + 1) % 4], m = a + (b - a) * 0.5;
            return new ThreePointArc(a, P(m.X + U(-s, s), m.Y + U(-s, s), m.Z + U(-s, s)), b).Edges()[0];
        })];
    }

    private static Edge[] Mixed(int seed)
    {
        var random = new Random(seed * 6151 + 4 * 389 + 3 * 97 + 'm');
        double U(double a, double b) => a + (b - a) * random.NextDouble();
        double z = U(0, 6);
        var c = Enumerable.Range(0, 4).Select(i =>
        {
            double t = 2 * Math.PI * (i + U(-0.3, 0.3)) / 4, q = U(6, 12);
            return P(q * Math.Cos(t), q * Math.Sin(t), U(-z, z));
        }).ToArray();
        double s = U(0.5, 6);
        return [.. Enumerable.Range(0, 4).Select(i =>
        {
            Point3D a = c[i], b = c[(i + 1) % 4];
            Point3D Middle() => P((a.X + b.X) / 2 + U(-s, s), (a.Y + b.Y) / 2 + U(-s, s), (a.Z + b.Z) / 2 + U(-s, s));
            return random.Next(3) switch { 0 => Line(a, b), 1 => new ThreePointArc(a, Middle(), b).Edges()[0], _ => new Spline(a, Middle(), b).Edges()[0] };
        })];
    }

    // The quick proof (decision 84308) never says yes where the kernel's doesn't, on patches that cross and on patches near
    // it, and says it for nearly all that don't
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void The_quick_proof_agrees_with_the_kernels(bool exact)
    {
        int proved = 0, quick = 0, crossing = 0;
        foreach (var loop in Enumerable.Range(0, 24).Select(Arcs).Concat(Enumerable.Range(1000, 24).Select(Mixed))
            .Concat(Enumerable.Range(0, 12).Select(k => Ribbon(300 + 12 * k).Cast<Edge>().ToArray())))
        {
            var face = exact && RationalCoons.Make(loop) is { } made ? ShapeFactory.FromSurface(made, checkResult: true).Value : Surfaces.Coons(loop).Value.Shape;
            var outcome = Surfaces.Folds(face).Value.Outcome;
            bool spread = PatchBuilder.Spread(face);
            Assert.False(spread && outcome is SurfaceFoldOutcome.CrossesItself or SurfaceFoldOutcome.Folds);
            (proved, quick, crossing) = (proved + (outcome == SurfaceFoldOutcome.Proved ? 1 : 0), quick + (spread ? 1 : 0), crossing + (outcome == SurfaceFoldOutcome.CrossesItself ? 1 : 0));
        }
        Assert.InRange(crossing, 5, 60);
        Assert.InRange(quick, proved * 9 / 10, 60);
    }

    // The quick proof works from the patch's own middle: moved a metre, a hundred metres or ten kilometres out, where the kernel's can't tell for
    // some, it proves as many, and still never one that crosses. A patch it can't settle is slower to make, and warned of
    [Theory]
    [InlineData(1e3)]
    [InlineData(1e5)]
    [InlineData(1e7)]
    public void The_quick_proof_holds_far_from_the_origin(double away)
    {
        var move = Placement.Translation(away, 0.7 * away, -0.4 * away);
        int here = 0, there = 0;
        foreach (var loop in Enumerable.Range(0, 60).Select(Arcs).Concat(Enumerable.Range(1000, 60).Select(Mixed))
            .Concat(Enumerable.Range(0, 12).Select(k => Ribbon(300 + 12 * k).Cast<Edge>().ToArray())))
        {
            var face = Surfaces.Coons(loop).Value.Shape;
            bool moved = PatchBuilder.Spread(Surfaces.Coons([.. loop.Select(e => (Edge)e.Moved(move))]).Value.Shape);
            Assert.False(moved && Surfaces.Folds(face).Value.Outcome is SurfaceFoldOutcome.CrossesItself or SurfaceFoldOutcome.Folds);
            (here, there) = (here + (PatchBuilder.Spread(face) ? 1 : 0), there + (moved ? 1 : 0));
        }
        Assert.InRange(here, 60, 132);
        Assert.Equal(here, there);
    }

    // So does the kernel's proof, and a point it names is where the patch lies. Ribbon(390) passes through itself near the
    // loop's start, and is refused ten kilometres out too
    [Theory]
    [InlineData(1e3)]
    [InlineData(1e7)]
    public void The_kernels_proof_is_asked_of_the_patch_moved_to_its_middle(double away)
    {
        var move = Placement.Translation(away, 0.7 * away, -0.4 * away);
        Edge[] Moved(double degrees) => [.. Ribbon(degrees).Cast<Edge>().Select(e => (Edge)e.Moved(move))];
        Assert.Equal(SurfaceFoldOutcome.Proved, PatchBuilder.KernelProof(Surfaces.Coons(Moved(300)).Value.Shape).Outcome);
        var proof = PatchBuilder.KernelProof(Surfaces.Coons(Moved(390)).Value.Shape);
        Assert.Equal(SurfaceFoldOutcome.CrossesItself, proof.Outcome);
        var at = proof.At!.Value - new Vector3D(away, 0.7 * away, -0.4 * away);
        Assert.InRange(Math.Sqrt(at.X * at.X + at.Y * at.Y), 19.9, 24.1);
        Assert.InRange(at.Z, 0, 20);
        Assert.Equal(ModelingDiagnostics.PatchFolds, Patch.Make(Moved(390).Cast<IShape>()).Error!.Code);
    }

    // Sound exact patches that the grid of normals takes for folded and the kernel's proof can't decide on are made, as the
    // older blends of the same loops were (decision 84302)
    [Fact]
    public void An_exact_patch_no_check_finds_a_fault_in_is_made()
    {
        foreach (Edge[] loop in new[] { Mixed(1071), Arcs(30) })
        {
            var made = Patch.Make(loop.Cast<IShape>());
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(PatchConstruction.Coons, made.Value.Report.Construction);
            Assert.False(IsBlend(made));
        }
    }

    // Here neither proof can tell, and the grid of normals sees a fold that a far finer one doesn't: the exact patch is made
    // and said not to be proved, not given up for the blend (decision 84302)
    [Fact]
    public void An_exact_patch_the_proof_cannot_decide_on_is_looked_at_more_finely()
    {
        var made = Patch.Make(Square(243).Cast<IShape>());
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(PatchConstruction.Coons, made.Value.Report.Construction);
        Assert.False(IsBlend(made));
        Assert.Contains("couldn't be shown not to fold", Folds(made)!.Message);
    }

    // Four arcs on a square's corners, moved: another run of random loops
    private static Edge[] Square(int seed)
    {
        var random = new Random(seed * 7919 + 4 * 104729);
        double U(double a, double b) => a + (b - a) * random.NextDouble();
        double z = U(0, 8);
        var c = Enumerable.Range(0, 4).Select(i => P((i is 1 or 2 ? 20 : 0) + U(-4, 4), (i > 1 ? 20 : 0) + U(-4, 4), U(-z, z))).ToArray();
        double s = U(1, 9);
        return [.. Enumerable.Range(0, 4).Select(i =>
        {
            Point3D a = c[i], b = c[(i + 1) % 4], m = a + (b - a) * 0.5;
            return new ThreePointArc(a, P(m.X + U(-s, s), m.Y + U(-s, s), m.Z + U(-s, s)), b).Edges()[0];
        })];
    }

    // The loop with its arcs' bows scaled
    private static Edge[] Bowed(Edge[] loop, double by) => [.. loop.Select(e =>
    {
        Point3D a = e.PositionAt(0), b = e.PositionAt(1), m = a + (b - a) * 0.5;
        return new ThreePointArc(a, m + (e.PositionAt(0.5) - m) * by, b).Edges()[0];
    })];

    // The two faces are one surface, whichever of its sides each starts from
    private static void AssertSame(Face expected, Face made)
    {
        var surface = made.ToSurface().Value;
        var (u, v) = surface.Bounds;
        for (int i = 0; i <= 8; i++)
            for (int j = 0; j <= 8; j++)
                Assert.InRange(expected.DistanceTo(surface.Evaluate(u.Minimum + (u.Maximum - u.Minimum) * i / 8, v.Minimum + (v.Maximum - v.Minimum) * j / 8)), 0, 1e-9);
    }

    private static bool IsBlend(Result<Patch> made) => made.IsSuccess && made.Diagnostics.Any(d => d.Code == ModelingDiagnostics.PatchFolds
        && d.Message.Contains("the older blend of the sides' control points was used"));

    // The seven of 864 random loops whose exact patch passes through itself where the older blend doesn't: made by that, the
    // kernel's own surface, and said
    [Theory]
    [InlineData(false, 5)]
    [InlineData(false, 61)]
    [InlineData(false, 100)]
    [InlineData(false, 104)]
    [InlineData(true, 201)]
    [InlineData(true, 203)]
    [InlineData(true, 212)]
    public void A_loop_whose_exact_patch_crosses_is_made_by_the_older_blend_and_said(bool square, int seed)
    {
        var loop = square ? Square(seed) : Arcs(seed);
        Assert.NotEqual(SurfaceFoldOutcome.Proved, Surfaces.Folds(ShapeFactory.FromSurface(RationalCoons.Make(loop)!, checkResult: true).Value).Value.Outcome);
        var made = Patch.Make(loop.Cast<IShape>());
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(IsBlend(made));
        Assert.Equal(PatchConstruction.Coons, made.Value.Report.Construction);
        AssertSame(Surfaces.Coons(loop).Value.Shape, made.Value.Faces()[0]);
        Assert.NotEqual(SurfaceFoldOutcome.CrossesItself, Surfaces.Folds(made.Value.Faces()[0]).Value.Outcome);
    }

    // As a loop's arcs bow further its exact patch comes to cross, at 0.936176 of this one's bows: short of it the exact patch
    // is made, past it the blend, and the shape jumps there (568.608 to 572.155 mm², 0.71 mm at most)
    [Fact]
    public void The_shape_jumps_where_the_exact_patch_comes_to_cross()
    {
        var loop = Arcs(5);
        Result<Patch> before = Patch.Make(Bowed(loop, 0.9361).Cast<IShape>()), after = Patch.Make(Bowed(loop, 0.9363).Cast<IShape>());
        Assert.True(before.IsSuccess && after.IsSuccess);
        Assert.False(IsBlend(before));
        Assert.True(IsBlend(after));
        Assert.InRange(after.Value.Area - before.Value.Area, 3.3, 3.8);
        AssertSame(Surfaces.Coons(Bowed(loop, 0.9363)).Value.Shape, after.Value.Faces()[0]);
    }

    [Fact]
    public void A_loop_whose_exact_patch_and_blend_both_cross_is_refused()
    {
        var loop = Bowed(Arcs(5), 1.25);
        foreach (var face in new[] { ShapeFactory.FromSurface(RationalCoons.Make(loop)!, checkResult: true).Value, Surfaces.Coons(loop).Value.Shape })
            Assert.Contains(Surfaces.Folds(face).Value.Outcome, new[] { SurfaceFoldOutcome.CrossesItself, SurfaceFoldOutcome.Folds });
        var made = Patch.Make(loop.Cast<IShape>());
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.PatchFolds, made.Error!.Code);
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
    public void A_plate_refused_for_its_accuracy_says_a_tolerance_to_try()
    {
        IShape[] square = [.. new Edge[] { new Line(P(-10, -10, 0), P(10, -10, 0)), new Line(P(10, -10, 0), P(10, 10, 0)), new Line(P(10, 10, 0), P(-10, 10, 0)), new Line(P(-10, 10, 0), P(-10, -10, 0)) }];
        var refused = Patch.Make(square, new PatchOptions { Points = [P(0, 0, 1)] });
        Assert.Equal(ModelingDiagnostics.PatchInexact, refused.Error!.Code);
        var said = System.Text.RegularExpressions.Regex.Match(refused.Error.Message, @"A Tolerance of (\S+) mm may be enough");
        Assert.True(said.Success, refused.Error.Message);
        double tolerance = double.Parse(said.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
        var made = Patch.Make(square, new PatchOptions { Points = [P(0, 0, 1)], Tolerance = tolerance });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.InRange(made.Value.Report.Deviation!.Value, 0, tolerance);
    }

    // Three times how far this loop's plate is off is over a hundredth of the loop's size: no tolerance to try. Asked through
    // a point it is a plate; without one it is its exact Coons patch
    [Fact]
    public void A_plate_refused_for_lying_far_off_names_no_tolerance_out_of_all_measure()
    {
        var loop = Bowed(Arcs(9), 0.8252);
        const double Tolerance = 0.01;
        Assert.Equal(PatchConstruction.Coons, Patch.Make(loop.Cast<IShape>()).Value.Report.Construction);
        var refused = Patch.Make(loop.Cast<IShape>(), new PatchOptions { Tolerance = Tolerance, Points = [P(9.84, 11.88, -0.42)] });
        Assert.Equal(ModelingDiagnostics.PatchInexact, refused.Error!.Code);
        var said = System.Text.RegularExpressions.Regex.Match(refused.Error.Message, @"surface is (\S+) mm off");
        Assert.True(said.Success, refused.Error.Message);
        // Near enough for a tolerance to be named, were it not for its size
        Assert.InRange(double.Parse(said.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture), 0.15, 100 * Tolerance);
        Assert.DoesNotContain("A Tolerance of", refused.Error.Message);
        Assert.Contains("Patch the loop in parts", refused.Error.Message);
    }

    [Fact]
    public void An_edge_beside_a_faces_edge_is_still_refused()
    {
        var (side, rim) = HalfRod();
        var made = Patch.Make(Above(rim.Trim(0, 0.5).Moved(Placement.Translation(0, 0, 0.01)), 3), new PatchOptions { TangentTo = [side] });
        Assert.Equal(ModelingDiagnostics.PatchTangentFace, made.Error!.Code);
    }
}
