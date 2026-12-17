// A thin bowl's rim cut by a box whose top lies in the rim's plane, tilted 0.001 degree across the rim's seam (BOOLFLOOR
// review, S1; kernel decision 3342). OCCT took the wall's crossing with the box's top for the rim's edge, as the crossing a
// hair from the seam's vertex had grown it, and dropped the sliver above the rim: a Boolean right in its tolerances, wrong
// by up to half, with no word. Each such cut is now right or fails boolean.section-edge-lost.
using Kerf.Booleans;
using Kerf.Construction;
using static Kerf.Modeling.Operations;
using KShape = Kerf.Topology.Shape;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class RimSeamTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    // The bowl's side, from its floor's edge at radius 20 to its rim at radius 40, 60 up
    private static readonly Point3D[] Side = [P(20, 0), P(35, 10), P(30, 40), P(40, 60)];

    // A bowl turned about Y, its side the Bezier or a polyline through the same points
    private static Part Bowl(bool poly)
    {
        var q = Side;
        List<Edge> e = poly
            ? [ShapeFactory.Line(q[0], q[1]).Value, ShapeFactory.Line(q[1], q[2]).Value, ShapeFactory.Line(q[2], q[3]).Value]
            : [ShapeFactory.FromCurve(new BezierCurve3D(q)).Value];
        e.AddRange([ShapeFactory.Line(q[3], P(0, 60)).Value, ShapeFactory.Line(P(0, 60), P(0, 0)).Value, ShapeFactory.Line(P(0, 0), q[0]).Value]);
        return Revolve(ShapeFactory.FromWire(ShapeFactory.FromEdges(e.ToArray()).Value).Value, Axis3D.YAxis, Angle.FromDegrees(360)).Value;
    }

    // The bowl offset outwards by d, open at its top
    private static Part OffsetShell(bool poly, double d)
    {
        Part bowl = Bowl(poly);
        var top = bowl.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Y)!;
        return Offset(bowl, d, new ModelOffsetOptions { Openings = [top] }).Value;
    }

    // A shell turned about Y: the side and the side moved out by d, the rim the ring from 40 to 40 + d at y = 60, the floor
    // from 0 down to -d; with a straight side, the wall of a cylinder
    private static Part TurnedShell(double d, bool straight = false)
    {
        var qo = Side.Select(p => P(p.X + d, p.Y)).Reverse().ToArray();
        Edge inner = straight ? ShapeFactory.Line(P(40, 0), P(40, 60)).Value : ShapeFactory.FromCurve(new BezierCurve3D(Side)).Value;
        Edge outer = straight ? ShapeFactory.Line(P(40 + d, 60), P(40 + d, 0)).Value : ShapeFactory.FromCurve(new BezierCurve3D(qo)).Value;
        double x0 = straight ? 40 : 20;
        Edge[] e = [ShapeFactory.Line(P(0, 0), P(x0, 0)).Value, inner, ShapeFactory.Line(P(40, 60), P(40 + d, 60)).Value, outer,
            ShapeFactory.Line(P(x0 + d, 0), P(x0 + d, -d)).Value, ShapeFactory.Line(P(x0 + d, -d), P(0, -d)).Value, ShapeFactory.Line(P(0, -d), P(0, 0)).Value];
        return Revolve(ShapeFactory.FromWire(ShapeFactory.FromEdges(e).Value).Value, Axis3D.YAxis, Angle.FromDegrees(360)).Value;
    }

    // The rim's inner and outer radii: its vertices are only at the seam, so its area gives the outer
    private static (double Inner, double Outer) Rim(Part shell)
    {
        var rim = shell.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Y)!;
        double inner = ((KShape)rim).SubShapes<Vertex>().Select(v => { var p = v.Point; return Math.Sqrt(p.X * p.X + p.Z * p.Z); }).Min();
        return (inner, Math.Sqrt(rim.Area / Math.PI + inner * inner));
    }

    // A prism 100 long along X, its flat bottom at y = bottom and its top the plane through y = 60 at z = z0, tilted by deg
    // about X: above y = 60 where z < z0
    private static Part Wedge(double bottom, double deg, double z0 = 0)
    {
        double t = Math.Tan(deg * Math.PI / 180);
        Point3D At(double z, double y) => new(-50, y, z);
        Point3D[] pts = [At(-50, bottom), At(50, bottom), At(50, 60 - (50 - z0) * t), At(-50, 60 + (50 + z0) * t)];
        var e = Enumerable.Range(0, 4).Select(i => ShapeFactory.Line(pts[i], pts[(i + 1) % 4]).Value).ToArray();
        Part prism = Extrude(ShapeFactory.FromWire(ShapeFactory.FromEdges(e).Value).Value, 100).Value;
        return prism.Translated(new Vector3D(-prism.Center().X, 0, 0));
    }

    // The review's box: 100 x (60 + d) x 100, its bottom at y = -d, turned by deg about an axis along X or Z through (0, -d, 0)
    private static Part ReviewBox(double d, bool aboutZ, double deg)
    {
        Part box = new Box(100, 60 + d, 100);
        box = box.Translated(new Vector3D(0, (60 + d) / 2, 0)).Rotated(aboutZ ? Axis3D.ZAxis : Axis3D.XAxis, Angle.FromDegrees(deg));
        return box.Translated(new Vector3D(0, -d, 0));
    }

    // The integral of (z - z0) over the ring between the radii where z > z0: the sliver above the tilted top, over tan
    private static double Sliver(double inner, double outer, double z0)
    {
        int n = 4000;
        double acc = 0, h = (outer - inner) / n;
        for (int i = 0; i <= n; i++)
        {
            double r = inner + i * h, f = 0;
            if (r > Math.Abs(z0))
            {
                double a = Math.Acos(z0 / r);
                f = 2 * (r * r * Math.Sin(a) - z0 * r * a);
            }
            acc += (i == 0 || i == n ? 1 : i % 2 == 1 ? 4 : 2) * f;
        }
        return acc * h / 3;
    }

    // Right, to 2%, or failed saying a section edge was lost (or, with loose, that the result broke the volume rules); never
    // a wrong success. True where it failed
    private static bool RightOrLost(Result<ShapeWithHistory<KShape>> made, double want, bool loose = false)
    {
        if (made.TryGetValue(out var value))
        {
            Assert.Equal(want, value.Shape.Volume, 0.02 * want);
            return false;
        }
        Assert.True(made.Error!.Code == BooleanDiagnostics.SectionEdgeLost || (loose && made.Error.Code == DiagnosticCode.InvalidResult), made.Error.Message);
        return true;
    }

    // The Modeling cut likewise: right, or failed with the kernel's error
    private static void ModelRightOrLost(Part shell, Part tool, double want, bool loose = false)
    {
        var made = shell.Subtract(tool);
        if (made.TryGetValue(out var value))
        {
            Assert.Equal(want, value.Volume, 0.02 * want);
            return;
        }
        Assert.True(made.Error!.Code == BooleanDiagnostics.SectionEdgeLost || (loose && made.Error.Code == DiagnosticCode.InvalidResult), made.Error.Message);
    }

    // The minimal case: the turned shell, its top crossing the rim at z0. Crossing it 1e-4 to 1e-2 off the seam lost the
    // sliver: the cut was empty, with only boolean.empty-result
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-3)]
    [InlineData(1e-2)]
    public void A_turned_shells_rim_crossed_near_its_seam_is_cut_right_or_fails_loudly(double z0)
    {
        Part shell = TurnedShell(2);
        Part tool = Wedge(-7, 0.001, z0);
        double want = Math.Tan(0.001 * Math.PI / 180) * Sliver(40, 42, z0);

        var made = BooleanOperations.Cut([(KShape)shell.Shape], [(KShape)tool.Shape]);

        // Today each fails; were the filler to keep the section, each would be right
        RightOrLost(made, want);
        ModelRightOrLost(shell, tool, want);
    }

    // The same with a second tool touching the first face to face, on its end x = 50, outside the shell (kernel decision
    // 92051): the check reads the pieces the touching tools share where they lie, and still finds the rim's lost section.
    // Right or loud, as with the one tool, and the same way as with it
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-3)]
    [InlineData(1e-2)]
    public void A_turned_shells_rim_crossed_near_its_seam_by_touching_tools_is_cut_right_or_fails_loudly(double z0)
    {
        Part shell = TurnedShell(2);
        Part tool = Wedge(-7, 0.001, z0);
        Part touching = Placement.Translation(55, 0, 0) * new Box(10, 10, 20);
        double want = Math.Tan(0.001 * Math.PI / 180) * Sliver(40, 42, z0);

        var one = BooleanOperations.Cut([(KShape)shell.Shape], [(KShape)tool.Shape]);
        var two = BooleanOperations.Cut([(KShape)shell.Shape], [(KShape)tool.Shape, (KShape)touching.Shape]);

        Assert.Equal(RightOrLost(one, want), RightOrLost(two, want));
        var model = shell.Subtract([tool, touching]);
        if (model.TryGetValue(out var value))
        {
            Assert.Equal(want, value.Volume, 0.02 * want);
        }
        else
        {
            Assert.Equal(BooleanDiagnostics.SectionEdgeLost, model.Error!.Code);
        }
    }

    // With a fuzzy value of 1e-4 the check was blind to the same case, as it took ten of the fuzzy value, 1e-3, for an edge's
    // reach, and the whole sliver, under 8.7e-4 thick, lies within that of the rim (review 1, S1): the fuzzy value is now added
    // once. Unchecked and checked alike, right or loud
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-2)]
    public void A_turned_shells_rim_crossed_near_its_seam_with_a_fuzzy_value_is_cut_right_or_fails_loudly(double z0)
    {
        Part shell = TurnedShell(2);
        Part tool = Wedge(-7, 0.001, z0);
        double want = Math.Tan(0.001 * Math.PI / 180) * Sliver(40, 42, z0);

        var unchecked_ = BooleanOperations.Cut([(KShape)shell.Shape], [(KShape)tool.Shape], new BooleanOptions { CheckResult = false, Simplify = false, FuzzyTolerance = 1e-4 });
        var checked_ = BooleanOperations.Cut([(KShape)shell.Shape], [(KShape)tool.Shape], new BooleanOptions { FuzzyTolerance = 1e-4 });

        RightOrLost(unchecked_, want);
        RightOrLost(checked_, want);
    }

    // Controls: crossing at the seam itself, on the far side of it, and a cylinder's wall, each right before and still
    [Theory]
    [InlineData(0.0, false)]
    [InlineData(-5.4e-4, false)]
    [InlineData(1e-3, true)]
    public void A_turned_shells_rim_crossed_at_or_past_its_seam_is_cut_right(double z0, bool straight)
    {
        Part shell = TurnedShell(2, straight);
        Part tool = Wedge(-7, 0.001, z0);
        double want = Math.Tan(0.001 * Math.PI / 180) * Sliver(40, 42, z0);

        var made = BooleanOperations.Cut([(KShape)shell.Shape], [(KShape)tool.Shape]);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(want, made.Value.Shape.Volume, 0.01 * want);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.SectionEdgeLost);
    }

    // The review's rigid box over the offset bowl and the turned shell: the sliver above the rim, and the wedge under its
    // tilted bottom across the floor (first order; the floor's flat disc is of radius 20 on the offset bowl, 20 + d turned).
    // Each was a success short by a quarter to a half, or built from a gap no check saw
    [Theory]
    [InlineData("offset-bezier", 0.5, false, 0.001)]
    [InlineData("offset-bezier", 2.0, false, 0.001)]
    [InlineData("offset-bezier", 2.0, true, 0.001)]
    [InlineData("offset-bezier", 0.5, false, 0.01)]
    [InlineData("turned-bezier", 2.0, false, 0.001)]
    [InlineData("offset-poly", 0.5, true, 0.001)]
    public void The_reviews_box_over_a_thin_bowl_is_cut_right_or_fails_loudly(string kind, double d, bool aboutZ, double deg)
    {
        Part shell = kind switch
        {
            "offset-bezier" => OffsetShell(false, d),
            "offset-poly" => OffsetShell(true, d),
            _ => TurnedShell(d),
        };
        // The poly bowl is wrong turned a quarter about Y, where its seam meets the tilt's crossing
        if (kind == "offset-poly")
        {
            shell = shell.Rotated(Axis3D.YAxis, Angle.FromDegrees(90));
        }
        var (inner, outer) = Rim(shell);
        double t = Math.Tan(deg * Math.PI / 180), floor = kind.StartsWith("turned", StringComparison.Ordinal) ? 20 + d : 20;
        double want = t * 2.0 / 3.0 * (outer * outer * outer - inner * inner * inner + floor * floor * floor);
        Part box = ReviewBox(d, aboutZ, deg);

        // At 0.01 degree the box's bottom, near parallel to the floor, also loses the floor's wedge, which no section shows
        // (decision 3342) but the volume rules catch
        bool loose = deg > 0.001;
        RightOrLost(BooleanOperations.Cut([(KShape)shell.Shape], [(KShape)box.Shape]), want, loose);
        ModelRightOrLost(shell, box, want, loose);
    }

    // Controls over the same bowls: the tilted top kept well above the rim, so its crossings are far from the seam, and an
    // upright box whose top is the rim's plane, which leaves nothing
    [Fact]
    public void A_thin_bowl_cut_well_clear_of_its_rim_is_right_and_keeps_its_edges()
    {
        Part shell = OffsetShell(false, 2);
        // Its top 1 below the rim at z = 0, tilted 1 degree: it crosses the wall all round, far from the rim
        Part tool = Wedge(-7, 1).Translated(new Vector3D(0, -1, 0));
        var made = BooleanOperations.Cut([(KShape)shell.Shape], [(KShape)tool.Shape]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.SectionEdgeLost);
        var common = BooleanOperations.Intersect([(KShape)shell.Shape], [(KShape)tool.Shape]);
        Assert.True(common.IsSuccess, common.Error?.Message);
        Assert.Equal(shell.Volume, made.Value.Shape.Volume + common.Value.Shape.Volume, 1e-6 * shell.Volume);
    }

    // OCCT #1643's lofts, which share their first section: cut one way the cut removed nothing, and its section through the
    // middle of their sides is lost; made the other way round it's right, and its section along the shared section's edge,
    // approximated within its own tolerance, is that edge, not a lost one (decision 3342's clearance takes the section's
    // tolerance too)
    [Fact]
    public void The_lofts_cut_the_other_way_round_is_right_and_its_section_along_their_shared_edge_isnt_lost()
    {
        var (body, lip) = Kerf.Tests.Shared.BooleanIssueShapes.Lofts();

        var first = BooleanOperations.Cut([body], [lip], new BooleanOptions { CheckResult = false });
        var made = BooleanOperations.Cut([body], [lip]);

        Assert.Equal(BooleanDiagnostics.SectionEdgeLost, first.Error?.Code);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithInputsSwapped);
        Assert.Equal(1521306.6, made.Value.Shape.Volume, 0.1);
    }
}
