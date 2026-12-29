using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Lane FF review 7. B2: where the contact line is off its face, each stretch of it is split where what lies beyond it or under
/// it can change, so a stretch that is part notch, part past the face's end is judged as both (Kerf decision 3197). B1: where no
/// cut is known, a face ChFi3d deleted is asked against the result: one the round or chamfer took wholly away lies outside it
/// (3189). N1: past both faces' ends is refused as such. References commute: the operation on the plain block, less what the
/// feature removed.
/// </summary>
public class FilletChamferPieceTests
{
    private static readonly Alignment Min3 = new(Align.Minimum, Align.Minimum, Align.Minimum);
    private static readonly Alignment CenterCenterMin = new(Align.Center, Align.Center, Align.Minimum);

    private static Part BoxAt(double x, double y, double z, double l, double w, double h) => Placement.Translation(x, y, z) * new Box(l, w, h, align: Min3);

    private static Part CylinderAt(double x, double y, double z, double r, double h) => Placement.Translation(x, y, z) * new Cylinder(r, h, align: CenterCenterMin);

    private static List<Edge> AlongX(Part p, double y, double z) =>
        [.. p.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.Center().Y - y) < 1e-6 && Math.Abs(e.Center().Z - z) < 1e-6)];

    private static double SymmetricDifference(Part a, Part b) => (a - b).Volume + (b - a).Volume;

    // A block 40 x 4 x 10 with a slot x 10..30, y 1.5..2.5 through it and a 0.2 channel from it to the far side at x = 22: the top's
    // contact at y = 2 is off the top over x 10..30, over the slot (the outline comes back beyond) except at 21.9..22.1, where the
    // channel takes it past the top's end
    private static (Part Block, Part Part) TChannel()
    {
        Part block = BoxAt(0, 0, 0, 40, 4, 10);
        return (block, block - BoxAt(10, 1.5, -1, 20, 1, 12) - BoxAt(21.9, 2.4, -1, 0.2, 2.1, 12));
    }

    private static Face Top(Part part) =>
        part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 10) < 1e-6).OrderByDescending(f => f.Area).First();

    // Before, asked at the stretch's middle and quarters (x 15, 20, 25), it was taken as a notch throughout: built without the
    // warning
    [Theory]
    [InlineData(45.0)]
    [InlineData(30.0)]
    public void A_chamfer_by_an_angle_past_its_faces_end_within_a_notch_is_built_with_the_warning(double degrees)
    {
        (Part block, Part part) = TChannel();
        Face top = Top(part);
        Face blockTop = Top(block);
        var made = Chamfer(part, AlongX(part, 0, 10), 2, Angle.FromDegrees(degrees), top);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Part reference = Chamfer(block, AlongX(block, 0, 10), 2, Angle.FromDegrees(degrees), blockTop).Value - (block - part);
        Assert.True(SymmetricDifference(made.Value, reference) < 1e-6);
        Assert.True(made.Value.IsValid);
    }

    // With a V from the front face at x = 22 as well, the size there runs past both faces' ends: refused (the owner's ruling),
    // where it was built, warned only as past one
    [Fact]
    public void A_chamfer_by_an_angle_past_both_faces_ends_within_a_notch_is_refused()
    {
        (_, Part part) = TChannel();
        Part v = Placement.Translation(0, 5, 0) * (Placement.Rotation(x: Angle.FromDegrees(90))
            * Extrude(new Polygon(new Point3D(22 - 2.16, -0.5, 0), new Point3D(22 + 2.16, -0.5, 0), new Point3D(22, 8.5, 0)), 6).Value);
        Part both = part - v;
        var made = Chamfer(both, AlongX(both, 0, 10), 2, Angle.FromDegrees(45), Top(both));
        Assert.False(made.IsSuccess);
    }

    // A fin tapered in plan (3 to 1 wide) and in height (its side 3 to 1 high): at 2.5 past both faces' ends for x > 10. Refused
    // with that reason in 0.12.0; the round is now built as if both faces went on, warned so (Kerf decision 3607; the kernel's
    // FilletPastBothTests hold it to the section, 123.193)
    [Fact]
    public void Past_both_faces_ends_is_built_with_the_warning()
    {
        Part plan = Extrude(new Polygon(new Point3D(0, 0, 0), new Point3D(40, 0, 0), new Point3D(40, 1, 0), new Point3D(0, 3, 0)), 10).Value;
        Part elevation = Placement.Translation(0, 5, 0) * (Placement.Rotation(x: Angle.FromDegrees(90))
            * Extrude(new Polygon(new Point3D(0, 7, 0), new Point3D(40, 9, 0), new Point3D(40, 10, 0), new Point3D(0, 10, 0)), 10).Value);
        Part fin = plan & elevation;
        var made = Fillet(fin, AlongX(fin, 0, 10), 2.5);
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : made.Error!.Message);
        Assert.True(made.Value.IsValid);
        Assert.Contains("past the ends of BOTH faces", Assert.Single(made.Diagnostics, d => d.Code == Kerf.Fillets.FilletDiagnostics.PastFaceEnd).Message);

        // The chamfer of 2.5 would take the whole section for x ≥ 35, removing the part's end: refused (Kerf decision 3609)
        var chamfered = Chamfer(fin, AlongX(fin, 0, 10), 2.5, options: new Kerf.Fillets.ChamferOptions { NarrowFaces = Kerf.Fillets.NarrowFaceChamfer.Continue });
        Assert.False(chamfered.IsSuccess);
        Assert.Contains("removing the part's end", chamfered.Error!.Message);

        // And by default as the faces are too narrow for it (89624)
        Assert.Contains("runs out from", Chamfer(fin, AlongX(fin, 0, 10), 2.5).Error!.Message);
    }

    // A shallow dimple, r 0.3 and 0.3 deep, wholly inside what the round or chamfer takes away: ChFi3d deletes its faces, and where
    // no cut is known (a circle, a loop, a throat chamfer, a variable radius) they lie outside the result: built, as before round 9
    public static TheoryData<string> Dimples => ["rim C2", "loop R2", "loop C2", "all R2", "throat C2"];

    [Theory]
    [MemberData(nameof(Dimples))]
    public void A_dimple_wholly_inside_the_round_or_chamfer_is_taken_away(string which)
    {
        Part cylinder = CylinderAt(0, 0, 0, 10, 10);
        Part box = BoxAt(0, 0, 0, 40, 10, 10);
        Part dimpled = which == "rim C2" ? cylinder - CylinderAt(9.6, 0, 9.7, 0.3, 1) : box - CylinderAt(20, 0.6, 9.7, 0.3, 1);
        Part plain = which == "rim C2" ? cylinder : box;
        List<Edge> Edges(Part p) => which switch
        {
            "rim C2" => [.. p.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0).Z - 10) < 1e-6 && e.Length > 50)],
            "loop R2" or "loop C2" => [.. p.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.Center().Z - 10) < 1e-6 && e.Length > 9.99)],
            "all R2" => [.. p.Edges().Where(e => e.GeometryKind == GeometryKind.Line && e.Length > 9.99)],
            _ => AlongX(p, 0, 10),
        };
        var throat = new ChamferOptions { Mode = ChamferMode.ConstantThroat };
        Result<Part> Make(Part p) => which switch
        {
            "loop R2" or "all R2" => Fillet(p, Edges(p), 2),
            "throat C2" => Chamfer(p, Edges(p), 2, throat),
            _ => Chamfer(p, Edges(p), 2),
        };
        var made = Make(dimpled);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(SymmetricDifference(made.Value, Make(plain).Value) < 1e-6);
        Assert.True(made.Value.IsValid);
    }

    // The same with a radius running 2 to 3 along the edge
    [Fact]
    public void A_dimple_wholly_inside_a_variable_round_is_taken_away()
    {
        Part box = BoxAt(0, 0, 0, 40, 10, 10);
        Part dimpled = box - CylinderAt(20, 0.6, 9.7, 0.3, 1);
        Result<Part> Make(Part p)
        {
            var made = FilletOperations.Fillet(p.Shape, AlongX(p, 0, 10).Select(e => new EdgeFillet((Kerf.Topology.Edge)e, 2, 3)));
            return made.IsSuccess ? Result<Part>.Success(new Part(made.Value.Shape)) : Result<Part>.Failure(made.Diagnostics);
        }
        var made = Make(dimpled);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(SymmetricDifference(made.Value, Make(box).Value) < 1e-6);
    }

    // Lane FF review 8, B1: the dimple turned 45° about its axis, so no vertex, edge middle or grid point of its faces lies toward +y.
    // From y 0.65 its floor's corner pokes past the round (to y 0.946 at z 9.7), and a remnant of it must stay; round 10 asked points
    // and built the plain round (3.6e-4 short at 0.72), silent. Asked as a whole face against the result, it was lost and refused; since
    // decision 86101 the remnant is cut from the round of the box without it. Wholly inside (0.64) it's the plain round, at either turn
    [Theory]
    [InlineData(0.64, 0.0)]
    [InlineData(0.64, 45.0)]
    [InlineData(0.65, 45.0)]
    [InlineData(0.68, 45.0)]
    [InlineData(0.72, 45.0)]
    public void A_dimple_partly_outside_the_round_on_a_loop_is_cut_wherever_its_seam_is(double y, double degrees)
    {
        Part box = BoxAt(0, 0, 0, 40, 10, 10);
        List<Edge> Loop(Part p) => [.. p.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.Center().Z - 10) < 1e-6 && e.Length > 9.99)];
        Part pocket = Placement.Translation(20, y, 9.7) * (Placement.Rotation(z: Angle.FromDegrees(degrees)) * new Cylinder(0.3, 1, align: CenterCenterMin));
        Part dimpled = box - pocket;
        var made = Fillet(dimpled, Loop(dimpled), 2);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(SymmetricDifference(made.Value, Fillet(box, Loop(box), 2).Value - pocket) < 1e-7);
    }

    // Lane FF review 9, B1: a turning of an outline edge along the corner's edge exactly where its slope is zero at a knot or a
    // sample was lost in round 11 (round 10 found it): a C2 cubic symmetric about its middle knot, and a NURBS semicircle (its extreme
    // on a knot, on one of the 64 samples) at two knot layouts. Each turning found by dense sampling of the edge has to be among
    // Turnings' places (more places are only more splits)
    public static TheoryData<string> KnotTurnings => ["cubic", "semicircle 0..2", "semicircle 0..3"];

    [Theory]
    [MemberData(nameof(KnotTurnings))]
    public void A_turning_exactly_at_a_knot_is_a_split(string which)
    {
        double w = Math.Sqrt(2) / 2;
        (Point3D[] poles, double[] knots, int degree, double[]? weights) = which switch
        {
            "cubic" => (new[] { new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(20, 0, 0), new Point3D(22, 1, 0), new Point3D(20, 2, 0),
                                new Point3D(10, 2, 0), new Point3D(0, 2, 0) }, new double[] { 0, 0, 0, 0, 1, 2, 3, 4, 4, 4, 4 }, 3, (double[]?)null),
            "semicircle 0..2" => (Semicircle(), new double[] { 0, 0, 0, 1, 1, 2, 2, 2 }, 2, new[] { 1, w, 1, w, 1 }),
            _ => (Semicircle(), new double[] { 0, 0, 0, 1.5, 1.5, 3, 3, 3 }, 2, new[] { 1, w, 1, w, 1 }),
        };
        var spline = new BSpline(poles, knots, degree, weights);
        Edge edge = spline.Edges().First();
        var outline = FillOutline(spline.Edges().Concat(new Line(poles[^1], poles[0]).Edges()));
        Assert.True(outline.IsSuccess);
        Face face = outline.Value.Faces().First();
        var method = typeof(FilletOperations).Assembly.GetType("Kerf.Fillets.FilletLimits")!
            .GetMethod("Turnings", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static)!;
        var places = (List<double>)method.Invoke(null, [face, new Point3D(0, 0, 0), new Direction3D(1, 0, 0)])!;
        List<double> wanted = Dense(edge);
        Assert.NotEmpty(wanted);
        foreach (double x in wanted)
        {
            Assert.Contains(places, p => Math.Abs(p - x) < 1e-4);
        }

        static Point3D[] Semicircle() =>
            [new Point3D(0, -1, 0), new Point3D(1, -1, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0), new Point3D(0, 1, 0)];
    }

    // Where x turns along the edge, from 50,000 steps
    private static List<double> Dense(Edge edge, int count = 50000)
    {
        var turnings = new List<double>();
        double before = edge.PositionAt(0).X;
        int previous = 0;
        for (int i = 1; i <= count; i++)
        {
            double x = edge.PositionAt((double)i / count).X;
            int sign = Math.Sign(Math.Round((x - before) * 1e14));
            if (sign != 0)
            {
                if (previous != 0 && sign != previous)
                {
                    turnings.Add(before);
                }
                previous = sign;
            }
            before = x;
        }
        return turnings;
    }
}
