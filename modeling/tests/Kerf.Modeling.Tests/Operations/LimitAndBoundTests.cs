using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Fillets;
using Kerf.Modeling;
using OffsetOperations = Kerf.Offsets.OffsetOperations;

/// <summary>
/// The two shared names for a size a failure gives, each with one promise (Swarf's request 14, the review of decision 2905).
/// <see cref="DiagnosticValue.Limit"/>: a size a thousandth under it builds, and none beyond it can. <see cref="DiagnosticValue.Bound"/>:
/// none beyond it can, but less may still fail. Every code that carries a limit is built here just under and just over it, at
/// three sizes of part, so that a program offering "try the limit, a little less" never misleads.
/// </summary>
public class LimitAndBoundTests
{
    private const double Under = 1 - 1e-3, Over = 1 + 1e-3;

    // The value carried by the first diagnostic of the code, which must carry it
    private static double Carried<T>(Result<T> result, DiagnosticCode code, string name)
    {
        Assert.False(result.IsSuccess);
        Diagnostic d = result.Diagnostics.First(d => d.Code == code);
        Assert.True(d.TryGetValue(name, out double value), $"{d.Code} carries no {name}: {d.Message}");
        return value;
    }

    // Past one face's end, where the next face turns away, a size beyond the limit is built as if the face went on, with a warning
    // carrying the limit instead (Kerf decision 3183): either way the limit is said, and a thousandth under it builds without one
    private static void IsTheLimitOrPast<T>(Func<double, Result<T>> make, double limit)
    {
        Result<T> over = make(limit * Over);
        Diagnostic said = over.IsSuccess
            ? over.Diagnostics.First(d => d.Code == FilletDiagnostics.PastFaceEnd)
            : over.Diagnostics.First(d => d.Code == FilletDiagnostics.TooLarge);
        Assert.True(said.TryGetValue(DiagnosticValue.Limit, out double value), $"{said.Code} carries no limit: {said.Message}");
        Assert.Equal(limit, value, 9 - (int)Math.Ceiling(Math.Log10(Math.Max(limit, 1))));
        Result<T> under = make(limit * Under);
        Assert.True(under.IsSuccess, under.Error?.Message);
        Assert.DoesNotContain(under.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    // A size beyond the limit fails saying the limit; a thousandth under it builds
    private static void IsTheLimit<T>(Func<double, Result<T>> make, double limit, DiagnosticCode code)
    {
        Result<T> over = make(limit * Over);
        Assert.Equal(limit, Carried(over, code, DiagnosticValue.Limit), 9 - (int)Math.Ceiling(Math.Log10(Math.Max(limit, 1))));
        Assert.False(over.Diagnostics.First(d => d.Code == code).TryGetValue(DiagnosticValue.Bound, out _));
        Result<T> under = make(limit * Under);
        Assert.True(under.IsSuccess, under.Error?.Message);
    }

    public static TheoryData<double> Scales => [0.1, 1, 100];

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_fillet_or_chamfer_against_a_faces_width(double s)
    {
        Part cube = new Box(10 * s, 10 * s, 10 * s);
        Edge edge = cube.Edges()[0];
        // Past it a fillet goes on past both faces, with a warning that carries the limit (kernel decision 88714)
        IsTheLimitOrPast(r => Fillet(cube, [edge], r), 10 * s);
        IsTheLimit(r => Chamfer(cube, [edge], r), 10 * s, FilletDiagnostics.TooLarge);
        // Two lengths: the one on the reference face against that face's width
        Face reference = cube.Faces().First(f => f.Edges().Any(e => e.IsSame(edge)));
        IsTheLimitOrPast(r => Chamfer(cube, [edge], r, 2 * s, reference), 10 * s);
        // Every edge of a box 40 × 30 × 20: the 20-high sides, both edges of each
        Part box = new Box(40 * s, 30 * s, 20 * s);
        IsTheLimit(r => Fillet(box, box.Edges(), r), 10 * s, FilletDiagnostics.TooLarge);
    }

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_chamfer_against_an_inset_or_a_convex_arc(double s)
    {
        // A hexagonal prism's top loop closes to its centre at its apothem
        Part hex = Extrude(new RegularPolygon(5 * s, 6), 8 * s).Value;
        var top = hex.Edges().GroupBy(Axis3D.ZAxis).Last();
        IsTheLimit(r => Chamfer(hex, top, r), 5 * s * Math.Cos(Math.PI / 6), FilletDiagnostics.TooLarge);
        // A box with upright edges rounded to 1.7: the top's arcs close to a point at their radius
        Part box = new Box(40 * s, 30 * s, 30 * s);
        Part rounded = Fillet(box, box.Edges().ParallelTo(Axis3D.ZAxis), 1.7 * s).Value;
        var loop = rounded.Edges().GroupBy(Axis3D.ZAxis).Last();
        IsTheLimit(r => Chamfer(rounded, loop, r), 1.7 * s, FilletDiagnostics.TooLarge);
    }

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_face_thickened_towards_its_centre(double s)
    {
        var round = new Cylinder(5 * s, 10 * s).Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).ToList();
        IsTheLimit(t => Thicken(round, -t), 5 * s, OffsetDiagnostics.TooLarge);
        IsTheLimit(t => Thicken(new Sphere(5 * s).Faces(), -t), 5 * s, OffsetDiagnostics.TooLarge);
        var cone = new Cone(5 * s, 2 * s, 10 * s).Faces().Where(f => f.GeometryKind == GeometryKind.Cone).ToList();
        IsTheLimit(t => Thicken(cone, -t), 2 * s / Math.Cos(Math.Atan(0.3)), OffsetDiagnostics.TooLarge);
    }

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_solid_shrunk_until_two_flat_faces_meet(double s)
    {
        // Every face flat, the box convex and holding a ball of radius 10 halfway between its top and bottom: every smaller
        // distance leaves a solid, so a limit
        Part box = new Box(40 * s, 30 * s, 20 * s);
        IsTheLimit(d => Offset(box, -d), 10 * s, OffsetDiagnostics.FacesMeet);
        foreach (double d in new[] { 9.9, 9.99, 9.999 })
            Assert.True(Offset(box, -d * s).IsSuccess);
        foreach (double d in new[] { 10, 10.01, 11 })
            Assert.Equal(10 * s, Carried(Offset(box, -d * s), OffsetDiagnostics.FacesMeet, DiagnosticValue.Limit), 6);
    }

    [Fact]
    public void Flat_faces_that_meet_after_the_solid_has_gone_give_only_a_bound()
    {
        // A prism on a 30-40-50 triangle, 30 long: its ends meet at 15, but the triangle, its inradius 10, is gone at 10. Nothing
        // can pass 15, but less fails too, so 15 is only a bound: no ball of radius 15 fits halfway between the ends
        Part prism = Extrude(new Polygon(new Point3D(0, 0, 0), new Point3D(40, 0, 0), new Point3D(0, 30, 0)), 30).Value;
        Assert.True(Offset(prism, -9).IsSuccess);
        var r = Offset(prism, -15.5);
        Assert.Equal(OffsetDiagnostics.FacesMeet, r.Error!.Code);
        Assert.Equal(15, Carried(r, OffsetDiagnostics.FacesMeet, DiagnosticValue.Bound), 9);
        Assert.False(r.Error.TryGetValue(DiagnosticValue.Limit, out _));
    }

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_shell_whose_walls_meet_carries_only_a_bound(double s)
    {
        // Open at the top, the sides 30 apart meet at 15, but the check of a wall can't see a cavity of less than a ten-thousandth
        // of the volume: 14.99 fails, and 15 isn't a limit. It was kerf.invalid-result, "its volume is 23999 from 24000", naming nothing
        Part box = new Box(40 * s, 30 * s, 20 * s);
        var open = new ModelOffsetOptions { Openings = [box.Faces().OrderBy(Axis3D.ZAxis).Last()] };
        Assert.True(Offset(box, -14.9 * s, open).IsSuccess);
        foreach (double d in new[] { 14.99, 15, 15.01, 16 })
        {
            var r = Offset(box, -d * s, open);
            Assert.Equal(OffsetDiagnostics.FacesMeet, r.Error!.Code);
            Assert.Equal(15 * s, Carried(r, OffsetDiagnostics.FacesMeet, DiagnosticValue.Bound), 6);
            Assert.False(r.Error.TryGetValue(DiagnosticValue.Limit, out _));
            Assert.Equal(2, r.Error.Shapes.Length);
        }
        Assert.Contains("come within", Offset(box, -14.99 * s, open).Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_solid_with_a_curved_face_carries_a_bound_not_a_limit()
    {
        // The reviewer's plate: its top and bottom meet at 10, and the whole plate lies between them, so nothing past 10 is left;
        // but with a curved face nothing confirms 9.99 builds right (it doesn't: from 8 Kerf gives the box without its hole, a
        // fault older than this, reported apart), so a bound, not a limit
        Part plate = new Box(40, 30, 20) - Placement.Translation(0, 0, -4) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * new Cylinder(1.5, 60);
        var r = Offset(plate, -11);
        Assert.Equal(OffsetDiagnostics.FacesMeet, r.Error!.Code);
        Assert.Equal(10, Carried(r, OffsetDiagnostics.FacesMeet, DiagnosticValue.Bound), 9);
        Assert.False(r.Error.TryGetValue(DiagnosticValue.Limit, out _));
    }

    [Fact]
    public void Faces_that_meet_where_the_solid_goes_on_past_them_carry_no_size()
    {
        // An L: its thin arm's faces, 2 apart, meet at 1, but the block 20 high goes on past that, so 1 is neither a limit nor a
        // bound of the offset; the failure, if any, says only where those faces meet
        Part l = new Box(40, 20, 2, align: Align.Minimum) + new Box(20, 20, 20, align: Align.Minimum);
        var r = Offset(l, -1);
        Assert.Equal(OffsetDiagnostics.FacesMeet, r.Error!.Code);
        Assert.Empty(r.Error.Values);
        Assert.EndsWith("two faces facing each other 2 apart meet at 1.", r.Error.Message, StringComparison.Ordinal);
        // As it should not: past 1 the arm has gone and the block is left, 18 then 10 on a side
        Assert.Equal(1000, Offset(l, -5).Value.Volume, 6);
        Assert.Equal(8, Offset(l, -9).Value.Volume, 6);
    }

    [Fact]
    public void A_freeform_faces_sampled_radius_is_a_bound()
    {
        // The least radius at the points sampled: a sharper bend between them can undercut it, so less may still fail
        var arc = new Spline([.. Enumerable.Range(0, 7).Select(i => new Point3D(5 * Math.Cos(i * Math.PI / 6), 5 * Math.Sin(i * Math.PI / 6), 0))]).Edge;
        Face face = (Face)global::Kerf.Construction.Sweeps.Extrude(arc, new Vector3D(0, 0, 10)).Value.Shape;
        var centre = face.Center();
        double inwards = face.NormalAt(centre).Dot(new Vector3D(-centre.X, -centre.Y, 0)) > 0 ? 1 : -1;
        var r = Thicken(face, 6 * inwards);
        double bound = Carried(r, OffsetDiagnostics.TooLarge, DiagnosticValue.Bound);
        Assert.InRange(bound, 4, 6);
        Assert.False(r.Diagnostics.First(d => d.Code == OffsetDiagnostics.TooLarge).TryGetValue(DiagnosticValue.Limit, out _));
    }

    [Fact]
    public void A_face_moved_past_its_centre_in_a_solid_carries_no_size()
    {
        // A face that closes up can rightly go, as a rounded box's edges do offset past their radius (ThickenLimitTests), so its
        // radius is neither a limit nor a bound of the operation: only where that face turns inside out
        Part cylinder = new Cylinder(5, 10);
        var r = Offset(cylinder, -6, new ModelOffsetOptions { Openings = [cylinder.Faces().OrderBy(Axis3D.ZAxis).Last()] });
        Diagnostic d = r.Diagnostics.First(d => d.Code == OffsetDiagnostics.TooLarge);
        Assert.Empty(d.Values);
    }
}
