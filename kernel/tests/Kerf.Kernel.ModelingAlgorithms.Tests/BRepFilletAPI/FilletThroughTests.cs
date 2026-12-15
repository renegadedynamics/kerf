// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Rounds and chamfers on straight edges that run into the rest of the part (lane FF; decisions 90601 to 90605): through a
/// thin wall into the space behind it, and over a hole in a face beside the edge. Both were built by ChFi3d, valid and wrong,
/// without a word. Every answer here is held to a section integral worked out apart from Kerf.
/// </summary>
public class FilletThroughTests
{
    // A box 104 x 64 x 42 at (-52, -32, 0) hollowed to walls (and a top) t thick, the cavity open at the bottom
    private static Shape Shell(double t) =>
        Solid.Box(new Point3D(-52, -32, 0), new Point3D(52, 32, 42)).Value.Shape
             .Cut(Solid.Box(new Point3D(-52 + t, -32 + t, -1), new Point3D(52 - t, 32 - t, 42 - t)).Value.Shape).Value.Shape;

    // A block 40 x 20 x 10 with a through hole of radius rh at (cx, cy)
    private static Shape Holed(double rh, double cx, double cy) =>
        Solid.Box(new Point3D(0, 0, 0), new Point3D(40, 20, 10)).Value.Shape
             .Cut(Solid.Cylinder(rh, 12, new Frame3D(new Point3D(cx, cy, -1), Direction3D.UnitZ)).Value.Shape).Value.Shape;

    private static Edge[] AlongX(Shape shape, double y, double z) =>
        [.. shape.AllEdges().Where(e => e.AllVertices() is { Length: 2 } v && v.All(p => Math.Abs(p.Point.Y - y) < 1e-9 && Math.Abs(p.Point.Z - z) < 1e-9))];

    // The area under ∫ sqrt(r² − s²) ds
    private static double F(double s, double r) => (s * Math.Sqrt(Math.Max(0, r * r - s * s)) + r * r * Math.Asin(Math.Clamp(s / r, -1, 1))) / 2;

    // The part of a right-angled corner's round region (between the edge, its contacts and the arc of r) deeper than t from both faces
    private static double RoundBeyond(double r, double t)
    {
        double s = Math.Sqrt(Math.Max(0, r * r - (r - t) * (r - t)));
        return r - t <= s ? 0 : (r - t) * (r - t - s) - (F(r - t, r) - F(s, r));
    }

    private static double ShellVolume(double t) => 104.0 * 64 * 42 - (104 - 2 * t) * (64 - 2 * t) * (42 - t);

    // The shell with its outer top edge at y = 32 rounded r: the corner's region along 104, less what of it lies in the cavity along 104 − 2t
    private static double ShellRounded(double t, double r) => ShellVolume(t) - 104 * (1 - Math.PI / 4) * r * r + (104 - 2 * t) * RoundBeyond(r, t);

    private static double ShellChamfered(double t, double d) =>
        ShellVolume(t) - 104 * d * d / 2 + (d > 2 * t ? (104 - 2 * t) * (d - 2 * t) * (d - 2 * t) / 2 : 0);

    // The block with its top edge at y = 20 rounded r (or chamfered r), the hole cutting through it: the corner's region along
    // 40, less what of it the hole had already taken, by strips across the section
    private static double HoledRounded(double r, double rh, double cx, double cy, bool chamfer = false)
    {
        const int n = 200_000;
        double overlap = 0, h = r / n;
        for (int i = 0; i < n; i++)
        {
            double u = (i + 0.5) * h, dy = 20 - u - cy;
            if (Math.Abs(dy) >= rh)
            {
                continue;
            }
            double deep = chamfer ? r - u : r - Math.Sqrt(r * r - (r - u) * (r - u));
            double half = Math.Sqrt(rh * rh - dy * dy);
            overlap += Math.Max(0, Math.Min(40, cx + half) - Math.Max(0, cx - half)) * deep * h;
        }
        return 8000 - Math.PI * rh * rh * 10 - 40 * (chamfer ? r * r / 2 : (1 - Math.PI / 4) * r * r) + overlap;
    }

    private static bool Warns(Result<ShapeWithHistory<Shape>> made, DiagnosticCode code) => made.Diagnostics.Any(d => d.Code == code && d.Severity == Severity.Warning);

    [Theory]
    [InlineData(2.0, 7.0)]      // SolidCore's fixture 1668 round_7: ChFi3d's was 0.507 low, its face through the cavity
    [InlineData(2.0, 6.838)]    // just past the limit 4 + 2√2
    [InlineData(2.0, 9.0)]
    [InlineData(1.0, 3.424)]
    [InlineData(1.0, 7.0)]      // ChFi3d's was 244 low
    [InlineData(3.0, 10.253)]
    public void A_round_wider_than_the_wall_cuts_through_it_and_says_so(double t, double r)
    {
        Shape shell = Shell(t);
        Result<ShapeWithHistory<Shape>> made = shell.Fillet(AlongX(shell, 32, 42), r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Analyzer(made.Value.Shape).IsValid());
        Assert.Equal(ShellRounded(t, r), made.Value.Shape.IntegrateVolume().Value, 1e-5);
        Assert.True(Warns(made, FilletDiagnostics.ThroughWall));
    }

    [Theory]
    [InlineData(2.0, 6.818)]    // SolidCore's own "largest that fits", 0.0104 under the limit 6.8284
    [InlineData(1.0, 3.404)]
    [InlineData(3.0, 10.233)]
    [InlineData(3.0, 7.0)]
    public void A_round_just_under_the_limit_keeps_the_wall(double t, double r)
    {
        Assert.True(r < (2 + Math.Sqrt(2)) * t);
        Shape shell = Shell(t);
        Result<ShapeWithHistory<Shape>> made = shell.Fillet(AlongX(shell, 32, 42), r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(ShellRounded(t, r), made.Value.Shape.IntegrateVolume().Value, 1e-5);
        Assert.Equal(ShellVolume(t) - 104 * (1 - Math.PI / 4) * r * r, made.Value.Shape.IntegrateVolume().Value, 1e-5);
        Assert.False(Warns(made, FilletDiagnostics.ThroughWall));
    }

    [Theory]
    [InlineData(2.0, 4.5)]      // ChFi3d's was 12.5 low
    [InlineData(2.0, 7.0)]      // 450 low
    [InlineData(1.0, 2.5)]
    [InlineData(3.0, 6.5)]
    public void A_chamfer_wider_than_the_wall_cuts_through_it_too(double t, double d)
    {
        Shape shell = Shell(t);
        Result<ShapeWithHistory<Shape>> made = shell.Chamfer(AlongX(shell, 32, 42), d);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(ShellChamfered(t, d), made.Value.Shape.IntegrateVolume().Value, 1e-5);
        Assert.True(Warns(made, FilletDiagnostics.ThroughWall));
    }

    [Fact]
    public void A_chamfer_under_twice_the_wall_is_ChFi3ds_as_before()
    {
        Shape shell = Shell(2);
        Result<ShapeWithHistory<Shape>> made = shell.Chamfer(AlongX(shell, 32, 42), 3.99);
        Assert.Equal(ShellChamfered(2, 3.99), made.Value.Shape.IntegrateVolume().Value, 1e-5);
        Assert.False(Warns(made, FilletDiagnostics.ThroughWall));
    }

    [Theory]
    [InlineData(3.0, 20.0, 14.5, 4.0)]   // SolidCore's fixture 324 round_4_over_hole: ChFi3d's was 2.237 high, a patch on the hole's rim
    [InlineData(3.0, 20.0, 14.5, 3.0)]   // 0.193 high
    [InlineData(2.0, 10.0, 15.0, 4.0)]   // 0.761 high
    [InlineData(1.0, 30.0, 17.5, 2.0)]   // 0.095 high
    [InlineData(3.0, 20.0, 13.0, 4.0)]   // the hole just touches the contact: ChFi3d's own, right
    [InlineData(3.0, 20.0, 14.5, 2.4)]   // the contact clear of the hole
    public void A_round_over_a_hole_is_the_round_the_hole_cuts_through(double rh, double cx, double cy, double r)
    {
        Shape holed = Holed(rh, cx, cy);
        Result<ShapeWithHistory<Shape>> made = holed.Fillet(AlongX(holed, 20, 10), r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Analyzer(made.Value.Shape).IsValid());
        Assert.Equal(HoledRounded(r, rh, cx, cy), made.Value.Shape.IntegrateVolume().Value, 1e-5);

        // And every face it has is a plane or a cylinder: no patch on the rim
        Assert.All(made.Value.Shape.AllFaces(), f => Assert.True(new FaceSurfaceAdaptor(f).GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder));
    }

    [Fact]
    public void A_chamfer_over_a_hole_still_fails_loudly_or_is_right()
    {
        // ChFi3d fails these, as before; where one builds it has to be right
        foreach ((double rh, double cx, double cy, double d) in new[] { (3.0, 20.0, 14.5, 4.0), (3.0, 20.0, 14.5, 2.4), (2.0, 10.0, 15.0, 4.0) })
        {
            Shape holed = Holed(rh, cx, cy);
            Result<ShapeWithHistory<Shape>> made = holed.Chamfer(AlongX(holed, 20, 10), d);
            if (made.IsSuccess)
            {
                Assert.Equal(HoledRounded(d, rh, cx, cy, chamfer: true), made.Value.Shape.IntegrateVolume().Value, 1e-5);
            }
        }
    }

    [Fact]
    public void Without_the_check_ChFi3ds_own_is_returned()
    {
        // CheckResult = false asks for what the algorithm makes: the shell's self-crossing round, as before
        Shape shell = Shell(2);
        Result<ShapeWithHistory<Shape>> made = shell.Fillet(AlongX(shell, 32, 42), 7, new FilletOptions { CheckResult = false });
        Assert.True(made.IsSuccess);
        Assert.False(Warns(made, FilletDiagnostics.ThroughWall));
        Assert.Equal(38458.389041, made.Value.Shape.IntegrateVolume().Value, 1e-5);
    }

    [Fact]
    public void A_made_face_through_another_is_caught_where_the_round_cant_be_cut()
    {
        // The whole top loop meets at corners, which the cut doesn't take: a failure naming the crossing
        Shape shell = Shell(2);
        Edge[] loop = [.. shell.AllEdges().Where(e => e.AllVertices() is { Length: 2 } v && v.All(p => Math.Abs(p.Point.Z - 42) < 1e-9)
                                                    && v.All(p => Math.Abs(Math.Abs(p.Point.Y) - 32) < 1e-9 || Math.Abs(Math.Abs(p.Point.X) - 52) < 1e-9))];
        Assert.Equal(4, loop.Length);
        Result<ShapeWithHistory<Shape>> made = shell.Fillet(loop, 7);
        Assert.True(made.IsFailure);
        Assert.Equal(FilletDiagnostics.SelfIntersecting, made.Error!.Code);
    }
}
