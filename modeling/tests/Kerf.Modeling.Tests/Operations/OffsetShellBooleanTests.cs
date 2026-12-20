// A bowl turned from a Bézier side (or an arc), shelled outwards with its top open, and a box placed on the shell's floor: the
// Booleans of the two lost the floor's slab, a common of -71 where the shell is the answer, and passed their checks (decision
// 3145). The offset carried the inside wall's surface on past its edge with its parameters moved, its edges grew to 0.83 to
// cover that, and the check's margins grew with them. Each figure here is worked out apart from Kerf: the slab under a plane
// by Pappus on the wall's section (the Bézier's offset by Gauss–Legendre, its arc join in closed form), the arc side's shell
// by Pappus on concentric arcs, the wedge under a tilted plane by integrating its depth over the floor.
using Kerf.Modeling.Tests.Examples.Build123d;
using Kerf.Healing;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;
using Meridian = Kerf.Modeling.Tests.Examples.Build123d.Independent.Meridian;
using Point2 = Kerf.Modeling.Tests.Examples.Build123d.Independent.Point2;

public class OffsetShellBooleanTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double z) => new(x, z, 0);

    // A bowl leaning out from a floor of radius 20 to a rim of 40, 60 high
    private static readonly Meridian Leaning = new(new(20, 0), new(35, 10), new(30, 40), new(40, 60));

    // The arc side's centre, in (r, z), through (20, 0), (34, 30) and (40, 60)
    private static readonly Point2 ArcCentre = new(-93, 71);

    // (at the scale given, every length times it)
    private static Part Bowl(bool arc, double scale = 1)
    {
        Point3D S(double x, double z) => P(x * scale, z * scale);
        Curve side = arc ? new Curve().Add([new ThreePointArc(S(20, 0), S(34, 30), S(40, 60))]).Value
                         : new Curve().Add([new Bezier(Leaning.Poles.Select(p => S(p.X, p.Y)))]).Value;
        Curve outline = side.Add([new Polyline(S(40, 60), S(0, 60), S(0, 0), S(20, 0))]).Value;
        return Revolve(Frame3D.XZ * FillOutline(outline).Value, Axis3D.ZAxis).Value;
    }

    // The bowl shelled d outwards, its top open (the bowl at the scale given, d as given)
    private static Part Shell(bool arc, double d, double scale = 1)
    {
        var bowl = Bowl(arc, scale);
        var top = bowl.Faces().Where(GeometryKind.Plane).OrderBy(Axis3D.ZAxis)[^1];
        var shell = Offset(bowl, d, new ModelOffsetOptions { Openings = [top] });
        Assert.True(shell.IsSuccess, shell.Error?.Message);
        return shell.Value;
    }

    // A box 100 × 100 × 62 with its bottom at z, turned first by the angle given about X
    private static Part Box62(double bottom, double turned = 0, bool aboutY = false)
    {
        Part box = new Box(100, 100, 62);
        if (turned != 0)
            box = box.Rotated(aboutY ? Axis3D.YAxis : Axis3D.XAxis, Angle.FromDegrees(turned));
        return box.Translated(new Vector3D(0, 0, bottom + 31));
    }

    // Refused loudly: the result proved wrong by the check (kerf.invalid-result), or a section edge it lost found
    // (boolean.section-edge-lost, kernel decision 3342), which comes first where both would
    private static void Refused(Diagnostic error) =>
        Assert.True(error.Code.Value is "kerf.invalid-result" or "boolean.section-edge-lost", error.ToString());

    // The largest tolerance of the shell's edges
    private static double LargestEdgeTolerance(Part part) =>
        ((Shape)part).AsShape().SubShapes<Kerf.Topology.Edge>().Max(e => Kerf.Engine.Topology.Brep.Tool.Tolerance(e));

    private static double Volume(Result<Part> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code.Value is "boolean.loose-input" or "offset.tolerance-grown" or "geometry.conversion-inexact");
        return made.Value.Solids().Any() ? RevolvedShellTests.Measured(made.Value) : 0;
    }

    /// <summary>
    /// The volume of the Bézier bowl's shell, d thick outwards, under the plane z = <paramref name="below"/> (below the side's
    /// start): π ∫ r² dz up the section's outer side, the arc join about (20, 0) from straight down to the side's normal at its
    /// start, then the side's offset curve to that height.
    /// </summary>
    internal static double ShellBelow(double d, double below)
    {
        if (below <= -d)
            return 0;
        var n0 = Leaning.Normal(0);
        double a0 = Math.Atan2(-n0.Y, -n0.X); // the outward normal, opposite the solid's side
        double aEnd = Math.Min(a0, Math.Asin(Math.Clamp(below / d, -1, 1)));
        double join = Independent.Integrate(a => (20 + d * Math.Cos(a)) * (20 + d * Math.Cos(a)) * d * Math.Cos(a), -Math.PI / 2, aEnd);
        double start = Leaning.Offset(0, -d).Y;
        double side = below > start ? Leaning.R2dZ(-d, 0, Leaning.WhereZ(-d, below)) : 0;
        return Math.PI * (join + side);
    }

    // The arc side's shell, d thick outwards: π ∫ r² dz up the outer section (floor, the join about (20, 0), the side's arc
    // about the centre at radius R + d up to z = 60) less the solid's (its arc at radius R)
    internal static double ArcShell(double d)
    {
        var (ox, oz) = (ArcCentre.X, ArcCentre.Y);
        double radius = Math.Sqrt((20 - ox) * (20 - ox) + oz * oz);
        double start = Math.Atan2(-oz, 20 - ox), end = Math.Atan2(60 - oz, 40 - ox);
        double Up(double rho, double from, double to) =>
            Independent.Integrate(t => (ox + rho * Math.Cos(t)) * (ox + rho * Math.Cos(t)) * rho * Math.Cos(t), from, to);
        double join = Independent.Integrate(a => (20 + d * Math.Cos(a)) * (20 + d * Math.Cos(a)) * d * Math.Cos(a), -Math.PI / 2, start);
        double outer = join + Up(radius + d, start, Math.Asin((60 - oz) / (radius + d)));
        return Math.PI * (outer - Up(radius, start, end));
    }

    /// <summary>
    /// The shell's volume under the bottom of the box turned <paramref name="degrees"/> about X with its bottom at z = -d: the
    /// plane z = c + y tan θ, c = −31 / cos θ + 31 − d, over the floor (z = −d out to r = 20) and the arc join, the depth's
    /// integral round each circle in closed form, ∫ max(0, a + b cos φ) dφ, and along r by Gauss–Legendre.
    /// </summary>
    internal static double WedgeUnder(double d, double degrees)
    {
        double theta = degrees * Math.PI / 180, k = Math.Tan(theta), c = -31 / Math.Cos(theta) + 31 - d;
        static double Round(double a, double b) =>
            a >= b ? 2 * Math.PI * a : a <= -b ? 0 : 2 * (a * Math.Acos(-a / b) + Math.Sqrt(b * b - a * a));
        var n0 = Leaning.Normal(0);
        double reach = 20 + d * (-n0.X); // where the join meets the side's offset, which lies above the plane
        Assert.True(Leaning.Offset(0, -d).Y > c + k * reach, "the plane reaches the side's offset: the integral would miss it");
        double Floor(double r) => r <= 20 ? -d : -Math.Sqrt(Math.Max(0, d * d - (r - 20) * (r - 20)));
        return Independent.Integrate(r => r * Round(c - Floor(r), k * r), 0, 20, 256)
               + Independent.Integrate(r => r * Round(c - Floor(r), k * r), 20, reach, 256);
    }

    // The independent figures, against the Python integrations worked out with the case (slab.py, arcvol.py, wedge.py)
    [Fact]
    public void The_independent_figures_are_those_worked_out_apart()
    {
        Assert.Equal(7126.2306 - 7124.9713, ShellBelow(0.5, -0.499), 2e-4);
        Assert.Equal(7126.2306 - 6997.9831, ShellBelow(0.5, -0.4), 2e-4);
        Assert.Equal(0, ShellBelow(0.5, -0.5), 12);
        Assert.Equal(7206.0720, ArcShell(0.5), 2e-4);
        Assert.Equal(0.93536, WedgeUnder(0.5, 0.01), 2e-5);
    }

    // The box's bottom at push - 62 above the floor's bottom, from 0.5 below it to 0.1 above it (62 puts it on the floor). Each
    // Boolean is held to the shell's volume and the slab under the box, within 5e-3: the shell's own volume, past its rim, is
    // Kerf's (its wall carried on to the opening's plane), and where the box's bottom grazes the join 1e-3 above the floor the
    // common and the cut add up to the shell only to 2.3e-3
    [Theory]
    [InlineData(61.5)]
    [InlineData(61.9)]
    [InlineData(61.999)]
    [InlineData(62)]
    [InlineData(62.001)]
    [InlineData(62.1)]
    public void A_box_on_the_floor_of_a_shelled_Bezier_bowl_keeps_the_floor(double push)
    {
        const double d = 0.5;
        var shell = Shell(arc: false, d);
        double whole = RevolvedShellTests.Measured(shell), bottom = -d - 62 + push;
        var box = Box62(bottom);
        double under = ShellBelow(d, bottom), boxVolume = 100 * 100 * 62;
        double common = Volume(shell.Intersect(box)), cut = Volume(shell.Subtract(box)), rest = Volume(box.Subtract(shell)), fused = Volume(shell.Add(box));
        output.WriteLine($"push {push}: shell {whole:F4}, under the box {under:F4}; common {common:F4}, shell - box {cut:F4}, box - shell {rest:F4}, fuse {fused:F4}");
        Assert.Equal(whole - under, common, 5e-3);
        Assert.Equal(under, cut, 5e-3);
        Assert.Equal(boxVolume - whole + under, rest, 5e-3);
        Assert.Equal(boxVolume + under, fused, 5e-3);
    }

    // The shell's edges are as tight as asked (1e-4): they were 0.83, from the wall carried on with its parameters moved
    [Theory]
    [InlineData(false, 0.5)]
    [InlineData(false, 0.1)]
    [InlineData(false, 2)]
    [InlineData(true, 0.5)]
    public void The_shells_edges_keep_the_tolerance_asked(bool arc, double d)
    {
        double largest = LargestEdgeTolerance(Shell(arc, d));
        output.WriteLine($"{(arc ? "arc" : "Bezier")} {d}: largest edge tolerance {largest:G3}");
        Assert.True(largest <= 1.01e-4, $"the shell's edges are {largest:G3} loose");
    }

    // Thin and thick, and the arc side: the box on the floor holds the whole shell, nothing of it outside (thickness 0.1 made
    // nothing, a success, and 2 a common 298 short)
    [Theory]
    [InlineData(false, 0.1)]
    [InlineData(false, 2)]
    [InlineData(true, 0.5)]
    public void A_box_holding_the_shell_has_all_of_it_in_common(bool arc, double d)
    {
        var shell = Shell(arc, d);
        double whole = RevolvedShellTests.Measured(shell);
        var box = Box62(-d);
        double common = Volume(shell.Intersect(box)), cut = Volume(shell.Subtract(box));
        output.WriteLine($"{(arc ? "arc" : "Bezier")} {d}: shell {whole:F4}, common {common:F4}, shell - box {cut:F4}");
        Assert.Equal(whole, common, 2e-3);
        Assert.Equal(0, cut, 2e-3);
        if (arc)
        {
            Assert.Equal(ArcShell(d), whole, 2e-3);
            Assert.Equal(ArcShell(d), common, 2e-3);
        }
    }

    // The box turned 0.01° about Y, its bottom through the floor's: the wedge of the floor under it, worked out apart
    [Fact]
    public void A_box_turned_a_hundredth_of_a_degree_cuts_the_wedge_under_it()
    {
        const double d = 0.5;
        var shell = Shell(arc: false, d);
        double whole = RevolvedShellTests.Measured(shell), wedge = WedgeUnder(d, 0.01);
        var box = Box62(-d, turned: 0.01, aboutY: true);
        double common = Volume(shell.Intersect(box)), cut = Volume(shell.Subtract(box));
        output.WriteLine($"shell {whole:F4}, wedge {wedge:F5}; common {common:F4}, shell - box {cut:F4}");
        Assert.Equal(wedge, cut, 2e-3);
        Assert.Equal(whole - wedge, common, 2e-3);
    }

    // Turned about X instead, the cut makes nothing where the wedge is, and the check proves it wrong: each Boolean is right or
    // refused, never wrong unsaid
    [Fact]
    public void A_box_turned_a_hundredth_of_a_degree_about_X_is_right_or_refused()
    {
        const double d = 0.5;
        var shell = Shell(arc: false, d);
        double whole = RevolvedShellTests.Measured(shell), wedge = WedgeUnder(d, 0.01);
        var box = Box62(-d, turned: 0.01);
        foreach (var (what, made, expected) in new[] { ("common", shell.Intersect(box), whole - wedge), ("shell - box", shell.Subtract(box), wedge) })
        {
            output.WriteLine($"{what}: {(made.IsSuccess ? $"{(made.Value.Solids().Any() ? RevolvedShellTests.Measured(made.Value) : 0):F4}" : made.Error!.ToString())}");
            if (made.IsSuccess)
                Assert.Equal(expected, made.Value.Solids().Any() ? RevolvedShellTests.Measured(made.Value) : 0, 2e-3);
            else
                Refused(made.Error!);
        }
    }

    // ---- What review 1 found the check passing (decision 3148) ----

    // The shell 2 thick less a box whose top is 1e-5 below the rim: the ring left between them is thinner than the shell's
    // tolerance, and the cut made a solid of -0.0316, a success with no warning. A solid inside out is never right: refused
    [Fact]
    public void A_cut_leaving_a_ring_thinner_than_the_tolerance_is_never_inside_out()
    {
        const double d = 2;
        var shell = Shell(arc: false, d);
        var made = shell.Subtract(Box62(-d - 1e-5));
        output.WriteLine(made.IsSuccess ? $"shell - box {made.Value.Volume:G6}" : made.Error!.ToString());
        if (made.IsSuccess)
            Assert.True(made.Value.Volume >= 0 && made.Value.Solids().All(s => s.Volume >= 0), $"a solid of the result is inside out: {made.Value.Volume:G6}");
        else
            Refused(made.Error!);
    }

    // The bowl at a thousandth of its size, shelled 2 thousandths: its tolerance (1e-4 of a part 0.08 across) is loose beside
    // it, and a box from 1e-6 to 5e-5 above its floor's underside had an empty common, a success said only by
    // boolean.loose-input and boolean.empty-result, where 2.95e-5 is right. The check now asks it at a sound input's depth
    [Theory]
    [InlineData(0.001)]
    [InlineData(0.01)]
    [InlineData(0.05)]
    public void A_box_on_the_floor_of_a_small_loose_shell_has_its_common_right_or_refused(double above)
    {
        const double s = 1e-3, d = 2;
        var shell = Shell(arc: false, d * s, s);
        Part box = new Box(100 * s, 100 * s, 62 * s);
        box = box.Translated(new Vector3D(0, 0, (-d + above + 31) * s));
        double right = (RevolvedShellTests.Measured(shell) / (s * s * s) - ShellBelow(d, -d + above)) * s * s * s;
        var made = box.Intersect(shell);
        output.WriteLine(made.IsSuccess ? $"common {made.Value.Volume:G6} (right {right:G6})" : made.Error!.ToString());
        if (made.IsSuccess)
            Assert.Equal(right, made.Value.Solids().Any() ? RevolvedShellTests.Measured(made.Value) : 0, right * 1e-3);
        else
            Refused(made.Error!);
    }

    // ---- The tolerance census's other offsets loose at the same site (MakeOffset.UpdateTolerance) ----

    // The largest tolerance of a result's edges (not degenerate) and vertices, as offset.tolerance-grown measures it
    private static double Largest(Part part)
    {
        var shape = ((Shape)part).AsShape();
        return Math.Max(shape.SubShapes<Kerf.Topology.Edge>().Where(e => !Kerf.Engine.Topology.Brep.Tool.Degenerated(e)).Select(e => Kerf.Engine.Topology.Brep.Tool.Tolerance(e)).DefaultIfEmpty(0).Max(),
                        shape.SubShapes<Kerf.Topology.Vertex>().Select(v => Kerf.Engine.Topology.Brep.Tool.Tolerance(v)).DefaultIfEmpty(0).Max());
    }

    // A result still loose past a hundred times the 1e-4 asked says so, its value the tolerance (decision 3146)
    private static void SaysItsLoose(Result<Part> made, double near)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        double largest = Largest(made.Value);
        Assert.Equal(near, largest, 0.01);
        var grown = Assert.Single(made.Diagnostics, d => d.Code.Value == "offset.tolerance-grown");
        Assert.True(grown.TryGetValue("largest", out double said));
        Assert.Equal(largest, said, 1e-12);
    }

    // A cylinder shelled 2 inwards with its top and side open: the 2 mm disc, right (π 10² 2), but two pieces of its seam 10.5
    // loose, as they were before the fix (they aren't from a surface carried on): said
    [Fact]
    public void A_cylinder_shelled_with_its_top_and_side_open_is_right_and_says_its_seam_is_loose()
    {
        var cylinder = new Cylinder(10, 20);
        var top = cylinder.Faces().Where(GeometryKind.Plane).OrderBy(Axis3D.ZAxis)[^1];
        var side = cylinder.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        var made = Offset(cylinder, -2, new ModelOffsetOptions { Openings = [top, side] });
        SaysItsLoose(made, 10.5);
        Assert.Equal(Math.PI * 100 * 2, made.Value.Volume, 1e-9);
    }

    // That disc, its seam 10.5 loose, and a box over half of it (x > 0), a quarter, or past x = 3: the common was empty, a
    // success said only by boolean.loose-input, where 314.16 (the half) is right; the cuts were refused. Now each common is right
    // or refused: an empty common is asked for points of the inputs' faces inside both, and, of loose inputs, at a sound
    // input's depth
    [Theory]
    [InlineData(25, 0)]
    [InlineData(25, 25)]
    [InlineData(28, 0)]
    public void The_shelled_cylinders_disc_has_its_common_with_a_box_right_or_refused(double x, double y)
    {
        var cylinder = new Cylinder(10, 20);
        var top = cylinder.Faces().Where(GeometryKind.Plane).OrderBy(Axis3D.ZAxis)[^1];
        var side = cylinder.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        var disc = Offset(cylinder, -2, new ModelOffsetOptions { Openings = [top, side] }).Value;
        // 2 thick: half the disc, a quarter, or the segment past x = 3
        double right = x == 28 ? 2 * (100 * Math.Acos(0.3) - 3 * Math.Sqrt(91)) : y == 0 ? 100 * Math.PI : 50 * Math.PI;
        var made = disc.Intersect(new Box(50, 50, 50).Translated(new Vector3D(x, y, 0)));
        output.WriteLine(made.IsSuccess ? $"common {made.Value.Volume:G9} (right {right:G9})" : made.Error!.ToString());
        if (made.IsSuccess)
            Assert.Equal(right, made.Value.Solids().Any() ? made.Value.Volume : 0, right * 1e-6);
        else
            Refused(made.Error!);
    }

    // A rounded L offset 2 outwards: right (the L's offset prism, V = 10 A(2) + 2 ∫ A(√(4 − s²)) ds with A(ρ) its section's
    // offset area, 300 + 80ρ + (5π/4 − 1)ρ², and the fillet's (1 − π/4)(1 − ρ)² more where ρ < 1), a vertex 2.05 loose: said
    [Fact]
    public void A_rounded_L_offset_outwards_is_right_and_says_its_vertex_is_loose()
    {
        Part l = new Box(20, 10, 10, align: Align.Minimum) + new Box(10, 20, 10, align: Align.Minimum);
        var inner = l.Edges().Where(e => Math.Abs(e.Center().X - 10) < 1e-6 && Math.Abs(e.Center().Y - 10) < 1e-6).ToList();
        var made = Offset(Fillet(l, inner, 1).Value, 2);
        SaysItsLoose(made, 2.05);
        double A(double r) => 300 + 80 * r + (5 * Math.PI / 4 - 1) * r * r + (r < 1 ? (1 - Math.PI / 4) * (1 - r) * (1 - r) : 0);
        const int N = 20000;
        double integral = 0;
        for (int i = 0; i < N; i++)
        {
            // the midpoint rule over s = 2 sin θ, θ from 0 to π/2 (ds = 2 cos θ dθ), smooth where A's piece changes
            double theta = (i + 0.5) * Math.PI / 2 / N;
            integral += A(2 * Math.Cos(theta)) * 2 * Math.Cos(theta) * Math.PI / 2 / N;
        }
        output.WriteLine($"volume {made.Value.Volume:F6}, independent {10 * A(2) + 2 * integral:F6}");
        Assert.Equal(10 * A(2) + 2 * integral, made.Value.Volume, 1e-4);
    }

    // A rounded taper offset whole: the kernel fails at each round's apex (decision 2925), loudly; its intermediate shell was
    // 1.79 loose. Where it ever builds, it is tight or says it isn't
    [Theory]
    [InlineData(0.3, JoinKind.Arc)]
    [InlineData(0.3, JoinKind.Intersection)]
    [InlineData(-0.3, JoinKind.Arc)]
    [InlineData(-0.3, JoinKind.Intersection)]
    public void A_rounded_taper_offset_whole_is_tight_says_its_loose_or_fails(double thickness, JoinKind kind)
    {
        var square = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], closed: true).Value).Value;
        var part = Extrude([square], 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-10), TaperCorners = TaperCorners.Rounded }).Value;
        var made = Offset(part, thickness, new ModelOffsetOptions { Join = kind });
        if (!made.IsSuccess)
        {
            Refused(made.Error!);
            return;
        }
        Assert.True(Largest(made.Value) <= 1e-2 || made.Diagnostics.Any(d => d.Code.Value == "offset.tolerance-grown"));
    }

    /// <summary>
    /// The shell d thick outwards inside the box 100 × 100 × 62 centred on the origin, the bowl turned about Y (Swarf's request
    /// 75): every slice y = const from the floor's bottom to the box's top face y = 50, the annulus between the outer and inner
    /// walls clipped to |z| ≤ 31, π r² or 2 (c √(r² − c²) + r² asin(c / r)) for a disc of radius r over c, the inner disc from
    /// y = 0 up, integrated along y by Gauss–Legendre in pieces cut where a wall's radius passes 31.
    /// </summary>
    internal static double ShellInCentredBox(double d)
    {
        const double c = 31, top = 50;
        static double Clipped(double r) => r <= c ? Math.PI * r * r : 2 * (c * Math.Sqrt(r * r - c * c) + r * r * Math.Asin(c / r));
        double joinTop = Leaning.Offset(0, -d).Y;
        double Outer(double y) => y <= joinTop ? 20 + Math.Sqrt(Math.Max(0, d * d - y * y)) : Leaning.Offset(Leaning.WhereZ(-d, y), -d).X;
        double Inner(double y) => y <= 0 ? 0 : Leaning.At(Leaning.WhereZ(0, y)).X;
        // Where a wall passes r = 31, by bisection on y (each wall's radius rises there)
        static double Cross(Func<double, double> r, double lo, double hi)
        {
            for (int i = 0; i < 200; i++)
            {
                double mid = (lo + hi) / 2;
                (lo, hi) = r(mid) < c ? (mid, hi) : (lo, mid);
            }
            return (lo + hi) / 2;
        }
        double[] cuts = [.. new[] { -d, joinTop, 0, Cross(Outer, joinTop, top), Cross(Inner, 0, top), top }.Order()];
        double sum = 0;
        for (int i = 0; i + 1 < cuts.Length; i++)
            sum += Independent.Integrate(y => Clipped(Outer(y)) - (y <= 0 ? 0 : Clipped(Inner(y))), cuts[i], cuts[i + 1], 256);
        return sum;
    }

    // Swarf's request 75: the shell 0.5 outwards, the bowl turned about Y, intersected with a box 100 × 100 × 62 centred on the
    // origin. It was made again for 4 gaps and left 2, each 1.03e-7 at a vertex of tolerance 1.01e-5 on the outer wall's seam,
    // and said exact 0, its volume right. Kerf now vouches for it: the 2 gaps said within tolerance (kernel decision 3365);
    // and the volume is the one worked out apart
    [Fact]
    public void A_box_across_the_shell_of_a_bowl_turned_about_Y_is_vouched_for()
    {
        const double d = 0.5;
        static Point3D Q(double x, double y) => new(x, y, 0);
        var outline = new Curve().Add([new Bezier(Q(20, 0), Q(35, 10), Q(30, 40), Q(40, 60)), new Polyline(Q(40, 60), Q(0, 60), Q(0, 0), Q(20, 0))]).Value;
        var bowl = Revolve(FillOutline(outline).Value, Axis3D.YAxis, Angle.FromDegrees(360)).Value;
        var top = bowl.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Y)!;
        var shell = Offset(bowl, d, new ModelOffsetOptions { Openings = [top] });
        Assert.True(shell.IsSuccess, shell.Error?.Message);
        var made = shell.Value.Intersect(new Box(100, 100, 62));
        Assert.True(made.IsSuccess, made.Error?.Message);
        double expected = ShellInCentredBox(d), measured = RevolvedShellTests.Measured(made.Value);
        output.WriteLine($"common {measured:F4}, worked out apart {expected:F4}; {string.Join("; ", made.Diagnostics)}");
        Assert.Equal(expected, measured, 2e-3);
        // Vouched for: no gap at all (exact), or every gap left within a tenth of its vertex's tolerance and the kept result
        // valid to the exact check (decision 3365, review 1's finding 2); so an info, not a warning (decision 3373, the
        // owner's ruling): exact 0, 2 gaps left, both within tolerance
        var said = Assert.Single(made.Diagnostics, x => x.Code.Value == "boolean.made-again-closed");
        Assert.Equal(0, said.Values.Single(v => v.Name == "exact").Value);
        Assert.Equal(2, said.Values.Single(v => v.Name == "gaps-left").Value);
        Assert.Equal(2, said.Values.Single(v => v.Name == "gaps-left-within-tolerance").Value);
        Assert.Equal(Severity.Info, said.Severity);
        Assert.Contains(said, made.Value.Warnings);
        Assert.DoesNotContain(made.Diagnostics, x => x.Severity == Severity.Warning && x.Code.Value != "boolean.made-again-closed");
        Assert.True(((Shape)made.Value).AsShape().Validate(new Kerf.Healing.ValidationOptions { Exact = true }).IsValid);
    }

    // Review 1's finding 2, placement 5 of its sweep (new Random(11)): the shell about Z less a box 100 × 100 × 62 turned
    // 54.1° about Z and moved by (2.81, 21.06, 22.53). The subtract is made again and keeps a way that leaves 2 gaps, each
    // within a tenth of its vertex's tolerance. Until kernel decision 97001 the kept result failed the exact check, because
    // the offset shell did: its top rim (a B-spline edge through (-40.56, 0, 60)) stated 1e-6 while its curve on a face ran
    // up to 1.16e-5 from it, a SameParameter fit stated from even samples. Now SameParameter states 1.22e-5 for it, the shell
    // and the kept result pass the exact check, and the subtract is vouched for, an info like the intersect (decisions 3365,
    // 3373). The not-vouched branch stays covered by BooleanVolumeTests (the first result standing with its gaps). The
    // volumes are pinned by the shell's: the two pieces make it up
    [Fact]
    public void A_way_kept_with_gaps_within_tolerance_is_vouched_for_once_the_shell_states_its_edges_distance()
    {
        var shell = Shell(false, 0.5);
        var exact = new Kerf.Healing.ValidationOptions { Exact = true };
        Assert.True(((Shape)shell).AsShape().Validate(exact).IsValid);
        var rim = shell.Edges().Single(e => e.GeometryKind == GeometryKind.BSpline && e.Center().DistanceTo(new Point3D(-40.559017003651206, 0, 60)) < 1e-3);
        Assert.True(rim.Tolerance > 1.16e-5 && rim.Tolerance < 1.3e-5, $"the rim's tolerance {rim.Tolerance}");
        Part box = ((Part)new Box(100, 100, 62)).Rotated(Axis3D.ZAxis, Angle.FromDegrees(54.116753197329466))
            .Translated(new Vector3D(2.80532736927519, 21.057437356122513, 22.52579225810514));
        var outside = shell.Subtract(box);
        var inside = shell.Intersect(box);
        Assert.True(outside.IsSuccess, outside.Error?.Message);
        Assert.True(inside.IsSuccess, inside.Error?.Message);
        double whole = shell.Volume;
        Assert.Equal(whole, outside.Value.Volume + inside.Value.Volume, 1e-7 * whole);
        Assert.Equal(1287.67187, outside.Value.Volume, 1e-3);
        static int Value(Diagnostic said, string name) => (int)said.Values.Single(v => v.Name == name).Value;
        var cut = Assert.Single(outside.Diagnostics, d => d.Code.Value == "boolean.made-again-closed");
        Assert.Equal(0, Value(cut, "exact"));
        Assert.Equal(2, Value(cut, "gaps-left"));
        Assert.Equal(2, Value(cut, "gaps-left-within-tolerance"));
        Assert.Equal(Severity.Info, cut.Severity);
        Assert.True(((Shape)outside.Value).AsShape().Validate(exact).IsValid);
        var common = Assert.Single(inside.Diagnostics, d => d.Code.Value == "boolean.made-again-closed");
        Assert.True(Value(common, "gaps-left") > 0, common.ToString());
        Assert.Equal(Value(common, "gaps-left"), Value(common, "gaps-left-within-tolerance"));
        Assert.Equal(Severity.Info, common.Severity);
    }
}
