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
/// Lane FF round 2 (decisions 3183 to 3190): fillets and chamfers past the end of a face beside the edge, built as the round as if
/// the face went on and cut where the part is (SolidCore's overflow cases 1080, 293 and 190); chamfers whose contact meets a pin
/// joined under a face beside the edge (4055); a boss beside the edge left to ChFi3d (review 1's B1); holes and bores ChFi3d deleted
/// (S1) and a hole beside a disc's rim (S2), cut. Every volume is held to a section integral worked out apart from Kerf.
/// </summary>
public class FilletThroughRound2Tests
{
    // Told to go on past a face too narrow for it, which a chamfer is refused for otherwise (decision 89624)
    private static readonly ChamferOptions GoOn = new() { NarrowFaces = NarrowFaceChamfer.Continue };

    private static Shape Box(double x, double y, double z, double l, double w, double h) =>
        Solid.Box(new Point3D(x, y, z), new Point3D(x + l, y + w, z + h)).Value.Shape;

    private static Shape CylinderZ(double x, double y, double z, double r, double h) =>
        Solid.Cylinder(r, h, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ)).Value.Shape;

    private static Shape CylinderX(double x, double y, double z, double r, double length) =>
        Solid.Cylinder(r, length, new Frame3D(new Point3D(x, y, z), Direction3D.D.X, Direction3D.D.Y)).Value.Shape;

    private static Shape Fuse(Shape a, Shape b) => a.Fuse(b).Value.Shape;

    private static Shape Cut(Shape a, Shape b) => a.Cut(b).Value.Shape;

    // The straight edge whose two ends both pass the test
    private static Edge[] Line(Shape shape, Func<Point3D, bool> end) =>
        [.. shape.AllEdges().Where(e => e.AllVertices() is { Length: 2 } v && v.All(p => end(p.Point)))];

    private static Edge[] AlongX(Shape shape, double y, double z) => Line(shape, p => Math.Abs(p.Y - y) < 1e-9 && Math.Abs(p.Z - z) < 1e-9);

    private static Edge[] AlongY(Shape shape, double x, double z) => Line(shape, p => Math.Abs(p.X - x) < 1e-9 && Math.Abs(p.Z - z) < 1e-9);

    // The circle about the z axis of radius r at height z
    private static Edge[] Rim(Shape shape, double r, double z) =>
        [.. shape.AllEdges().Where(e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle
                                        && Math.Abs(c.Circle().Radius - r) < 1e-9 && Math.Abs(c.Circle().Origin.Z - z) < 1e-9)];

    // ∫ sqrt(r² − s²) ds
    private static double F(double s, double r) => (s * Math.Sqrt(Math.Max(0, r * r - s * s)) + r * r * Math.Asin(Math.Clamp(s / r, -1, 1))) / 2;

    // The area of a right-angled corner's round region of r over the part of the section within w of the second face (a strip w
    // wide beside the first face): ∫ from r − w to r of (r − sqrt(r² − u²)) du
    private static double RoundOver(double r, double w) => w * r - (F(r, r) - F(r - w, r));

    // A midpoint sum, fine enough for 1e-6 here
    private static double Sum(Func<double, double> f, double a, double b, int n = 400_000)
    {
        double h = (b - a) / n, s = 0;
        for (int i = 0; i < n; i++)
        {
            s += f(a + (i + 0.5) * h);
        }
        return s * h;
    }

    private static bool Warns(Result<ShapeWithHistory<Shape>> made, DiagnosticCode code) => made.Diagnostics.Any(d => d.Code == code && d.Severity == Severity.Warning);

    private static double Built(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Analyzer(made.Value.Shape).IsValid());
        Assert.Single(made.Value.Shape.AllSolids());
        return made.Value.Shape.IntegrateVolume().Value;
    }

    // A block 40 x 30 x 20 with a fin 2 wide and 10 high standing on it at x 19 to 21 (SolidCore's 293)
    private static Shape Fin() => Fuse(Box(0, 0, 0, 40, 30, 20), Box(19, 0, 20, 2, 30, 10));

    [Theory]
    [InlineData(3.0)]
    [InlineData(4.0)] // SolidCore's 293-fin R4
    public void A_fillet_past_a_fins_top_is_the_round_as_if_the_top_went_on(double r)
    {
        Shape fin = Fin();
        Result<ShapeWithHistory<Shape>> made = fin.Fillet(AlongY(fin, 21, 30), r);
        Assert.Equal(24600 - 30 * RoundOver(r, 2), Built(made), 1e-6);
        Diagnostic warned = Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.Equal(Severity.Warning, warned.Severity);
        Assert.True(warned.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(2, limit, 1e-9);
    }

    [Fact]
    public void A_chamfer_past_a_fins_top_is_the_chamfer_as_if_the_top_went_on()
    {
        // The triangle of legs 3, less the corner of legs 1 past the fin's far side
        Shape fin = Fin();
        Result<ShapeWithHistory<Shape>> made = fin.Chamfer(AlongY(fin, 21, 30), 3, GoOn);
        Assert.Equal(24600 - 30 * (4.5 - 0.5), Built(made), 1e-6);
        Assert.True(Warns(made, FilletDiagnostics.PastFaceEnd));
    }

    [Fact]
    public void Into_a_pocket_the_round_and_the_chamfer_are_cut_where_the_part_is()
    {
        // SolidCore's 1080: a block 40 x 20 x 20 with a pocket 10 x 10 x 10 at x 26 to 36, 4 from the edge at x = 40, z = 20
        Shape pocketed = Cut(Box(0, 0, 0, 40, 20, 20), Box(26, 5, 10, 10, 10, 10));
        Edge[] edge = AlongY(pocketed, 40, 20);
        // The corner along 20, less the part over the pocket (x 35 to 36, within 1 of the round's centre) along its 10
        double rounded = 15000 - 20 * (1 - Math.PI / 4) * 25 + 10 * (5 - (F(1, 5) - F(0, 5)));
        Assert.Equal(rounded, Built(pocketed.Fillet(edge, 5)), 1e-6);
        Assert.Equal(15000 - 360 + 20, Built(pocketed.Chamfer(edge, 6)), 1e-6);
        Assert.True(Warns(pocketed.Fillet(edge, 5), FilletDiagnostics.PastFaceEnd));
    }

    [Fact]
    public void A_box_edge_rounded_past_the_whole_side_face()
    {
        // 40 x 30 x 20, the edge y = 0, z = 20 at R25: the front face 20 high is used up; the section's area past the arc, the depth
        // clamped to the box's 20 where the arc is deeper (y below 25 − √600)
        Shape box = Box(0, 0, 0, 40, 30, 20);
        double s = Math.Sqrt(600);
        double area = 20 * (25 - s) + 25 * s - F(s, 25);
        Result<ShapeWithHistory<Shape>> made = box.Fillet(AlongX(box, 0, 20), 25);
        Assert.Equal(24000 - 40 * area, Built(made), 1e-6);
        Assert.True(Warns(made, FilletDiagnostics.PastFaceEnd));
    }

    // A disc's rim, turned: the part of the corner's round region of r at (a, h), by Pappus, within the disc's z ≥ 0
    private static double RimRemoved(double r, double a, double h) =>
        Sum(rho => 2 * Math.PI * rho * Math.Max(0, h - Math.Max(0, h - r + Math.Sqrt(Math.Max(0, r * r - (rho - (a - r)) * (rho - (a - r)))))), a - r, a);

    [Theory]
    [InlineData(2.001)] // SolidCore's 190
    [InlineData(2.5)]   // SolidCore's 190
    [InlineData(3.0)]
    public void A_discs_rim_rounded_past_its_thickness(double r)
    {
        Shape disc = CylinderZ(0, 0, 0, 13, 2);
        Result<ShapeWithHistory<Shape>> made = disc.Fillet(Rim(disc, 13, 2), r);
        Assert.Equal(Math.PI * 169 * 2 - RimRemoved(r, 13, 2), Built(made), 1e-6);
        Assert.True(Warns(made, FilletDiagnostics.PastFaceEnd));
    }

    [Fact]
    public void Past_a_face_end_is_still_refused_where_the_face_turns_in_or_is_shared()
    {
        // The fin's side runs down to the block at a concave edge: the face carried on would run into the part
        Shape fin = Fin();
        Result<ShapeWithHistory<Shape>> concave = fin.Fillet(AlongY(fin, 21, 30), 12);
        Assert.Equal(FilletDiagnostics.TooLarge, concave.Error!.Code);
        Assert.True(concave.Error.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(2, limit, 1e-9);

        // Both top edges share the fin's top
        Assert.Equal(FilletDiagnostics.TooLarge, fin.Fillet([.. AlongY(fin, 21, 30), .. AlongY(fin, 19, 30)], 4).Error!.Code);

        // A second fin 3 away: what the tool reaches of it is apart from the edge
        Shape fins = Fuse(fin, Box(14, 0, 20, 2, 30, 10));
        Assert.Equal(FilletDiagnostics.TooLarge, fins.Fillet(AlongY(fins, 21, 30), 6).Error!.Code);

        // Past a disc's centre
        Shape disc = CylinderZ(0, 0, 0, 13, 2);
        Assert.Equal(FilletDiagnostics.TooLarge, disc.Fillet(Rim(disc, 13, 2), 14).Error!.Code);

        // And without the check, what the algorithm makes: nothing is cut in its place
        Assert.False(Warns(fin.Fillet(AlongY(fin, 21, 30), 4, new FilletOptions { CheckResult = false }), FilletDiagnostics.PastFaceEnd));
    }

    [Theory]
    [InlineData(8.0, 2.0)] // SolidCore's 4055: ChFi3d's was invalid
    [InlineData(8.0, 2.5)] // ChFi3d failed these
    [InlineData(8.0, 3.0)]
    [InlineData(8.0, 4.0)] // SolidCore refuses these two
    [InlineData(8.0, 5.0)]
    [InlineData(6.0, 5.0)]
    public void A_chamfer_whose_contact_meets_a_pin_under_the_bar_is_the_bar_chamfered_and_the_pin(double rp, double d)
    {
        Shape part = Fuse(CylinderZ(0, 0, 0, rp, 30), Box(-50, -10, 30, 100, 20, 15));
        Result<ShapeWithHistory<Shape>> made = part.Chamfer(AlongX(part, -10, 30), d);
        Assert.Equal(Math.PI * rp * rp * 30 + 30000 - d * d / 2 * 100, Built(made), 1e-6);
        Assert.Empty(made.Diagnostics.Where(static x => x.Severity == Severity.Warning));
    }

    [Fact]
    public void A_boss_beside_the_edge_keeps_the_algorithms_blend()
    {
        // Review 1's B1: the cut's tool would take the boss above the face, which a ball can't pass through, so the round of the
        // bare edge isn't the answer either. ChFi3d's blend against the boss stands, as before round 1 (its volumes then)
        Shape block = Box(0, 0, 0, 40, 20, 10);
        Shape top = Fuse(block, CylinderZ(20, 16.5, 10, 2, 5));
        Assert.Equal(7987.4152, Built(top.Fillet(AlongX(top, 20, 10), 3)), 1e-3);
        Shape side = Fuse(block, Solid.Cylinder(1.5, 3, new Frame3D(new Point3D(20, 20, 5), Direction3D.D.Y, Direction3D.D.X)).Value.Shape);
        Assert.Equal(7884.0034, Built(side.Fillet(AlongX(side, 20, 10), 4)), 1e-3);
    }

    // The area of the corner's region of r (or a chamfer of r) at (ey, ez), y below and z below, that a circle of radius rb at (cy, cz)
    // also covers: strips across y
    private static double CornerInCircle(double r, double ey, double ez, double rb, double cy, double cz, bool chamfer) =>
        Sum(u =>
        {
            double y = ey - u, dy = y - cy;
            if (Math.Abs(dy) >= rb)
            {
                return 0;
            }
            double deep = chamfer ? r - u : r - Math.Sqrt(r * r - (r - u) * (r - u)); // the region is z from ez − deep to ez
            double half = Math.Sqrt(rb * rb - dy * dy);
            return Math.Max(0, Math.Min(ez, cz + half) - Math.Max(ez - deep, cz - half));
        }, 0, r);

    [Fact]
    public void A_bore_the_algorithm_deleted_is_cut_through_instead()
    {
        // Review 1's S1: a box 104 x 64 x 42, a bore r3 along x at (y 28, z 38), the edge y = 32, z = 42 at R7. ChFi3d gave
        // 278458.389, the plain box's round, more than the bored box itself
        Shape box = Box(-52, -32, 0, 104, 64, 42);
        Shape bored = Cut(box, CylinderX(-60, 28, 38, 3, 120));
        double want = 104.0 * 64 * 42 - Math.PI * 9 * 104 - 104 * (1 - Math.PI / 4) * 49 + 104 * CornerInCircle(7, 32, 42, 3, 28, 38, false);
        Assert.Equal(want, Built(bored.Fillet(AlongX(bored, 32, 42), 7)), 1e-5);
    }

    [Theory]
    [InlineData(1.0, 18.0, 8.0, 3.0, true)]  // ChFi3d's chamfer had the bore gone, 114 high
    [InlineData(1.0, 18.0, 8.0, 4.0, true)]
    [InlineData(1.5, 17.5, 7.5, 4.0, true)]  // 223 high
    [InlineData(1.5, 17.5, 7.5, 4.0, false)]
    public void A_bore_beside_a_blocks_edge_is_kept_as_the_round_cuts_it(double rb, double cy, double cz, double r, bool chamfer)
    {
        Shape bored = Cut(Box(0, 0, 0, 40, 20, 10), CylinderX(-1, cy, cz, rb, 42));
        Edge[] edge = AlongX(bored, 20, 10);
        double want = 8000 - Math.PI * rb * rb * 40 - 40 * (chamfer ? r * r / 2 : (1 - Math.PI / 4) * r * r) + 40 * CornerInCircle(r, 20, 10, rb, cy, cz, chamfer);
        Assert.Equal(want, Built(chamfer ? bored.Chamfer(edge, r) : bored.Fillet(edge, r)), 1e-5);
    }

    [Fact]
    public void A_hole_beside_a_discs_rim_is_kept_as_the_turned_round_cuts_it()
    {
        // Review 1's S2: a disc r20 h10 with a through hole r1.5 at (16.5, 0); its top rim at R3 was 0.633 high (a B-spline resting
        // on the hole's edge), and at R4 failed. The ring's region, less what of it the hole's column had taken, summed over the hole
        static double Depth(double rho, double r) => rho < 20 - r || rho > 20 ? 0 : r - Math.Sqrt(Math.Max(0, r * r - (rho - (20 - r)) * (rho - (20 - r))));
        Shape disc = Cut(CylinderZ(0, 0, 0, 20, 10), CylinderZ(16.5, 0, -1, 1.5, 12));
        foreach (double r in new[] { 3.0, 4.0 })
        {
            double ring = Sum(rho => 2 * Math.PI * rho * Depth(rho, r), 20 - r, 20);
            double overlap = Sum(x =>
            {
                double half = Math.Sqrt(Math.Max(0, 2.25 - (x - 16.5) * (x - 16.5)));
                return Sum(y => Depth(Math.Sqrt(x * x + y * y), r), -half, half, 2000);
            }, 15, 18, 2000);
            double want = Math.PI * 400 * 10 - Math.PI * 2.25 * 10 - ring + overlap;
            Assert.Equal(want, Built(disc.Fillet(Rim(disc, 20, 10), r)), 1e-3);
        }
    }

    // Review 2: a 10 cube about the origin less a hole along z, its edge y = -5, z = -5 along x rounded r. What the round takes of
    // the hole is the round's depth over the hole's section, summed (the reviewer's R2.CubeHole); none where the contact is tangent
    private static double CubeLessHole(Shape cube, double hx, double hy, double hr, double r)
    {
        double Depth(double y)
        {
            double u = y + 5;
            return u < 0 || u > r ? 0 : r - Math.Sqrt(Math.Max(0, r * r - (r - u) * (r - u)));
        }
        double overlap = Sum(y =>
        {
            double half = Math.Sqrt(Math.Max(0, hr * hr - (y - hy) * (y - hy)));
            double xa = Math.Max(-5, hx - half), xb = Math.Min(5, hx + half);
            return xb > xa ? Depth(y) * (xb - xa) : 0;
        }, hy - hr, hy + hr);
        return cube.IntegrateVolume().Value - 10 * (1 - Math.PI / 4) * r * r + overlap;
    }

    [Theory]
    [InlineData(0.0, 0.0, 3.0, 2.0)]
    [InlineData(0.0, 1.0, 3.0, 3.0)]
    [InlineData(2.0, -1.0, 2.0, 2.0)]
    public void A_contact_tangent_to_a_hole_is_right_and_silent(double hx, double hy, double hr, double r)
    {
        // Review 2's S1: the face check reads the touch at the hole's rim as a crossing, and the cut builds the same right solid,
        // which opens nothing, so it's not warned through-wall (708.6726, 697.9425 and 865.7522, as base)
        Shape cube = Cut(Box(-5, -5, -5, 10, 10, 10), CylinderZ(hx, hy, -6, hr, 12));
        var made = cube.Fillet(AlongX(cube, -5, -5), r);
        Assert.Equal(CubeLessHole(cube, hx, hy, hr, r), Built(made), 1e-4);
        Assert.False(Warns(made, FilletDiagnostics.ThroughWall));
    }

    [Theory]
    [InlineData(2.1)]
    [InlineData(2.5)]
    [InlineData(2.9)]
    public void A_hole_breaking_out_through_the_end_under_the_contact_is_drilled_through_the_round(double r)
    {
        // Review 2's S2: the hole, r 3 about (-3, 0), breaks out through the end x = -5, a notch in the bottom face's outline that the
        // contact line crosses. ChFi3d rested its ball on the notch's rim (+0.1868 at 2.5, silent); nothing of the part lies under
        // the contact there, so it's the round cut through, as a hole within the face is (decision 3194): 738.7676 at 2.1, 734.8319
        // at 2.5, the reviewer's references
        Shape cube = Cut(Box(-5, -5, -5, 10, 10, 10), CylinderZ(-3, 0, -6, 3, 12));
        var made = cube.Fillet(AlongX(cube, -5, -5), r);
        Assert.Equal(CubeLessHole(cube, -3, 0, 3, r), Built(made), 1e-4);
        Assert.DoesNotContain(made.Diagnostics, d => d.Severity == Severity.Warning);
    }

    [Fact]
    public void The_notchs_references_are_the_reviewers()
    {
        Shape cube = Cut(Box(-5, -5, -5, 10, 10, 10), CylinderZ(-3, 0, -6, 3, 12));
        Assert.Equal(738.7676, CubeLessHole(cube, -3, 0, 3, 2.1), 1e-4);
        Assert.Equal(734.8319, CubeLessHole(cube, -3, 0, 3, 2.5), 1e-4);
    }

    [Theory]
    [InlineData(3.0, 1.0, 800 - 40 * 4.0 / 3)]
    [InlineData(1.0, 12.0, 800 - 40 * (6 - 1.0 / 6))]
    public void A_two_length_chamfer_past_a_faces_end_is_built(double onTop, double onSide, double volume)
    {
        // Review 2's S3: a fin 40 x 2 x 10 alone, its edge y = 2, z = 10, the first length on the top. 3 on the top runs past its 2:
        // the chamfer's line from (-1, 10) to (2, 9) leaves 4/3 of the section. 12 down the 10 high side runs past onto the bottom:
        // the triangle (2, 10), (1, 10), (2, -2), 6, less 1/6 below the bottom
        Shape fin = Box(0, 0, 0, 40, 2, 10);
        Edge edge = AlongX(fin, 2, 10)[0];
        Face top = fin.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        var made = fin.Chamfer([EdgeChamfer.Distances(edge, onTop, onSide, top)], GoOn);
        Assert.Equal(volume, Built(made), 1e-6);
        Diagnostic warned = Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.True(warned.TryGetValue(DiagnosticValue.Limit, out _));
    }

    // SolidCore's 851 knife: a plate 0..x0 by -21..0 by 10 less a cylinder r21 about (x0, -21), its flat top meeting the wall
    // tangent at the edge x = x0, y = 0 (a knife edge)
    private const double KnifeX = 62.166666666666664;

    // What a chamfer d1 on the flat and d2 on the wall (a chord's length) takes of the section: the edge, the flat's contact, the
    // chord to the wall's, and the arc back, by the shoelace over 20000 points of the arc (SC2 review's KnifeArea)
    private static double KnifeArea(double d1, double d2)
    {
        double th = 2 * Math.Asin(d2 / 42);
        var pts = new List<(double X, double Y)> { (KnifeX, 0), (KnifeX - d1, 0) };
        const int N = 20000;
        for (int i = N; i >= 0; i--)
        {
            double t = th * i / N;
            pts.Add((KnifeX - 21 * Math.Sin(t), -21 + 21 * Math.Cos(t)));
        }
        double a = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var p = pts[i];
            var q = pts[(i + 1) % pts.Count];
            a += p.X * q.Y - q.X * p.Y;
        }
        return Math.Abs(a) / 2;
    }

    [Theory]
    [InlineData(5.0, 62.0)]
    [InlineData(3.0, 40.0)]
    [InlineData(8.0, 30.0)]
    public void A_two_length_chamfer_measured_from_a_knife_edges_wall_is_the_one_measured_from_its_flat(double onWall, double onFlat)
    {
        // Measured from the curved wall, ChFi3d gave the piece taken instead of what's left (179.5 for 9411.9), valid and silent, on
        // base too (SC2's review). It's measured from the flat now (decision 3196): built, it's right; here ChFi3d fails from the
        // flat, which is loud (lane SC2's branch builds it right)
        Shape knife = Cut(Box(0, -21, 0, KnifeX, 21, 10), CylinderZ(KnifeX, -21, 0, 21, 10));
        Edge edge = Line(knife, p => Math.Abs(p.X - KnifeX) < 1e-9 && Math.Abs(p.Y) < 1e-9)[0];
        Face wall = knife.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Cylinder);
        double whole = knife.IntegrateVolume().Value;
        var made = knife.Chamfer([EdgeChamfer.Distances(edge, onWall, onFlat, wall)]);
        if (made.IsSuccess)
        {
            Assert.Equal(whole - 10 * KnifeArea(onFlat, onWall), Built(made), 1e-6);
        }
        else
        {
            Assert.Equal(Severity.Error, made.Error!.Severity);
        }
    }

    // Review 3's B1: a contact off its face is taken as crossing a notch only where it leaves the face's outline through an edge other
    // than the face's far edge. Past the far edge it's past the face's end: past both faces refused (the owner's ruling), past one
    // built with fillet.past-face-end, or failed; never built silently (decision 3197)
    private static void RefusedOrPastFaceEnd(Result<ShapeWithHistory<Shape>> made)
    {
        if (made.IsSuccess)
        {
            Assert.True(new Analyzer(made.Value.Shape).IsValid());
            Diagnostic warned = Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
            Assert.True(warned.TryGetValue(DiagnosticValue.Limit, out _));
        }
        else
        {
            Assert.Equal(Severity.Error, made.Error!.Severity);
        }
    }

    [Fact]
    public void A_two_length_chamfer_past_both_of_a_fins_faces_is_refused()
    {
        // The fin 40 x 2 x 10, its edge y = 2, z = 10: 3 on the 2 wide top and 10.5 down the 10 high side, and 3 on the top at 80°
        // (17.0 down the side), each past both faces (silent at 241.4286 and 66.0796 in round 3)
        Shape fin = Box(0, 0, 0, 40, 2, 10);
        Edge edge = AlongX(fin, 2, 10)[0];
        Face top = fin.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        var lengths = fin.Chamfer([EdgeChamfer.Distances(edge, 3, 10.5, top)], GoOn);
        Assert.False(lengths.IsSuccess);
        Assert.Equal(Severity.Error, lengths.Error!.Severity);
        var angled = fin.Chamfer([EdgeChamfer.DistanceAngle(edge, 3, Angle.FromDegrees(80), top)], GoOn);
        Assert.False(angled.IsSuccess);
        Assert.Equal(Severity.Error, angled.Error!.Severity);
    }

    [Theory]
    [InlineData(2.1, false)]
    [InlineData(2.5, false)]
    [InlineData(3.0, false)]
    [InlineData(2.1, true)]
    [InlineData(2.5, true)]
    [InlineData(3.0, true)]
    public void Past_a_tops_rounded_far_edge_is_refused_or_warned(double size, bool chamfer)
    {
        // The fin 40 x 2 x 10 with its far top edge rounded r 1 first: the top is 1 wide, and the near edge's contact on it runs past
        // its far edge onto the round (silent in round 3: R 755.0721, 741.2604, 721.6817, C 708.7819, 679.3662, 640.0)
        Shape plain = Box(0, 0, 0, 40, 2, 10);
        Shape fin = plain.Fillet(AlongX(plain, 2, 10), 1).Value.Shape;
        Edge[] edge = AlongX(fin, 0, 10);
        RefusedOrPastFaceEnd(chamfer ? fin.Chamfer(edge, size, GoOn) : fin.Fillet(edge, size));
    }

    // Review 3's S1: a blind hole r 3 about (-3, 0) from the bottom of the cube, breaking out through x = -5, h deep. Shallower than
    // the corner's region, the part under the notch lies within the corner's depth, and ChFi3d's patch on the notch's rim isn't the
    // round (+0.1868 at 2.5, silent, in round 3; then off-round, decision 3197). The round is the plain cube's less the notch: nothing
    // stands proud of the faces, so the cut is that (decision 3608), exact and without a warning, as a hole's

    // The section's depth of the round (or the chamfer) at u from the front face, along the bottom
    private static double CornerDepth(double u, double r, bool chamfer) =>
        u >= r ? 0 : chamfer ? r - u : r - Math.Sqrt(Math.Max(0, r * r - (r - u) * (r - u)));

    // The hole's chord along x at y (its disc about (-3, 0), r 3, the cube's x from -5)
    private static double HoleChord(double y)
    {
        double s = Math.Sqrt(Math.Max(0, 9 - y * y));
        return Math.Max(0, -3 + s - Math.Max(-5, -3 - s));
    }

    // The hole's area within the cube: the disc less its segment past x = -5 (2 from its centre)
    private static readonly double HoleArea = 9 * Math.PI - (9 * Math.Acos(2.0 / 3) - 2 * Math.Sqrt(5));

    // What of the hole's prism over heights lo to hi above the bottom lies in the corner: its chord times the corner's depth held to
    // that band, along u from 2 (y -3, where the disc starts) to r. The depth's kinks split the sum
    private static double HoleInCorner(double r, bool chamfer, double lo, double hi)
    {
        double In(double u) => HoleChord(u - 5) * Math.Clamp(CornerDepth(u, r, chamfer) - lo, 0, hi - lo);
        var cuts = new List<double> { 2, r };
        foreach (double level in new[] { lo, hi })
        {
            double at = chamfer ? r - level : r - Math.Sqrt(Math.Max(0, r * r - (r - level) * (r - level)));
            if (at > 2 && at < r)
            {
                cuts.Add(at);
            }
        }
        cuts.Sort();
        double sum = 0;
        for (int k = 0; k + 1 < cuts.Count; k++)
        {
            sum += Sum(In, cuts[k], cuts[k + 1]);
        }
        return sum;
    }

    private static double RoundedCube(double r, bool chamfer) => 1000 - 10 * (chamfer ? r * r / 2 : r * r * (1 - Math.PI / 4));

    [Theory]
    [InlineData(1.0, 2.1)]
    [InlineData(1.0, 2.5)]
    [InlineData(2.0, 2.1)]
    [InlineData(2.0, 2.5)]
    [InlineData(2.45, 2.5)]
    public void A_shallow_notch_under_the_contact_is_the_round_less_the_notch(double h, double r)
    {
        Shape cube = Cut(Box(-5, -5, -5, 10, 10, 10), CylinderZ(-3, 0, -6, 3, 1 + h));
        var made = cube.Fillet(AlongX(cube, -5, -5), r);
        double want = RoundedCube(r, false) - (HoleArea * h - HoleInCorner(r, false, 0, h));
        Assert.Equal(want, Built(made), 1e-6);
        Assert.DoesNotContain(made.Diagnostics, d => d.Severity == Severity.Warning);
    }

    // The through notch with a shelf 0.1 thick left in it 0.4 to 0.5 up, within the corner's depth (+0.1868 at 2.5, silent, in round 3)
    private static Shape Shelved(out Shape plain)
    {
        plain = Box(-5, -5, -5, 10, 10, 10);
        Shape hole = CylinderZ(-3, 0, -6, 3, 12);
        Shape shelf = Box(-5, -3, -5 + 0.4, 5, 6, 0.1).Intersect(plain.Intersect(hole).Value.Shape).Value.Shape;
        return Fuse(Cut(plain, hole), shelf);
    }

    [Theory]
    [InlineData(2.5, false)]
    [InlineData(2.1, false)]
    [InlineData(2.5, true)]
    public void A_notch_with_a_shelf_in_it_under_the_contact_is_the_round_less_the_notch(double r, bool chamfer)
    {
        // The notch takes the hole's prism, 10 high, less the shelf, each less what of it lies in the corner
        Shape cube = Shelved(out _);
        Edge[] edge = AlongX(cube, -5, -5);
        var made = chamfer ? cube.Chamfer(edge, r) : cube.Fillet(edge, r);
        double notch = HoleArea * 10 - HoleInCorner(r, chamfer, 0, 10);
        double shelf = HoleArea * 0.1 - HoleInCorner(r, chamfer, 0.4, 0.5);
        Assert.Equal(RoundedCube(r, chamfer) - notch + shelf, Built(made), 1e-6);
        // No past-face-end: nothing's past a face's end. The chamfer's cut goes through the shelf, 0.1 thick, and 3185's test reads
        // that as a wall broken through (fillet.through-wall); the fillet's cut doesn't say so. Both exact
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.True(chamfer || !made.Diagnostics.Any(d => d.Severity == Severity.Warning));
    }

    // Adversarial (decision 3608): material standing proud of a face beside the edge, over the corner, leaves no round of the plain
    // wedge to stand on. A boss under the bottom, in the corner's reach, beside the shelved notch or under it: never built silently,
    // and not ChFi3d's patch (3186's way, where there's no shelf)
    [Theory]
    [InlineData(2.0)]
    [InlineData(-3.0)]
    public void A_shelved_notch_with_material_proud_of_a_face_isnt_built(double x)
    {
        Shape cube = Fuse(Shelved(out _), Box(x, -4.8, -5.5, 1, 1, 0.6));
        var made = cube.Fillet(AlongX(cube, -5, -5), 2.5);
        Assert.False(made.IsSuccess);
        // The boss named (decision 86101), the algorithm's own failure after it
        Assert.Equal(FilletDiagnostics.ReachesFeature, made.Error!.Code);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.OffRound);
        var chamfered = cube.Chamfer(AlongX(cube, -5, -5), 2.5);
        Assert.False(chamfered.IsSuccess);
    }

    [Theory]
    [InlineData(2.55, 2.5)]
    [InlineData(3.0, 2.5)]
    [InlineData(3.0, 2.9)]
    public void A_notch_as_deep_as_the_corner_is_still_drilled_through_the_round(double h, double r)
    {
        // Deeper than the corner's region, nothing of the part is under the contact: the round less the hole, exact
        Shape plain = Box(-5, -5, -5, 10, 10, 10);
        Shape hole = CylinderZ(-3, 0, -6, 3, 1 + h);
        Shape cube = Cut(plain, hole);
        double want = Cut(plain.Fillet(AlongX(plain, -5, -5), r).Value.Shape, hole).IntegrateVolume().Value;
        Assert.Equal(want, Built(cube.Fillet(AlongX(cube, -5, -5), r)), 1e-6);
    }

    // Review 4's B2: past a far edge that isn't straight along the edge (an arc, a taper), the contact isn't over a notch: the outline
    // doesn't come back round beyond it, as a notch's far side does. Built as if the face went on, with fillet.past-face-end and the
    // least width found as its limit; round 4 built these silently (decision 3197)
    private static Shape ArcFin() => Cut(Box(0, 0, 0, 40, 3, 10), CylinderZ(20, 41.5, -1, 40, 12));

    private static double ArcWidth(double x) => Math.Min(3, 41.5 - Math.Sqrt(1600 - (x - 20) * (x - 20)));

    // A chamfer d d's section on a top w wide at the edge (y 0, z 10), and a round r's
    private static double ChamferSection(double d, double w) => d * Math.Min(w, d) - Math.Min(w, d) * Math.Min(w, d) / 2;

    [Theory]
    [InlineData(2.0, false)]
    [InlineData(2.5, false)]
    [InlineData(2.0, true)]
    [InlineData(2.5, true)]
    public void Past_a_concave_arc_far_edge_is_built_with_the_warning(double size, bool round)
    {
        Shape fin = ArcFin();
        Edge edge = AlongX(fin, 0, 10)[0];
        var made = round ? fin.Fillet([edge], size) : fin.Chamfer([edge], size, GoOn);
        double removed = Sum(x => round ? RoundOver(size, Math.Min(size, ArcWidth(x))) : ChamferSection(size, ArcWidth(x)), 0, 40);
        Assert.Equal(fin.IntegrateVolume().Value - removed, Built(made), 1e-5);
        Diagnostic warned = Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        // The least width found at the points asked isn't known to be what fits, so it's said, not given as a limit (review 5's N5)
        Assert.False(warned.TryGetValue(DiagnosticValue.Limit, out _));
        Assert.Contains("1.5 wide", warned.Message);
    }

    // A fin 10 high tapered in plan from 2.5 wide at x 0 to 1.5 at x 40
    private static Shape TaperedFin() => ChamferConvexTests.Prism(10, (0, 0), (40, 0), (40, 1.5), (0, 2.5));

    [Fact]
    public void A_two_length_chamfer_past_a_tapered_far_edge_is_built_with_the_warning()
    {
        // 3 on the top, past its slanted far edge everywhere, 1 down the side: the section's depth 1 - y / 3 over the top's width
        Shape fin = TaperedFin();
        Edge edge = AlongX(fin, 0, 10)[0];
        Face top = fin.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        var made = fin.Chamfer([EdgeChamfer.Distances(edge, 3, 1, top)], GoOn);
        double removed = Sum(x => { double w = 2.5 - x / 40; return w - w * w / 6; }, 0, 40);
        Assert.Equal(fin.IntegrateVolume().Value - removed, Built(made), 1e-6);
        Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    [Fact]
    public void A_hole_in_a_tapered_fins_top_stays_when_the_chamfer_runs_past_its_far_edge()
    {
        // Review 4's N5: on base the hole r 0.4 at (10, 1.2) was deleted (2.11 of symmetric difference, silent); the chamfer less the
        // hole, as the cut builds it, with the warning (past the far edge for x > 20)
        Shape plain = TaperedFin();
        Shape hole = CylinderZ(10, 1.2, 5, 0.4, 6);
        Shape holed = Cut(plain, hole);
        var made = holed.Chamfer(AlongX(holed, 0, 10), 2, GoOn);
        double want = Cut(plain.Chamfer(AlongX(plain, 0, 10), 2, GoOn).Value.Shape, hole).IntegrateVolume().Value;
        Assert.Equal(want, Built(made), 1e-6);
        Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    [Fact]
    public void A_chamfer_past_both_faces_of_a_fin_tapered_in_plan_and_height_isnt_built_silently()
    {
        // Review 4's B2: 3 to 1 wide in plan, its side 3 to 1 high: C2.5 runs past both faces for x > 20, refused (the owner's
        // ruling); round 4 built it as if both went on (70.6250), silent
        Shape plan = ChamferConvexTests.Prism(10, (0, 0), (40, 0), (40, 1), (0, 3));
        Point3D[] side = [new(0, -1, 7), new(40, -1, 9), new(40, -1, 10), new(0, -1, 10)];
        Shape elevation = Face.FromWire(Wire.Polygon(side, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 5, 0)).Value.Shape;
        Shape fin = plan.Intersect(elevation).Value.Shape;
        var made = fin.Chamfer(AlongX(fin, 0, 10), 2.5, GoOn);
        Assert.False(made.IsSuccess && !made.Diagnostics.Any(d => d.Severity == Severity.Warning));
    }

    // Review 5's S1: a chamfer by a distance and an angle over a blind pocket under its face. ChFi3d filled the pocket in (3920,
    // silent, on base too): the angle's spec is its two lengths on two planes for the cut, so the deleted pocket is seen and the
    // chamfer cut in its place, the chamfer less the pocket (the two commute)
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_chamfer_by_an_angle_over_a_blind_pocket_keeps_it(bool hole)
    {
        Shape plain = Box(0, 0, 0, 40, 10, 10);
        Shape pocket = hole ? CylinderZ(20, 1.3, 6, 0.3, 5) : Box(5, 1, 6, 30, 0.6, 5);
        Shape block = Cut(plain, pocket);
        static EdgeChamfer[] Spec(Shape s)
        {
            Edge edge = AlongX(s, 0, 10)[0];
            Face top = s.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
            return [EdgeChamfer.DistanceAngle(edge, 2, Angle.FromDegrees(45), top)];
        }
        double want = Cut(plain.Chamfer(Spec(plain)).Value.Shape, pocket).IntegrateVolume().Value;
        Assert.Equal(hole ? 3919.0669 : 3860.6, want, 1e-4);
        Assert.Equal(want, Built(block.Chamfer(Spec(block))), 1e-6);
    }

    // Review 6's B1: a contact off its face only between the points round 7 asked. A block 40 x 4 x 10, its near top edge (y 0,
    // z 10); a notch from the far side whose tip or floor is at x 18, between the points
    private static Shape Prism(double z0, double height, params (double X, double Y)[] corners)
    {
        Point3D[] points = [.. corners.Select(c => new Point3D(c.X, c.Y, z0))];
        return Face.FromWire(Wire.Polygon(points, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, height)).Value.Shape;
    }

    private static Shape VNotched() => Cut(Box(0, 0, 0, 40, 4, 10), Prism(-1, 12, (15.84, 4.5), (20.16, 4.5), (18, 1.5)));

    [Fact]
    public void A_round_past_a_V_notchs_tip_between_samples_is_warned()
    {
        // The contact at 2 is off the top for |x - 18| < 0.36: the round as if the top went on, exact, now with the warning
        Shape plain = Box(0, 0, 0, 40, 4, 10);
        Shape part = VNotched();
        var made = part.Fillet(AlongX(part, 0, 10), 2);
        double want = Cut(plain.Fillet(AlongX(plain, 0, 10), 2).Value.Shape, Prism(-1, 12, (15.84, 4.5), (20.16, 4.5), (18, 1.5))).IntegrateVolume().Value;
        Assert.Equal(want, Built(made), 1e-6);
        Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    [Fact]
    public void A_chamfer_past_both_faces_between_samples_isnt_built()
    {
        // And a V in the front face too, through y, its tip at z 8.5: at x 18 the chamfer of 2 runs past both faces (refused, the
        // owner's ruling); round 7 built it, silent
        Point3D[] side = [new(15.84, -1, 10.5), new(20.16, -1, 10.5), new(18, -1, 8.5)];
        Shape front = Face.FromWire(Wire.Polygon(side, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 6, 0)).Value.Shape;
        Shape part = Cut(VNotched(), front);
        var made = part.Chamfer(AlongX(part, 0, 10), 2);
        Assert.False(made.IsSuccess && !made.Diagnostics.Any(d => d.Severity == Severity.Warning));
        Assert.False(made.IsSuccess);
    }

    [Theory]
    [InlineData(1.7, 45.0)]
    [InlineData(1.4, 30.0)]
    public void A_chamfer_by_an_angle_onto_a_rounded_notch_between_samples_is_refused(double d, double degrees)
    {
        // A slot from the far side, x 17.7 to 18.3, y from 1.5, its top rim rounded 0.2: the contact leaves the top onto the round only
        // for x about 17.5 to 18.5. 3200 refuses it, and the cut doesn't stand in (round 8 built it as if the face went on, silent)
        Shape slotted = Cut(Box(0, 0, 0, 40, 4, 10), Box(17.7, 1.5, -1, 0.6, 3, 12));
        Edge[] rim = [.. slotted.AllEdges().Where(e => e.AllVertices() is { Length: 2 } v && v.All(p => Math.Abs(p.Point.Z - 10) < 1e-9)
                                                     && v.All(p => Math.Abs(p.Point.X - 18) < 0.5) && v.Any(p => p.Point.Y > 1.4) && v.All(p => p.Point.Y < 3.9))];
        Shape part = slotted.Fillet(rim, 0.2).Value.Shape;
        Edge edge = AlongX(part, 0, 10)[0];
        Face top = part.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9))
                       .First(f => f.AllEdges().Any(e => e.IsSame(edge)));
        var made = part.Chamfer([EdgeChamfer.DistanceAngle(edge, d, Angle.FromDegrees(degrees), top)]);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
    }

    // Review 3's N3: the least and most of mid + cosine cos t + sine sin t over an arc's range, however far from zero the range lies
    [Theory]
    [InlineData(12 * Math.PI + 0.5, 12 * Math.PI + 2.5, 0.3, 1.0, -0.4)]
    [InlineData(-14 * Math.PI - 3.0, -14 * Math.PI + 1.0, 0.0, -0.7, 0.2)]
    [InlineData(40.0, 40.0 + 2 * Math.PI, 1.0, 0.5, 0.5)]
    [InlineData(-25.0, -24.0, 0.0, 1.0, 0.0)]
    public void An_arcs_range_far_from_zero_has_its_turning_points(double first, double last, double mid, double cosine, double sine)
    {
        (double least, double most) = EdgeCrossings.ArcRange(mid, cosine, sine, first, last);
        double lo = double.MaxValue, hi = double.MinValue;
        for (int i = 0; i <= 200_000; i++)
        {
            double t = first + (last - first) * i / 200_000;
            double d = mid + cosine * Math.Cos(t) + sine * Math.Sin(t);
            lo = Math.Min(lo, d);
            hi = Math.Max(hi, d);
        }
        Assert.Equal(lo, least, 1e-8);
        Assert.Equal(hi, most, 1e-8);
    }
}
