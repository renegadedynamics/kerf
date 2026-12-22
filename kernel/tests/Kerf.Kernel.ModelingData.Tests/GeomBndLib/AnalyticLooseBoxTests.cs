// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 2950: an analytic surface's loose box (<c>SurfaceBounds.Box</c>, so <c>BndLib</c>'s) holds its patch, since
/// the offset size check's proved enclosure and a pcurve's proved bound take it as an enclosure. Each box is checked
/// against the patch's extremes along each world axis, found by a refined grid (and, for a whole torus, its closed form:
/// the centre ± (R·√(1 − a²) + r), a the axis's component), and is no looser than a share of the surface's size, so a fix
/// can't pass by growing without limit. The sweep runs ring, horn and spindle tori, thin and fat, at 1e5 and 1e-3, offset
/// out and in; spheres inside their poles, up to one, past one and both, and past a half turn, offset too; cones on one
/// side of their apex, across it, ending at it and within 3e-7 and 5e-8 of it; cylinders; each over twenty frames
/// (axis-aligned, the review's π/8 tilt turned 22°, π/2, near the axis and seeded random ones) and parameter ranges whole,
/// in part, across the seam, past a turn, reversed and slivers.
/// </summary>
public class AnalyticLooseBoxTests(ITestOutputHelper output)
{
    // The patch's extremes along each world axis (−x, −y, −z, x, y, z): a 120 × 120 grid, refined six times by fifths
    // about each extreme, so an extreme is found to about 1e-12 of the surface's size
    private static double[] Extremes(Surface s, double u1, double u2, double v1, double v2)
    {
        (u1, u2) = (Math.Min(u1, u2), Math.Max(u1, u2));
        (v1, v2) = (Math.Min(v1, v2), Math.Max(v1, v2));
        const int n = 120;
        double du = (u2 - u1) / n, dv = (v2 - v1) / n;
        var best = new (double Value, double U, double V)[6];
        for (int k = 0; k < 6; k++)
        {
            best[k] = (double.NegativeInfinity, 0, 0);
        }
        void Visit(double u, double v)
        {
            u = Math.Clamp(u, u1, u2);
            v = Math.Clamp(v, v1, v2);
            Point3D p = s.Value(u, v);
            Span<double> signed = [-p.X, -p.Y, -p.Z, p.X, p.Y, p.Z];
            for (int k = 0; k < 6; k++)
            {
                if (signed[k] > best[k].Value)
                {
                    best[k] = (signed[k], u, v);
                }
            }
        }
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                Visit(u1 + du * i, v1 + dv * j);
            }
        }
        for (int k = 0; k < 6; k++)
        {
            double cu = du, cv = dv;
            for (int level = 0; level < 6; level++)
            {
                var (_, bu, bv) = best[k];
                for (int i = -10; i <= 10; i++)
                {
                    for (int j = -10; j <= 10; j++)
                    {
                        Visit(bu + cu * i / 5, bv + cv * j / 5);
                    }
                }
                (cu, cv) = (cu / 5, cv / 5);
            }
        }
        return [.. best.Select(b => b.Value)];
    }

    // The box's sides as the extremes are signed (−x min, …, z max)
    private static double[] Sides(Box box)
    {
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return [-x0, -y0, -z0, x1, y1, z1];
    }

    // A frame at `centre`: its axis tilted from z by `tilt` towards a direction turned `turn` about z, its x direction
    // spun `spin` about the axis
    private static CoordinateSystem Frame(Point3D centre, double tilt, double turn, double spin)
    {
        var axis = new Vector3D(Math.Sin(tilt) * Math.Cos(turn), Math.Sin(tilt) * Math.Sin(turn), Math.Cos(tilt));
        var helper = Math.Abs(axis.Z) < 0.9 ? new Vector3D(0, 0, 1) : new Vector3D(1, 0, 0);
        Vector3D x0 = helper.Cross(axis).Normalized();
        Vector3D y0 = axis.Cross(x0);
        Vector3D x = x0 * Math.Cos(spin) + y0 * Math.Sin(spin);
        return new CoordinateSystem(centre, new Direction3D(axis), new Direction3D(x));
    }

    private static IEnumerable<(double Tilt, double Turn, double Spin)> Frames()
    {
        (double, double, double)[] chosen =
        [
            (0, 0, 0), (Math.PI / 8, 0, 22 * Math.PI / 180), (Math.PI / 4, 0.3, 0.7), (Math.PI / 2, 0, 0), (Math.PI / 2, 0.4, 1.1),
            (0.123, 2.0, 0.4), (1.0, -1.3, 2.9), (2.5, 0.9, -0.6), (Math.PI / 16, 0.1, 0.05), (Math.PI / 4, Math.PI / 4, Math.PI / 4),
        ];
        var rng = new Random(12601);
        return chosen.Concat([.. Enumerable.Range(0, 10).Select(_ => (Math.PI * rng.NextDouble(), 2 * Math.PI * rng.NextDouble(), 2 * Math.PI * rng.NextDouble()))]);
    }

    // The ranges of u and v a torus is tried over: whole, in part, across the seam, past a turn, reversed and slivers
    private static readonly (string Name, double U1, double U2, double V1, double V2)[] TorusRanges =
    [
        ("whole", 0, 2 * Math.PI, 0, 2 * Math.PI), ("part of u", 0.3, 1.9, 0, 2 * Math.PI), ("outer band", 0, 2 * Math.PI, -0.6, 0.9),
        ("quarter", 0, Math.PI / 2, 0, Math.PI / 2), ("sliver of u", 0.1, 0.15, 0.2, 1.4), ("inner band", 0.5, 5.5, 2.2, 4.1),
        ("both in part", 0.4, 1.3, 1.0, 2.0), ("past a turn", -1, 7, 0, 6.5), ("small", 1.0, 1.05, 3.0, 3.03),
        ("across the seam", 5.5, 7.0, 5.9, 6.6), ("reversed v", 0.2, 2.2, 1.9, -0.4), ("sliver of v", 0, 2 * Math.PI, 0.7, 0.701),
        ("upper half", 0, 2 * Math.PI, 0, Math.PI), ("negative", -2.0, -0.5, -3.0, -1.2),
        // Far from zero, where reducing an angle into a turn drifts (decision 2950)
        ("u at 1e6", 1e6, 1e6 + 0.5, 0.2, 1.4), ("v at 1e6", 0.3, 1.9, 1e6, 1e6 + 0.5),
        ("u at 1e12", 1e12, 1e12 + 0.5, 0.2, 1.4), ("v at 1e12", 0.3, 1.9, 1e12, 1e12 + 0.5), ("both at -1e12", -1e12 - 0.5, -1e12, -1e12 - 0.4, -1e12),
    ];

    // The tori: ring, thin, very thin, horn, spindle and deep spindle, and the ring at 1e5 and 1e-3
    private static readonly (double Major, double Minor, double Scale)[] Tori =
    [
        (10, 3, 1), (10, 0.5, 1), (10, 1e-3, 1), (3, 3, 1), (2, 3, 1), (0.5, 3, 1), (10, 3, 1e5), (10, 3, 1e-3),
    ];

    [Fact]
    public void A_toruss_loose_box_holds_every_patch_of_it()
    {
        double worstShort = double.NegativeInfinity, worstLoose = 0;
        string where = "";
        foreach (var (major, minor, scale) in Tori)
        {
            var centre = new Point3D(1 * scale, -2 * scale, 3 * scale);
            // Sides are compared as shares of the size, the centre's distance from the origin included, as rounding is
            double size = (major + minor + 4) * scale;
            foreach (var f in Frames())
            {
                CoordinateSystem frame = Frame(centre, f.Tilt, f.Turn, f.Spin);
                var torus = new ToroidalSurface(frame, major * scale, minor * scale);
                // A ring torus's offsets out and in, which the box takes through the torus they are (radius r ± 0.5); a horn's
                // or spindle's has no normal on its axis
                Surface[] surfaces = scale == 1 && minor == 3 && major > minor ? [torus, new OffsetSurface(torus, 0.5), new OffsetSurface(torus, -0.5)] : [torus];
                foreach (Surface surface in surfaces)
                {
                    foreach (var r in TorusRanges)
                    {
                        double[] sides = Sides(new SurfaceBounds(surface).Box(r.U1, r.U2, r.V1, r.V2, 0));
                        double[] reach = Extremes(surface, r.U1, r.U2, r.V1, r.V2);
                        if (r.Name == "whole" && surface is ToroidalSurface)
                        {
                            double[] axis = [frame.ZDirection.X, frame.ZDirection.Y, frame.ZDirection.Z], at = [centre.X, centre.Y, centre.Z];
                            for (int k = 0; k < 6; k++)
                            {
                                double a = axis[k % 3], c = at[k % 3];
                                double extent = major * scale * Math.Sqrt(Math.Max(0, 1 - a * a)) + minor * scale;
                                reach[k] = Math.Max(reach[k], k < 3 ? extent - c : c + extent);
                            }
                        }
                        double shortBy = Enumerable.Range(0, 6).Max(k => reach[k] - sides[k]) / size;
                        double looseBy = Enumerable.Range(0, 6).Max(k => sides[k] - reach[k]) / size;
                        if (shortBy > worstShort)
                        {
                            (worstShort, where) = (shortBy, $"{major}/{minor} ×{scale} {f} {r.Name} {surface.GetType().Name}");
                        }
                        worstLoose = Math.Max(worstLoose, looseBy);
                        Assert.True(shortBy <= 1e-12, $"torus {major}/{minor} ×{scale}, frame {f}, {r.Name} ({surface.GetType().Name}): the loose box is short by {shortBy * size:G4}");
                        Assert.True(looseBy <= 0.09, $"torus {major}/{minor} ×{scale}, frame {f}, {r.Name} ({surface.GetType().Name}): the loose box is larger than the patch by {looseBy * size:G4}");
                    }
                }
            }
        }
        output.WriteLine($"worst short {worstShort:G3} of the size ({where}); loosest {worstLoose:G3} of the size");
    }

    /// <summary>
    /// Decision 2748: a torus patch's optimal box (worked out from where each coordinate is extreme, unit 11E) holds the
    /// patch, over the same tori, frames and ranges as the loose box, far from zero too: finding where an extreme falls by
    /// ElCLib.InPeriod, whose period is (u1 + 2π) − u1 rounded at u1's size, drifted there as the loose boxes did (0.39
    /// short over u in [1e12, 1e12 + 0.5] at radii 10 and 3), until the range was moved into a turn by the one rule.
    /// </summary>
    [Fact]
    public void A_toruss_optimal_box_holds_every_patch_of_it_far_from_zero_too()
    {
        double worstShort = double.NegativeInfinity, worstLoose = 0;
        string where = "", loosest = "";
        foreach (var (major, minor, scale) in Tori)
        {
            var centre = new Point3D(1 * scale, -2 * scale, 3 * scale);
            double size = (major + minor + 4) * scale;
            foreach (var f in Frames())
            {
                var torus = new ToroidalSurface(Frame(centre, f.Tilt, f.Turn, f.Spin), major * scale, minor * scale);
                foreach (var r in TorusRanges)
                {
                    // Tolerance 0: the box is grown by Confusion alone
                    double[] sides = Sides(new SurfaceBounds(torus).BoxOptimal(r.U1, r.U2, r.V1, r.V2, 0));
                    double[] reach = Extremes(torus, r.U1, r.U2, r.V1, r.V2);
                    if (Math.Abs(r.U2 - r.U1) >= 2 * Math.PI && Math.Abs(r.V2 - r.V1) >= 2 * Math.PI)
                    {
                        // The whole torus, whose extremes the grid finds only to its cells: the closed form
                        CoordinateSystem frame = Frame(centre, f.Tilt, f.Turn, f.Spin);
                        double[] axis = [frame.ZDirection.X, frame.ZDirection.Y, frame.ZDirection.Z], at = [centre.X, centre.Y, centre.Z];
                        for (int k = 0; k < 6; k++)
                        {
                            double a = axis[k % 3], c = at[k % 3];
                            double extent = major * scale * Math.Sqrt(Math.Max(0, 1 - a * a)) + minor * scale;
                            reach[k] = Math.Max(reach[k], k < 3 ? extent - c : c + extent);
                        }
                    }
                    double shortBy = Enumerable.Range(0, 6).Max(k => reach[k] - sides[k]) / size;
                    double looseBy = Enumerable.Range(0, 6).Max(k => sides[k] - reach[k]) / size;
                    if (shortBy > worstShort)
                    {
                        (worstShort, where) = (shortBy, $"{major}/{minor} ×{scale} {f} {r.Name}");
                    }
                    if (looseBy > worstLoose)
                    {
                        (worstLoose, loosest) = (looseBy, $"{major}/{minor} ×{scale} {f} {r.Name}");
                    }
                    Assert.True(shortBy <= 1e-12, $"torus {major}/{minor} ×{scale}, frame {f}, {r.Name}: the optimal box is short by {shortBy * size:G4}");
                    // Every point the box is made of lies on the patch, so it is larger only by Confusion and, far from zero,
                    // by the move into a turn's widening (8e-16 of the angle each way, decision 2950, at most twice that times
                    // the radii); the grid can miss the extreme it refines towards where two lie close (6e-4 seen over part of
                    // u), so it is held to a thousandth of the size here, which a box that wasn't moved into a turn passes too
                    double reachAngle = Math.Max(Math.Max(Math.Abs(r.U1), Math.Abs(r.U2)), Math.Max(Math.Abs(r.V1), Math.Abs(r.V2)));
                    double allowed = 1e-7 + (reachAngle > 2 * Math.PI ? 2 * 8e-16 * reachAngle * (major + minor) * scale : 0) + 1e-3 * size;
                    Assert.True(looseBy * size <= allowed, $"torus {major}/{minor} ×{scale}, frame {f}, {r.Name}: the optimal box is larger than the patch by {looseBy * size:G4}");
                }
            }
        }
        output.WriteLine($"worst short {worstShort:G3} of the size ({where}); loosest {worstLoose:G3} of the size ({loosest})");
    }

    [Fact]
    public void A_spheres_loose_box_holds_every_patch_of_it_past_its_poles_too()
    {
        (string Name, double V1, double V2)[] bands =
        [
            ("inside the poles", -1.2, 0.4), ("up to a pole", 0.2, Math.PI / 2), ("past a pole by 1e-4", 1.0, Math.PI / 2 + 1e-4),
            ("past a pole by 0.2", 0.2, Math.PI / 2 + 0.2), ("past a pole by 1", -0.3, Math.PI / 2 + 1), ("past the lower pole", -Math.PI / 2 - 0.7, 0.1),
            ("past both", -2.0, 2.0), ("beyond a pole only", 1.7, 2.4), ("past a half turn", -0.5, 5.0),
        ];
        (double, double)[] us = [(0.0, 2 * Math.PI), (0.3, 1.9), (2.0, 5.5), (5.9, 7.1), (1e6, 1e6 + 0.5), (1e12, 1e12 + 0.5)];
        double worst = double.NegativeInfinity;
        foreach (var f in Frames())
        {
            var sphere = new SphericalSurface(Frame(new Point3D(1, -2, 3), f.Tilt, f.Turn, f.Spin), 5);
            Surface[] surfaces = [sphere, new OffsetSurface(sphere, 0.5)];
            foreach (Surface surface in surfaces)
            {
                foreach (var (name, v1, v2) in bands)
                {
                    foreach (var (u1, u2) in us)
                    {
                        double[] sides = Sides(new SurfaceBounds(surface).Box(u1, u2, v1, v2, 0));
                        double[] reach = Extremes(surface, u1, u2, v1, v2);
                        double shortBy = Enumerable.Range(0, 6).Max(k => reach[k] - sides[k]);
                        double looseBy = Enumerable.Range(0, 6).Max(k => sides[k] - reach[k]);
                        worst = Math.Max(worst, shortBy);
                        Assert.True(shortBy <= 1e-11, $"sphere ({surface.GetType().Name}), frame {f}, {name}, u [{u1}, {u2}]: the loose box is short by {shortBy:G4}");
                        // Past a half turn the box is the whole sphere's, by the rule, however little of u the patch takes
                        Assert.True(looseBy <= 2 || name == "past a half turn", $"sphere ({surface.GetType().Name}), frame {f}, {name}, u [{u1}, {u2}]: the loose box is larger than the patch by {looseBy:G4}");
                    }
                }
            }
        }
        output.WriteLine($"worst short {worst:G3}");
    }

    [Fact]
    public void A_cones_and_a_cylinders_loose_boxes_hold_every_patch_of_them()
    {
        double apex = -2 / Math.Sin(0.3);
        (string Name, double V1, double V2)[] bands =
        [
            ("one side", 0, 6), ("across the apex", -12, 3), ("ending at the apex", apex, 3), ("ending 3e-7 from the apex", apex + 3e-7 / Math.Sin(0.3), 3),
            ("ending 5e-8 from the apex", apex - 5e-8 / Math.Sin(0.3), 3), ("beyond the apex", -14, apex - 1),
        ];
        (double, double)[] us = [(0.0, 2 * Math.PI), (0.3, 1.9), (2.0, 5.5), (5.9, 7.1), (0.1, 0.15), (1e6, 1e6 + 0.5), (1e12, 1e12 + 0.5)];
        double worst = double.NegativeInfinity, loosest = 0;
        foreach (var f in Frames())
        {
            CoordinateSystem frame = Frame(new Point3D(1, -2, 3), f.Tilt, f.Turn, f.Spin);
            var cone = new ConicalSurface(frame, Angle.FromRadians(0.3), 2);
            var cylinder = new CylindricalSurface(frame, 4);
            var cases = bands.Select(b => ((Surface)cone, "cone " + b.Name, b.V1, b.V2)).Append(((Surface)cylinder, "cylinder", -3, 7));
            foreach (var (surface, name, v1, v2) in cases)
            {
                foreach (var (u1, u2) in us)
                {
                    double[] sides = Sides(new SurfaceBounds(surface).Box(u1, u2, v1, v2, 0));
                    double[] reach = Extremes(surface, u1, u2, v1, v2);
                    double shortBy = Enumerable.Range(0, 6).Max(k => reach[k] - sides[k]);
                    double looseBy = Enumerable.Range(0, 6).Max(k => sides[k] - reach[k]);
                    worst = Math.Max(worst, shortBy);
                    loosest = Math.Max(loosest, looseBy);
                    Assert.True(shortBy <= 1e-11, $"{name}, frame {f}, u [{u1}, {u2}]: the loose box is short by {shortBy:G4}");
                    // A cone's and a cylinder's arcs are boxed by their extremes, so the box is the patch's but for the
                    // widening of a range far from zero (8e-16 of 1e12, at radii up to 6)
                    Assert.True(looseBy <= 1e-2, $"{name}, frame {f}, u [{u1}, {u2}]: the loose box is larger than the patch by {looseBy:G4}");
                }
            }
        }
        output.WriteLine($"worst short {worst:G3}; loosest {loosest:G3}");
    }

    // The polygon about the tube's arc holds it: no direction sees a point of the arc past every corner (64 directions,
    // the arc sampled at 201 points), for spans from a sliver to past a turn, in both orders and far from zero
    [Fact]
    public void The_polygon_about_a_meridian_arc_holds_it()
    {
        Span<double> radial = stackalloc double[BndLib.MeridianCorners], axial = stackalloc double[BndLib.MeridianCorners];
        var rng = new Random(126011);
        for (int trial = 0; trial < 2000; trial++)
        {
            // Slivers of about 1e-3, whose sagitta (1.2e-7) a missing push-out would leave outside the allowance
            double t1 = (rng.NextDouble() - 0.5) * 40, span = trial % 5 == 0 ? 1e-3 * (0.5 + rng.NextDouble()) : 7 * rng.NextDouble();
            double v1 = trial % 2 == 0 ? t1 : t1 + span, v2 = trial % 2 == 0 ? t1 + span : t1;
            int n = BndLib.MeridianPolygon(v1, v2, radial, axial);
            Assert.InRange(n, 3, BndLib.MeridianCorners);
            for (int i = 0; i <= 200; i++)
            {
                double t = t1 + span * i / 200, c = Math.Cos(t), s = Math.Sin(t);
                for (int d = 0; d < 64; d++)
                {
                    double a = 2 * Math.PI * d / 64, dx = Math.Cos(a), dy = Math.Sin(a), most = double.NegativeInfinity;
                    for (int k = 0; k < n; k++)
                    {
                        most = Math.Max(most, radial[k] * dx + axial[k] * dy);
                    }
                    // Within rounding of angles up to 20 (their units in the last place, 3.6e-15)
                    Assert.True(c * dx + s * dy <= most + 1e-13, $"[{v1}, {v2}]: the arc at {t} is past the polygon along {a}");
                }
            }
        }
    }

    // The box of a circle's or an ellipse's arc, in 3D and 2D, by each of the two ways the kernel boxes one (BndLib's
    // polygon and GeomBndLib's extremes), holds the arc at its true angles near zero and far from it (decision 2950:
    // reducing 1e12 into a turn drifts by 3.9e-5, which left such an arc's box short)
    [Fact]
    public void An_arcs_loose_box_holds_it_far_from_zero()
    {
        (double, double)[] ranges = [(0.3, 1.9), (5.9, 7.1), (-3.0, -0.2), (1e6, 1e6 + 0.5), (1e12, 1e12 + 0.5), (-1e12 - 0.5, -1e12)];
        double worst = double.NegativeInfinity;
        foreach (var f in Frames().Take(6))
        {
            CoordinateSystem frame = Frame(new Point3D(1, -2, 3), f.Tilt, f.Turn, f.Spin);
            var circle = new CircleCurve3D(frame.Frame, 5);
            var ellipse = new EllipseCurve3D(frame.Frame, 6, 2);
            var axis = new Axis2D(new Point2D(1, -2), new Direction2D(Math.Cos(f.Turn), Math.Sin(f.Turn)));
            var circle2 = new CircleCurve2D(axis, 5);
            var ellipse2 = new EllipseCurve2D(axis, 6, 2);
            foreach (var (u1, u2) in ranges)
            {
                (double Lo, double Hi) = (Math.Min(u1, u2), Math.Max(u1, u2));
                double[] Reach3(Curve3D c)
                {
                    var ps = Enumerable.Range(0, 4001).Select(i => c.Value(Lo + (Hi - Lo) * i / 4000)).ToArray();
                    return [-ps.Min(p => p.X), -ps.Min(p => p.Y), -ps.Min(p => p.Z), ps.Max(p => p.X), ps.Max(p => p.Y), ps.Max(p => p.Z)];
                }
                double[] Reach2(Curve2D c)
                {
                    var ps = Enumerable.Range(0, 4001).Select(i => c.Value(Lo + (Hi - Lo) * i / 4000)).ToArray();
                    return [-ps.Min(p => p.X), -ps.Min(p => p.Y), ps.Max(p => p.X), ps.Max(p => p.Y)];
                }
                double[] Sides2(Box2d box)
                {
                    box.Get(out double x0, out double y0, out double x1, out double y1);
                    return [-x0, -y0, x1, y1];
                }
                Box polygonCircle = new(), polygonEllipse = new();
                BndLib.Add(circle.Circle, u1, u2, 0, ref polygonCircle);
                BndLib.Add(ellipse.Ellipse, u1, u2, 0, ref polygonEllipse);
                Box2d polygonCircle2 = new(), polygonEllipse2 = new();
                BndLib.Add(circle2.Circle, u1, u2, 0, ref polygonCircle2);
                BndLib.Add(ellipse2.Ellipse, u1, u2, 0, ref polygonEllipse2);
                var cases = new (string Name, double[] Sides, double[] Reach)[]
                {
                    ("circle, BndLib", Sides(polygonCircle), Reach3(circle)),
                    ("circle, extremes", Sides(CircleBounds.Box(circle.Circle, u1, u2, 0)), Reach3(circle)),
                    ("ellipse, BndLib", Sides(polygonEllipse), Reach3(ellipse)),
                    ("ellipse, extremes", Sides(EllipseBounds.Box(ellipse.Ellipse, u1, u2, 0)), Reach3(ellipse)),
                    ("2D circle, BndLib", Sides2(polygonCircle2), Reach2(circle2)),
                    ("2D circle, extremes", Sides2(Circle2dBounds.Box(circle2.Circle, u1, u2, 0)), Reach2(circle2)),
                    ("2D ellipse, BndLib", Sides2(polygonEllipse2), Reach2(ellipse2)),
                    ("2D ellipse, extremes", Sides2(Ellipse2dBounds.Box(ellipse2.Ellipse, u1, u2, 0)), Reach2(ellipse2)),
                };
                foreach (var (name, sides, reach) in cases)
                {
                    double shortBy = Enumerable.Range(0, sides.Length).Max(k => reach[k] - sides[k]);
                    worst = Math.Max(worst, shortBy);
                    Assert.True(shortBy <= 1e-11, $"{name}, frame {f}, [{u1}, {u2}]: the box is short by {shortBy:G4}");
                }
            }
        }
        output.WriteLine($"worst short {worst:G3}");
    }
}
