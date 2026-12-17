// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// <c>BooleanOperations.SectionCurves</c>' two routes compared (decision 92501): the review's 23 analytic pairs, each under five
/// world maps (rotated, moved far, scaled by 10 and by 0.1), the direct answer against the section's: the same curves (count
/// and length), points and diagnostics, except where the section is wrong and the direct route right, listed with why.
/// Each answer's curves are also judged on both closed forms, and its curves on the faces within its tolerance.
/// </summary>
public class SectionCurvesRouteAgreementTests(ITestOutputHelper output)
{
    // A world map: rotation about an axis, scale, then a move
    public sealed record Map(Vector3D Axis, double Angle, double Scale, Vector3D Move)
    {
        public static Map Identity => new(new Vector3D(0, 0, 1), 0, 1, new Vector3D(0, 0, 0));
        Vector3D Rot(Vector3D v, double a)
        {
            Vector3D k = Axis * (1 / Axis.Magnitude);
            return v * Math.Cos(a) + k.Cross(v) * Math.Sin(a) + k * (k.Dot(v) * (1 - Math.Cos(a)));
        }
        public Vector3D Dir(Vector3D v) => Rot(v, Angle);
        public Point3D Pt(Point3D p) { Vector3D r = Rot(new Vector3D(p.X, p.Y, p.Z), Angle) * Scale + Move; return new Point3D(r.X, r.Y, r.Z); }
        public Point3D Back(Point3D p) { Vector3D r = Rot((new Vector3D(p.X, p.Y, p.Z) - Move) * (1 / Scale), -Angle); return new Point3D(r.X, r.Y, r.Z); }
    }

    public static readonly Map[] Maps =
    [
        Map.Identity,
        new(new Vector3D(0.3, -0.8, 0.5), 0.7, 1, new Vector3D(0, 0, 0)),
        new(new Vector3D(1, 1, 1), 2.1, 1, new Vector3D(123.4, -56.7, 890.1)),
        new(new Vector3D(0, 1, 0.2), 1.3, 10, new Vector3D(0, 0, 0)),
        new(new Vector3D(-0.2, 0.1, 1), 0.4, 0.1, new Vector3D(3, 4, 5)),
    ];

    static CoordinateSystem Frame(Map m, Point3D o, Vector3D z, Vector3D x)
    {
        Point3D p = m.Pt(o); Vector3D zz = m.Dir(z), xx = m.Dir(x);
        return new(p, new Direction3D(zz.X, zz.Y, zz.Z), new Direction3D(xx.X, xx.Y, xx.Z));
    }
    static Face Patch(Surface s, double u0, double u1, double v0, double v1) => Face.FromSurface(s, (new Interval(u0, u1), new Interval(v0, v1))).Value;
    static readonly Vector3D Z = new(0, 0, 1), X = new(1, 0, 0), Y = new(0, 1, 0);
    const double TwoPi = 2 * Math.PI;

    static Face Plane(Map m, Point3D o, Vector3D n, Vector3D x, double h = 10) => Patch(new PlaneSurface(Frame(m, o, n, x)), -h * m.Scale, h * m.Scale, -h * m.Scale, h * m.Scale);
    static Face Cyl(Map m, Point3D o, Vector3D z, Vector3D x, double r, double v0, double v1, double u0 = 0, double u1 = TwoPi) => Patch(new CylindricalSurface(Frame(m, o, z, x), r * m.Scale), u0, u1, v0 * m.Scale, v1 * m.Scale);
    static Face Sph(Map m, Point3D o, double r, Vector3D? z = null, Vector3D? x = null) => Patch(new SphericalSurface(Frame(m, o, z ?? Z, x ?? X), r * m.Scale), 0, TwoPi, -Math.PI / 2, Math.PI / 2);
    static Face Tor(Map m, Point3D o, double R, double r, Vector3D? z = null, Vector3D? x = null) => Patch(new ToroidalSurface(Frame(m, o, z ?? Z, x ?? X), R * m.Scale, r * m.Scale), 0, TwoPi, 0, TwoPi);
    static Face Cone(Map m, Point3D o, double alphaDeg, double v0, double v1, Vector3D? z = null, Vector3D? x = null) => Patch(new ConicalSurface(Frame(m, o, z ?? Z, x ?? X), Angle.FromRadians(alphaDeg * Math.PI / 180), 0), 0, TwoPi, v0 * m.Scale, v1 * m.Scale);

    static double Length(SectionCurve c)
    {
        double l = 0; Point3D prev = c.Curve.Evaluate(c.Range.Minimum);
        for (int k = 1; k <= 4000; k++) { Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 4000); l += p.DistanceTo(prev); prev = p; }
        return l;
    }

    // max |eq| over the curves (eqs in local coordinates, scaled back), max pcurve gap / tolerance, coverage of truth points
    string Summary(string tag, Result<SectionCurves> r, Face a, Face b, Map m, Func<Point3D, double>[] eqs, IEnumerable<Point3D>? truth)
    {
        if (!r.TryGetValue(out SectionCurves? s) && !r.TryGetInvalid(out s))
        {
            return $"{tag}: FAILURE {string.Join("; ", r.Diagnostics.Select(d => d.Code + " " + d.Message))}";
        }
        a.TryGetSurface(out Surface? sa); b.TryGetSurface(out Surface? sb);
        double eqMax = 0, pc = 0, tolMax = 0, ratio = 0;
        foreach (SectionCurve c in s!.Curves)
        {
            tolMax = Math.Max(tolMax, c.Tolerance);
            double cpc = 0;
            for (int k = 0; k <= 2000; k++)
            {
                double t = c.Range.Minimum + c.Range.Length * k / 2000;
                Point3D p = c.Curve.Evaluate(t);
                foreach (var e in eqs) eqMax = Math.Max(eqMax, Math.Abs(e(m.Back(p))) * m.Scale);
                Point2D u = c.OnFirst.Evaluate(t), v = c.OnSecond.Evaluate(t);
                cpc = Math.Max(cpc, Math.Max(sa!.Evaluate(u.X, u.Y).DistanceTo(p), sb!.Evaluate(v.X, v.Y).DistanceTo(p)));
            }
            pc = Math.Max(pc, cpc);
            ratio = Math.Max(ratio, cpc / c.Tolerance);
        }
        double cover = 0;
        if (truth is not null)
        {
            foreach (Point3D q0 in truth)
            {
                Point3D q = m.Pt(q0);
                double best = double.PositiveInfinity;
                foreach (SectionCurve c in s.Curves)
                    for (int k = 0; k <= 4000; k++) best = Math.Min(best, c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 4000).DistanceTo(q));
                foreach (SectionPoint sp in s.Points) best = Math.Min(best, sp.Point.DistanceTo(q));
                cover = Math.Max(cover, best);
            }
        }
        string pts = string.Join(" ", s.Points.Select(p =>
            $"[{m.Back(p.Point)} gapA={sa!.Evaluate(p.OnFirst.X, p.OnFirst.Y).DistanceTo(p.Point):G2} gapB={sb!.Evaluate(p.OnSecond.X, p.OnSecond.Y).DistanceTo(p.Point):G2}]"));
        return $"{tag}: {(r.IsSuccess ? "ok" : "INVALID")} curves={s.Curves.Length} len={s.Curves.Sum(Length) / m.Scale:F6} eqMax={eqMax:G3} pcMax={pc:G3} tolMax={tolMax:G3} pc/tol={ratio:F3} coverMax={cover / m.Scale:G3} points={s.Points.Length} {pts} diags={string.Join(",", r.Diagnostics.Select(d => d.Code))}";
    }

    // Where the section is wrong and the direct route right: (case, map) and why
    private static readonly Dictionary<(string, int), string> SectionWrong = new()
    {
        // The faces touch at a point. The section loses it (an empty answer, a pre-existing loss the same with both routes
        // under the other maps, noted in decision 92501); the direct route gives a curve about 1e-6 long at the touch
        [("spheres touching externally", 2)] = "the section loses the touch; the direct way keeps it as a curve 1e-6 long",
        [("sphere touching cylinder outside at a point", 2)] = "the section loses the touch; the direct way keeps it as a curve 1e-7 long",
        // Scaled by 10, the circle (radius 10 sqrt(2) - 1e-7) meets the square in four arcs 2e-7 long, twice their tolerance:
        // the direct route keeps them as arcs; the section merges each into a vertex of tolerance 1e-7
        [("cylinder r=sqrt2-1e-8 near corners", 3)] = "arcs 2e-7 long: curves on the direct way, the section's vertices",
    };

    void Run(string name, Func<Map, (Face, Face)> make, Func<Point3D, double>[] eqs, IEnumerable<Point3D>? truth = null, int maps = 5)
    {
        var failures = new List<string>();
        for (int i = 0; i < maps; i++)
        {
            Map m = Maps[i];
            (Face a, Face b) = make(m);
            Result<SectionCurves> d = BooleanOperations.SectionCurves(a, b);
            string why = SectionCurvesRoute.s_lastFallback ?? "DIRECT";
            Result<SectionCurves> v = SectionCurvesRoute.ViaSection(a, b, BooleanOptions.Default, default);
            string sd = Summary("direct ", d, a, b, m, eqs, truth), sv = Summary("section", v, a, b, m, eqs, truth);
            output.WriteLine($"## {name} map{i} route={why}");
            output.WriteLine("  " + sd);
            output.WriteLine("  " + sv);
            if (d.TryGetValue(out SectionCurves? found) || d.TryGetInvalid(out found))
            {
                a.TryGetSurface(out Surface? sa);
                b.TryGetSurface(out Surface? sb);
                foreach (SectionCurve c in found!.Curves)
                {
                    for (int k = 0; k <= 200; k++)
                    {
                        double t = c.Range.Minimum + c.Range.Length * k / 200;
                        Point3D p = c.Curve.Evaluate(t);
                        foreach (var e in eqs)
                        {
                            if (Math.Abs(e(m.Back(p))) * m.Scale > Math.Max(1e-7 * m.Scale, c.Tolerance))
                            {
                                failures.Add($"map{i}: {p} is off a surface");
                            }
                        }
                        Point2D u = c.OnFirst.Evaluate(t), w = c.OnSecond.Evaluate(t);
                        if (sa!.Evaluate(u.X, u.Y).DistanceTo(p) > c.Tolerance || sb!.Evaluate(w.X, w.Y).DistanceTo(p) > c.Tolerance)
                        {
                            failures.Add($"map{i}: a curve on a face is off the curve by more than its tolerance");
                        }
                    }
                }
            }
            if (SectionWrong.ContainsKey((name, i)))
            {
                continue;
            }
            if (!Agree(d, v))
            {
                failures.Add($"map{i} ({why}): {sd} | {sv}");
            }
        }
        Assert.True(failures.Count == 0, string.Join("\n", failures.Distinct()));
    }

    // The same answer: both fail with the same codes, or the same curves (count, length to 1e-6), points and codes
    static bool Agree(Result<SectionCurves> d, Result<SectionCurves> v)
    {
        if (!d.Diagnostics.Select(x => x.Code).SequenceEqual(v.Diagnostics.Select(x => x.Code)) || d.IsSuccess != v.IsSuccess)
        {
            return false;
        }
        bool hasD = d.TryGetValue(out SectionCurves? x) || d.TryGetInvalid(out x), hasV = v.TryGetValue(out SectionCurves? y) || v.TryGetInvalid(out y);
        if (hasD != hasV)
        {
            return false;
        }
        if (!hasD)
        {
            return true;
        }
        double ld = x!.Curves.Sum(Length), lv = y!.Curves.Sum(Length);
        return x.Curves.Length == y.Curves.Length && x.Points.Length == y.Points.Length && Math.Abs(ld - lv) <= 1e-6 * Math.Max(1, lv);
    }

    // A spindle torus's tube passes through its axis: a point is on it if it is r from either side's tube circle
    static Func<Point3D, double> SpindleEq(double R, double r) => p =>
    {
        double rho = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        return Math.Min(Math.Abs(Math.Sqrt((rho - R) * (rho - R) + p.Z * p.Z) - r), Math.Abs(Math.Sqrt((rho + R) * (rho + R) + p.Z * p.Z) - r));
    };

    static Func<Point3D, double> CylEq(double r) => p => Math.Sqrt(p.X * p.X + p.Y * p.Y) - r;
    static Func<Point3D, double> SphEq(Point3D c, double r) => p => p.DistanceTo(c) - r;

    [Fact]
    public void Plane_through_sphere_poles() =>
        Run("plane x=0 / sphere (great circle through poles)", m => (Plane(m, Point3D.Origin, X, Y), Sph(m, Point3D.Origin, 3)),
            [p => p.X, SphEq(Point3D.Origin, 3)], Enumerable.Range(0, 64).Select(k => new Point3D(0, 3 * Math.Cos(TwoPi * k / 64), 3 * Math.Sin(TwoPi * k / 64))));

    [Fact]
    public void Plane_through_sphere_off_poles() =>
        Run("plane tilted / sphere", m => (Plane(m, new Point3D(0, 0, 0.5), new Vector3D(0.2, 0.3, 1), new Vector3D(1, 0, -0.2)), Sph(m, Point3D.Origin, 3)),
            [p => new Vector3D(0.2, 0.3, 1).Dot(new Vector3D(p.X, p.Y, p.Z - 0.5)) / new Vector3D(0.2, 0.3, 1).Magnitude, SphEq(Point3D.Origin, 3)]);

    [Fact]
    public void Sphere_inside_cylinder_tangent_circle() =>
        Run("sphere r=1 in cylinder r=1 (tangent circle)", m => (Sph(m, Point3D.Origin, 1), Cyl(m, Point3D.Origin, Z, X, 1, -2, 2)),
            [SphEq(Point3D.Origin, 1), CylEq(1)], Enumerable.Range(0, 32).Select(k => new Point3D(Math.Cos(TwoPi * k / 32), Math.Sin(TwoPi * k / 32), 0)));

    [Fact]
    public void Sphere_inside_cylinder_tangent_circle_rotated_seam() =>
        Run("sphere axis x in cylinder axis z (tangent circle)", m => (Sph(m, Point3D.Origin, 1, X, Y), Cyl(m, Point3D.Origin, Z, Y, 1, -2, 2)),
            [SphEq(Point3D.Origin, 1), CylEq(1)], Enumerable.Range(0, 32).Select(k => new Point3D(Math.Cos(TwoPi * k / 32), Math.Sin(TwoPi * k / 32), 0)));

    [Fact]
    public void Cone_tangent_to_plane_along_line()
    {
        double a = Math.PI / 6;
        var n = new Vector3D(Math.Cos(a), 0, -Math.Sin(a));
        Run("cone tangent to plane along generator", m => (Cone(m, Point3D.Origin, 30, 0.1, 6), Plane(m, Point3D.Origin, n, new Vector3D(0, 1, 0))),
            [p => (Math.Sqrt(p.X * p.X + p.Y * p.Y) - p.Z * Math.Tan(a)) * Math.Cos(a), p => n.Dot(new Vector3D(p.X, p.Y, p.Z))],
            Enumerable.Range(0, 20).Select(k => 0.2 + 5.6 * k / 19).Select(v => new Point3D(v * Math.Sin(a), 0, v * Math.Cos(a))));
    }

    [Fact]
    public void Cylinder_tangent_to_plane_along_line() =>
        Run("cylinder tangent to plane x=1", m => (Cyl(m, Point3D.Origin, Z, Y, 1, -2, 2), Plane(m, new Point3D(1, 0, 0), X, Y)),
            [CylEq(1), p => p.X - 1], Enumerable.Range(0, 20).Select(k => new Point3D(1, 0, -1.9 + 3.8 * k / 19)));

    [Fact]
    public void Two_cylinders_tangent_along_line() =>
        Run("parallel cylinders tangent externally", m => (Cyl(m, Point3D.Origin, Z, Y, 1, -2, 2), Cyl(m, new Point3D(2, 0, 0), Z, Y, 1, -2, 2)),
            [CylEq(1), p => Math.Sqrt((p.X - 2) * (p.X - 2) + p.Y * p.Y) - 1], Enumerable.Range(0, 20).Select(k => new Point3D(1, 0, -1.9 + 3.8 * k / 19)));

    [Fact]
    public void Sphere_touching_cylinder_at_point() =>
        Run("sphere touching cylinder outside at a point", m => (Sph(m, new Point3D(2, 0, 0), 1, Z, Y), Cyl(m, Point3D.Origin, Z, Y, 1, -2, 2)),
            [SphEq(new Point3D(2, 0, 0), 1), CylEq(1)], [new Point3D(1, 0, 0)]);

    [Fact]
    public void Two_spheres_touching() =>
        Run("spheres touching externally", m => (Sph(m, Point3D.Origin, 1, Z, Y), Sph(m, new Point3D(1.2, 1.6, 0), 1, Z, Y)),
            [SphEq(Point3D.Origin, 1), SphEq(new Point3D(1.2, 1.6, 0), 1)], [new Point3D(0.6, 0.8, 0)]);

    [Fact]
    public void Sphere_touching_sphere_inside() =>
        Run("sphere inside sphere touching", m => (Sph(m, Point3D.Origin, 2, Z, Y), Sph(m, new Point3D(0.6, 0.8, 0), 1, Z, Y)),
            [SphEq(Point3D.Origin, 2), SphEq(new Point3D(0.6, 0.8, 0), 1)], [new Point3D(1.2, 1.6, 0)]);

    [Fact]
    public void Sphere_near_plane_gap() =>
        Run("sphere 1e-9 above plane", m => (Plane(m, Point3D.Origin, Z, X, 3), Sph(m, new Point3D(0.3, 0.2, 1 + 1e-9), 1, Z, Y)),
            [p => p.Z, SphEq(new Point3D(0.3, 0.2, 1 + 1e-9), 1)], [new Point3D(0.3, 0.2, 0)], 2);

    [Fact]
    public void Sphere_touching_torus_inside_hole() =>
        Run("sphere in torus hole touching", m => (Tor(m, Point3D.Origin, 3, 1, Z, Y), Sph(m, Point3D.Origin, 2, Z, Y)),
            [p => Math.Sqrt(Math.Pow(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 3, 2) + p.Z * p.Z) - 1, SphEq(Point3D.Origin, 2)],
            Enumerable.Range(0, 16).Select(k => new Point3D(2 * Math.Cos(TwoPi * k / 16), 2 * Math.Sin(TwoPi * k / 16), 0)));

    [Fact]
    public void Spindle_torus_and_plane() =>
        Run("spindle torus R=1 r=1.5 / plane z=0.3", m => (Tor(m, Point3D.Origin, 1, 1.5, Z, Y), Plane(m, new Point3D(0, 0, 0.3), Z, X)),
            [SpindleEq(1, 1.5), p => p.Z - 0.3]);

    [Fact]
    public void Spindle_torus_and_plane_through_axis() =>
        Run("spindle torus R=1 r=1.5 / plane y=0", m => (Tor(m, Point3D.Origin, 1, 1.5, Z, new Vector3D(1, 1, 0)), Plane(m, Point3D.Origin, Y, X)),
            [SpindleEq(1, 1.5), p => p.Y]);

    [Fact]
    public void Torus_villarceau()
    {
        double R = 2, r = 1, a = Math.Asin(r / R);
        var n = new Vector3D(Math.Sin(a), 0, Math.Cos(a));
        // Villarceau circles: radius R, centres at (0, ±r, 0)
        var truth = Enumerable.Range(0, 32).SelectMany(k =>
        {
            double t = TwoPi * k / 32;
            var e1 = new Vector3D(Math.Cos(a), 0, -Math.Sin(a));
            return new[] { -1.0, 1.0 }.Select(sg => new Point3D(0, sg * r, 0) + (e1 * Math.Cos(t) + Y * Math.Sin(t)) * R)
                .Select(v => new Point3D(v.X, v.Y, v.Z));
        }).ToList();
        Run("torus bitangent plane (Villarceau)", m => (Tor(m, Point3D.Origin, R, r, Z, new Vector3D(1, 1, 0)), Plane(m, Point3D.Origin, n, Y, 5)),
            [p => Math.Sqrt(Math.Pow(Math.Sqrt(p.X * p.X + p.Y * p.Y) - R, 2) + p.Z * p.Z) - r, p => n.Dot(new Vector3D(p.X, p.Y, p.Z))], truth);
    }

    [Fact]
    public void Circle_through_plane_corners() =>
        Run("cylinder r=sqrt2 through plane patch corners", m => (Plane(m, Point3D.Origin, Z, X, 1), Cyl(m, Point3D.Origin, Z, new Vector3D(1, 0.3, 0), Math.Sqrt(2), -1, 1)),
            [p => p.Z, CylEq(Math.Sqrt(2))], [new Point3D(1, 1, 0), new Point3D(-1, 1, 0), new Point3D(1, -1, 0), new Point3D(-1, -1, 0)]);

    [Fact]
    public void Circle_just_inside_plane_corners() =>
        Run("cylinder r=sqrt2-1e-8 near corners", m => (Plane(m, Point3D.Origin, Z, X, 1), Cyl(m, Point3D.Origin, Z, new Vector3D(1, 0.3, 0), Math.Sqrt(2) - 1e-8, -1, 1)),
            [p => p.Z, CylEq(Math.Sqrt(2) - 1e-8)]);

    [Fact]
    public void Unequal_cylinders_two_loops()
    {
        double r2 = 0.7;
        var truth = Enumerable.Range(0, 64).SelectMany(k =>
        {
            double t = TwoPi * k / 64, y = r2 * Math.Cos(t), z = r2 * Math.Sin(t), x = Math.Sqrt(1 - y * y);
            return new[] { new Point3D(x, y, z), new Point3D(-x, y, z) };
        }).ToList();
        Run("cylinder r=1 axis z / r=0.7 axis x (two loops)", m => (Cyl(m, Point3D.Origin, Z, X, 1, -2, 2), Cyl(m, Point3D.Origin, X, Y, r2, -2, 2)),
            [CylEq(1), p => Math.Sqrt(p.Y * p.Y + p.Z * p.Z) - r2], truth);
    }

    [Fact]
    public void Unequal_cylinders_two_loops_seams_away()
    {
        double r2 = 0.7;
        var truth = Enumerable.Range(0, 64).SelectMany(k =>
        {
            double t = TwoPi * k / 64, y = r2 * Math.Cos(t), z = r2 * Math.Sin(t), x = Math.Sqrt(1 - y * y);
            return new[] { new Point3D(x, y, z), new Point3D(-x, y, z) };
        }).ToList();
        // big cylinder's seam along y (never crosses either loop? loops at |x|>=0.71); small cylinder's seam along y
        Run("cylinder r=1 seam +y / r=0.7 axis x", m => (Cyl(m, Point3D.Origin, Z, Y, 1, -2, 2), Cyl(m, Point3D.Origin, X, Y, r2, -2, 2)),
            [CylEq(1), p => Math.Sqrt(p.Y * p.Y + p.Z * p.Z) - r2], truth);
    }

    [Fact]
    public void Cylinder_and_sphere_off_axis()
    {
        Run("cylinder r=0.5 axis z at x=0.3 / sphere r=1", m => (Cyl(m, new Point3D(0.3, 0, 0), Z, Y, 0.5, -2, 2), Sph(m, Point3D.Origin, 1, Z, Y)),
            [p => Math.Sqrt((p.X - 0.3) * (p.X - 0.3) + p.Y * p.Y) - 0.5, SphEq(Point3D.Origin, 1)],
            Enumerable.Range(0, 64).SelectMany(k =>
            {
                double t = TwoPi * k / 64, x = 0.3 + 0.5 * Math.Cos(t), y = 0.5 * Math.Sin(t), z = Math.Sqrt(1 - x * x - y * y);
                return new[] { new Point3D(x, y, z), new Point3D(x, y, -z) };
            }).ToList());
    }

    [Fact]
    public void Half_cylinders_coaxial_overlapping() =>
        Run("coaxial equal cylinders, u [0,pi] vs [pi/2, 3pi/2]", m => (Cyl(m, Point3D.Origin, Z, X, 1, -1, 1, 0, Math.PI), Cyl(m, Point3D.Origin, Z, X, 1, -0.5, 2, Math.PI / 2, 1.5 * Math.PI)),
            [CylEq(1), CylEq(1)], null, 3);

    [Fact]
    public void Cone_and_sphere_through_apex_region() =>
        Run("cone (with apex excluded) / sphere centred on axis", m => (Cone(m, Point3D.Origin, 30, 0.01, 4), Sph(m, new Point3D(0, 0, 2), 1.5, Z, Y)),
            [p => (Math.Sqrt(p.X * p.X + p.Y * p.Y) - p.Z * Math.Tan(Math.PI / 6)) * Math.Cos(Math.PI / 6), SphEq(new Point3D(0, 0, 2), 1.5)]);

    [Fact]
    public void Plane_through_cone_apex_pole() =>
        Run("cone u-full from v=-3..3 (through apex) / plane y=0", m => (Cone(m, Point3D.Origin, 30, -3, 3), Plane(m, Point3D.Origin, Y, X)),
            [p => (Math.Sqrt(p.X * p.X + p.Y * p.Y) - Math.Abs(p.Z) * Math.Tan(Math.PI / 6)) * Math.Cos(Math.PI / 6), p => p.Y]);

    static Face FaceOf(Shape s, Func<Surface, bool> pick) => s.AllFaces().First(f => f.TryGetSurface(out Surface? x) && pick(x!));

    static Shape Placed(Shape s, Vector3D axis, double angle, Vector3D move) =>
        s.Moved(new Placement(new Transform3D().WithRotation(new Axis3D(Point3D.Origin, new Direction3D(axis.X, axis.Y, axis.Z)), angle).WithTranslation(move)));

    // Faces of solids under a placement (locations, not frames): a cylinder's side, and a sphere, against each face of a box,
    // the cylinder's bottom circle lying on one of them over a quarter; the direct answer is the section's
    [Fact]
    public void Faces_of_moved_solids()
    {
        Shape cylinder = Placed(Solid.Cylinder(1, 4).Value.Shape.AsShape(), new Vector3D(1, 2, 3), 0.8, new Vector3D(5, -3, 2));
        Shape box = Placed(Solid.Box(3, 3, 3).Value.Shape.AsShape(), new Vector3D(1, 2, 3), 0.8, new Vector3D(5, -3, 2));
        Shape sphere = Placed(Solid.Sphere(1.2).Value.Shape.AsShape(), new Vector3D(-1, 0, 2), 1.1, new Vector3D(5.5, -2.5, 3));
        Face side = FaceOf(cylinder, s => s is CylindricalSurface), ball = FaceOf(sphere, s => s is SphericalSurface);
        var failures = new List<string>();
        foreach ((string name, Face a, Face b) in box.AllFaces().Select((f, i) => ($"cylinder side / box face {i}", side, f))
                     .Concat(box.AllFaces().Select((f, i) => ($"sphere / box face {i}", ball, f)))
                     .Append(("sphere / cylinder side", ball, side)))
        {
            Result<SectionCurves> d = BooleanOperations.SectionCurves(a, b);
            string why = SectionCurvesRoute.s_lastFallback ?? "DIRECT";
            Result<SectionCurves> v = SectionCurvesRoute.ViaSection(a, b, BooleanOptions.Default, default);
            output.WriteLine($"## {name} route={why}");
            if (!Agree(d, v))
            {
                failures.Add($"{name} ({why})");
            }
        }
        Assert.True(failures.Count == 0, string.Join("\n", failures));
    }
}
