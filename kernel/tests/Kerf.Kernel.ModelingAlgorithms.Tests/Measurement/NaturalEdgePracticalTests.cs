// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Measurement;

/// <summary>
/// Decision 93701 (NEN's review 2): crossings within a few T of the curved natural edges of ordinary freeform faces (a
/// NURBS cylinder, a half revolution, a loft, a fillet, an imported patch) were answered on the base and stay answered:
/// the tangent-line rule refuses the one-sheet proof beside a curved natural edge, but the walk's pieces come away from it.
/// A fast subset of the review's 2,160-call harness.
/// </summary>
public class NaturalEdgePracticalTests
{
    private static readonly double R2 = Math.Sqrt(0.5);

    // Rational circle-arc data: 9 poles, degree 2, a full circle of radius r in the xy plane at height z
    private static (double X, double Y, double W)[] Circle() =>
        [(1, 0, 1), (1, 1, R2), (0, 1, 1), (-1, 1, R2), (-1, 0, 1), (-1, -1, R2), (0, -1, 1), (1, -1, R2), (1, 0, 1)];

    // A: NURBS cylinder r 10, height 20 (u round, v up)
    private static BSplineSurface Cylinder()
    {
        var c = Circle();
        var p = new Point3D[9 * 2];
        var w = new double[9 * 2];
        for (int i = 0; i < 9; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                p[(i * 2) + j] = new Point3D(10 * c[i].X, 10 * c[i].Y, 20 * j);
                w[(i * 2) + j] = c[i].W;
            }
        }

        return new BSplineSurface(new Grid<Point3D>(p, 9, 2), [0, 0.25, 0.5, 0.75, 1], [0, 1], [3, 2, 2, 2, 3], [2, 2], 2, 1, false, false, new Grid<double>(w, 9, 2));
    }

    // B: a cubic arch profile (x from 3 to 9, z up and down) revolved 180 degrees about z (u round, rational; v along the profile)
    private static BSplineSurface HalfRevolution()
    {
        (double R, double Z)[] prof = [(3, 0), (4, 4), (7, 5), (9, 1)];
        (double X, double Y, double W)[] arc = [(1, 0, 1), (1, 1, R2), (0, 1, 1), (-1, 1, R2), (-1, 0, 1)];
        var p = new Point3D[5 * 4];
        var w = new double[5 * 4];
        for (int i = 0; i < 5; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                p[(i * 4) + j] = new Point3D(prof[j].R * arc[i].X, prof[j].R * arc[i].Y, prof[j].Z);
                w[(i * 4) + j] = arc[i].W;
            }
        }

        return new BSplineSurface(new Grid<Point3D>(p, 5, 4), [0, 0.5, 1], [0, 1], [3, 2, 3], [4, 4], 2, 3, false, false, new Grid<double>(w, 5, 4));
    }

    // C: a lofted wavy bicubic, 6 x 6 poles, its outline warped in xy (bulging out on two sides, in on two)
    private static BSplineSurface Loft()
    {
        var p = new Point3D[36];
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 6; j++)
            {
                double x = 2 * i, y = 2 * j;
                double sx = Math.Sin(Math.PI * j / 5), sy = Math.Sin(Math.PI * i / 5);
                x += i == 0 ? -1.5 * sx : i == 5 ? -1.0 * sx : 0;   // left bulges out, right in
                y += j == 0 ? -1.5 * sy : j == 5 ? -1.0 * sy : 0;   // bottom out, top in
                p[(i * 6) + j] = new Point3D(x, y, (1.5 * Math.Sin(0.7 * i)) + Math.Cos(0.9 * j));
            }
        }

        return new BSplineSurface(new Grid<Point3D>(p, 6, 6), [0, 0.3, 0.6, 1], [0, 0.4, 0.7, 1], [4, 1, 1, 4], [4, 1, 1, 4], 3, 3);
    }

    // D: a fillet blend, a rational quarter circle (u) swept along a cubic spine (v) that bends in plan
    private static BSplineSurface Fillet()
    {
        (double X, double Y)[] spine = [(0, 0), (5, 2), (10, -2), (15, 1)];
        var p = new Point3D[3 * 4];
        var w = new double[3 * 4];
        for (int j = 0; j < 4; j++)
        {
            double x = spine[j].X, y = spine[j].Y;
            // the quarter: from (y - 2, z 0) round to (y, z 2) about (y - 2, z 2), i.e. a concave fillet between a floor and a wall
            p[j] = new Point3D(x, y - 2, 0);
            p[4 + j] = new Point3D(x, y, 0);
            p[8 + j] = new Point3D(x, y, 2);
            w[j] = 1;
            w[4 + j] = R2;
            w[8 + j] = 1;
        }

        return new BSplineSurface(new Grid<Point3D>(p, 3, 4), [0, 1], [0, 1], [3, 3], [4, 4], 2, 3, false, false, new Grid<double>(w, 3, 4));
    }

    // E: an imported-looking bicubic, 8 x 7 poles, non-uniform knots, a domed patch with a rounded (convex) outline
    private static BSplineSurface Imported()
    {
        var p = new Point3D[56];
        for (int i = 0; i < 8; i++)
        {
            for (int j = 0; j < 7; j++)
            {
                double a = (i / 7.0) - 0.5, b = (j / 6.0) - 0.5;
                double x = 20 * a * (1 - (0.35 * b * b * 4)), y = 14 * b * (1 - (0.35 * a * a * 4));
                p[(i * 7) + j] = new Point3D(x + (0.3 * b), y, 3 - (0.02 * ((x * x) + (y * y))) + (0.2 * Math.Sin(i + j)));
            }
        }

        return new BSplineSurface(new Grid<Point3D>(p, 8, 7), [0, 0.11, 0.3, 0.42, 0.7, 1], [0, 0.2, 0.33, 0.8, 1], [4, 1, 1, 1, 1, 4], [4, 1, 1, 1, 4], 3, 3);
    }

    private static (double X, double Y, double Z) V(Point3D p) => (p.X, p.Y, p.Z);

    private static (double X, double Y, double Z) Sub((double X, double Y, double Z) a, (double X, double Y, double Z) b) => (a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    private static (double X, double Y, double Z) Cross((double X, double Y, double Z) a, (double X, double Y, double Z) b) =>
        ((a.Y * b.Z) - (a.Z * b.Y), (a.Z * b.X) - (a.X * b.Z), (a.X * b.Y) - (a.Y * b.X));

    private static double Len((double X, double Y, double Z) a) => Math.Sqrt((a.X * a.X) + (a.Y * a.Y) + (a.Z * a.Z));

    [Fact]
    public void Crossings_near_the_curved_natural_edges_of_ordinary_faces_are_answered()
    {
        const double tol = 1e-6;
        var odd = new List<string>();
        var cases = new (string Name, BSplineSurface S)[] { ("cyl", Cylinder()), ("rev", HalfRevolution()), ("loft", Loft()), ("fillet", Fillet()), ("imp", Imported()) };
        int right = 0, refused = 0, wrong = 0;
        foreach (var (name, s) in cases)
        {
            var (bu, bv) = s.Bounds;
            Face face = ShapeFactory.FromSurface(s, (bu, bv), checkResult: true).Value;
            double u0 = bu.Minimum, u1 = bu.Maximum, v0 = bv.Minimum, v1 = bv.Maximum;
            // the four sides (the cylinder's u sides, its closed seam, are skipped)
            foreach (int side in new[] { 0, 1, 2, 3 })
            {
                if (name == "cyl" && side >= 2)
                {
                    // its u sides are its closed seam: no edge, the surface goes on ("outside" crosses it)
                    continue;
                }

                foreach (double at in new[] { 0.5 })
                {
                    foreach (double dist in new[] { -2, 0.3, 2 })
                    {
                        foreach (double ang in new[] { 90.0, 20 })
                        {
                            // a place at 3D distance ~dist*tol inside the side
                            double eu = 1e-7 * (u1 - u0), ev = 1e-7 * (v1 - v0);
                            Func<double, (double, double)> uvAt = side switch
                            {
                                0 => q => (u0 + (at * (u1 - u0)), v0 + q),
                                1 => q => (u0 + (at * (u1 - u0)), v1 - q),
                                2 => q => (u0 + q, v0 + (at * (v1 - v0))),
                                _ => q => (u1 - q, v0 + (at * (v1 - v0))),
                            };
                            var (ua, va) = uvAt(0);
                            var (ub, vb) = uvAt(1e-6);
                            double rate = Len(Sub(V(s.Evaluate(ub, vb)), V(s.Evaluate(ua, va)))) / 1e-6;
                            var (u, v) = uvAt(Math.Max(dist, 0) * tol / rate);
                            var pt = V(s.Evaluate(u, v));
                            var su = Sub(V(s.Evaluate(u + eu, v)), V(s.Evaluate(u - eu, v)));
                            var sv = Sub(V(s.Evaluate(u, v + ev)), V(s.Evaluate(u, v - ev)));
                            var n = Cross(su, sv);
                            double nl = Len(n);
                            n = (n.X / nl, n.Y / nl, n.Z / nl);
                            // along the side, and outward square to it in the tangent plane
                            var tan = side < 2 ? su : sv;
                            double tl = Len(tan);
                            tan = (tan.X / tl, tan.Y / tl, tan.Z / tl);
                            var outw = Cross(n, tan);
                            (double X, double Y, double Z) inn = side switch { 0 => sv, 1 => (-sv.X, -sv.Y, -sv.Z), 2 => su, _ => (-su.X, -su.Y, -su.Z) };
                            double sg = (outw.X * inn.X) + (outw.Y * inn.Y) + (outw.Z * inn.Z) > 0 ? -1 : 1;
                            if (dist < 0)
                            {
                                pt = (pt.X + (sg * outw.X * -dist * tol), pt.Y + (sg * outw.Y * -dist * tol), pt.Z + (sg * outw.Z * -dist * tol));
                            }

                            double sa = Math.Sin(ang * Math.PI / 180), ca = Math.Cos(ang * Math.PI / 180);
                            (double X, double Y, double Z) dir = ((n.X * sa) + (tan.X * ca), (n.Y * sa) + (tan.Y * ca), (n.Z * sa) + (tan.Z * ca));
                            double half = 50 * tol;
                            var start = new Point3D(pt.X - (half * dir.X), pt.Y - (half * dir.Y), pt.Z - (half * dir.Z));
                            Edge edge = ShapeFactory.FromCurve(new LineCurve3D(start, new Direction3D(dir.X, dir.Y, dir.Z)), new Interval(0, 2 * half)).Value;
                            var r = edge.FindMeetings(face, new MeetingOptions { Tolerance = tol });
                            string what;
                            if (!r.IsSuccess)
                            {
                                refused++;
                                what = "REFUSED " + r.Diagnostics[0].Code;
                            }
                            else if (dist < 0 ? !r.Value.Any(m => m.Kind == MeetingKind.Crossing) : r.Value.Count(m => m.Kind == MeetingKind.Crossing) == 1 && r.Value.Count() == 1)
                            {
                                right++;
                                what = "right";
                            }
                            else
                            {
                                wrong++;
                                what = "ODD " + string.Join(", ", r.Value.Select(m => $"{m.Kind} {m.Flags}"));
                            }

                            if (what != "right")
                            {
                                odd.Add($"{name} side={side} d={dist}T ang={ang}: {what}");
                            }
                        }
                    }
                }
            }
        }

        Assert.True(refused == 0 && wrong == 0, $"right {right}: " + string.Join("; ", odd));
    }
}
