// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Geometry;
using Kerf.Geometry;
using Kerf.Topology;
using Tool = Kerf.Engine.Topology.Brep.Tool;

namespace Kerf.Booleans;

/// <summary>
/// The elementary completeness check (decision 93303): a section of two elementary faces (planes, cylinders, cones, spheres,
/// tori) checked against the surfaces' own equations, which the intersector's answer doesn't use once it has approximated a
/// curve. It proves, never suspects: (1) a point of the section where the surfaces cross, not touch, inside both faces, has a
/// curve through it that the section lacks; (2) a point where one face, sampled on a grid, crosses the other surface, found
/// to the root, inside both faces, that no curve or point of the section comes near, is a piece the section lacks; (3) a
/// curve whose points, taken to the surfaces' true intersection, move by more than a share of its length isn't that
/// intersection (a loop a hair wide, where the faces are near tangent and any curve between them is within tolerance of
/// both). (1) and (2) refuse as <c>boolean.section-contact-missed</c>, (3) as <c>boolean.section-curve-off</c>.
/// </summary>
internal static partial class SectionCurvesRoute
{
    // Samples of each face each way for (2)
    internal const int CheckSamples = 48;

    // How far, as a share of the smaller face's size, a found point must be from the section, and from both faces' sides
    internal const double CheckReach = 1e-2;

    // The sine between the surfaces' normals above which a point of the section is a crossing, not a touch
    internal const double CrossingSine = 0.05;

    // The share of a curve's length by which its points may move to the true intersection (3)
    internal const double OffShare = 2e-3;

    // A surface's equation: a signed distance from it, zero on the whole surface, with the gradient. Exact for planes,
    // cylinders and spheres; for a cone, the distance in the meridian half-plane from the nearer nappe's generator (both
    // nappes: a face may run past the apex); for a torus, from the nearer of the meridian circle and, for a spindle torus,
    // its mirror (the inner lemon, where R + r cos v < 0). A cone's apex and a horn or spindle torus's points on its axis are
    // singular: the gradient there is arbitrary, and the checks leave points within reach of them alone (Singular)
    private readonly record struct Implicit(int Kind, Point3D O, Vector3D A, double R1, double R2, double Sin, double Cos)
    {
        public static Implicit? Of(Surface s) => s switch
        {
            PlaneSurface p => new Implicit(0, p.Plane.Origin, new Vector3D(p.Plane.Axis.Direction), 0, 0, 0, 1),
            CylindricalSurface c => new Implicit(1, c.Cylinder.Origin, new Vector3D(c.Cylinder.Axis.Direction), c.Cylinder.Radius, 0, 0, 1),
            ConicalSurface k => new Implicit(2, k.Cone.Origin, new Vector3D(k.Cone.Axis.Direction), k.Cone.ReferenceRadius, 0,
                                             Math.Sin(k.Cone.SemiAngle.Radians), Math.Cos(k.Cone.SemiAngle.Radians)),
            SphericalSurface p => new Implicit(3, p.Sphere.Origin, new Vector3D(0, 0, 1), p.Sphere.Radius, 0, 0, 1),
            ToroidalSurface t => new Implicit(4, t.Torus.Origin, new Vector3D(t.Torus.Axis.Direction), t.Torus.MajorRadius, t.Torus.MinorRadius, 0, 1),
            _ => null,
        };

        public double Value(Point3D p, out Vector3D grad)
        {
            Vector3D w = new(O, p);
            if (Kind == 0)
            {
                grad = A;
                return w.Dot(A);
            }
            if (Kind == 3)
            {
                double d = w.Magnitude;
                grad = d > 0 ? w / d : A;
                return d - R1;
            }
            double h = w.Dot(A);
            Vector3D radial = w - A * h;
            double rho = radial.Magnitude;
            Vector3D out1 = rho > 1e-300 ? radial / rho : Perpendicular(A);
            switch (Kind)
            {
                case 1:
                    grad = out1;
                    return rho - R1;
                case 2:
                {
                    // The cone's radius at this height, negative past the apex: there the nappe is the other way round
                    double r = R1 + h * Sin / Cos, s = r < 0 ? -1 : 1;
                    grad = out1 * Cos - A * (s * Sin);
                    return (rho - Math.Abs(r)) * Cos;
                }
                default:
                {
                    double qr = rho - R1, q = Math.Sqrt(qr * qr + h * h);
                    Vector3D g1 = q > 0 ? (out1 * qr + A * h) / q : out1;
                    double f1 = q - R2;
                    if (!(R2 > R1 && R1 > 0))
                    {
                        grad = g1;
                        return f1;
                    }
                    // A spindle torus: the lemon, the meridian circle mirrored in the axis, is the surface too. Outside the
                    // apple f1 > 0; between apple and lemon f1 < 0 < f2; inside the lemon f2 < 0 and the sign is back to +
                    double pr = rho + R1, q2 = Math.Sqrt(pr * pr + h * h), f2 = q2 - R2;
                    Vector3D g2 = q2 > 0 ? (out1 * pr + A * h) / q2 : out1;
                    if (f2 <= 0)
                    {
                        grad = -g2;
                        return -f2;
                    }
                    if (f1 >= 0 || -f1 <= f2)
                    {
                        grad = g1;
                        return f1;
                    }
                    grad = -g2;
                    return -f2;
                }
            }
        }

        // Whether p is within reach of the surface's singular points: a cone's apex, a horn or spindle torus's points on
        // its axis
        public bool Singular(Point3D p, double reach)
        {
            if (Kind == 2)
            {
                return p.DistanceTo(O + A * (-R1 * Cos / Sin)) <= reach;
            }
            if (Kind == 4 && R2 >= R1)
            {
                double h = Math.Sqrt(R2 * R2 - R1 * R1);
                return p.DistanceTo(O + A * h) <= reach || p.DistanceTo(O - A * h) <= reach;
            }
            return false;
        }

        private static Vector3D Perpendicular(Vector3D a)
        {
            Vector3D t = Math.Abs(a.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
            Vector3D n = a.Cross(t);
            return n / n.Magnitude;
        }
    }

    // One face for the check: its surface's equation, its parameter box, its size
    private sealed record CheckedFace(Face Face, Surface Surface, Implicit Equation, ParameterBox Box, double Size)
    {
        public static CheckedFace? Of(Face face, bool rectangular)
        {
            if (Tool.Surface(face) is not { } surface || Implicit.Of(surface) is not { } equation || !(rectangular || Rectangular(face)))
            {
                return null;
            }
            ParameterBox box = ParameterBox.Of(face);
            double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
            for (int i = 0; i <= 8; i++)
            {
                for (int j = 0; j <= 8; j++)
                {
                    Point3D p = surface.Evaluate(box.U.Low + (box.U.High - box.U.Low) * i / 8, box.V.Low + (box.V.High - box.V.Low) * j / 8);
                    x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); z0 = Math.Min(z0, p.Z);
                    x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y); z1 = Math.Max(z1, p.Z);
                }
            }
            double size = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
            return double.IsFinite(size) && size > 0 ? new CheckedFace(face, surface, equation, box, size) : null;
        }

        // The point's parameters on the face, in closed form
        public Point2D Parameters(Point3D p)
        {
            double u, v;
            switch (Surface)
            {
                case PlaneSurface s: ElSLib.Parameters(s.Plane, p, out u, out v); break;
                case CylindricalSurface s: ElSLib.Parameters(s.Cylinder, p, out u, out v); break;
                case ConicalSurface s: ElSLib.Parameters(s.Cone, p, out u, out v); break;
                case SphericalSurface s: ElSLib.Parameters(s.Sphere, p, out u, out v); break;
                default: ElSLib.Parameters(((ToroidalSurface)Surface).Torus, p, out u, out v); break;
            }
            // Into the box's period
            u = Into(u, Box.U);
            v = Into(v, Box.V);
            return new Point2D(u, v);
        }

        private static double Into(double x, ParameterRange r)
        {
            if (r.Period > 0)
            {
                while (x < r.Low)
                {
                    x += r.Period;
                }
                while (x > r.Low + r.Period)
                {
                    x -= r.Period;
                }
            }
            return x;
        }

        // Whether p, on the surface, is inside the face and farther than reach from its sides (a sphere's poles and a full
        // period's seam aren't sides: curves pass through them)
        public bool Inside(Point3D p, double reach)
        {
            Point2D uv = Parameters(p);
            if (Surface.Evaluate(uv.X, uv.Y).DistanceTo(p) > reach || !Box.Holds(uv))
            {
                return false;
            }
            bool fullU = Box.U.Period > 0 && Box.U.High - Box.U.Low >= Box.U.Period * (1 - 1e-12);
            bool fullV = Surface is SphericalSurface && Box.V.Low <= -Math.PI / 2 + 1e-12 && Box.V.High >= Math.PI / 2 - 1e-12
                         || Box.V.Period > 0 && Box.V.High - Box.V.Low >= Box.V.Period * (1 - 1e-12);
            if (!fullU && Math.Min(p.DistanceTo(Surface.Evaluate(Box.U.Low, uv.Y)), p.DistanceTo(Surface.Evaluate(Box.U.High, uv.Y))) <= reach)
            {
                return false;
            }
            if (!fullV && Math.Min(p.DistanceTo(Surface.Evaluate(uv.X, Box.V.Low)), p.DistanceTo(Surface.Evaluate(uv.X, Box.V.High))) <= reach)
            {
                return false;
            }
            return true;
        }
    }

    // What the check found, for the tests and probes: the worst share of a curve's length its points move to the true
    // intersection, and the first proof of a miss
    internal readonly record struct ElementaryFinding(double WorstOffShare, string? Missed, string? Off);

    // The result, with CheckElementary's verdict, its fits watched in a scope of their own (decision 2797): the section's
    // and the direct way's scopes have closed by now, so an inexact fit is a warning on the result, not an escape, and an
    // expected failure in the check is the result's error, as at every public boundary (decision 3010)
    private static Result<SectionCurves> Checked(Face first, Face second, SectionCurves made, bool closedForm,
                                                 Func<Diagnostic, Result<SectionCurves>> wrong, Func<Result<SectionCurves>> right)
        => InexactFits.Watched(() => CheckElementary(first, second, made.Curves, made.Touches, closedForm) is { } error
            ? wrong(error)
            : right());

    /// <summary>The error if the section of two elementary faces is proved incomplete or off (decision 93303); null if not, or
    /// if the faces aren't both elementary and rectangular. <paramref name="closedForm"/>: the direct route's answer, all lines
    /// and conics, which skips the grid (2).</summary>
    internal static Diagnostic? CheckElementary(Face first, Face second, IReadOnlyList<SectionCurve> curves, IReadOnlyList<SectionTouch> touches,
                                                bool closedForm = false)
    {
        if (Elementary(first, second, curves, touches, closedForm) is not { } found)
        {
            return null;
        }
        if (found.Missed is { } missed)
        {
            return Diagnostic.Error(BooleanDiagnostics.SectionContactMissed, missed);
        }
        return found.Off is { } off ? Diagnostic.Error(BooleanDiagnostics.SectionCurveOff, off) : null;
    }

    internal static ElementaryFinding? Elementary(Face first, Face second, IReadOnlyList<SectionCurve> curves, IReadOnlyList<SectionTouch> touches,
                                                  bool closedForm = false)
    {
        // The direct route has asked that both are their parameter boxes
        if (CheckedFace.Of(first, closedForm) is not { } a || CheckedFace.Of(second, closedForm) is not { } b)
        {
            return null;
        }
        double reach = CheckReach * Math.Min(a.Size, b.Size);
        static string At(Point3D p) => string.Create(CultureInfo.InvariantCulture, $"({p.X:G9}, {p.Y:G9}, {p.Z:G9})");

        if (closedForm && touches.Count == 0 && curves.Count == 0)
        {
            return new ElementaryFinding(0, null, null);
        }
        // The section as points and segments, for how near a point comes to it
        var points = new List<Point3D>(touches.Select(t => t.Point));
        var segments = new List<(Point3D, Point3D)>();
        bool gridded = !closedForm && (curves.Count == 0 || curves.Any(c => !Exact(c.Curve)));
        foreach (SectionCurve c in gridded ? curves : [])
        {
            Point3D previous = c.Curve.Evaluate(c.Range.Minimum);
            points.Add(previous);
            for (int k = 1; k <= 256; k++)
            {
                Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 256);
                segments.Add((previous, p));
                previous = p;
            }
        }
        // The grid's roots come in runs along the section: the search starts at the chord the last one was near
        int lastNear = 0;
        bool Near(Point3D q, double within)
        {
            foreach (Point3D p in points)
            {
                if (p.DistanceTo(q) <= within)
                {
                    return true;
                }
            }
            for (int k = 0; k < segments.Count; k++)
            {
                int m = (lastNear + k) % segments.Count;
                (Point3D s, Point3D e) = segments[m];
                Vector3D d = new(s, e), w = new(s, q);
                double l2 = d.Dot(d), t = l2 > 0 ? Math.Clamp(w.Dot(d) / l2, 0, 1) : 0;
                if ((s + d * t).DistanceTo(q) <= within)
                {
                    lastNear = m;
                    return true;
                }
            }
            return false;
        }

        // Within reach of a cone's apex or a torus's point on its axis, either gradient is arbitrary: (1) and (3) leave such
        // points alone
        bool Singular(Point3D p) => a.Equation.Singular(p, reach) || b.Equation.Singular(p, reach);

        // (1) A point of the section where the surfaces cross
        foreach (SectionTouch t in touches)
        {
            if (Singular(t.Point))
            {
                continue;
            }
            a.Equation.Value(t.Point, out Vector3D g1);
            b.Equation.Value(t.Point, out Vector3D g2);
            if (g1.Cross(g2).Magnitude > CrossingSine && a.Inside(t.Point, reach) && b.Inside(t.Point, reach))
            {
                return new ElementaryFinding(0, $"The section is incomplete: the faces cross at {At(t.Point)}, inside both, where the section has only a point; a curve through it is missing.", null);
            }
        }

        // (2) Where each face, sampled, crosses the other surface. Not for the direct route's answer, whose curves are the
        // analytic intersectors' whole lines and conics, nothing approximated (and where the grid would cost as much as the
        // section: 0.2 to 0.6 ms on a 0.4 to 1.3 ms pair)
        // Nor where every curve the section's way gave is a line or conic: the analytic intersectors' answer there too. It
        // runs where a curve was approximated, or where there's no curve at all
        foreach ((CheckedFace grid, CheckedFace other) in gridded ? new[] { (a, b), (b, a) } : [])
        {
            int n = CheckSamples;
            var values = new double[n + 1, n + 1];
            double U(int i) => grid.Box.U.Low + (grid.Box.U.High - grid.Box.U.Low) * i / n;
            double V(int j) => grid.Box.V.Low + (grid.Box.V.High - grid.Box.V.Low) * j / n;
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= n; j++)
                {
                    values[i, j] = other.Equation.Value(grid.Surface.Evaluate(U(i), V(j)), out _);
                }
            }
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= n; j++)
                {
                    foreach ((int i2, int j2) in new[] { (i + 1, j), (i, j + 1) })
                    {
                        if (i2 > n || j2 > n || !(values[i, j] * values[i2, j2] < 0))
                        {
                            continue;
                        }
                        // The root along the grid's edge, bracketed (regula falsi, Illinois): a point of the face on the
                        // other surface, to 1e-9 of the size; the bracket's halving each third step keeps it to the
                        // bisection's 60 steps at worst
                        double lo = 0, hi = 1, flo = values[i, j], fhi = values[i2, j2], rootTol = 1e-9 * Math.Max(1, other.Size);
                        Point3D q = default;
                        double fq = double.NaN;
                        for (int k = 0, side = 0; k < 60; k++)
                        {
                            double mid = k % 3 == 2 ? 0.5 * (lo + hi) : (lo * fhi - hi * flo) / (fhi - flo);
                            if (!(mid > lo && mid < hi))
                            {
                                mid = 0.5 * (lo + hi);
                            }
                            q = grid.Surface.Evaluate(U(i) + (U(i2) - U(i)) * mid, V(j) + (V(j2) - V(j)) * mid);
                            fq = other.Equation.Value(q, out _);
                            if (Math.Abs(fq) <= rootTol || hi - lo < 1e-15)
                            {
                                break;
                            }
                            if (fq * flo > 0)
                            {
                                lo = mid;
                                flo = fq;
                                fhi = side == -1 ? fhi / 2 : fhi;
                                side = -1;
                            }
                            else
                            {
                                hi = mid;
                                fhi = fq;
                                flo = side == 1 ? flo / 2 : flo;
                                side = 1;
                            }
                        }
                        if (!(Math.Abs(fq) <= rootTol) || !grid.Inside(q, reach) || !other.Inside(q, reach))
                        {
                            continue;
                        }
                        if (!Near(q, reach))
                        {
                            return new ElementaryFinding(0, $"The section is incomplete: the faces meet at {At(q)}, inside both, and no curve or point of the section comes within {reach:G3} of it.", null);
                        }
                    }
                }
            }
        }

        // (3) Each curve's points taken to the true intersection (Gauss-Newton on both equations, the least move)
        double worst = 0;
        string? off = null;
        foreach (SectionCurve c in curves)
        {
            // A line or conic, as made, has no wiggle to miss between 16 points; an approximated curve is taken at 64
            int n = Exact(c.Curve) ? 16 : 64;
            double length = 0, moved = 0;
            Point3D previous = c.Curve.Evaluate(c.Range.Minimum);
            for (int k = 0; k <= n; k++)
            {
                Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / n);
                length += p.DistanceTo(previous);
                previous = p;
                if (!Singular(p) && Project(a.Equation, b.Equation, p) is { } q && !Singular(q))
                {
                    moved = Math.Max(moved, p.DistanceTo(q));
                }
            }
            if (!(length > 0))
            {
                continue;
            }
            double share = moved / length;
            worst = Math.Max(worst, share);
            if (share > OffShare && moved > 4 * c.Tolerance && off is null)
            {
                off = string.Create(CultureInfo.InvariantCulture,
                    $"A curve of the section, {length:G3} long, is off the faces' intersection: its points lie up to {moved:G3} from it ({share:P2} of its length), though within its tolerance of both faces, as where the faces are near tangent.");
            }
        }
        return new ElementaryFinding(worst, null, off);
    }

    // Whether a section's curve is a line or a conic (not an approximation)
    private static bool Exact(Curve3D curve) =>
        (curve is TrimmedCurve3D t ? t.BasisCurve : curve) is LineCurve3D or ConicCurve3D;

    // The point of both surfaces nearest p, by Gauss-Newton's least moves; null if it doesn't settle
    private static Point3D? Project(Implicit a, Implicit b, Point3D p)
    {
        Point3D q = p;
        for (int k = 0; k < 40; k++)
        {
            double f1 = a.Value(q, out Vector3D g1), f2 = b.Value(q, out Vector3D g2);
            if (Math.Abs(f1) < 1e-15 && Math.Abs(f2) < 1e-15)
            {
                return q;
            }
            double m11 = g1.Dot(g1), m12 = g1.Dot(g2), m22 = g2.Dot(g2), det = m11 * m22 - m12 * m12;
            if (!(det > 1e-24))
            {
                return null;
            }
            double l1 = (m22 * f1 - m12 * f2) / det, l2 = (m11 * f2 - m12 * f1) / det;
            Vector3D step = g1 * l1 + g2 * l2;
            q = q - step;
            if (step.Magnitude < 1e-15)
            {
                return q;
            }
        }
        return Math.Abs(a.Value(q, out _)) < 1e-12 && Math.Abs(b.Value(q, out _)) < 1e-12 ? q : null;
    }
}
