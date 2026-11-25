// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: how far a face's mesh is from its surface, bounded on the triangles themselves, whatever algorithm made them
/// (decisions 10201 and 10209). OCCT's control measures the surface's distance from each triangle's plane at the triangle's
/// middle in parameters and its links' midpoints, which isn't the mesh's distance from the surface: a B-spline extrusion
/// meshed at 0.001 was 0.0107 from its surface, and the control's own figure, 0.0133, was never reported.
/// </summary>
/// <remarks>
/// <para>
/// <b>In closed form.</b> A plane's triangle is as far from it as its furthest corner. A sphere bounds a ball, so a
/// triangle's furthest point inside it is R less the least distance from the centre to the triangle, and outside it the
/// furthest corner; a cylinder likewise, with the least distance from the axis to the triangle, measured across it (the
/// triangle seen along the axis). Both are exact. A cone bounds a convex solid on one nappe, and a point's signed distance
/// from it, f (positive inside), is concave, so over a triangle f is at most its tangent plane's largest at a corner, taken at
/// the furthest inside of the samples below, and at least its least at a corner: a bound.
/// </para>
/// <para>
/// <b>Elsewhere, a torus among them,</b> the triangle T is divided n by n, and each point q of the grid compared with the
/// surface at the same share of the corners' parameters, φ: d = |q − S(φ)|, the distance to a point of the surface, so never
/// less than q's distance from it. Over each small triangle, T less S at the parameters interpolated is at most the largest
/// d at its corners plus the linear interpolation's error, (|S_uu| Δu² + 2 |S_uv| Δu Δv + |S_vv| Δv²) / 8 over the
/// small triangle's spans Δu and Δv in the parameters: so no point of T is further from the surface than that. The second
/// derivatives are bounded in closed form on a torus (R + r, r and r); on another surface each is the largest at the
/// triangle's corners and middle, doubled: the bound holds wherever a second derivative over a triangle is within twice
/// the largest sampled, which is the measure's one assumption. A triangle
/// whose bound passes the limit is divided again at 8 and 16, each point now projected to its foot on the
/// surface (Gauss-Newton, every step on the surface, the nearest kept) and the parameters interpolated from the feet, until
/// it's decided. A face's figure is the largest bound; the largest point measured is kept beside it.
/// </para>
/// </remarks>
internal static class MeshDeviation
{
    // The weights of the seven samples at which a cone's signed distance is compared for its tangent plane
    private static readonly (double A, double B, double C)[] Samples =
    [
        (1.0 / 3, 1.0 / 3, 1.0 / 3),
        (0.5, 0.25, 0.25), (0.25, 0.5, 0.25), (0.25, 0.25, 0.5),
        (0.5, 0.5, 0.0), (0.0, 0.5, 0.5), (0.5, 0.0, 0.5),
    ];

    // How near two corners of a triangle are taken as one point
    private const double Coincident = 1e-9;

    // The divisions of a triangle tried in turn, the first with two steps of projection, the others to the foot
    private static readonly int[] Divisions = [4, 8, 16];

    /// <summary>
    /// The furthest the triangulation's triangles can be from the surface, as above, in the surface's own coordinates (the
    /// nodes' before they're stored in the face), and in <paramref name="measured"/> the furthest point measured.
    /// </summary>
    public static double Of(FaceSurfaceAdaptor surface, Triangulation triangulation, double limit, out double measured)
    {
        measured = 0.0;
        if (triangulation.TriangleCount == 0 || !triangulation.HasUVNodes)
        {
            return 0.0;
        }

        SurfaceKind kind = surface.GetType();
        Bound bound = kind switch
        {
            SurfaceKind.Plane => Bound.Plane(surface.Plane()),
            SurfaceKind.Cylinder => Bound.Cylinder(surface.Cylinder()),
            SurfaceKind.Sphere => Bound.Sphere(surface.Sphere()),
            SurfaceKind.Cone => Bound.Cone(surface.Cone()),
            _ => default,
        };
        // The second derivatives' bounds on a torus, in closed form (|S_uu| ≤ R + r, |S_vv| = r, |S_uv| ≤ r); elsewhere
        // sampled, each node's once
        Curvatures? torus = kind == SurfaceKind.Torus
            ? new Curvatures(surface.Torus().MajorRadius + surface.Torus().MinorRadius, surface.Torus().MinorRadius, surface.Torus().MinorRadius)
            : null;
        Torus3D? feet = kind == SurfaceKind.Torus ? surface.Torus() : null;
        Curvatures[]? nodeCurvature = null;
        // An extrusion of a polynomial curve: its second derivative bounded from the curve's poles, span by span, which is
        // a bound, not a sample
        CurveSecond? extruded = kind == SurfaceKind.SurfaceOfExtrusion ? CurveSecond.Of(surface.BasisCurve()) : null;

        double worst = 0.0;
        Span<Point3D> corners = stackalloc Point3D[3];
        Span<Point2D> parameters = stackalloc Point2D[3];
        Span<int> nodes = stackalloc int[3];
        for (int t = 1; t <= triangulation.TriangleCount; t++)
        {
            triangulation.Triangle(t).Get(out nodes[0], out nodes[1], out nodes[2]);
            for (int k = 0; k < 3; k++)
            {
                corners[k] = triangulation.Node(nodes[k]);
                parameters[k] = triangulation.UVNode(nodes[k]);
            }

            // A triangle with two corners at one point, as at a cone's apex, has no area, and its points are those of its
            // other two sides, each a neighbour's side too: its corners' parameters, at a pole, can't be interpolated
            if (corners[0].SquareDistanceTo(corners[1]) <= Coincident * Coincident || corners[1].SquareDistanceTo(corners[2]) <= Coincident * Coincident
                || corners[2].SquareDistanceTo(corners[0]) <= Coincident * Coincident)
            {
                continue;
            }

            if (bound.Kind != BoundKind.None && bound.Of(corners) is double exact)
            {
                worst = Math.Max(worst, exact);
                measured = Math.Max(measured, exact);
                continue;
            }

            Curvatures curvature;
            if (torus is { } closedForm)
            {
                curvature = closedForm;
            }
            else if (extruded is not null)
            {
                // Over the triangle's span in u, widened by itself each way, for its points' feet
                double lo = Math.Min(parameters[0].X, Math.Min(parameters[1].X, parameters[2].X));
                double hi = Math.Max(parameters[0].X, Math.Max(parameters[1].X, parameters[2].X));
                curvature = new Curvatures(extruded.Max(lo - (hi - lo), hi + (hi - lo)), 0.0, 0.0) with { Lo = lo - (hi - lo), Hi = hi + (hi - lo) };
            }
            else
            {
                nodeCurvature ??= new Curvatures[triangulation.NodeCount + 1];
                var middle = new Point2D((parameters[0].X + parameters[1].X + parameters[2].X) / 3, (parameters[0].Y + parameters[1].Y + parameters[2].Y) / 3);
                curvature = Curvature(surface, middle);
                for (int k = 0; k < 3; k++)
                {
                    if (!nodeCurvature[nodes[k]].Known)
                    {
                        nodeCurvature[nodes[k]] = Curvature(surface, parameters[k]);
                    }

                    curvature = curvature.Max(nodeCurvature[nodes[k]]);
                }

                curvature = curvature.Doubled();
            }

            worst = Math.Max(worst, Subdivided(surface, feet, corners, parameters, limit, curvature, ref measured));
        }

        return worst;
    }

    // The sizes of the surface's second derivatives, |S_uu|, |S_vv| and |S_uv|, bounds of them over a triangle
    private readonly record struct Curvatures(double UU, double VV, double UV)
    {
        // The range of u the bound holds over, where it's the curve's (infinite otherwise): a small triangle whose points'
        // feet fall outside it is bounded from its points' own parameters only
        public double Lo { get; init; } = double.NegativeInfinity;

        public double Hi { get; init; } = double.PositiveInfinity;

        public bool Known => UU > 0 || VV > 0 || UV > 0 || double.IsPositiveInfinity(UU);

        public Curvatures Max(Curvatures other) => new(Math.Max(UU, other.UU), Math.Max(VV, other.VV), Math.Max(UV, other.UV));

        public Curvatures Doubled() => new(2 * UU, 2 * VV, 2 * UV);

        // The linear interpolation's error over a small triangle whose corners span du and dv in the parameters: at a point,
        // half of Σ μ D²S[δ, δ] over its corners' offsets δ. The weighted squares of the offsets in u are at most a quarter
        // of du² (a variance over an interval), likewise in v, and Σ μ |δu δv| is at most the root of their product
        // (Cauchy-Schwarz), so it's at most (UU du² + 2 UV du dv + VV dv²) / 8: a long thin triangle along u gains nothing
        // from S_uv
        public double Error(double du, double dv) => (UU * du * du + 2 * UV * du * dv + VV * dv * dv) / 8;
    }

    // The second derivatives' sizes at (u, v); infinite where they can't be evaluated, so the triangle is divided to the end
    // and its bound said
    private static Curvatures Curvature(FaceSurfaceAdaptor surface, Point2D at)
    {
        try
        {
            surface.D2(at.X, at.Y, out _, out _, out _, out Vector3D uu, out Vector3D vv, out Vector3D uv);
            var sizes = new Curvatures(uu.Magnitude, vv.Magnitude, uv.Magnitude);
            // A zero everywhere (a plane's) is known too
            return double.IsFinite(sizes.UU + sizes.VV + sizes.UV) ? sizes with { UU = Math.Max(sizes.UU, double.Epsilon) }
                                                                   : new Curvatures(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            return new Curvatures(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        }
    }

    // The triangle divided n by n, for n of Divisions in turn, until its bound is within the limit or a point of it is past
    // it: the bound, the largest point measured taken into measured
    private static double Subdivided(FaceSurfaceAdaptor surface, Torus3D? feet, ReadOnlySpan<Point3D> corners, ReadOnlySpan<Point2D> parameters, double limit,
                                     Curvatures curvature, ref double measured)
    {
        double bound = double.PositiveInfinity, largest = 0.0;
        foreach (int n in Divisions)
        {
            // First a step or two of Newton's method from each point's parameters, which takes out most of a point's figure
            // that is its distance along the surface; then, where that doesn't decide, finer and to the foot
            int steps = n == Divisions[0] ? 2 : 16;
            bound = Divided(surface, feet, corners, parameters, n, steps, n == Divisions[0] ? 0.5 * limit : 0.0, curvature, out largest);
            // Within the limit, it's decided. Past it, it's divided to the finest, so the bound said is as near the furthest
            // point as the division can bring it
            if (bound <= limit)
            {
                measured = Math.Max(measured, largest);
                return bound;
            }
        }

        // Past the limit at the finest: the bound is said, with the furthest point found
        measured = Math.Max(measured, largest);
        return bound;
    }

    // The bound over the triangle divided n by n: at each small triangle the largest of its corners' distances to the surface
    // at their parameters, plus the interpolation's error there; and the largest of those distances
    private static double Divided(FaceSurfaceAdaptor surface, Torus3D? feet, ReadOnlySpan<Point3D> corners, ReadOnlySpan<Point2D> parameters, int n, int steps,
                                  double near, Curvatures curvature, out double largest)
    {
        int count = (n + 1) * (n + 2) / 2;
        // Each point's distance at its share of the corners' parameters, and from its foot found by projection: a small
        // triangle's bound holds with either set of parameters interpolated, and the smaller is taken (a foot found across a
        // seam, or anywhere about a pole, spans the parameters widely, where the shares don't)
        Span<double> distance = count <= 160 ? stackalloc double[count] : new double[count];
        Span<Point2D> at = count <= 160 ? stackalloc Point2D[count] : new Point2D[count];
        Span<double> footDistance = count <= 160 ? stackalloc double[count] : new double[count];
        Span<Point2D> foot = count <= 160 ? stackalloc Point2D[count] : new Point2D[count];
        largest = 0.0;
        for (int a = 0; a <= n; a++)
        {
            for (int b = 0; a + b <= n; b++)
            {
                int c = n - a - b;
                double wa = (double)a / n, wb = (double)b / n, wc = (double)c / n;
                var q = new Point3D(wa * corners[0].X + wb * corners[1].X + wc * corners[2].X,
                                    wa * corners[0].Y + wb * corners[1].Y + wc * corners[2].Y,
                                    wa * corners[0].Z + wb * corners[1].Z + wc * corners[2].Z);
                double u = wa * parameters[0].X + wb * parameters[1].X + wc * parameters[2].X;
                double v = wa * parameters[0].Y + wb * parameters[1].Y + wc * parameters[2].Y;
                double d = q.DistanceTo(surface.Value(u, v));
                int i = Index(a, b, n);
                distance[i] = d;
                at[i] = new Point2D(u, v);
                double fu = u, fv = v;
                // On a torus the foot is found in closed form; elsewhere, a point already within half the limit needs no foot:
                // it decides nothing past it
                footDistance[i] = feet is { } torus ? TorusFoot(torus, q, ref fu, ref fv)
                    : d > near ? Projected(surface, q, ref fu, ref fv, d, steps) : d;
                foot[i] = new Point2D(fu, fv);
                largest = Math.Max(largest, footDistance[i]);
            }
        }

        double bound = 0.0;
        for (int a = 0; a < n; a++)
        {
            for (int b = 0; a + b < n; b++)
            {
                // The small triangle pointing up, (a, b), (a + 1, b), (a, b + 1), and where there's room the one pointing down
                int i = Index(a, b, n), j = Index(a + 1, b, n), k = Index(a, b + 1, n);
                bound = Math.Max(bound, Math.Min(Small(distance, at, i, j, k, curvature), Small(footDistance, foot, i, j, k, curvature)));
                if (a + b + 1 < n)
                {
                    int l = Index(a + 1, b + 1, n);
                    bound = Math.Max(bound, Math.Min(Small(distance, at, j, k, l, curvature), Small(footDistance, foot, j, k, l, curvature)));
                }
            }
        }

        return bound;
    }

    // The grid point (a, b) of a triangle divided n by n, in the order Divided fills them
    private static int Index(int a, int b, int n) => a * (n + 1) - a * (a - 1) / 2 + b;

    // A small triangle's bound: its corners' largest distance, plus the interpolation's error over its span in parameters
    private static double Small(ReadOnlySpan<double> distance, ReadOnlySpan<Point2D> at, int i, int j, int k, Curvatures curvature)
    {
        if (at[i].X < curvature.Lo || at[j].X < curvature.Lo || at[k].X < curvature.Lo
            || at[i].X > curvature.Hi || at[j].X > curvature.Hi || at[k].X > curvature.Hi)
        {
            return double.PositiveInfinity;
        }

        double du = Math.Max(at[i].X, Math.Max(at[j].X, at[k].X)) - Math.Min(at[i].X, Math.Min(at[j].X, at[k].X));
        double dv = Math.Max(at[i].Y, Math.Max(at[j].Y, at[k].Y)) - Math.Min(at[i].Y, Math.Min(at[j].Y, at[k].Y));
        return Math.Max(distance[i], Math.Max(distance[j], distance[k])) + curvature.Error(du, dv);
    }

    // The point's distance from the torus and its foot's parameters, each the branch nearest (u, v): the foot's angle about
    // the axis is the point's, and its angle round the tube the point's about the tube's centre circle there
    private static double TorusFoot(in Torus3D torus, in Point3D q, ref double u, ref double v)
    {
        CoordinateSystem frame = torus.Position;
        double x = (q.X - frame.Location.X) * frame.XDirection.X + (q.Y - frame.Location.Y) * frame.XDirection.Y + (q.Z - frame.Location.Z) * frame.XDirection.Z;
        double y = (q.X - frame.Location.X) * frame.YDirection.X + (q.Y - frame.Location.Y) * frame.YDirection.Y + (q.Z - frame.Location.Z) * frame.YDirection.Z;
        double z = (q.X - frame.Location.X) * frame.Direction.X + (q.Y - frame.Location.Y) * frame.Direction.Y + (q.Z - frame.Location.Z) * frame.Direction.Z;
        double rho = Math.Sqrt(x * x + y * y);
        double fu = Math.Atan2(y, x), fv = Math.Atan2(z, rho - torus.MajorRadius);
        u = fu + 2 * Math.PI * Math.Round((u - fu) / (2 * Math.PI));
        v = fv + 2 * Math.PI * Math.Round((v - fv) / (2 * Math.PI));
        return Math.Abs(Math.Sqrt((rho - torus.MajorRadius) * (rho - torus.MajorRadius) + z * z) - torus.MinorRadius);
    }

    // The distance from the point to the nearest surface point that Newton's method (Gauss-Newton on the squared distance)
    // reaches from (u, v), each step's point on the surface, so the result is never less than the point's distance; (u, v)
    // becomes that point's parameters
    private static double Projected(FaceSurfaceAdaptor surface, in Point3D point, ref double u, ref double v, double distance, int steps)
    {
        double best = distance;
        double cu = u, cv = v;
        for (int step = 0; step < steps; step++)
        {
            surface.D1(cu, cv, out Point3D on, out Vector3D du, out Vector3D dv);
            var r = new Vector3D(point, on);
            double a = du.Dot(du), b = du.Dot(dv), c = dv.Dot(dv);
            double ru = du.Dot(r), rv = dv.Dot(r);
            double det = a * c - b * b;
            if (!(Math.Abs(det) > 1e-300))
            {
                break;
            }

            double stepU = (b * rv - c * ru) / det, stepV = (b * ru - a * rv) / det;
            // A step that overshoots, as near a hard bend, is halved until it brings the point nearer
            double next = point.DistanceTo(surface.Value(cu + stepU, cv + stepV));
            for (int half = 0; half < 6 && !(next < best); half++)
            {
                stepU *= 0.5;
                stepV *= 0.5;
                next = point.DistanceTo(surface.Value(cu + stepU, cv + stepV));
            }

            if (!(next < best))
            {
                break;
            }

            cu += stepU;
            cv += stepV;
            (best, u, v) = (next, cu, cv);
            if (Math.Abs(stepU) * Math.Sqrt(a) + Math.Abs(stepV) * Math.Sqrt(c) < 1e-9 * Math.Max(1.0, best))
            {
                break;
            }
        }

        return best;
    }

    // A polynomial curve's second derivative bounded span by span from its poles: a B-spline's second derivative is a
    // B-spline of degree p - 2 on the same knots, whose poles are the poles' second differences scaled by the knots, and a
    // B-spline lies in the hull of the poles of its span. A rational or periodic curve isn't taken (null): its surface's
    // derivatives are sampled instead
    private sealed class CurveSecond
    {
        private readonly double[] _starts;
        private readonly double[] _most;

        private CurveSecond(double[] starts, double[] most)
        {
            _starts = starts;
            _most = most;
        }

        public static CurveSecond? Of(CurveAdaptorBase curve)
        {
            try
            {
                switch (curve.GetType())
                {
                    case CurveKind.Line:
                        return new CurveSecond([double.NegativeInfinity], [0.0]);
                    case CurveKind.BezierCurve:
                    {
                        BezierCurve3D bezier = curve.Bezier();
                        if (bezier.IsRational)
                        {
                            return null;
                        }

                        int degree = bezier.Degree;
                        var poles = new Point3D[bezier.PoleCount];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            poles[i] = bezier.Pole(i + 1);
                        }

                        double[] knots = [.. Enumerable.Repeat(0.0, degree + 1), .. Enumerable.Repeat(1.0, degree + 1)];
                        return FromPoles(poles, knots, degree);
                    }
                    case CurveKind.BSplineCurve:
                    {
                        BSplineCurve3D spline = curve.BSpline();
                        if (spline.IsRational || spline.IsPeriodic)
                        {
                            return null;
                        }

                        var poles = new Point3D[spline.PoleCount];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            poles[i] = spline.Pole(i + 1);
                        }

                        var knots = new List<double>();
                        for (int i = 1; i <= spline.KnotCount; i++)
                        {
                            for (int m = 0; m < spline.Multiplicity(i); m++)
                            {
                                knots.Add(spline.Knot(i));
                            }
                        }

                        return knots.Count == poles.Length + spline.Degree + 1 ? FromPoles(poles, [.. knots], spline.Degree) : null;
                    }
                    default:
                        return null;
                }
            }
            catch (Exception e) when (Foundation.Refusal.IsFailure(e))
            {
                return null;
            }
        }

        // For each span [t_k, t_k+1] of the flat knots, the largest second-derivative pole acting on it
        private static CurveSecond FromPoles(Point3D[] poles, double[] t, int p)
        {
            int n = poles.Length;
            var spans = new List<double>();
            var most = new List<double>();
            if (p < 2)
            {
                return new CurveSecond([double.NegativeInfinity], [0.0]);
            }

            // First-derivative poles Q_i (i < n - 1), degree p - 1; second R_i (i < n - 2), degree p - 2
            var q = new Vector3D[n - 1];
            for (int i = 0; i < n - 1; i++)
            {
                double span = t[i + p + 1] - t[i + 1];
                q[i] = span > 0 ? new Vector3D(poles[i], poles[i + 1]) * (p / span) : default;
            }

            var r = new double[Math.Max(0, n - 2)];
            for (int i = 0; i < n - 2; i++)
            {
                double span = t[i + p + 1] - t[i + 2];
                r[i] = span > 0 ? (q[i + 1] - q[i]).Magnitude * ((p - 1) / span) : 0.0;
            }

            for (int k = p; k < n; k++)
            {
                if (!(t[k + 1] > t[k]))
                {
                    continue;
                }

                double largest = 0.0;
                for (int i = Math.Max(0, k - p); i <= Math.Min(r.Length - 1, k - 2); i++)
                {
                    largest = Math.Max(largest, r[i]);
                }

                spans.Add(t[k]);
                most.Add(largest);
            }

            return new CurveSecond([.. spans], [.. most]);
        }

        // The largest over the spans meeting [lo, hi], the first reaching back past the curve's start and the last on past its end
        public double Max(double lo, double hi)
        {
            double largest = 0.0;
            for (int s = 0; s < _starts.Length; s++)
            {
                double start = s == 0 ? double.NegativeInfinity : _starts[s];
                double end = s + 1 < _starts.Length ? _starts[s + 1] : double.PositiveInfinity;
                if (start <= hi && end >= lo)
                {
                    largest = Math.Max(largest, _most[s]);
                }
            }

            return largest;
        }
    }

    private enum BoundKind
    {
        None,
        Plane,
        Cylinder,
        Sphere,
        Cone,
    }

    // A surface whose distance from a triangle is found or bounded in closed form
    private readonly record struct Bound(BoundKind Kind, Point3D Origin, Direction3D Axis, double Radius, double Sin, double Cos)
    {
        public static Bound Plane(in Plane3D plane) => new(BoundKind.Plane, plane.Location, plane.Axis.Direction, 0, 0, 1);

        public static Bound Cylinder(in Cylinder3D cylinder) => new(BoundKind.Cylinder, cylinder.Location, cylinder.Axis.Direction, cylinder.Radius, 0, 1);

        public static Bound Sphere(in Sphere3D sphere) => new(BoundKind.Sphere, sphere.Location, default, sphere.Radius, 0, 1);

        public static Bound Cone(in Cone3D cone) =>
            new(BoundKind.Cone, cone.Location, cone.Axis.Direction, cone.RefRadius, Math.Sin(cone.SemiAngle), Math.Cos(cone.SemiAngle));

        // The triangle's distance from the surface (a bound, for a cone), or null where the closed form doesn't hold (a
        // cone's triangle reaching past its apex, or one about its axis)
        public double? Of(ReadOnlySpan<Point3D> corners)
        {
            switch (Kind)
            {
                case BoundKind.Plane:
                {
                    double most = 0.0;
                    foreach (Point3D p in corners)
                    {
                        most = Math.Max(most, Math.Abs(Height(p)));
                    }

                    return most;
                }
                case BoundKind.Sphere:
                {
                    // Inside: R less the least distance from the centre; outside: the furthest corner
                    double outside = 0.0;
                    foreach (Point3D p in corners)
                    {
                        outside = Math.Max(outside, p.DistanceTo(Origin) - Radius);
                    }

                    return Math.Max(outside, Radius - Nearest(Origin, corners[0], corners[1], corners[2]));
                }
                case BoundKind.Cylinder:
                {
                    // The same across the axis: the triangle seen along the axis, a point being its distance from it
                    Span<Point3D> across = stackalloc Point3D[3];
                    double outside = 0.0;
                    for (int k = 0; k < 3; k++)
                    {
                        across[k] = Across(corners[k]);
                        outside = Math.Max(outside, new Vector3D(across[k].X, across[k].Y, across[k].Z).Magnitude - Radius);
                    }

                    return Math.Max(outside, Radius - Nearest(new Point3D(0, 0, 0), across[0], across[1], across[2]));
                }
                default:
                    return Cone(corners);
            }
        }

        // The point less its height along the axis, from the axis's origin: its position across the axis
        private Point3D Across(in Point3D p)
        {
            double z = Height(p);
            return new Point3D(p.X - Origin.X - z * Axis.X, p.Y - Origin.Y - z * Axis.Y, p.Z - Origin.Z - z * Axis.Z);
        }

        private double Height(in Point3D p) =>
            (p.X - Origin.X) * Axis.X + (p.Y - Origin.Y) * Axis.Y + (p.Z - Origin.Z) * Axis.Z;

        // A cone's bound: the concave signed distance under its tangent plane, at the furthest inside of the samples. The
        // surface's radius R + z tan α runs negative on its other nappe, where a face of a cone whose reference circle is its
        // apex lies: there the same holds with the radius's sign turned, which the triangle's middle decides
        private double? Cone(ReadOnlySpan<Point3D> corners)
        {
            var mid = new Point3D((corners[0].X + corners[1].X + corners[2].X) / 3, (corners[0].Y + corners[1].Y + corners[2].Y) / 3,
                                  (corners[0].Z + corners[1].Z + corners[2].Z) / 3);
            Bound nappe = Height(mid) * Sin + Radius * Cos < 0 ? this with { Radius = -Radius, Sin = -Sin } : this;
            return nappe.OnNappe(corners);
        }

        private double? OnNappe(ReadOnlySpan<Point3D> corners)
        {
            Point3D touch = default;
            double atTouch = double.NegativeInfinity;
            Vector3D gradient = default;
            foreach ((double a, double b, double c) in Samples)
            {
                var point = new Point3D(a * corners[0].X + b * corners[1].X + c * corners[2].X,
                                        a * corners[0].Y + b * corners[1].Y + c * corners[2].Y,
                                        a * corners[0].Z + b * corners[1].Z + c * corners[2].Z);
                // A sample on the axis has no gradient: another is taken
                if (Signed(point, out Vector3D g, wanted: true) is not double f)
                {
                    continue;
                }

                if (f > atTouch)
                {
                    (touch, atTouch, gradient) = (point, f, g);
                }
            }

            if (double.IsNegativeInfinity(atTouch))
            {
                return null;
            }

            double over = double.NegativeInfinity, least = double.PositiveInfinity;
            foreach (Point3D p in corners)
            {
                if (Signed(p, out _, wanted: false) is not double f)
                {
                    return null;
                }

                least = Math.Min(least, f);
                over = Math.Max(over, gradient.Dot(new Vector3D(touch, p)));
            }

            return Math.Max(Math.Max(0.0, atTouch + over), Math.Max(0.0, -least));
        }

        // A point's signed distance from the cone, positive inside, and its gradient; null where it isn't defined. It's the
        // distance from the generator on the point's side, which is no less than the surface's while the foot of the
        // perpendicular is on this nappe, short of the apex: t sin α + R > 0, t the foot along the generator from the
        // reference circle, which is ρ sin² α + cos α (z sin α + R cos α); with ρ ≥ 0, z sin α + R cos α > 0 at the corners,
        // which is linear, keeps every point of the triangle so
        private double? Signed(in Point3D p, out Vector3D gradient, bool wanted)
        {
            gradient = default;
            double z = Height(p);
            Point3D across = Across(p);
            var radial = new Vector3D(across.X, across.Y, across.Z);
            double rho = radial.Magnitude;
            // At the apex itself (a corner there) the foot is the apex, on the surface
            if (!(z * Sin + Radius * Cos > -1e-7 * Math.Max(1.0, Math.Abs(Radius))))
            {
                return null;
            }

            if (!wanted)
            {
                return (Radius - rho) * Cos + z * Sin;
            }

            if (!(rho > 1e-12 * Math.Max(1.0, Radius)))
            {
                return null;
            }

            var outwards = radial / rho;
            gradient = new Vector3D(Sin * Axis.X - Cos * outwards.X, Sin * Axis.Y - Cos * outwards.Y, Sin * Axis.Z - Cos * outwards.Z);
            return (Radius - rho) * Cos + z * Sin;
        }

        // The least distance from the point to the triangle: to its plane where the foot is inside it, else to its sides
        private static double Nearest(in Point3D p, in Point3D a, in Point3D b, in Point3D c)
        {
            var ab = new Vector3D(a, b);
            var ac = new Vector3D(a, c);
            Vector3D normal = ab.Crossed(ac);
            double size = normal.Magnitude;
            if (size > 1e-300)
            {
                normal /= size;
                var ap = new Vector3D(a, p);
                double h = ap.Dot(normal);
                var foot = new Vector3D(ap.X - h * normal.X, ap.Y - h * normal.Y, ap.Z - h * normal.Z);
                // Inside where the foot is on the inner side of all three sides
                var bc = new Vector3D(b, c);
                var bp = new Vector3D(b, new Point3D(a.X + foot.X, a.Y + foot.Y, a.Z + foot.Z));
                var cp = new Vector3D(c, new Point3D(a.X + foot.X, a.Y + foot.Y, a.Z + foot.Z));
                var ca = new Vector3D(c, a);
                if (ab.Crossed(foot).Dot(normal) >= 0 && bc.Crossed(bp).Dot(normal) >= 0 && ca.Crossed(cp).Dot(normal) >= 0)
                {
                    return Math.Abs(h);
                }
            }

            return Math.Min(ToSegment(p, a, b), Math.Min(ToSegment(p, b, c), ToSegment(p, c, a)));
        }

        private static double ToSegment(in Point3D p, in Point3D a, in Point3D b)
        {
            var ab = new Vector3D(a, b);
            double length = ab.Dot(ab);
            double t = length > 0 ? Math.Clamp(new Vector3D(a, p).Dot(ab) / length, 0.0, 1.0) : 0.0;
            return p.DistanceTo(new Point3D(a.X + t * ab.X, a.Y + t * ab.Y, a.Z + t * ab.Z));
        }
    }
}
