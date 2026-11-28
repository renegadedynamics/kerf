// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decision 11401): shapes that a screw motion carries into themselves, and the proved least distance between two of
/// them. A thread's flanks, crests and roots are ruled helicoids (a straight profile in a meridian, turned about an axis
/// and risen a pitch a turn), built as B-splines ruled between two one-turn helices; its corners are helices. Each such
/// shape, and anything on one (an edge on a flank), is a <see cref="Strip"/> of a <see cref="Screw"/>: a profile segment
/// turned through a range of angles, every point of the shape within a proved deviation of it.
/// </summary>
/// <remarks>
/// <para>
/// <b>Recognised by a proof, not a sample.</b> A B-spline is a polynomial on each knot span, and a helix's point at an
/// angle linear in the parameter is r(cos θ, sin θ) plus a rise linear in θ. Their difference interpolated at the span's
/// q = degree + 1 Chebyshev nodes is the B-spline less the helix's interpolant (the B-spline interpolates itself), so the
/// difference is no more than the Lebesgue constant (at most 2/π ln q + 1) times its largest value at the nodes, plus the
/// helix's interpolation error, √2 r w^q 2^(1 − 2q) / q! where w is the angle the span turns through: every q-th derivative
/// of the turning part is r w^q long, and the rise has none. A ruled face is linear across, as the helicoid between its two
/// helices is, so its deviation is its two rows' larger.
/// </para>
/// <para>
/// <b>The distance.</b> The screw carries each strip along itself, so two strips' distance depends only on the profile
/// parameters s and t and the angle Δ between their points: F = (r_a − r_b)² + 2 r_a r_b (1 − cos Δ) + (z_a − z_b − c Δ)²,
/// Δ over the difference of their turns. At each Δ, F is a quadratic in (s, t), least over the square in closed form, and
/// over an interval of Δ it is bounded below to second order (<see cref="Nearest"/>), so a search in Δ alone proves its
/// least; the bound below the shapes' distance is its root less the two deviations. A plane square to the axis or a coaxial
/// cone isn't screwed but turned: it is measured by its edges where a strip is proved not to meet it (PairNearest.Measure).
/// </para>
/// </remarks>
internal static class Helicoids
{
    /// <summary>The most a recognised shape may be from its strip: beyond it, not a helicoid worth the name.</summary>
    internal const double MostDeviation = 1e-6;

    /// <summary>The most an edge on a helicoid may be from it (its curve from its pcurve's points) for its strip to be used:
    /// a Boolean's section edges are, up to 4.6e-6 measured, whatever their tolerance says.</summary>
    internal const double MostApart = 1e-4;

    /// <summary>
    /// A screw motion: about the axis through <see cref="O"/> along <see cref="A"/>, angles from <see cref="X"/> towards
    /// <see cref="Y"/> (A × X), rising <see cref="C"/> a radian (negative: left-handed about A).
    /// </summary>
    internal readonly record struct Screw(Point3D O, Vector3D A, Vector3D X, Vector3D Y, double C)
    {
        /// <summary>A point's distance from the axis, its angle and its height along the axis.</summary>
        public (double Rho, double Theta, double Z) Of(in Point3D p)
        {
            var q = new Vector3D(O, p);
            double x = q.Dot(X), y = q.Dot(Y);
            return (Math.Sqrt(x * x + y * y), Math.Atan2(y, x), q.Dot(A));
        }

        /// <summary>The point at radius r and angle θ whose height less the rise is ζ.</summary>
        public Point3D At(double r, double theta, double zeta) =>
            O.Translated(X * (r * Math.Cos(theta)) + Y * (r * Math.Sin(theta)) + A * (zeta + C * theta));
    }

    /// <summary>
    /// The points X(s, θ) = r(s)(cos θ, sin θ) + (ζ(s) + c θ) along the axis, s in [0, 1] along the profile from (R0, Z0) to
    /// (R1, Z1), θ in [T0, T1]; every point of the shape it stands for within <see cref="Deviation"/> of one of them.
    /// </summary>
    internal readonly record struct Strip(double R0, double Z0, double R1, double Z1, double T0, double T1, double Deviation)
    {
        public bool IsPoint() => R0 == R1 && Z0 == Z1;

        /// <summary>The same profile turned through every angle.</summary>
        public Strip Whole() => this with { T0 = double.NegativeInfinity, T1 = double.PositiveInfinity };
    }

    /// <summary>A recognised ruled helicoid face's surface: its strip over the whole surface and how the surface's parameters
    /// map to the strip's (θ = Theta0 + K (u − U0); s = (v − V0) / (V1 − V0), or u and v the other way round).</summary>
    internal sealed record Sheet(Screw Screw, double R0, double Z0, double R1, double Z1, double U0, double U1, double Theta0, double K, double V0,
                                 double V1, bool AcrossU, double Deviation)
    {
        public double Theta(double along) => Theta0 + K * (along - U0);

        public double Along(double theta) => U0 + (theta - Theta0) / K;

        /// <summary>The strip over a box of the surface's parameters (u along the helices, v across, as the surface's own);
        /// null where the box runs along past the rows' knots, where the deviation isn't proved.</summary>
        public Strip? Over(double u0, double u1, double v0, double v1, double deviation)
        {
            (double a0, double a1, double c0, double c1) = AcrossU ? (v0, v1, u0, u1) : (u0, u1, v0, v1);
            double slack = 1e-9 * (1 + Math.Abs(U0) + Math.Abs(U1));
            if (Math.Min(a0, a1) < U0 - slack || Math.Max(a0, a1) > U1 + slack)
            {
                return null;
            }

            double s0 = (c0 - V0) / (V1 - V0), s1 = (c1 - V0) / (V1 - V0);
            double t0 = Theta(a0), t1 = Theta(a1);
            // Past the rows (a pcurve's hull a hair outside them) the surface runs on straight, (1 − s) C0 + s C1, as the
            // helicoid does, each row's deviation weighted by |1 − s| and |s|
            double past = Math.Max(0, Math.Max(-Math.Min(s0, s1), Math.Max(s0, s1) - 1));
            return new Strip(R0 + s0 * (R1 - R0), Z0 + s0 * (Z1 - Z0), R0 + s1 * (R1 - R0), Z0 + s1 * (Z1 - Z0),
                             Math.Min(t0, t1), Math.Max(t0, t1), Deviation * (1 + 2 * past) + deviation);
        }

        /// <summary>The surface's parameters at the strip's (s, θ), the strip being <see cref="Over"/>'s with v from v0 to v1.</summary>
        public (double U, double V) Parameters(double across0, double across1, double s, double theta)
        {
            double along = Along(theta), across = across0 + s * (across1 - across0);
            return AcrossU ? (across, along) : (along, across);
        }
    }

    // ---- Recognition ----

    /// <summary>
    /// The face's surface as a ruled helicoid, proved within <see cref="MostDeviation"/>: a non-rational B-spline of degree
    /// one across, whose two rows are helices of one screw (fitted from the first, or <paramref name="given"/>) at angles
    /// that are one linear function of the parameter along them; null otherwise.
    /// </summary>
    public static Sheet? SheetOf(in Face face, Screw? given) => SheetOf(Tool.Surface(face, out Placement placed), placed, given);

    /// <summary>As <see cref="SheetOf(in Face, Screw?)"/>, for a surface at a placement.</summary>
    public static Sheet? SheetOf(Surface? surface, in Placement placed, Screw? given)
    {
        if (surface is not BSplineSurface s || s.IsURational || s.IsVRational || s.IsUPeriodic || s.IsVPeriodic)
        {
            return null;
        }

        bool acrossU;
        if (s.VDegree == 1 && s.VKnots.Count == 2 && s.Poles.ColumnCount == 2)
        {
            acrossU = false;
        }
        else if (s.UDegree == 1 && s.UKnots.Count == 2 && s.Poles.RowCount == 2)
        {
            acrossU = true;
        }
        else
        {
            return null;
        }

        Transform3D t = placed.Transformation;
        IReadOnlyList<double> knots = acrossU ? s.VKnots : s.UKnots;
        int degree = acrossU ? s.VDegree : s.UDegree;
        IReadOnlyList<double> across = acrossU ? s.UKnots : s.VKnots;
        double a0 = knots[0], a1 = knots[^1], c0 = across[0], c1 = across[^1];
        Func<double, Point3D> row0 = acrossU ? v => s.Value(c0, v).Transformed(t) : u => s.Value(u, c0).Transformed(t);
        Func<double, Point3D> row1 = acrossU ? v => s.Value(c1, v).Transformed(t) : u => s.Value(u, c1).Transformed(t);
        if ((given ?? Fit(row0, a0, a1)) is not { } screw || Angles(screw, row0, a0, a1) is not var (theta0, k) || k == 0)
        {
            return null;
        }

        var (r0, th0, z0) = screw.Of(row0(a0));
        var (r1, th1, z1) = screw.Of(row1(a0));
        // The two rows start at one angle, so the ruling between them is a profile in a meridian
        if (Math.Abs(Remainder(th0 - theta0)) > 1e-6 || Math.Abs(Remainder(th1 - theta0)) > 1e-6)
        {
            return null;
        }

        double zeta0 = z0 - screw.C * theta0, zeta1 = z1 - screw.C * theta0;
        double e0 = Deviation(screw, row0, knots, degree, a0, a1, r0, zeta0, theta0, k, a0);
        double e1 = e0 <= MostDeviation ? Deviation(screw, row1, knots, degree, a0, a1, r1, zeta1, theta0, k, a0) : double.PositiveInfinity;
        double e = Math.Max(e0, e1);
        return e <= MostDeviation ? new Sheet(screw, r0, zeta0, r1, zeta1, a0, a1, theta0, k, c0, c1, acrossU, e) : null;
    }

    /// <summary>
    /// The edge's curve as a helix of the screw (fitted from it, or <paramref name="given"/>), proved within
    /// <see cref="MostDeviation"/>: a non-rational B-spline whose angle is linear in its parameter. A strip of one point
    /// profile over the angles of the edge's range, and the map from angle to parameter; null otherwise.
    /// </summary>
    public static (Screw Screw, Strip Strip, double U0, double Theta0, double K)? HelixOf(in Edge edge, Screw? given)
    {
        if (Tool.Degenerated(edge) || Tool.Curve(edge, out Placement placed, out double first, out double last) is not { } curve)
        {
            return null;
        }

        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }

        if (curve is not BSplineCurve3D b || b.IsRational || b.IsPeriodic)
        {
            return null;
        }

        Transform3D t = placed.Transformation;
        Func<double, Point3D> at = u => b.Value(u).Transformed(t);
        double a0 = b.Knots[0], a1 = b.Knots[^1];
        if ((given ?? Fit(at, a0, a1)) is not { } screw || Angles(screw, at, a0, a1) is not var (theta0, k) || k == 0)
        {
            return null;
        }

        // The proof holds over the knots only: an edge running past them (the curve extrapolated) isn't taken
        double slack = 1e-9 * (1 + Math.Abs(a0) + Math.Abs(a1));
        if (first < a0 - slack || last > a1 + slack)
        {
            return null;
        }

        var (r, _, z) = screw.Of(at(a0));
        double zeta = z - screw.C * theta0;
        double e = Deviation(screw, at, b.Knots, b.Degree, Math.Max(a0, first), Math.Min(a1, last), r, zeta, theta0, k, a0);
        if (!(e <= MostDeviation))
        {
            return null;
        }

        double t0 = theta0 + k * (first - a0), t1 = theta0 + k * (last - a0);
        return (screw, new Strip(r, zeta, r, zeta, Math.Min(t0, t1), Math.Max(t0, t1), e), a0, theta0, k);
    }

    /// <summary>
    /// A face of a cylinder coaxial with the screw as a strip: its points' heights less their rise, ζ = z − c θ, are linear
    /// in its parameters, so they range over its boundary's, bounded by the pcurves' ends (lines) or poles (B-splines); its
    /// axis's misalignment with the screw's is its deviation. Null where an edge's pcurve is another kind, or the axes
    /// aren't one.
    /// </summary>
    public static Strip? CylinderOf(in Face face, Screw screw)
    {
        var surface = new FaceSurfaceAdaptor(face, false);
        if (surface.GetType() != SurfaceKind.Cylinder)
        {
            return null;
        }

        Cylinder3D cy = surface.Cylinder();
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        if (Coaxial(screw, cy.Axis, cy.XAxis.Direction, cy.Radius, v0, v1) is not var (sigma, beta, height, deviation))
        {
            return null;
        }

        // ζ(u, v) = height + σ v − c (β + σ u), linear
        double Zeta(double u, double v) => height + sigma * v - screw.C * (beta + sigma * u);
        if (Range(face, Zeta) is not var (lo, hi))
        {
            return null;
        }

        double t0 = beta + sigma * u0, t1 = beta + sigma * u1;
        return new Strip(cy.Radius, lo, cy.Radius, hi, Math.Min(t0, t1), Math.Max(t0, t1), deviation);
    }

    /// <summary>A circle (or arc) coaxial with the screw as a strip: its heights less their rise over its angles.</summary>
    public static Strip? CircleOf(in Edge edge, Screw screw)
    {
        var curve = new EdgeCurveAdaptor(edge);
        if (curve.GetType() != CurveKind.Circle)
        {
            return null;
        }

        Circle3D circle = curve.Circle();
        if (Coaxial(screw, circle.Axis, circle.XAxis.Direction, circle.Radius, 0, 0) is not var (sigma, beta, height, deviation))
        {
            return null;
        }

        double t0 = beta + sigma * curve.FirstParameter(), t1 = beta + sigma * curve.LastParameter();
        (t0, t1) = (Math.Min(t0, t1), Math.Max(t0, t1));
        return new Strip(circle.Radius, height - screw.C * (screw.C > 0 ? t1 : t0), circle.Radius, height - screw.C * (screw.C > 0 ? t0 : t1), t0, t1,
                         deviation);
    }

    /// <summary>
    /// A B-spline edge that is a circle (or arc) about the screw's axis, proved so as a helix of no rise (a Boolean's section of a
    /// plane or cone with a coaxial cylinder): as <see cref="CircleOf"/>, its deviation the helix's, its rise over its angles
    /// and its axis's misalignment with the screw's.
    /// </summary>
    public static Strip? RoundOf(in Edge edge, Screw screw)
    {
        if (HelixOf(edge, null) is not var (own, strip, _, _, _) || Math.Abs(own.C) * (strip.T1 - strip.T0) > MostDeviation)
        {
            return null;
        }

        var dir = own.A;
        double angle = dir.Crossed(screw.A).Magnitude, sigma = dir.Dot(screw.A) >= 0 ? 1 : -1;
        var off = new Vector3D(screw.O, own.O.Translated(own.A * strip.Z0));
        double height = off.Dot(screw.A), apart = (off - screw.A * height).Magnitude;
        double deviation = strip.Deviation + Math.Abs(own.C) * (strip.T1 - strip.T0) + apart + angle * (strip.R0 + Math.Abs(strip.Z0));
        if (deviation > MostDeviation)
        {
            return null;
        }

        // Its angles in the screw's frame: its own X's angle there, and its own angles one way or the other
        double beta = Math.Atan2(own.X.Dot(screw.Y), own.X.Dot(screw.X));
        double t0 = beta + sigma * strip.T0, t1 = beta + sigma * strip.T1;
        (t0, t1) = (Math.Min(t0, t1), Math.Max(t0, t1));
        double z0 = height - screw.C * t0, z1 = height - screw.C * t1;
        return new Strip(strip.R0, Math.Min(z0, z1), strip.R0, Math.Max(z0, z1), t0, t1, deviation);
    }

    /// <summary>A line in a half-plane through the screw's axis (a ruling of a helicoid) as a strip of one angle; its distance
    /// from the half-plane is its deviation.</summary>
    public static Strip? MeridianLineOf(in Edge edge, Screw screw)
    {
        var curve = new EdgeCurveAdaptor(edge);
        if (curve.GetType() != CurveKind.Line)
        {
            return null;
        }

        Point3D p0 = curve.Value(curve.FirstParameter()), p1 = curve.Value(curve.LastParameter());
        var (r0, theta, z0) = screw.Of(p0);
        var q1 = new Vector3D(screw.O, p1);
        Vector3D radial = screw.X * Math.Cos(theta) + screw.Y * Math.Sin(theta), normal = screw.A.Crossed(radial);
        double r1 = q1.Dot(radial), off = Math.Abs(q1.Dot(normal)), z1 = q1.Dot(screw.A);
        if (r0 <= 0 || r1 <= 0 || off > MostDeviation)
        {
            return null;
        }

        return new Strip(r0, z0 - screw.C * theta, r1, z1 - screw.C * theta, theta, theta, off);
    }

    /// <summary>A point as a strip of one point profile at one angle.</summary>
    public static Strip PointOf(in Point3D p, Screw screw)
    {
        var (rho, theta, z) = screw.Of(p);
        return new Strip(rho, z - screw.C * theta, rho, z - screw.C * theta, theta, theta, 0);
    }

    /// <summary>
    /// An edge on a recognised helicoid or a coaxial cylinder (an edge of a flank or a crest cut by the end of the part or a
    /// chamfer) as the strip of that surface over its pcurve's parameters there, its deviation the surface's and the proved
    /// distance its curve keeps from the surface at its pcurve's points (<see cref="Apart"/>); null where none of its pcurves
    /// is on one, or that distance can't be proved within <see cref="MostDeviation"/>.
    /// </summary>
    public static Strip? OnSheetOf(in Edge edge, Screw screw)
    {
        if (Tool.Degenerated(edge))
        {
            return null;
        }

        Curve2D? c = null;
        Surface? s = null;
        var l = new Placement();
        double first = 0, last = 0;
        for (int i = 1; i <= 8; i++)
        {
            Curve2D? before = c;
            Tool.CurveOnSurface(edge, ref c, ref s, ref l, ref first, ref last, i);
            if (c is null || (i > 1 && ReferenceEquals(c, before)))
            {
                return null;
            }

            if (Hull(c, first, last) is not { } hull)
            {
                continue;
            }

            double ulo = hull.Min(p => p.U), uhi = hull.Max(p => p.U), vlo = hull.Min(p => p.V), vhi = hull.Max(p => p.V);
            if (s is BSplineSurface && SheetOf(s, l, screw) is { } sheet)
            {
                return Apart(edge, c, first, last, s, l) is var off && off <= MostApart ? sheet.Over(ulo, uhi, vlo, vhi, off) : null;
            }

            if (s is CylindricalSurface cs)
            {
                Cylinder3D cy = cs.Cylinder.Transformed(l.Transformation);
                if (Coaxial(screw, cy.Axis, cy.XAxis.Direction, cy.Radius, vlo, vhi) is not var (sigma, beta, height, deviation))
                {
                    continue;
                }

                double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
                foreach (var (u, v) in hull)
                {
                    double zeta = height + sigma * v - screw.C * (beta + sigma * u);
                    (lo, hi) = (Math.Min(lo, zeta), Math.Max(hi, zeta));
                }

                double off = Apart(edge, c, first, last, s, l);
                if (!(off <= MostApart))
                {
                    return null;
                }

                double t0 = beta + sigma * ulo, t1 = beta + sigma * uhi;
                return new Strip(cy.Radius, lo, cy.Radius, hi, Math.Min(t0, t1), Math.Max(t0, t1), deviation + off);
            }
        }

        return null;
    }

    // Each edge's proved distances from its surfaces, by pcurve, worked out once for the edge (its TShape: a placement moves
    // its curve and surfaces together) and shared by every pair it is in
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<object, Dictionary<Curve2D, double>> ApartCache = new();

    /// <summary>
    /// The proved distance between an edge's curve and its pcurve's points on a surface (a non-rational B-spline, or a
    /// cylinder), W(t) = C(t) − S(u(t), v(t)): at samples a step h apart, the largest |W| plus M h² / 8, M a bound on |W''|
    /// from the curves' and surface's poles (their derivatives' control points hold their derivatives in their hulls): |C''|
    /// + |S_uu| u'² + 2 |S_uv| |u' v'| + |S_vv| v'² + |S_u| |u''| + |S_v| |v''|. Infinity where a curve is of another kind or
    /// the samples needed are too many.
    /// </summary>
    private static double Apart(in Edge edge, Curve2D pcurve, double first, double last, Surface surface, in Placement placed)
    {
        Edge e = edge;
        var known = ApartCache.GetValue(edge.TShape()!, _ =>
        {
            var all = new Dictionary<Curve2D, double>(ReferenceEqualityComparer.Instance);
            Curve2D? c = null;
            Surface? s = null;
            var l = new Placement();
            double f = 0, t = 0;
            for (int i = 1; i <= 8; i++)
            {
                Curve2D? before = c;
                Tool.CurveOnSurface(e, ref c, ref s, ref l, ref f, ref t, i);
                if (c is null || (i > 1 && ReferenceEquals(c, before)))
                {
                    break;
                }

                if (s is BSplineSurface or CylindricalSurface)
                {
                    all[c] = Measure(e, c, f, t, s, l);
                }
            }

            return all;
        });
        return known.TryGetValue(pcurve, out double apart) ? apart : double.PositiveInfinity;

        static double Measure(Edge edge, Curve2D pcurve, double first, double last, Surface surface, Placement placed)
        {
            if (Tool.Curve(edge, out Placement cl, out double cf, out double clast) is not { } curve || Math.Abs(cf - first) > 1e-9 * (1 + Math.Abs(first))
                || Math.Abs(clast - last) > 1e-9 * (1 + Math.Abs(last)))
            {
                return double.PositiveInfinity;
            }

            while (curve is TrimmedCurve3D t3)
            {
                curve = t3.BasisCurve;
            }

            double c2 = curve switch
            {
                LineCurve3D => 0,
                BSplineCurve3D b when !b.IsRational => Derivatives(b.Poles.Select(p => new[] { p.X, p.Y, p.Z }).ToList(), b.KnotSequence, b.Degree).Second,
                _ => double.NaN,
            };
            Curve2D pc = pcurve;
            while (pc is TrimmedCurve2D t2)
            {
                pc = t2.BasisCurve;
            }

            (double du, double dv, double ddu, double ddv) = pc switch
            {
                LineCurve2D line => (Math.Abs(line.Line.Direction.X), Math.Abs(line.Line.Direction.Y), 0.0, 0.0),
                BSplineCurve2D b when !b.IsRational => Components(b),
                _ => (double.NaN, double.NaN, double.NaN, double.NaN),
            };
            (double su, double sv, double suu, double suv, double svv) = surface switch
            {
                BSplineSurface b when !b.IsURational && !b.IsVRational && !b.IsUPeriodic && !b.IsVPeriodic => SurfaceDerivatives(b),
                CylindricalSurface cy => (cy.Radius, 1.0, cy.Radius, 0.0, 0.0),
                _ => (double.NaN, double.NaN, double.NaN, double.NaN, double.NaN),
            };
            double m = c2 + suu * du * du + 2 * suv * du * dv + svv * dv * dv + su * ddu + sv * ddv;
            if (!double.IsFinite(m) || !(last > first))
            {
                return double.PositiveInfinity;
            }

            // Steps so that M h² / 8 is a twentieth of a model's tolerance
            const double within = 5e-9;
            double h = m > 0 ? Math.Sqrt(8 * within / m) : last - first;
            double steps = Math.Ceiling((last - first) / h);
            if (steps > 200_000)
            {
                return double.PositiveInfinity;
            }

            int n = Math.Max(1, (int)steps);
            h = (last - first) / n;
            Transform3D tc = cl.Transformation, ts = placed.Transformation;
            double most = 0, scale = 1;
            for (int k = 0; k <= n; k++)
            {
                double t = first + h * k;
                Point2D uv = pcurve.Value(t);
                Point3D p = curve.Value(t).Transformed(tc), q = surface.Value(uv.X, uv.Y).Transformed(ts);
                most = Math.Max(most, p.DistanceTo(q));
                scale = Math.Max(scale, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
            }

            return most + m * h * h / 8 + 1e-13 * scale;
        }
    }

    // Bounds on a non-rational B-spline's first and second derivatives over its whole range: the largest of its derivatives'
    // control points (p (P[i+1] − P[i]) / (t[i+p+1] − t[i+1]), and again), whose hull holds them
    private static (double First, double Second) Derivatives(List<double[]> poles, IReadOnlyList<double> flat, int degree)
    {
        var d1 = Difference(poles, flat, degree, 0);
        var d2 = degree >= 2 ? Difference(d1, flat, degree - 1, 1) : d1 is null ? null : [];
        return (Most(d1), Most(d2));
    }

    private static List<double[]>? Difference(List<double[]>? poles, IReadOnlyList<double> flat, int degree, int shift)
    {
        if (poles is null)
        {
            return null;
        }

        var d = new List<double[]>();
        for (int i = 0; i + 1 < poles.Count; i++)
        {
            double span = flat[i + degree + 1 + shift] - flat[i + 1 + shift];
            if (span <= 0)
            {
                // A span of no length: the bounds below would be misaligned, so none is given
                return null;
            }

            d.Add([.. poles[i + 1].Select((x, k) => degree * (x - poles[i][k]) / span)]);
        }

        return d;
    }

    private static double Most(List<double[]>? v) => v is null ? double.NaN : v.Count == 0 ? 0 : v.Max(x => Math.Sqrt(x.Sum(c => c * c)));

    private static (double U, double V, double UU, double VV) Components(BSplineCurve2D b)
    {
        var poles = b.Poles.Select(p => new[] { p.X, p.Y }).ToList();
        var d1 = Difference(poles, b.KnotSequence, b.Degree, 0);
        var d2 = b.Degree >= 2 ? Difference(d1, b.KnotSequence, b.Degree - 1, 1) : d1 is null ? null : [];
        static double Of(List<double[]>? v, int k) => v is null ? double.NaN : v.Count == 0 ? 0 : v.Max(x => Math.Abs(x[k]));
        return (Of(d1, 0), Of(d1, 1), Of(d2, 0), Of(d2, 1));
    }

    // Bounds on a non-rational B-spline surface's derivatives, from its poles' differences along u, along v and both
    private static (double U, double V, double UU, double UV, double VV) SurfaceDerivatives(BSplineSurface b)
    {
        Grid<Point3D> g = b.Poles;
        IReadOnlyList<double> fu = b.UKnotSequence, fv = b.VKnotSequence;
        int nu = g.RowCount, nv = g.ColumnCount, p = b.UDegree, q = b.VDegree;
        List<double[]> Row(int j) => [.. Enumerable.Range(0, nu).Select(i => new[] { g[i, j].X, g[i, j].Y, g[i, j].Z })];
        List<double[]> Column(int i) => [.. Enumerable.Range(0, nv).Select(j => new[] { g[i, j].X, g[i, j].Y, g[i, j].Z })];
        double su = 0, suu = 0, sv = 0, svv = 0, suv = 0;
        var rowsU = new List<List<double[]>>();
        for (int j = 0; j < nv; j++)
        {
            var (a, c) = Derivatives(Row(j), fu, p);
            (su, suu) = (Math.Max(su, a), Math.Max(suu, c));
            if (Difference(Row(j), fu, p, 0) is not { } row || double.IsNaN(a) || double.IsNaN(c))
            {
                return (double.NaN, double.NaN, double.NaN, double.NaN, double.NaN);
            }

            rowsU.Add(row);
        }

        for (int i = 0; i < nu; i++)
        {
            var (a, c) = Derivatives(Column(i), fv, q);
            if (double.IsNaN(a) || double.IsNaN(c))
            {
                return (double.NaN, double.NaN, double.NaN, double.NaN, double.NaN);
            }

            (sv, svv) = (Math.Max(sv, a), Math.Max(svv, c));
        }

        // The mixed derivative: the u-derivatives' control points differenced along v
        int m = rowsU.Count > 0 ? rowsU[0].Count : 0;
        for (int i = 0; i < m && rowsU.All(r => r.Count == m); i++)
        {
            var column = rowsU.Select(r => r[i]).ToList();
            double mixed = Most(Difference(column, fv, q, 0));
            suv = double.IsNaN(mixed) ? double.NaN : Math.Max(suv, mixed);
        }

        if (rowsU.Any(r => r.Count != m))
        {
            suv = double.NaN;
        }

        return (su, sv, suu, suv, svv);
    }

    // ---- The pair ----

    /// <summary>
    /// The least distance between two strips of one screw rising <paramref name="c"/> a radian, proved: a bound below every
    /// pair's distance (no more than <paramref name="limit"/>: pairs no nearer than it are set aside), and the nearest pair
    /// found (s, t, Δ) with its distance, where one is nearer than the limit. Null where the search ran out of intervals.
    /// The strips' deviations aren't taken off.
    /// </summary>
    /// <remarks>
    /// At a fixed Δ, a strip's point at angle 0 and the other's at angle Δ are each affine in their profile parameter, so F
    /// is a quadratic in (s, t), and so is ∂F/∂Δ: their least over the square is found exactly (inside, where the quadratic
    /// is convex, or on an edge, or at a corner). Over an interval Δc ± h, F(s, t, Δ) ≥ F(s, t, Δc) + δ ∂F/∂Δ(s, t, Δc) − M h² / 2
    /// for every (s, t), M = 2 r_a r_b + 2 c² bounding ∂²F/∂Δ²; the least over (s, t) of the first two terms is concave in δ,
    /// so it is least at δ = ±h, each an exact least over the square. So the bound is second order, and the search in Δ
    /// settles at the nearest pair however long the strips' valley of near pairs is (two parallel flanks).
    /// </remarks>
    public static (double Lower, double Best, double S, double T, double Delta)? Nearest(Strip a, Strip b, double c, double limit)
    {
        double dra = a.R1 - a.R0, dza = a.Z1 - a.Z0, drb = b.R1 - b.R0, dzb = b.Z1 - b.Z0;
        double scale = Math.Max(Math.Max(Math.Max(a.R0, a.R1), Math.Max(b.R0, b.R1)), 1);
        // Pairs further than the limit by more than the strips' heights can't be nearer: the height term alone is past it
        double reach = limit + Math.Abs(dza) + Math.Abs(dzb) + Math.Abs(a.Z0 - b.Z0) + 1e-9 * scale;
        double d0 = b.T0 - a.T1, d1 = b.T1 - a.T0;
        if (Math.Abs(c) > 1e-300)
        {
            d0 = Math.Max(d0, -reach / Math.Abs(c));
            d1 = Math.Min(d1, reach / Math.Abs(c));
        }

        if (double.IsInfinity(d0) || double.IsInfinity(d1))
        {
            return null;
        }

        if (!(d0 <= d1))
        {
            // No angles between them near enough
            return (limit, limit, 0, 0, 0);
        }

        double span = Math.Ceiling((d1 - d0) / (Math.PI / 8));
        if (span > 4096)
        {
            return null;
        }

        double limit2 = limit * limit;
        // How exactly F's least is proved: to 1e-9 of the distance (a hundredth of the model's tolerance), and F's rounding.
        // Each quadratic's coefficients and value are a dozen products and sums of terms no larger than the radii's and the
        // heights' squares (scale² + reach²), each rounded by half an ulp (1.1e-16): their error is under 20 × 2.2e-16 of
        // that, which 64e-16 of it covers three times over; the least over the square is certified separately (Least) but
        // for that rounding of the quadratic's value, which this takes off
        double rounding = 64 * 1e-16 * (scale * scale + reach * reach);
        double Tau(double f) => 2e-9 * Math.Sqrt(Math.Max(f, 0)) * (1 + Math.Sqrt(Math.Max(f, 0))) + rounding;
        double sHi = dra == 0 && dza == 0 ? 0 : 1, tHi = drb == 0 && dzb == 0 ? 0 : 1;
        double bend = 2 * Math.Max(a.R0, a.R1) * Math.Max(b.R0, b.R1) + 2 * c * c;

        // F and ∂F/∂Δ at Δ as quadratics in (s, t): A s² + B t² + C s t + D s + E t + K, from r_a = a0 + α s, r_b = b0 + β t,
        // w = w0 + γ s − η t, written with 1 − cos Δ = 2 sin²(Δ/2) so the near pairs' small F keeps its digits
        (double A, double B, double C, double D, double E, double K) Value(double d)
        {
            double cos = Math.Cos(d), half = Math.Sin(d / 2), versine = 2 * half * half, w0 = a.Z0 - b.Z0 - c * d;
            double a0 = a.R0, b0 = b.R0;
            return (dra * dra + dza * dza, drb * drb + dzb * dzb, -2 * cos * dra * drb - 2 * dza * dzb,
                    2 * dra * (a0 - b0 + b0 * versine) + 2 * w0 * dza, 2 * drb * (b0 - a0 + a0 * versine) - 2 * w0 * dzb,
                    (a0 - b0) * (a0 - b0) + 2 * a0 * b0 * versine + w0 * w0);
        }

        (double A, double B, double C, double D, double E, double K) Slope(double d)
        {
            double sin = Math.Sin(d), w0 = a.Z0 - b.Z0 - c * d, a0 = a.R0, b0 = b.R0;
            return (0, 0, 2 * sin * dra * drb, 2 * sin * b0 * dra - 2 * c * dza, 2 * sin * a0 * drb + 2 * c * dzb, 2 * sin * a0 * b0 - 2 * c * w0);
        }

        double best = double.PositiveInfinity, bs = 0, bt = 0, bd = 0;
        var intervals = new PriorityQueue<(double D, double H), double>();
        int pieces = Math.Max(1, (int)span);
        for (int i = 0; i < pieces; i++)
        {
            double lo = d0 + (d1 - d0) * i / pieces, hi = d0 + (d1 - d0) * (i + 1) / pieces;
            intervals.Enqueue(((lo + hi) / 2, (hi - lo) / 2), 0);
        }

        double unsettled = double.PositiveInfinity;
        int count = 0;
        while (intervals.TryDequeue(out var interval, out double below))
        {
            double target = Math.Min(best, limit2);
            if (below >= target - Tau(target))
            {
                unsettled = Math.Min(unsettled, below);
                break;
            }

            if (++count > 100_000)
            {
                return null;
            }

            var (d, h) = interval;
            var q = Value(d);
            var (f, fs, ft) = Least(q, sHi, tHi);
            if (f < best)
            {
                (best, bs, bt, bd) = (f, fs, ft, d);
            }

            var g = Slope(d);
            double low = Math.Min(Least(Add(q, g, -h), sHi, tHi).F, Least(Add(q, g, h), sHi, tHi).F) - 0.5 * bend * h * h;
            double lower = Math.Max(Math.Max(low, below), 0) - rounding;
            target = Math.Min(best, limit2);
            if (lower >= target - Tau(target))
            {
                unsettled = Math.Min(unsettled, lower);
                continue;
            }

            if (h <= 1e-15 * (1 + Math.Abs(d)))
            {
                unsettled = Math.Min(unsettled, Math.Max(lower, 0));
                continue;
            }

            intervals.Enqueue((d - h / 2, h / 2), lower);
            intervals.Enqueue((d + h / 2, h / 2), lower);
        }

        double least = Math.Min(unsettled, Math.Min(best, limit2));
        double lowerDistance = Math.Sqrt(Math.Max(0, least - Tau(least)));
        return best < limit2 ? (Math.Min(lowerDistance, Math.Sqrt(best)), Math.Sqrt(best), bs, bt, bd)
                             : (Math.Min(lowerDistance, limit), limit, bs, bt, bd);
    }

    private static (double, double, double, double, double, double) Add((double A, double B, double C, double D, double E, double K) q,
                                                                        (double A, double B, double C, double D, double E, double K) g, double by) =>
        (q.A + by * g.A, q.B + by * g.B, q.C + by * g.C, q.D + by * g.D, q.E + by * g.E, q.K + by * g.K);

    // The least of A s² + B t² + C s t + D s + E t + K over s in [0, sHi], t in [0, tHi] (a width of 0 holds it at 0): at the
    // corners, the least on each edge (a quadratic in one, less Q'² / 4B for where it was found), and inside a bound below
    // certified as the comment there says. The figure returned is no more than the least, less the rounding of Q's own
    // evaluation (a few ulps of its terms' sizes, |A| s² + … + |K|), which Nearest's 'rounding' takes off
    internal static (double F, double S, double T) Least((double A, double B, double C, double D, double E, double K) q, double sHi, double tHi)
    {
        var (a, b, c, d, e, k) = q;
        double Q(double s, double t) => a * s * s + b * t * t + c * s * t + d * s + e * t + k;
        (double F, double S, double T) best = (Q(0, 0), 0, 0);
        void Try(double f, double s, double t)
        {
            if (f < best.F)
            {
                best = (f, s, t);
            }
        }

        Try(Q(sHi, 0), sHi, 0);
        Try(Q(0, tHi), 0, tHi);
        Try(Q(sHi, tHi), sHi, tHi);
        // Along each edge: in t at s = 0 and s = sHi, in s at t = 0 and t = tHi
        foreach (double s in new[] { 0.0, sHi })
        {
            if (b > 0 && tHi > 0)
            {
                double t = Math.Clamp(-(c * s + e) / (2 * b), 0, tHi), slope = 2 * b * t + c * s + e;
                Try(Q(s, t) - (t > 0 && t < tHi ? slope * slope / (4 * b) : 0), s, t);
            }
        }

        foreach (double t in new[] { 0.0, tHi })
        {
            if (a > 0 && sHi > 0)
            {
                double s = Math.Clamp(-(c * t + d) / (2 * a), 0, sHi), slope = 2 * a * s + c * t + d;
                Try(Q(s, t) - (s > 0 && s < sHi ? slope * slope / (4 * a) : 0), s, t);
            }
        }

        if (sHi > 0 && tHi > 0 && a > 0 && b > 0)
        {
            // Inside, where the quadratic is convex: the Hessian H = [[2A, C], [C, 2B]] has eigenvalues A + B ± √((A − B)² + C²),
            // the larger computed as 'most', the least λ_min = det / most with det = 4AB − C². det is computed to within
            // (4AB + C²) ε + |det| ε ≤ 2 (4AB + C²) ε, ε = 1.1e-16, under a third of 'slack'; the rest of the slack covers the
            // few ulps of 'most', so λ_lo ≤ λ_min ≤ λ_hi, and det_lo = det − slack is no more than the exact determinant.
            // Its least x*, solved in floating point (ill-conditioned where two strips are nearly parallel, as two flanks
            // are), is certified three ways, each a figure no more than Q(x*):
            // - by the eigenvector: Q rises by λ_min τ² / 2 along the least eigenvector from x*, and that line leaves the
            //   box within its diagonal d (half its chord would do), so the boundary's least, best.F (no more than it, as the
            //   edges' figures are certified), is at most Q(x*) + λ_min d² / 2: Q(x*) ≥ best.F − λ_hi d² / 2;
            // - by the residual at the computed x, r = ∇Q(x) = H (x − x*): Q(x) − Q(x*) = rᵀ H⁻¹ r / 2, the gap, with the
            //   exact inverse H⁻¹ = adj H / det, adj H = [[2B, −C], [−C, 2A]], so Q(x*) ≥ Q(x) − gap;
            // - by the boundary, where x is outside the box: the segment from x* to x leaves the box at some p, and Q rises
            //   along it from x*, so best.F ≤ Q(p) ≤ Q(x) = Q(x*) + gap, and Q(x*) ≥ best.F − gap.
            // The gap is bounded above as computed: r is the computed residual r_c, within 'off' of the exact one, so
            // √(2 gap) ≤ √(r_cᵀ adj r_c / det) + off / √λ_min, the quadratic form computed to within 8e-16 of its terms'
            // sizes and divided by det_lo. The inverse matters: Cramer's rule leaves a residual along the steep direction,
            // where rᵀ H⁻¹ r is |r|² / λ_max, not the |r|² / λ_min the eigenvalue alone bounds it by. The highest of the
            // three is kept. The least is the boundary's only where x* is
            // outside the box, which a computed x outside shows only when it is further outside than x* can be from it,
            // |x − x*| = |adj r / det|, bounded the same way: an x just outside is as far from x* as its rounding, and x* may
            // be just inside. The figures are certified but for the rounding of Q's own evaluation, which Nearest takes off.
            // Where the quadratic isn't convex its least is on the boundary, found above, so a lower figure added does no harm
            double most = a + b + Math.Sqrt((a - b) * (a - b) + c * c), det = 4 * a * b - c * c, slack = 8e-16 * (4 * a * b + c * c);
            double lambdaLo = Math.Max(0, det - slack) / most, lambdaHi = (Math.Max(0, det) + slack) / most;
            double inside = best.F - 0.5 * lambdaHi * (sHi * sHi + tHi * tHi);
            if (lambdaLo > 0)
            {
                double s = (c * e - 2 * b * d) / det, t = (c * d - 2 * a * e) / det, detLo = det - slack;
                double rs = 2 * a * s + c * t + d, rt = c * s + 2 * b * t + e;
                double off = 4e-16 * (2 * a * Math.Abs(s) + Math.Abs(c) * (Math.Abs(s) + Math.Abs(t)) + 2 * b * Math.Abs(t) + Math.Abs(d) + Math.Abs(e));
                // rᵀ adj r and adj r, each bounded above by their rounding; a part in 1e12 over for the roots and quotients
                double t1 = 2 * b * rs * rs, t2 = 2 * c * rs * rt, t3 = 2 * a * rt * rt;
                double form = t1 - t2 + t3 + 8e-16 * (Math.Abs(t1) + Math.Abs(t2) + Math.Abs(t3));
                double root = Math.Sqrt(Math.Max(0, form) / detLo) + off / Math.Sqrt(lambdaLo);
                double gap = 0.5 * root * root * (1 + 1e-12);
                double us = 2 * b * rs - c * rt, ut = 2 * a * rt - c * rs;
                double spread = 4e-16 * (2 * b * Math.Abs(rs) + 2 * a * Math.Abs(rt) + Math.Abs(c) * (Math.Abs(rs) + Math.Abs(rt)));
                double far = ((Math.Sqrt(us * us + ut * ut) + spread) / detLo + off / lambdaLo) * (1 + 1e-12);
                // How far x is outside the box, with a hundredth over for its own rounding
                double ps = Math.Max(0, Math.Max(-s, s - sHi)), pt = Math.Max(0, Math.Max(-t, t - tHi));
                double outside = Math.Sqrt(ps * ps + pt * pt);
                if (outside > 1.01 * far)
                {
                    // x* is outside the box too: the convex quadratic's least over the box is on its boundary
                    inside = best.F;
                }
                else
                {
                    inside = Math.Max(inside, Q(s, t) - gap);
                    if (outside > 0)
                    {
                        inside = Math.Max(inside, best.F - gap);
                    }
                }
            }

            Try(inside, best.S, best.T);
        }

        return best;
    }

    /// <summary>
    /// A bound below a strip's distance from a plane: its height over the plane, n·(X(s, θ) − p0) = h0 + r(s) ρ cos(θ − φ) +
    /// (ζ(s) + c θ) γ, is linear in s, so least and most at s = 0 or 1, and at each over θ at the ends or where its derivative,
    /// −r ρ sin(θ − φ) + c γ, vanishes; 0 where the heights change sign. Its deviation is taken off.
    /// </summary>
    public static double FromPlane(Strip strip, Screw screw, Plane3D plane)
    {
        if (double.IsInfinity(strip.T0) || double.IsInfinity(strip.T1) || strip.T1 - strip.T0 > 64 * Math.PI)
        {
            return 0;
        }

        var n = new Vector3D(plane.Axis.Direction);
        double h0 = new Vector3D(plane.Location, screw.O).Dot(n), alpha = n.Dot(screw.X), beta = n.Dot(screw.Y), gamma = n.Dot(screw.A);
        double rho = Math.Sqrt(alpha * alpha + beta * beta), phi = Math.Atan2(beta, alpha);
        double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
        foreach (var (r, zeta) in new[] { (strip.R0, strip.Z0), (strip.R1, strip.Z1) })
        {
            double Height(double theta) => h0 + r * rho * Math.Cos(theta - phi) + (zeta + screw.C * theta) * gamma;
            var at = new List<double> { strip.T0, strip.T1 };
            double ratio = r * rho > 0 ? screw.C * gamma / (r * rho) : double.NaN;
            if (Math.Abs(ratio) <= 1)
            {
                // sin(θ − φ) = ratio: θ = φ + asin(ratio) or φ + π − asin(ratio), every turn
                double first = Math.Asin(ratio);
                foreach (double root in new[] { first, Math.PI - first })
                {
                    double theta = phi + root;
                    theta += 2 * Math.PI * Math.Ceiling((strip.T0 - theta) / (2 * Math.PI));
                    for (; theta <= strip.T1; theta += 2 * Math.PI)
                    {
                        at.Add(theta);
                    }
                }
            }

            foreach (double theta in at)
            {
                double h = Height(theta);
                (lo, hi) = (Math.Min(lo, h), Math.Max(hi, h));
            }
        }

        double scale = 1 + Math.Abs(h0) + Math.Max(strip.R0, strip.R1) + Math.Abs(strip.Z0) + Math.Abs(strip.Z1) + Math.Abs(screw.C * strip.T1);
        double least = lo > 0 ? lo : hi < 0 ? -hi : 0;
        return Math.Max(0, least - strip.Deviation - 1e-14 * scale);
    }

    // ---- Helpers ----

    // A screw fitted to points of a curve sampled at equal steps of its parameter: where its angle is linear in the parameter
    // (a helix's), the second differences point square to the axis, three points give the axis's place, and the rise per
    // radian is the height over the angle. Null where the samples aren't such a curve; the proof decides how near it is
    private static Screw? Fit(Func<double, Point3D> curve, double u0, double u1)
    {
        const int n = 48;
        var p = new Point3D[n + 1];
        for (int k = 0; k <= n; k++)
        {
            p[k] = curve(u0 + (u1 - u0) * k / n);
        }

        Vector3D Second(int k) => new Vector3D(p[k], p[k - 1]) + new Vector3D(p[k], p[k + 1]);
        Vector3D first = Second(1), cross = default;
        double most = 0;
        for (int k = 2; k < n; k++)
        {
            Vector3D x = first.Crossed(Second(k));
            if (x.Magnitude > most)
            {
                (most, cross) = (x.Magnitude, x);
            }
        }

        if (!(most > 1e-12 * first.SquareMagnitude) || first.Magnitude < 1e-14)
        {
            return null;
        }

        Vector3D a = cross / most;
        // The axis's place: the centre of the circle through three of the points seen along it
        Vector3D Flat(in Point3D q) { var v = new Vector3D(p[0], q); return v - a * v.Dot(a); }
        Vector3D q1 = Flat(p[n / 3]), q2 = Flat(p[2 * n / 3]);
        Vector3D e1 = q1.Magnitude > 1e-300 ? q1.Normalized() : default;
        if (q1.Magnitude <= 1e-300)
        {
            return null;
        }

        Vector3D e2 = a.Crossed(e1);
        double bx = q1.Magnitude, cx = q2.Dot(e1), cy = q2.Dot(e2);
        double den = 2 * (bx * cy);
        if (Math.Abs(den) < 1e-300)
        {
            return null;
        }

        // Circumcentre of (0, 0), (bx, 0), (cx, cy)
        double ox = bx / 2, oy = (cx * cx + cy * cy - bx * cx) / (2 * cy);
        Point3D o = p[0].Translated(e1 * ox + e2 * oy);
        var radial = new Vector3D(o, p[0]);
        radial -= a * radial.Dot(a);
        if (radial.Magnitude < 1e-12)
        {
            return null;
        }

        Vector3D x0 = radial.Normalized(), y0 = a.Crossed(x0);
        var provisional = new Screw(o, a, x0, y0, 0);
        if (Angles(provisional, curve, u0, u1) is not var (theta0, k1) || k1 == 0)
        {
            return null;
        }

        double z0 = new Vector3D(o, p[0]).Dot(a), z1 = new Vector3D(o, p[n]).Dot(a), turned = k1 * (u1 - u0);
        return Math.Abs(turned) < 0.5 ? null : provisional with { C = (z1 - z0) / turned };
    }

    // The angle at the curve's first parameter and its rate, from samples unwrapped (each step under a quarter turn)
    private static (double Theta0, double K)? Angles(in Screw screw, Func<double, Point3D> curve, double u0, double u1)
    {
        const int n = 48;
        double previous = screw.Of(curve(u0)).Theta, theta0 = previous, total = 0;
        for (int k = 1; k <= n; k++)
        {
            double at = screw.Of(curve(u0 + (u1 - u0) * k / n)).Theta;
            double step = Remainder(at - previous);
            if (Math.Abs(step) > Math.PI / 2)
            {
                return null;
            }

            total += step;
            previous = at;
        }

        return u1 > u0 ? (theta0, total / (u1 - u0)) : null;
    }

    // The proved distance between a polynomial piecewise curve and the helix of radius r, height less rise ζ, at the angle
    // θ0 + k (u − u0), over [from, to]: on each knot span cut so the helix's interpolation error is negligible, the Lebesgue
    // constant times the largest difference at the Chebyshev nodes, plus that error, plus rounding
    private static double Deviation(in Screw screw, Func<double, Point3D> curve, IReadOnlyList<double> knots, int degree, double from, double to,
                                    double r, double zeta, double theta0, double k, double uRef)
    {
        int q = degree + 1;
        double lebesgue = 2 / Math.PI * Math.Log(q) + 1;
        double factorial = 1;
        for (int i = 2; i <= q; i++)
        {
            factorial *= i;
        }

        double Error(double w) => Math.Sqrt(2) * r * Math.Pow(w, q) * Math.Pow(2, 1 - 2 * q) / factorial;
        double worst = 0, scale = 1 + new Vector3D(screw.O.X, screw.O.Y, screw.O.Z).Magnitude + r;
        for (int i = 0; i + 1 < knots.Count; i++)
        {
            double lo = Math.Max(knots[i], from), hi = Math.Min(knots[i + 1], to);
            if (!(hi > lo))
            {
                continue;
            }

            int pieces = 1;
            while (Error(Math.Abs(k) * (hi - lo) / pieces) > 1e-13 * (1 + r) && pieces < 256)
            {
                pieces *= 2;
            }

            if (Error(Math.Abs(k) * (hi - lo) / pieces) > 1e-13 * (1 + r))
            {
                return double.PositiveInfinity;
            }

            for (int j = 0; j < pieces; j++)
            {
                double a = lo + (hi - lo) * j / pieces, b = lo + (hi - lo) * (j + 1) / pieces, most = 0;
                for (int m = 0; m < q; m++)
                {
                    double u = a + (b - a) * (1 - Math.Cos((2 * m + 1) * Math.PI / (2 * q))) / 2;
                    Point3D p = curve(u);
                    scale = Math.Max(scale, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
                    most = Math.Max(most, p.DistanceTo(screw.At(r, theta0 + k * (u - uRef), zeta)));
                }

                worst = Math.Max(worst, lebesgue * most + Error(Math.Abs(k) * (b - a)));
            }
        }

        return worst + 1e-13 * scale;
    }

    // Where a cylinder's or circle's axis is the screw's, to within a deviation: which way its axis runs (σ), the screw's angle
    // of its X axis, the height of its location along the screw's axis, and how far its points can be from the coaxial
    // shape with the same parameters (the axes' distance at the middle of its height and their angle over its reach)
    private static (double Sigma, double Beta, double Height, double Deviation)? Coaxial(in Screw screw, in Axis3D axis, in Direction3D xAxis, double radius,
                                                                                         double v0, double v1)
    {
        var dir = new Vector3D(axis.Direction);
        double dot = dir.Dot(screw.A), sigma = dot >= 0 ? 1 : -1;
        double angle = dir.Crossed(screw.A).Magnitude;
        Point3D middle = axis.Location.Translated(dir * ((v0 + v1) / 2));
        var off = new Vector3D(screw.O, middle);
        double height = off.Dot(screw.A);
        double apart = (off - screw.A * height).Magnitude;
        double deviation = apart + angle * (radius + Math.Abs(v1 - v0) / 2 + Math.Abs(v0 + v1) / 2);
        if (deviation > MostDeviation)
        {
            return null;
        }

        var x = new Vector3D(xAxis);
        double beta = Math.Atan2(x.Dot(screw.Y), x.Dot(screw.X));
        // The location's height: the middle's less the way along to it
        return (sigma, beta, height - sigma * (v0 + v1) / 2, deviation);
    }

    // The range of a function linear in a face's parameters over the face, from its edges' pcurves: a line's ends, a
    // B-spline's or Bézier's poles (whose hull holds it); null where a pcurve is of another kind
    private static (double Lo, double Hi)? Range(in Face face, Func<double, double, double> linear)
    {
        double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
        foreach (Edge e in face.Explore<Edge>())
        {
            if (Tool.CurveOnSurface(e, face, out double first, out double last) is not { } c)
            {
                return null;
            }

            if (Hull(c, first, last) is not { } points)
            {
                return null;
            }

            foreach (var (u, v) in points)
            {
                double x = linear(u, v);
                lo = Math.Min(lo, x);
                hi = Math.Max(hi, x);
            }
        }

        return lo <= hi ? (lo, hi) : null;
    }

    // Points whose convex hull holds a pcurve over [first, last]: a line's ends, a B-spline's poles (positive weights)
    private static List<(double U, double V)>? Hull(Curve2D c, double first, double last)
    {
        while (c is TrimmedCurve2D trimmed)
        {
            c = trimmed.BasisCurve;
        }

        switch (c)
        {
            case LineCurve2D:
            {
                Point2D p = c.Value(first), q = c.Value(last);
                return [(p.X, p.Y), (q.X, q.Y)];
            }
            case BSplineCurve2D b:
            {
                if (b.IsRational && b.Weights.Any(w => w <= 0))
                {
                    return null;
                }

                return [.. b.Poles.Select(p => (p.X, p.Y))];
            }
            default:
                return null;
        }
    }

    private static double Remainder(double a) => Math.IEEERemainder(a, 2 * Math.PI);
}
