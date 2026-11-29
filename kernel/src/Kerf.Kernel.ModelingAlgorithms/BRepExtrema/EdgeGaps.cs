// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decisions 11401 and 11601): how far an edge's curve is from its pcurves' points on its faces' surfaces. A face is
/// the part of its surface its pcurves bound, and its edges' curves are measured in its boundary's place; the edge's
/// tolerance says how far apart the two may be, and this proves how far apart they are, where it can.
/// </summary>
internal static class EdgeGaps
{
    /// <summary>
    /// How far the face's own boundary along the edge (its pcurve's points on the face's surface, both of a seam's) may be
    /// from the edge's curve, which is measured in its place: the distance proved (<see cref="Apart"/>) where it can be,
    /// else the edge's tolerance, which says it is no more. Nothing for an edge whose tolerance is the model's: such an
    /// edge is exact to the model's resolution, which the deflection already allows for (decision 11601).
    /// </summary>
    public static double Band(in Edge edge, in Face face)
    {
        double tolerance = Tool.Tolerance(edge);
        if (tolerance <= global::Kerf.Engine.Foundation.Precision.Confusion() || Tool.Degenerated(edge))
        {
            return 0;
        }

        double most = OnFace(edge, face);
        if (Tool.IsClosed(edge, face))
        {
            most = Math.Max(most, OnFace(edge.Reversed(), face));
        }

        return double.IsFinite(most) ? most : tolerance;
    }

    // The proved distance between the edge's curve and its pcurve's points on the face (as oriented), infinity where unproved
    private static double OnFace(in Edge edge, in Face face)
    {
        Curve2D? pcurve = Tool.CurveOnSurface(edge, face, out double first, out double last, out bool stored);
        if (pcurve is null)
        {
            return double.PositiveInfinity;
        }

        if (stored)
        {
            return Apart(edge, pcurve);
        }

        // A plane's projection of the curve, made for the call: measured, not kept
        Surface? surface = Tool.Surface(face, out Placement placed);
        return surface is PlaneSurface ? Measure(edge, pcurve, first, last, surface, placed) : double.PositiveInfinity;
    }

    // Each edge's proved distances from its surfaces, by pcurve, worked out once for the edge (its TShape: a placement moves
    // its curve and surfaces together) and shared by every pair it is in
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<object, Dictionary<Curve2D, double>> ApartCache = new();

    /// <summary>
    /// The proved distance between an edge's curve and its pcurve's points on a surface (a non-rational B-spline, a cylinder,
    /// a cone or a plane), W(t) = C(t) − S(u(t), v(t)): at samples a step h apart, the largest |W| plus M h² / 8, M a bound on |W''|
    /// from the curves' and surface's poles (their derivatives' control points hold their derivatives in their hulls): |C''|
    /// + |S_uu| u'² + 2 |S_uv| |u' v'| + |S_vv| v'² + |S_u| |u''| + |S_v| |v''|. Infinity where a curve is of another kind (a line,
    /// a circle or a non-rational B-spline, in 3D and as the pcurve) or the samples needed are too many.
    /// </summary>
    public static double Apart(in Edge edge, Curve2D pcurve)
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

                if (s is not null)
                {
                    all[c] = Measure(e, c, f, t, s, l);
                }
            }

            return all;
        });
        return known.TryGetValue(pcurve, out double apart) ? apart : double.PositiveInfinity;
    }

    // W's largest length over the pcurve's range, proved as Apart says; infinity where it can't be
    private static double Measure(Edge edge, Curve2D pcurve, double first, double last, Surface surface, Placement placed)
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
            CircleCurve3D circle => circle.Radius,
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
            // r (−sin t X + cos t Y) and its derivative: each component no more than r, as X and Y are orthonormal
            CircleCurve2D circle => (circle.Radius, circle.Radius, circle.Radius, circle.Radius),
            BSplineCurve2D b when !b.IsRational => Components(b),
            _ => (double.NaN, double.NaN, double.NaN, double.NaN),
        };
        // A trimmed surface is its basis over its parameters' box, so its basis's bounds hold
        Surface basis = surface;
        while (basis is TrimmedSurface trimmed)
        {
            basis = trimmed.BasisSurface;
        }

        (double su, double sv, double suu, double suv, double svv) = basis switch
        {
            BSplineSurface b when !b.IsURational && !b.IsVRational && !b.IsUPeriodic && !b.IsVPeriodic => SurfaceDerivatives(b),
            CylindricalSurface cy => (cy.Radius, 1.0, cy.Radius, 0.0, 0.0),
            PlaneSurface => (1.0, 1.0, 0.0, 0.0, 0.0),
            // (R + v sin α)(cos u X + sin u Y) + v cos α Z: S_u and S_uu as long as the radius there, no more than at the
            // pcurve's furthest v; S_v of unit length, S_uv of |sin α|, S_vv nothing
            ConicalSurface co when FurthestV(pc, first, last) is var v && double.IsFinite(v)
                => (Math.Abs(co.RefRadius) + v * Math.Abs(Math.Sin(co.SemiAngle)), 1.0,
                    Math.Abs(co.RefRadius) + v * Math.Abs(Math.Sin(co.SemiAngle)), Math.Abs(Math.Sin(co.SemiAngle)), 0.0),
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

    // The most |v| a pcurve reaches over its range: a line's at its ends, a circle's centre's and radius, a B-spline's poles'
    // (whose hull holds it); infinity for another kind
    private static double FurthestV(Curve2D pcurve, double first, double last) => pcurve switch
    {
        LineCurve2D line => Math.Max(Math.Abs(line.Value(first).Y), Math.Abs(line.Value(last).Y)),
        CircleCurve2D circle => Math.Abs(circle.Location.Y) + circle.Radius,
        BSplineCurve2D b => b.Poles.Max(p => Math.Abs(p.Y)),
        _ => double.PositiveInfinity,
    };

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
}
