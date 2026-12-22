// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decisions 2750 and 2949): how far an edge's curve is from its pcurves' points on its faces' surfaces. A face is
/// the part of its surface its pcurves bound, and its edges' curves are measured in its boundary's place; the edge's
/// tolerance says how far apart the two may be, and this proves how far apart they are, where it can.
/// </summary>
internal static class EdgeGaps
{
    /// <summary>
    /// How far the face's own boundary along the edge (its pcurve's points on the face's surface, both of a seam's) may be
    /// from the edge's curve, which is measured in its place: the distance proved (<see cref="Apart"/>) where it can be,
    /// whatever the edge's tolerance says (a Boolean's section edges can be further off than theirs), else the edge's
    /// tolerance, which says it is no more (decision 2949).
    /// </summary>
    public static double Band(in Edge edge, in Face face)
    {
        if (Tool.Degenerated(edge))
        {
            return 0;
        }

        double most = OnFace(edge, face);
        if (Tool.IsClosed(edge, face))
        {
            most = Math.Max(most, OnFace(edge.Reversed(), face));
        }

        return double.IsFinite(most) ? most : Tool.Tolerance(edge);
    }

    // The proved distance between the edge's curve and its pcurve's points on the face (as oriented), infinity where unproved
    private static double OnFace(in Edge edge, in Face face)
    {
        Curve2D? pcurve = Tool.CurveOnSurface(edge, face, out double first, out double last, out bool stored);
        Surface? surface = Tool.Surface(face, out Placement placed);
        if (pcurve is null || surface is null)
        {
            return double.PositiveInfinity;
        }

        // A plane's projection of the curve is made for the call, so its gap is kept by what the projection is made from
        return stored ? Apart(edge, pcurve, surface, placed, first, last) : OnPlane(edge, pcurve, surface, placed, first, last);
    }

    // The proved gap of an edge's projection on a plane (decision 3024), kept with the edge by everything the projection
    // and the proof read. The projection (Tool.CurveOnPlane) is a function of the edge's 3D curve, its range and placement,
    // the plane and the plane's placement, and the proof (Measure) of those and the projection, each worked the same way
    // every time; so with the curve and the surface frozen (they never change again) and the placements the same by their
    // datums (Placement.IsEqual, so their chains and transformations match), the figure is the same, bit for bit. Not kept
    // for a curve or a surface that isn't frozen
    private static double OnPlane(in Edge edge, Curve2D pcurve, Surface surface, in Placement placed, double first, double last)
    {
        if (edge.TShape() is not { } tShape || !surface.IsFrozen || Tool.Curve(edge, out Placement located, out _, out _) is not { IsFrozen: true } curve)
        {
            s_planeProofs++;
            return Measure(edge, pcurve, first, last, surface, placed);
        }

        PlaneGaps kept = PlaneCache.GetValue(tShape, static _ => new PlaneGaps());
        if (kept.Find(curve, located, surface, placed, first, last) is { } known)
        {
            return known;
        }

        s_planeProofs++;
        double gap = Measure(edge, pcurve, first, last, surface, placed);
        kept.Add(curve, located, surface, placed, first, last, gap);
        return gap;
    }

    // Each edge's proved gaps on planes, as OnPlane keys them, held as ApartCache's are: weak keys, and values of the edge's
    // own curve, the planes it lies on and their placements' datums, which keep nothing else alive. Threads: an edge's list
    // is of nodes that never change, read and published with Volatile; two threads adding at once can lose one, which is
    // only a gap proved again
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<object, PlaneGaps> PlaneCache = new();

    /// <summary>Whether an edge's proved gaps on planes are kept (for the tests).</summary>
    internal static bool KeepsOnPlane(in Edge edge) => PlaneCache.TryGetValue(edge.TShape()!, out PlaneGaps? kept) && kept.First is not null;

    // The proofs of gaps on planes run on this thread (for the tests)
    [ThreadStatic]
    internal static int s_planeProofs;

    private sealed class PlaneGaps
    {
        // At most this many planes and placements of one edge: an edge lies on two faces, and a part moved about has new
        // placements at every move; past it a gap is proved each time, as before
        private const int Most = 8;

        private Node? _first;

        public Node? First => Volatile.Read(ref _first);

        public double? Find(Curve3D curve, in Placement located, Surface surface, in Placement placed, double first, double last)
        {
            for (Node? node = First; node is not null; node = node.Next)
            {
                if (ReferenceEquals(node.Curve, curve) && ReferenceEquals(node.Surface, surface) && node.First.Equals(first)
                    && node.Last.Equals(last) && node.Located.IsEqual(located) && node.Placed.IsEqual(placed))
                {
                    return node.Gap;
                }
            }

            return null;
        }

        public void Add(Curve3D curve, in Placement located, Surface surface, in Placement placed, double first, double last, double gap)
        {
            Node? head = First;
            if ((head?.Count ?? 0) < Most)
            {
                Volatile.Write(ref _first, new Node(curve, located, surface, placed, first, last, gap, head));
            }
        }

        public sealed class Node(Curve3D curve, Placement located, Surface surface, Placement placed, double first, double last, double gap, Node? next)
        {
            public readonly Curve3D Curve = curve;
            public readonly Placement Located = located;
            public readonly Surface Surface = surface;
            public readonly Placement Placed = placed;
            public readonly double First = first;
            public readonly double Last = last;
            public readonly double Gap = gap;
            public readonly Node? Next = next;
            public readonly int Count = (next?.Count ?? 0) + 1;
        }
    }

    // Each edge's proved distances from its surfaces, by pcurve and surface, worked out once for the edge (its TShape: a
    // placement moves its curve and surfaces together) and shared by every pair it is in, and every later measurement of
    // the same shapes (Swarf measures the same parts at every change); safe to share between threads. The table holds its
    // keys weakly and its values (the edge's own pcurves and surfaces, and figures) keep nothing else alive, so an entry
    // lives exactly as long as its edge's geometry is reachable from somewhere else
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<object, System.Collections.Concurrent.ConcurrentDictionary<(Curve2D, Surface), double>> ApartCache = new();

    /// <summary>
    /// The proved distance between an edge's curve and its pcurve's points on a surface (a non-rational, non-periodic
    /// B-spline, a plane, a cylinder, a cone, a sphere, a torus, or one of them trimmed), W(t) = C(t) − S(u(t), v(t)), with the surface's
    /// placement and the pcurve's range: infinity where it can't be proved. The range is cut at every knot of either
    /// curve, and on each piece, where both are polynomials, the largest |W| at samples a step h apart plus M h² / 8 bounds
    /// it, M a bound on |W''| there from the curves' poles over that piece (their derivatives' control points hold their
    /// derivatives in their hulls) and the surface's over all of it: |C''| + |S_uu| u'² + 2 |S_uv| |u' v'| + |S_vv| v'² +
    /// |S_u| |u''| + |S_v| |v''|. Cut at the knots, a kink (a degree-1 B-spline's, or a knot as many-fold as the degree),
    /// where W'' has no bound, is a sample, not inside a piece; a surface with such a crease, which the pcurve may cross
    /// anywhere, gives none. Infinity too where a curve is of another kind (a line, a circle or a non-rational,
    /// non-periodic B-spline, in 3D and as the pcurve) or the samples needed are too many.
    /// </summary>
    public static double Apart(in Edge edge, Curve2D pcurve, Surface surface, in Placement placed, double first, double last)
    {
        Edge e = edge;
        Placement l = placed;
        var known = ApartCache.GetValue(edge.TShape()!, _ => new(ReferencePair.Instance));
        return known.GetOrAdd((pcurve, surface), key => Measure(e, key.Item1, first, last, key.Item2, l));
    }

    /// <summary>Whether an edge's proved gaps are kept (for the test that they go with the edge).</summary>
    internal static bool Keeps(in Edge edge) => ApartCache.TryGetValue(edge.TShape()!, out _);

    // Two references, compared as references
    private sealed class ReferencePair : IEqualityComparer<(Curve2D, Surface)>
    {
        public static readonly ReferencePair Instance = new();

        public bool Equals((Curve2D, Surface) x, (Curve2D, Surface) y) => ReferenceEquals(x.Item1, y.Item1) && ReferenceEquals(x.Item2, y.Item2);

        public int GetHashCode((Curve2D, Surface) obj) =>
            HashCode.Combine(System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(obj.Item1), System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(obj.Item2));
    }

    // W's largest length over the pcurve's range, proved as Apart says; infinity where it can't be
    internal static double Measure(Edge edge, Curve2D pcurve, double first, double last, Surface surface, Placement placed)
    {
        if (Tool.Curve(edge, out Placement cl, out double cf, out double clast) is not { } curve || Math.Abs(cf - first) > 1e-9 * (1 + Math.Abs(first))
            || Math.Abs(clast - last) > 1e-9 * (1 + Math.Abs(last)) || !(last > first))
        {
            return double.PositiveInfinity;
        }

        Curve3D c3 = Untrimmed(curve);

        Curve2D pc = pcurve;
        while (pc is TrimmedCurve2D t2)
        {
            pc = t2.BasisCurve;
        }

        // A trimmed surface is its basis over its parameters' box, so its basis's bounds hold
        Surface basis = surface;
        while (basis is TrimmedSurface trimmed)
        {
            basis = trimmed.BasisSurface;
        }

        (double su, double sv, double suu, double suv, double svv) = basis switch
        {
            BSplineSurface b when !b.IsURational && !b.IsVRational && !b.IsUPeriodic && !b.IsVPeriodic
                                  && !Creased(b.UKnots, b.UMultiplicities, b.UDegree) && !Creased(b.VKnots, b.VMultiplicities, b.VDegree)
                => SurfaceDerivatives(b),
            CylindricalSurface cy => (cy.Radius, 1.0, cy.Radius, 0.0, 0.0),
            PlaneSurface => (1.0, 1.0, 0.0, 0.0, 0.0),
            // R (cos v (cos u X + sin u Y) + sin v Z): every first and second derivative no longer than R
            SphericalSurface sp => (sp.Radius, sp.Radius, sp.Radius, sp.Radius, sp.Radius),
            // (R + r cos v)(cos u X + sin u Y) + r sin v Z: S_u and S_uu no longer than R + r, the rest than r
            ToroidalSurface to => (Math.Abs(to.MajorRadius) + to.MinorRadius, to.MinorRadius, Math.Abs(to.MajorRadius) + to.MinorRadius, to.MinorRadius, to.MinorRadius),
            // C(u) + v D: S_u and S_uu the basis curve's derivatives, anywhere along it; S_v the unit direction
            // (where the pcurve's u stays within the basis's pieces: past them they bound nothing; a periodic basis repeats
            // its one period's pieces, whose largest bound every u. A pcurve's poles past the end by its rounding, 1e-12 of
            // the parameter, as a Boolean's section edge's are, reach the last piece's polynomial so little further that its
            // derivatives there differ from its bounds by far less than the samples' margin)
            ExtrusionSurface ex when Pieces(Untrimmed(ex.BasisCurve)) is var (reach, along) && along.Length > 0
                                     && (Untrimmed(ex.BasisCurve).IsPeriodic || URange(pc, first, last) is var (ulo, uhi)
                                         && ulo >= reach[0] - 1e-12 * (1 + Math.Abs(reach[0])) && uhi <= reach[^1] + 1e-12 * (1 + Math.Abs(reach[^1])))
                => (along.Max(x => x[1]), 1.0, along.Max(x => x[0]), 0.0, 0.0),
            // (R + v sin α)(cos u X + sin u Y) + v cos α Z: S_u and S_uu as long as the radius there, no more than at the
            // pcurve's furthest v; S_v of unit length, S_uv of |sin α|, S_vv nothing
            ConicalSurface co when FurthestV(pc, first, last) is var v && double.IsFinite(v)
                => (Math.Abs(co.ReferenceRadius) + v * Math.Abs(Math.Sin(co.SemiAngle.Radians)), 1.0,
                    Math.Abs(co.ReferenceRadius) + v * Math.Abs(Math.Sin(co.SemiAngle.Radians)), Math.Abs(Math.Sin(co.SemiAngle.Radians)), 0.0),
            _ => (double.NaN, double.NaN, double.NaN, double.NaN, double.NaN),
        };
        if (!double.IsFinite(su + sv + suu + suv + svv) || Pieces(c3) is not var (breaks3, bounds3) || Pieces(pc) is not var (breaks2, bounds2)
            || first < breaks3[0] || last > breaks3[^1] || first < breaks2[0] || last > breaks2[^1])
        {
            // A range past a B-spline's (a periodic one's run over its seam) is beyond the pieces bounded
            return double.PositiveInfinity;
        }

        // The pieces where both curves are polynomials: the range cut at every break of either
        var cuts = new SortedSet<double> { first, last };
        foreach (double b in breaks3.Concat(breaks2))
        {
            if (b > first && b < last)
            {
                cuts.Add(b);
            }
        }

        // Steps so that M h² / 8 is a twentieth of a model's tolerance on each piece
        const double within = 5e-9;
        double[] at = [.. cuts];
        var plan = new (double A, double B, int N, double M)[at.Length - 1];
        long total = 0;
        for (int i = 0; i + 1 < at.Length; i++)
        {
            double a = at[i], b = at[i + 1], mid = 0.5 * (a + b);
            double c2 = bounds3[Piece(breaks3, mid)][0];
            double[] q = bounds2[Piece(breaks2, mid)];
            double m = c2 + suu * q[0] * q[0] + 2 * suv * q[0] * q[1] + svv * q[1] * q[1] + su * q[2] + sv * q[3];
            if (!double.IsFinite(m))
            {
                return double.PositiveInfinity;
            }

            double h = m > 0 ? Math.Sqrt(8 * within / m) : b - a;
            double steps = Math.Max(1, Math.Ceiling((b - a) / h));
            total += (long)Math.Min(steps, 1e9);
            if (total > 200_000)
            {
                return double.PositiveInfinity;
            }

            plan[i] = (a, b, (int)steps, m);
        }

        Transform3D tc = cl.Transform, ts = placed.Transform;
        double most = 0, scale = 1, slack = 0;
        foreach (var (a, b, n, m) in plan)
        {
            double h = (b - a) / n;
            slack = Math.Max(slack, m * h * h / 8);
            for (int k = 0; k <= n; k++)
            {
                double t = k == n ? b : a + h * k;
                Point2D uv = pcurve.Value(t);
                Point3D p = curve.Value(t).Transformed(tc), r = surface.Value(uv.X, uv.Y).Transformed(ts);
                most = Math.Max(most, p.DistanceTo(r));
                scale = Math.Max(scale, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
            }
        }

        return most + slack + 1e-13 * scale;
    }

    private static Curve3D Untrimmed(Curve3D curve)
    {
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }

        return curve;
    }

    // Whether a B-spline's knots leave a crease: an interior knot as many-fold as the degree, where it is only continuous
    private static bool Creased(IReadOnlyList<double> knots, IReadOnlyList<int> multiplicities, int degree)
    {
        for (int i = 1; i + 1 < multiplicities.Count; i++)
        {
            if (multiplicities[i] >= degree)
            {
                return true;
            }
        }

        return false;
    }

    // The piece of a curve's breaks that holds t (the last that starts at or before it)
    private static int Piece(double[] breaks, double t)
    {
        int i = Array.BinarySearch(breaks, t);
        i = i >= 0 ? i : ~i - 1;
        return Math.Clamp(i, 0, Math.Max(0, breaks.Length - 2));
    }

    // A 3D curve or a pcurve in pieces: breaks b_0 < … < b_k and, for each piece, its bounds there (a 3D curve's |C''| and
    // |C'|; a pcurve's |u'|, |v'|, |u''|, |v''|). A line or a circle is one piece; a non-rational B-spline one a knot span,
    // from its derivatives' control points over that span alone (a periodic one taken as its unperiodic form, the same
    // curve over one period, whose poles' differences don't wrap). Null for another kind
    private static (double[] Breaks, double[][] Bounds)? Pieces(Curve3D curve)
    {
        switch (curve)
        {
            case LineCurve3D:
                return ([double.NegativeInfinity, double.PositiveInfinity], [[0.0, 1.0]]);
            case CircleCurve3D circle:
                return ([double.NegativeInfinity, double.PositiveInfinity], [[circle.Radius, circle.Radius]]);
            case BSplineCurve3D b when !b.IsRational:
                if (b.IsPeriodic)
                {
                    b = new BSplineCurve3D(b);
                    b.SetNotPeriodic();
                }

                return Spans([.. b.ControlPoints.Select(p => new[] { p.X, p.Y, p.Z })], b.KnotSequence, b.Degree, false);
            default:
                return null;
        }
    }

    private static (double[] Breaks, double[][] Bounds)? Pieces(Curve2D curve)
    {
        switch (curve)
        {
            case LineCurve2D line:
                return ([double.NegativeInfinity, double.PositiveInfinity], [[Math.Abs(line.Line.Direction.X), Math.Abs(line.Line.Direction.Y), 0.0, 0.0]]);
            case CircleCurve2D circle:
                // r (−sin t X + cos t Y) and its derivative: each component no more than r, as X and Y are orthonormal
                return ([double.NegativeInfinity, double.PositiveInfinity], [[circle.Radius, circle.Radius, circle.Radius, circle.Radius]]);
            case BSplineCurve2D b when !b.IsRational:
                if (b.IsPeriodic)
                {
                    b = new BSplineCurve2D(b);
                    b.SetNotPeriodic();
                }

                return Spans([.. b.ControlPoints.Select(p => new[] { p.X, p.Y })], b.KnotSequence, b.Degree, true);
            default:
                return null;
        }
    }

    // A B-spline's spans and each one's bounds: over span [t_k, t_k+1] it is P_k−p … P_k's, its derivative D_k−p … D_k−1's
    // and its second derivative E_k−p … E_k−2's, D_i = p (P_i+1 − P_i) / (t_i+p+1 − t_i+1) and E likewise of D, degree p − 1
    private static (double[] Breaks, double[][] Bounds)? Spans(double[][] poles, IReadOnlyList<double> flat, int degree, bool components)
    {
        double[][] d1 = Differences(poles, flat, degree, 0);
        double[][] d2 = degree >= 2 ? Differences(d1, flat, degree - 1, 1) : [];
        var breaks = new List<double>();
        var bounds = new List<double[]>();
        int n = poles.Length;
        for (int k = degree; k < n; k++)
        {
            if (!(flat[k + 1] > flat[k]))
            {
                continue;
            }

            double[] bound = components ? new double[4] : new double[2];
            for (int i = k - degree; i <= k - 1; i++)
            {
                if (components)
                {
                    bound[0] = Math.Max(bound[0], Math.Abs(d1[i][0]));
                    bound[1] = Math.Max(bound[1], Math.Abs(d1[i][1]));
                }
                else
                {
                    bound[1] = Math.Max(bound[1], Math.Sqrt(d1[i].Sum(c => c * c)));
                }
            }

            for (int i = k - degree; i <= k - 2; i++)
            {
                if (components)
                {
                    bound[2] = Math.Max(bound[2], Math.Abs(d2[i][0]));
                    bound[3] = Math.Max(bound[3], Math.Abs(d2[i][1]));
                }
                else
                {
                    bound[0] = Math.Max(bound[0], Math.Sqrt(d2[i].Sum(c => c * c)));
                }
            }

            // A control point of an empty span (NaN, which Max and Abs keep) among them leaves the piece unbounded
            if (bound.Any(double.IsNaN))
            {
                return null;
            }

            breaks.Add(flat[k]);
            bounds.Add(bound);
        }

        if (breaks.Count == 0)
        {
            return null;
        }

        breaks.Add(flat[n]);
        return ([.. breaks], [.. bounds]);
    }

    // A B-spline's derivative's control points; NaN where their span is empty (used by no span of positive length)
    private static double[][] Differences(double[][] poles, IReadOnlyList<double> flat, int degree, int shift)
    {
        var d = new double[Math.Max(0, poles.Length - 1)][];
        for (int i = 0; i + 1 < poles.Length; i++)
        {
            double span = flat[i + degree + 1 + shift] - flat[i + 1 + shift];
            d[i] = span > 0 ? [.. poles[i + 1].Select((x, k) => degree * (x - poles[i][k]) / span)] : [.. poles[i].Select(_ => double.NaN)];
        }

        return d;
    }

    // The most |v| a pcurve reaches over its range: a line's at its ends, a circle's centre's and radius, a B-spline's poles'
    // (whose hull holds it); infinity for another kind
    private static double FurthestV(Curve2D pcurve, double first, double last) => pcurve switch
    {
        LineCurve2D line => Math.Max(Math.Abs(line.Value(first).Y), Math.Abs(line.Value(last).Y)),
        CircleCurve2D circle => Math.Abs(circle.Origin.Y) + circle.Radius,
        BSplineCurve2D b => b.ControlPoints.Max(p => Math.Abs(p.Y)),
        _ => double.PositiveInfinity,
    };

    // The range of u a pcurve keeps to: a line's between its ends, a circle's about its centre, a B-spline's within its poles
    // (whose hull holds it); everything for another kind, which no piece holds
    private static (double Lo, double Hi) URange(Curve2D pcurve, double first, double last) => pcurve switch
    {
        LineCurve2D line => (Math.Min(line.Value(first).X, line.Value(last).X), Math.Max(line.Value(first).X, line.Value(last).X)),
        CircleCurve2D circle => (circle.Origin.X - circle.Radius, circle.Origin.X + circle.Radius),
        BSplineCurve2D b => SpanHull(b, first, last),
        _ => (double.NegativeInfinity, double.PositiveInfinity),
    };

    // A B-spline pcurve's u over [first, last], within the hull of the poles of the spans that range meets (each span is
    // in its own poles' hull, which is tighter than the whole curve's at its ends: an edge's pcurve ending at its surface's
    // end usually has its last span's poles there too)
    private static (double Lo, double Hi) SpanHull(BSplineCurve2D b, double first, double last)
    {
        if (b.IsPeriodic)
        {
            return (b.ControlPoints.Min(p => p.X), b.ControlPoints.Max(p => p.X));
        }

        IReadOnlyList<double> flat = b.KnotSequence;
        IReadOnlyList<Point2D> poles = b.ControlPoints;
        int p = b.Degree, n = poles.Count;
        double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
        for (int k = p; k < n; k++)
        {
            if (!(flat[k + 1] > flat[k]) || flat[k + 1] <= first || flat[k] >= last)
            {
                continue;
            }

            for (int i = k - p; i <= k; i++)
            {
                (lo, hi) = (Math.Min(lo, poles[i].X), Math.Max(hi, poles[i].X));
            }
        }

        return lo <= hi ? (lo, hi) : (double.NegativeInfinity, double.PositiveInfinity);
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

    // Bounds on a non-rational B-spline surface's derivatives, from its poles' differences along u, along v and both
    private static (double U, double V, double UU, double UV, double VV) SurfaceDerivatives(BSplineSurface b)
    {
        Grid<Point3D> g = b.ControlPoints;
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
