// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement;

/// <summary>
/// Whether a point of a face's parameters lies in the face's trim, proved (decision 90651): in, out, or undecided. For the
/// cut of a trimmed sphere's or torus's box side back to its boundary, which needs its interior critical points proved out
/// of the face, not only out of the range of parameters that holds it.
/// </summary>
/// <remarks>
/// <para>
/// The pcurves become 2D Bézier segments (<see cref="PcurveSegments"/>: their poles hold them, conics exactly), and a ray
/// from the point, along one parameter t, counts its crossings with them. A segment's crossings with the ray's line are
/// counted only where they are proved: no pole beyond the line (none), or the ends strictly either side with one sign
/// change along the poles (exactly one, by the variation diminishing property, which holds for positive weights), its
/// t then strictly on the ray's side; otherwise the segment is halved, up to a depth, and past it the ray is undecided.
/// </para>
/// <para>
/// A seam's two pcurves aren't boundary where the surface is periodic across it (they are iso lines of a parameter with a
/// period): they glue the face across the period, so they are left out and that parameter, s, is read modulo its period.
/// On a surface closed but not periodic (a closed B-spline) the seam's pcurves are boundary as any edge's, and its vertices'
/// ends at either side close the loop there apart. INTERNAL and EXTERNAL edges are left out, as the face classifier does. The pcurves meet at vertices only to within their tolerance, so the ray must
/// clear the box of each vertex's pcurve ends (lifted to one period), which holds the gap that closes the loop there; and
/// each vertex must close an even number of ends, or the boundary isn't a cycle. The ray is run both ways along t: the
/// two parities must agree (they differ where the boundary goes round the surface's period without bounding the face,
/// a face missing its pole's degenerate edge). A ray through a vertex or along a tangency is undecided, so the ray is
/// also slanted, by shearing s against t, a few ways in turn. t is a parameter the face doesn't wrap round: not
/// periodic, or its pcurves' lifted range less than a period.
/// </para>
/// </remarks>
internal sealed class TrimPoints : IUvRegion
{
    private const int MaxDepth = 60;

    // The most halvings one ray, or one rectangle's test, may make: a segment along the ray's line is ambiguous all along,
    // and its halving would otherwise double at every level
    private const int MaxWork = 4096;

    // The most pcurve segments a trim reads: every query visits each of them
    private const int MaxSegments = 2048;

    private int _work;
    private static readonly double[] Shears = [0.0, 0.3719, -0.6113, 1.4142, -2.2361];

    // Each non-seam segment's homogeneous poles (u·w, v·w, w), and its box in (u, v)
    private readonly List<(double[] Poles, double U0, double V0, double U1, double V1)> _segments = [];

    // Each vertex's box of pcurve ends, lifted to the first end's period
    private readonly List<(double U0, double V0, double U1, double V1)> _clusters = [];

    // Each segment's sense: +1 where the face's material is on the left of its poles' order, −1 on the right
    private readonly List<int> _senses = [];

    // Points beside the boundary proved in the face, found once where first needed (ByReference)
    private List<(double U, double V)>? _references;

    private readonly double _uPeriod, _vPeriod, _margin;

    // The surface's domain: a reference off it in a direction without a period has its sense wrong (review 2, B1)
    private double _uLo = double.NegativeInfinity, _uHi = double.PositiveInfinity, _vLo = double.NegativeInfinity, _vHi = double.PositiveInfinity;

    // The lifted range of every pcurve, seams included
    private double _uMin = double.PositiveInfinity, _uMax = double.NegativeInfinity;
    private double _vMin = double.PositiveInfinity, _vMax = double.NegativeInfinity;

    private TrimPoints(double uPeriod, double vPeriod, double margin)
    {
        _uPeriod = uPeriod;
        _vPeriod = vPeriod;
        _margin = margin;
    }

    /// <summary>The face's trim, or null where a pcurve is missing or can't be bounded, or the boundary isn't a cycle.</summary>
    public static TrimPoints? Of(in Face face, double uPeriod, double vPeriod)
    {
        var segments = new List<(double[] Poles, double U0, double V0, double U1, double V1)>();
        var senses = new List<int>();
        var ends = new List<(Vertex Vertex, double U, double V)>();
        double uMin = double.PositiveInfinity, uMax = double.NegativeInfinity, vMin = double.PositiveInfinity, vMax = double.NegativeInfinity;
        double size = Math.Max(1, Math.Max(uPeriod, vPeriod));
        // Explored on the face oriented FORWARD, so each edge's orientation says which way the face's material lies: on the
        // left of its pcurve, walked forward for a FORWARD edge and back for a REVERSED one (the references, ByReference)
        Face forward = face;
        forward.Orient(Orientation.Forward);
        for (var ex = new Explorer(forward, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Edge e = ShapeCasts.Edge(ex.Current());
            // An INTERNAL or EXTERNAL edge bounds nothing: the face classifier reads only FORWARD and REVERSED edges for its
            // ray (FaceExplorer), so the face is on both sides of an INTERNAL one (an imprint), and an EXTERNAL one isn't its
            if (e.Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                continue;
            }
            // The pcurve of the edge as the FORWARD face holds it: the face's own orientation would reverse the edge again (as
            // OCCT does), swapping a kept seam's two pcurves on a REVERSED face and so its segments' senses (review 2, B1)
            Curve2D? c = Tool.CurveOnSurface(e, forward, out double t1, out double t2);
            if (c is null || PcurveSegments.Of(c, t1, t2) is not { } pieces || pieces.Count == 0)
            {
                return null;
            }
            foreach (UvSegment piece in pieces)
            {
                if (piece.ObstacleOnly || !(double.IsFinite(piece.UMin + piece.UMax + piece.VMin + piece.VMax)))
                {
                    return null;
                }
            }
            // A seam glues the face across a period only where the surface has one in the direction the seam closes it: its
            // pcurves iso lines of that parameter. On a surface closed there but not periodic (a closed B-spline, as STEP
            // files from other systems have them), the parameter isn't read modulo anything, so the seam's two pcurves are
            // the face's boundary in (u, v), as any edge's (decision 90651)
            bool seam = Tool.IsClosed(e, face) && ReallyClosed(forward, e) && Glues(pieces, uPeriod, vPeriod);
            foreach (UvSegment piece in pieces)
            {
                (uMin, uMax, vMin, vMax) = (Math.Min(uMin, piece.UMin), Math.Max(uMax, piece.UMax), Math.Min(vMin, piece.VMin), Math.Max(vMax, piece.VMax));
                size = Math.Max(size, Math.Max(Math.Max(Math.Abs(piece.UMin), Math.Abs(piece.UMax)), Math.Max(Math.Abs(piece.VMin), Math.Abs(piece.VMax))));
                if (!seam)
                {
                    segments.Add(((double[])piece.Poles.C.Clone(), piece.UMin, piece.VMin, piece.UMax, piece.VMax));
                    senses.Add(e.Orientation == Orientation.Forward ? 1 : -1);
                }
            }
            if (!seam)
            {
                Exploration.Vertices(e, out Vertex first, out Vertex last);
                if (first.IsDefault || last.IsDefault)
                {
                    return null;
                }
                Point2D a = c.Value(t1), b = c.Value(t2);
                ends.Add((first, a.X, a.Y));
                ends.Add((last, b.X, b.Y));
            }
        }
        // Each query reads every segment: past the cap the face takes no trim (undecided, so its side is said), bounding a
        // query's work on a face of many thousands of pcurve pieces
        if (segments.Count == 0 || segments.Count > MaxSegments)
        {
            return null;
        }
        // The poles are the pcurves' to rounding (a few units in the last place of the parameters' size); the margin stands
        // well clear of that
        var trim = new TrimPoints(uPeriod, vPeriod, 1e-9 * size);
        if (Tool.Surface(face, out _) is { } surface)
        {
            surface.ParameterBounds(out trim._uLo, out trim._uHi, out trim._vLo, out trim._vHi);
        }
        trim._segments.AddRange(segments);
        trim._senses.AddRange(senses);
        (trim._uMin, trim._uMax, trim._vMin, trim._vMax) = (uMin, uMax, vMin, vMax);
        // A vertex's ends, lifted to its first end's period, then parted where a parameter has no period: a vertex on a kept
        // seam has ends at both of its sides, which close the loop at each side apart. Ends of one vertex join where they lie
        // within a tenth of the pcurves' range along each such parameter (the pcurves meet to within their tolerance, far
        // less); each group's box holds the gap that closes the loop there, and must close an even number of ends. A group
        // parted wrongly has an odd count, so no trim, never a wrong one
        double uReach = uPeriod > 0 ? double.PositiveInfinity : 0.1 * (uMax - uMin);
        double vReach = vPeriod > 0 ? double.PositiveInfinity : 0.1 * (vMax - vMin);
        var done = new bool[ends.Count];
        var group = new List<(double U, double V)>();
        var joined = new List<bool>();
        for (int i = 0; i < ends.Count; i++)
        {
            if (done[i])
            {
                continue;
            }
            group.Clear();
            for (int j = i; j < ends.Count; j++)
            {
                if (done[j] || !((Shape)ends[j].Vertex).IsSame(ends[i].Vertex))
                {
                    continue;
                }
                done[j] = true;
                group.Add((Nearest(ends[j].U, ends[i].U, uPeriod), Nearest(ends[j].V, ends[i].V, vPeriod)));
            }
            joined.Clear();
            joined.AddRange(Enumerable.Repeat(false, group.Count));
            for (int seed = 0; seed < group.Count; seed++)
            {
                if (joined[seed])
                {
                    continue;
                }
                joined[seed] = true;
                int count = 1;
                double u0 = group[seed].U, u1 = u0, v0 = group[seed].V, v1 = v0;
                // Grown until no end of the vertex lies within reach of the box
                for (bool grew = true; grew;)
                {
                    grew = false;
                    for (int j = 0; j < group.Count; j++)
                    {
                        var (u, v) = group[j];
                        if (joined[j] || u < u0 - uReach || u > u1 + uReach || v < v0 - vReach || v > v1 + vReach)
                        {
                            continue;
                        }
                        joined[j] = true;
                        grew = true;
                        count++;
                        (u0, u1, v0, v1) = (Math.Min(u0, u), Math.Max(u1, u), Math.Min(v0, v), Math.Max(v1, v));
                    }
                }
                if (count % 2 != 0)
                {
                    return null;
                }
                trim._clusters.Add((u0, v0, u1, v1));
            }
        }
        return trim;
    }

    // Whether the face holds the edge both ways (FORWARD and REVERSED), as a seam it glues across: an edge with two pcurves
    // on the surface (Tool.IsClosed) may bound this face on one side only, the other side another face's (a torus split at
    // its seam into two faces), and is then boundary (BRepTools::IsReallyClosed)
    private static bool ReallyClosed(in Face face, in Edge edge)
    {
        int ways = 0;
        for (var ex = new Explorer(face, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Shape current = ex.Current();
            if (current.IsSame(edge))
            {
                ways |= current.Orientation == Orientation.Forward ? 1 : current.Orientation == Orientation.Reversed ? 2 : 0;
            }
        }
        return ways == 3;
    }

    // Whether a seam's pcurve is an iso line of a parameter with a period, so the seam glues the face across it
    private static bool Glues(List<UvSegment> pieces, double uPeriod, double vPeriod)
    {
        double u0 = double.PositiveInfinity, u1 = double.NegativeInfinity, v0 = double.PositiveInfinity, v1 = double.NegativeInfinity;
        foreach (UvSegment piece in pieces)
        {
            (u0, u1, v0, v1) = (Math.Min(u0, piece.UMin), Math.Max(u1, piece.UMax), Math.Min(v0, piece.VMin), Math.Max(v1, piece.VMax));
        }
        return (uPeriod > 0 && u1 - u0 <= 1e-9 * Math.Max(1, uPeriod)) || (vPeriod > 0 && v1 - v0 <= 1e-9 * Math.Max(1, vPeriod));
    }

    /// <summary>
    /// In, out or undecided for a rectangle of the face's parameters: undecided where any segment's box or vertex's box of
    /// ends meets it (lifted by whole periods), grown by the margin; otherwise no boundary crosses it, so all of it is as its
    /// centre is. For the proved query of a free-form face's critical points (decision 90651).
    /// </summary>
    public RegionAnswer Classify(double u0, double u1, double v0, double v1)
    {
        if (!(u1 >= u0) || !(v1 >= v0) || !double.IsFinite(u0 + u1 + v0 + v1))
        {
            return RegionAnswer.Undecided;
        }
        double m = _margin;
        foreach (var (a0, b0, a1, b1) in _clusters)
        {
            if (Meets(u0, u1, a0, a1, _uPeriod, m) && Meets(v0, v1, b0, b1, _vPeriod, m))
            {
                return RegionAnswer.Undecided;
            }
        }
        _work = 0;
        foreach (var (poles, a0, b0, a1, b1) in _segments)
        {
            if (Meets(u0, u1, a0, a1, _uPeriod, m) && Meets(v0, v1, b0, b1, _vPeriod, m) && SegmentMeets(poles, u0, u1, v0, v1, 0))
            {
                return RegionAnswer.Undecided;
            }
        }
        return Classify(0.5 * (u0 + u1), 0.5 * (v0 + v1));
    }

    // Whether a segment's halves' pole boxes, refined to a depth, still meet the rectangle (grown by the margin, and by whole
    // periods): its pole box holds it, so a half whose box misses it is clear of it
    private bool SegmentMeets(double[] p, double u0, double u1, double v0, double v1, int depth)
    {
        int n = p.Length / 3;
        double a0 = double.PositiveInfinity, a1 = double.NegativeInfinity, b0 = double.PositiveInfinity, b1 = double.NegativeInfinity;
        for (int i = 0; i < n; i++)
        {
            double w = p[3 * i + 2], u = p[3 * i] / w, v = p[3 * i + 1] / w;
            (a0, a1, b0, b1) = (Math.Min(a0, u), Math.Max(a1, u), Math.Min(b0, v), Math.Max(b1, v));
        }
        if (!(Meets(u0, u1, a0, a1, _uPeriod, _margin) && Meets(v0, v1, b0, b1, _vPeriod, _margin)))
        {
            return false;
        }
        if (depth >= 30 || ++_work > MaxWork)
        {
            return true;
        }
        var (left, right) = Halves(p);
        return SegmentMeets(left, u0, u1, v0, v1, depth + 1) || SegmentMeets(right, u0, u1, v0, v1, depth + 1);
    }

    // The two halves of a segment's homogeneous poles (de Casteljau at the middle)
    private static (double[] Left, double[] Right) Halves(double[] p)
    {
        int deg = p.Length / 3 - 1;
        var left = new double[p.Length];
        var right = new double[p.Length];
        var work = (double[])p.Clone();
        for (int k = 0; k < 3; k++)
        {
            left[k] = work[k];
            right[3 * deg + k] = work[3 * deg + k];
        }
        for (int level = 1; level <= deg; level++)
        {
            for (int i = 0; i <= deg - level; i++)
            {
                for (int k = 0; k < 3; k++)
                {
                    work[3 * i + k] = 0.5 * (work[3 * i + k] + work[3 * (i + 1) + k]);
                }
            }
            for (int k = 0; k < 3; k++)
            {
                left[3 * level + k] = work[k];
                right[3 * (deg - level) + k] = work[3 * (deg - level) + k];
            }
        }
        return (left, right);
    }

    // Whether [lo, hi] meets [a, b] grown by m, moved by any whole number of periods
    private static bool Meets(double lo, double hi, double a, double b, double period, double m)
    {
        if (!(period > 0))
        {
            return hi >= a - m && lo <= b + m;
        }
        double k = Math.Ceiling((a - m - hi) / period);
        return lo + k * period <= b + m;
    }

    /// <summary>In, out or undecided for the point (<paramref name="u"/>, <paramref name="v"/>) of the face's parameters.</summary>
    public RegionAnswer Classify(double u, double v)
    {
        foreach (bool alongV in new[] { true, false })
        {
            // t: the parameter the ray runs along; the face mustn't wrap round it
            double tPeriod = alongV ? _vPeriod : _uPeriod, tMin = alongV ? _vMin : _uMin, tMax = alongV ? _vMax : _uMax;
            double t0 = alongV ? v : u, s0 = alongV ? u : v, sPeriod = alongV ? _uPeriod : _vPeriod;
            if (tPeriod > 0)
            {
                if (!(tMax - tMin < tPeriod - 4 * _margin))
                {
                    continue;
                }
                t0 = Lift(t0, tMin, tPeriod);
            }
            foreach (double shear in Shears)
            {
                int up = Count(alongV, s0, t0, sPeriod, shear, 1), down = Count(alongV, s0, t0, sPeriod, shear, -1);
                if (up >= 0 && down >= 0 && up % 2 == down % 2)
                {
                    return up % 2 == 1 ? RegionAnswer.In : RegionAnswer.Out;
                }
            }
        }
        return ByReference(u, v);
    }

    /// <summary>
    /// In, out or undecided for a point, from points proved in the face (decision 90651, round 3): where no ray decides (a
    /// face that wraps round both its periods, a torus's with a hole through its tube, has no parameter a ray can run along
    /// without coming back), the point's state is a reference's, flipped by each crossing of the straight segment to it. A
    /// reference is a point beside a boundary segment, a small step to the side the face's material is on (the left of the
    /// pcurve walked as the edge runs, on the face oriented FORWARD: B-rep's own rule), proved by the step's segment through
    /// the boundary to its mirror point crossing it exactly once. Two references, from different segments, must agree where
    /// both decide. The segment is in the parameters unwrapped, the point lifted to the reference's nearest period, and every
    /// lift of the boundary that can meet it is counted.
    /// </summary>
    internal RegionAnswer ByReference(double u, double v)
    {
        if (!double.IsFinite(u + v))
        {
            return RegionAnswer.Undecided;
        }
        _references ??= References();
        RegionAnswer answer = RegionAnswer.Undecided;
        foreach (var (qu, qv) in _references)
        {
            int n = CountSegment(qu, qv, Nearest(u, qu, _uPeriod), Nearest(v, qv, _vPeriod));
            if (n < 0)
            {
                continue;
            }
            RegionAnswer here = n % 2 == 0 ? RegionAnswer.In : RegionAnswer.Out;
            if (answer != RegionAnswer.Undecided && answer != here)
            {
                return RegionAnswer.Undecided;
            }
            answer = here;
        }
        return answer;
    }

    /// <summary>The references ByReference classifies from (found once), for tests.</summary>
    internal IReadOnlyList<(double U, double V)> ReferencePoints() => _references ??= References();

    // Up to two references, from segments spread through the boundary, at a few points along each
    private List<(double U, double V)> References()
    {
        var found = new List<(double U, double V)>();
        int count = _segments.Count;
        double size = Math.Max(_uMax - _uMin, _vMax - _vMin);
        if (count == 0 || !(size > 0) || !double.IsFinite(size))
        {
            return found;
        }
        var used = new HashSet<int>();
        double[] fractions = [0.5, 0.3, 0.7];
        for (int attempt = 0; attempt < 12 && found.Count < 2; attempt++)
        {
            int k = (int)((long)attempt * count / 12 % count);
            double lambda = fractions[attempt % fractions.Length];
            if (found.Count == 1 && used.Contains(k))
            {
                continue;
            }
            double[] p = _segments[k].Poles;
            int deg = p.Length / 3 - 1;
            if (deg < 1)
            {
                continue;
            }
            // de Casteljau to the last two points, whose difference is the tangent's direction (a rational curve's too)
            var w = (double[])p.Clone();
            for (int level = 1; level < deg; level++)
            {
                for (int i = 0; i <= deg - level; i++)
                {
                    for (int c = 0; c < 3; c++)
                    {
                        w[3 * i + c] = (1 - lambda) * w[3 * i + c] + lambda * w[3 * (i + 1) + c];
                    }
                }
            }
            double au = w[0] / w[2], av = w[1] / w[2], bu = w[3] / w[5], bv = w[4] / w[5];
            double mw = (1 - lambda) * w[2] + lambda * w[5];
            double mu = ((1 - lambda) * w[0] + lambda * w[3]) / mw, mv = ((1 - lambda) * w[1] + lambda * w[4]) / mw;
            double du = bu - au, dv = bv - av, length = Math.Sqrt(du * du + dv * dv);
            if (!(length > 1e-9 * size) || !double.IsFinite(mu + mv))
            {
                continue;
            }
            // The left normal, by the segment's sense
            double nu = -_senses[k] * dv / length, nv = _senses[k] * du / length;
            foreach (double h in new[] { 1e-4 * size, 1e-6 * size })
            {
                double qu = mu + h * nu, qv = mv + h * nv;
                // The mirror check can't tell which side is material; only the sense says it, and a sense pointing off the
                // surface's domain where it has no period is wrong: no reference from that segment
                if ((!(_uPeriod > 0) && (qu < _uLo || qu > _uHi)) || (!(_vPeriod > 0) && (qv < _vLo || qv > _vHi)))
                {
                    break;
                }
                if (CountSegment(qu, qv, mu - h * nu, mv - h * nv) == 1)
                {
                    found.Add((qu, qv));
                    used.Add(k);
                    break;
                }
            }
        }
        return found;
    }

    // The crossings of the open straight segment from (ua, va) to (ub, vb) with the boundary, each lift of it by whole
    // periods that can meet it counted; −1 where undecided (a vertex's box met, a tangency, the work bound)
    private int CountSegment(double ua, double va, double ub, double vb)
    {
        bool alongV = Math.Abs(vb - va) >= Math.Abs(ub - ua);
        double sa = alongV ? ua : va, ta = alongV ? va : ua, sb = alongV ? ub : vb, tb = alongV ? vb : ub;
        if (!(Math.Abs(tb - ta) > 0) || !double.IsFinite(sa + ta + sb + tb))
        {
            return -1;
        }
        double shear = (sb - sa) / (tb - ta), m = _margin;
        double tLo = Math.Min(ta, tb), tHi = Math.Max(ta, tb), sLo = Math.Min(sa, sb), sHi = Math.Max(sa, sb);
        double sPeriod = alongV ? _uPeriod : _vPeriod, tPeriod = alongV ? _vPeriod : _uPeriod;
        foreach (var (u0, v0, u1, v1) in _clusters)
        {
            double ca = alongV ? u0 : v0, cb = alongV ? u1 : v1, da = alongV ? v0 : u0, db = alongV ? v1 : u1;
            foreach (double ds in Shifts(ca, cb, sLo, sHi, sPeriod))
            {
                foreach (double dt in Shifts(da, db, tLo, tHi, tPeriod))
                {
                    double t1 = Math.Clamp(da + dt, tLo, tHi), t2 = Math.Clamp(db + dt, tLo, tHi);
                    double c1 = ca + ds - shear * (t1 - ta), c2 = ca + ds - shear * (t2 - ta), c3 = cb + ds - shear * (t1 - ta), c4 = cb + ds - shear * (t2 - ta);
                    if (Math.Min(Math.Min(c1, c2), Math.Min(c3, c4)) - m <= sa && sa <= Math.Max(Math.Max(c1, c2), Math.Max(c3, c4)) + m)
                    {
                        return -1;
                    }
                }
            }
        }
        int total = 0;
        _work = 0;
        foreach (var (poles, a0, b0, a1, b1) in _segments)
        {
            double ca = alongV ? a0 : b0, cb = alongV ? a1 : b1, da = alongV ? b0 : a0, db = alongV ? b1 : a1;
            int n = poles.Length / 3;
            foreach (double ds in Shifts(ca, cb, sLo, sHi, sPeriod))
            {
                foreach (double dt in Shifts(da, db, tLo, tHi, tPeriod))
                {
                    var p = new double[poles.Length];
                    for (int i = 0; i < n; i++)
                    {
                        double w = poles[3 * i + 2], sw = alongV ? poles[3 * i] : poles[3 * i + 1], tw = (alongV ? poles[3 * i + 1] : poles[3 * i]) + dt * w;
                        p[3 * i] = sw + ds * w - shear * (tw - ta * w);
                        p[3 * i + 1] = tw;
                        p[3 * i + 2] = w;
                    }
                    int c = CrossingsIn(p, n, sa, tLo, tHi, 0);
                    if (c < 0)
                    {
                        return -1;
                    }
                    total += c;
                }
            }
        }
        return total;
    }

    // The whole-period shifts k·period that move [a, b] to meet [lo, hi], grown by the margin; 0 alone where not periodic
    private IEnumerable<double> Shifts(double a, double b, double lo, double hi, double period)
    {
        double m = _margin;
        if (!(period > 0))
        {
            if (b >= lo - m && a <= hi + m)
            {
                yield return 0;
            }
            yield break;
        }
        for (double k = Math.Ceiling((lo - m - b) / period); a + k * period <= hi + m; k++)
        {
            yield return k * period;
        }
    }

    // The crossings of a rational Bézier segment (sheared homogeneous poles) with the line s = s0 for t strictly within
    // (tLo, tHi); −1 where not proved by the depth
    private int CrossingsIn(double[] p, int n, double s0, double tLo, double tHi, int depth)
    {
        double m = _margin, lo = double.PositiveInfinity, hi = double.NegativeInfinity;
        int changes = 0, last = 0;
        bool ambiguous = false;
        for (int i = 0; i < n; i++)
        {
            double w = p[3 * i + 2], d = p[3 * i] / w - s0, t = p[3 * i + 1] / w;
            (lo, hi) = (Math.Min(lo, t), Math.Max(hi, t));
            int sign = d > m ? 1 : d < -m ? -1 : 0;
            if (sign == 0)
            {
                ambiguous = true;
                continue;
            }
            if (last != 0 && sign != last)
            {
                changes++;
            }
            last = sign;
        }
        if (!ambiguous && changes == 0)
        {
            return 0;
        }
        if (hi < tLo - m || lo > tHi + m)
        {
            return 0;
        }
        if (!ambiguous && changes == 1 && lo > tLo + m && hi < tHi - m)
        {
            return 1;
        }
        if (depth >= MaxDepth || ++_work > MaxWork)
        {
            return -1;
        }
        var (left, right) = Halves(p);
        int a = CrossingsIn(left, n, s0, tLo, tHi, depth + 1);
        if (a < 0)
        {
            return -1;
        }
        int b = CrossingsIn(right, n, s0, tLo, tHi, depth + 1);
        return b < 0 ? -1 : a + b;
    }

    // The crossings of the ray from (s0, t0) along t (dir +1 or −1), slanted by the shear (s' = s − shear·(t − t0), so the
    // ray is s' = s0), with the boundary; −1 where undecided
    private int Count(bool alongV, double s0, double t0, double sPeriod, double shear, int dir)
    {
        double m = _margin;
        foreach (var (u0, v0, u1, v1) in _clusters)
        {
            double sa = alongV ? u0 : v0, sb = alongV ? u1 : v1, ta = alongV ? v0 : u0, tb = alongV ? v1 : u1;
            if (dir * (tb - t0) < -m && dir * (ta - t0) < -m)
            {
                continue;
            }
            // The sheared box's s-range, from its corners
            double c1 = sa - shear * (ta - t0), c2 = sa - shear * (tb - t0), c3 = sb - shear * (ta - t0), c4 = sb - shear * (tb - t0);
            double lo = Math.Min(Math.Min(c1, c2), Math.Min(c3, c4)), hi = Math.Max(Math.Max(c1, c2), Math.Max(c3, c4));
            if (Lifts(s0, lo - m, hi + m, sPeriod).Any())
            {
                return -1;
            }
        }
        int total = 0;
        _work = 0;
        foreach (var (poles, u0, v0, u1, v1) in _segments)
        {
            int n = poles.Length / 3;
            var p = new double[poles.Length];
            for (int i = 0; i < n; i++)
            {
                double w = poles[3 * i + 2], sw = alongV ? poles[3 * i] : poles[3 * i + 1], tw = alongV ? poles[3 * i + 1] : poles[3 * i];
                p[3 * i] = sw - shear * (tw - t0 * w);
                p[3 * i + 1] = tw;
                p[3 * i + 2] = w;
            }
            double sa = double.PositiveInfinity, sb = double.NegativeInfinity;
            for (int i = 0; i < n; i++)
            {
                double s = p[3 * i] / p[3 * i + 2];
                (sa, sb) = (Math.Min(sa, s), Math.Max(sb, s));
            }
            foreach (double s in Lifts(s0, sa - m, sb + m, sPeriod))
            {
                int c = Crossings(p, n, s, t0, dir, 0);
                if (c < 0)
                {
                    return -1;
                }
                total += c;
            }
        }
        return total;
    }

    // The crossings of a rational Bézier segment (homogeneous poles, s and t) with the ray s = s0, dir·(t − t0) ≥ 0; −1
    // where not proved by the depth
    private int Crossings(double[] p, int n, double s0, double t0, int dir, int depth)
    {
        double m = _margin, tLo = double.PositiveInfinity, tHi = double.NegativeInfinity;
        int changes = 0, last = 0;
        bool ambiguous = false;
        for (int i = 0; i < n; i++)
        {
            double w = p[3 * i + 2], d = p[3 * i] / w - s0, t = dir * (p[3 * i + 1] / w - t0);
            (tLo, tHi) = (Math.Min(tLo, t), Math.Max(tHi, t));
            int sign = d > m ? 1 : d < -m ? -1 : 0;
            if (sign == 0)
            {
                ambiguous = true;
                continue;
            }
            if (last != 0 && sign != last)
            {
                changes++;
            }
            last = sign;
        }
        if (!ambiguous && changes == 0)
        {
            return 0;
        }
        if (tHi < -m)
        {
            return 0;
        }
        if (!ambiguous && changes == 1 && tLo > m)
        {
            return 1;
        }
        if (depth >= MaxDepth || ++_work > MaxWork)
        {
            return -1;
        }
        // Halved at the middle (de Casteljau on the homogeneous poles)
        int deg = n - 1;
        var left = new double[p.Length];
        var right = new double[p.Length];
        var work = (double[])p.Clone();
        for (int k = 0; k < 3; k++)
        {
            left[k] = work[k];
            right[3 * deg + k] = work[3 * deg + k];
        }
        for (int level = 1; level <= deg; level++)
        {
            for (int i = 0; i <= deg - level; i++)
            {
                for (int k = 0; k < 3; k++)
                {
                    work[3 * i + k] = 0.5 * (work[3 * i + k] + work[3 * (i + 1) + k]);
                }
            }
            for (int k = 0; k < 3; k++)
            {
                left[3 * level + k] = work[k];
                right[3 * (deg - level) + k] = work[3 * (deg - level) + k];
            }
        }
        int a = Crossings(left, n, s0, t0, dir, depth + 1);
        if (a < 0)
        {
            return -1;
        }
        int b = Crossings(right, n, s0, t0, dir, depth + 1);
        return b < 0 ? -1 : a + b;
    }

    // The values s0 + k·period (k whole) within [lo, hi]; s0 alone where not periodic and within
    private static IEnumerable<double> Lifts(double s0, double lo, double hi, double period)
    {
        if (!(period > 0))
        {
            if (s0 >= lo && s0 <= hi)
            {
                yield return s0;
            }
            yield break;
        }
        for (double s = s0 + period * Math.Ceiling((lo - s0) / period); s <= hi; s += period)
        {
            yield return s;
        }
    }

    // x moved by whole periods to lie nearest the reference
    private static double Nearest(double x, double reference, double period) =>
        period > 0 ? x - period * Math.Round((x - reference) / period) : x;

    // x moved by whole periods to lie in [reference, reference + period)
    private static double Lift(double x, double reference, double period) =>
        period > 0 ? x - period * Math.Floor((x - reference) / period) : x;
}
