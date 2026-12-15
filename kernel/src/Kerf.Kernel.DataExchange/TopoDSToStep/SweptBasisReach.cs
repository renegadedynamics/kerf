// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Exchange.Step.Export;

/// <summary>
/// Kerf (decision 91151; Swarf's request 67): a face's swept surface (of revolution or of linear extrusion, or an offset of
/// one) as the STEP writer must write it so that it holds the face. A swept surface's basis curve may be a trimmed
/// B-spline or Bézier whose face reaches past the trim (its pcurves run there, and the face is the surface evaluated there,
/// decisions 2683 and 2977), and the writer wrote the basis cut to the trim: the surface read back stopped short of the
/// face's own edges, which the reader then took as lying off it, by 3.57 mm on Swarf's turned bowl (tolerances of 6.78,
/// the loose box 2.98 mm short), unsaid. A Bézier cut so was also put on [0, 1] again, so every pcurve written in the face's
/// parameters pointed at the wrong part of it. Here the basis is written in its own parameter over the trim and the face's
/// reach together: a B-spline cut there (its parameter kept), a Bézier as the B-spline it is, and either carried on exactly
/// past its own knots where the face reaches past them (its end span's polynomial, as evaluating it there gives).
/// </summary>
internal static class SweptBasisReach
{
    /// <summary>
    /// <paramref name="surface"/> (the face's own, unwrapped from a rectangular trim) with its swept basis curve covering the
    /// face; the same instance where it already does, or where the surface isn't a swept surface over a trimmed or
    /// overhung B-spline or Bézier.
    /// </summary>
    internal static Surface Covering(Surface surface, in Face face)
    {
        if (surface is OffsetSurface offset)
        {
            Surface basis = Covering(offset.BasisSurface, face);
            return ReferenceEquals(basis, offset.BasisSurface) ? surface : offset.WithBasisSurface(basis, skipContinuityCheck: true);
        }
        if (surface is not (RevolutionSurface or ExtrusionSurface))
        {
            return surface;
        }
        var swept = (SweptSurface)surface;
        BrepTools.ReachedUVBounds(face, out double u1, out double u2, out double v1, out double v2);
        // Along the basis curve: a surface of revolution's v, an extrusion's u
        (double r1, double r2) = surface is RevolutionSurface ? (v1, v2) : (u1, u2);
        if (Basis(swept.BasisCurve, r1, r2) is not { } covering)
        {
            return surface;
        }
        return surface is RevolutionSurface revolution ? revolution.WithBasisCurve(covering) : ((ExtrusionSurface)surface).WithBasisCurve(covering);
    }

    // The basis curve over its trim and [r1, r2], in its own parameter; null where the written basis already holds it
    private static Curve3D? Basis(Curve3D curve, double r1, double r2)
    {
        if (!double.IsFinite(r1) || !double.IsFinite(r2) || r2 < r1)
        {
            return null;
        }
        Curve3D inner = curve is TrimmedCurve3D t ? t.BasisCurve : curve;
        if (inner is not (BSplineCurve3D or BezierCurve3D) || inner.IsPeriodic)
        {
            return null;
        }
        double t1 = curve.FirstParameter, t2 = curve.LastParameter;
        double first = inner.FirstParameter, last = inner.LastParameter;
        // Over the trim and, beyond it, the face's reach: a reach past the trim by no more than the model's resolution in
        // space is the trim's, nothing past it to hold
        double lo = r1 < t1 && Past(inner, r1, t1) ? r1 : t1, hi = r2 > t2 && Past(inner, r2, t2) ? r2 : t2;
        bool trimmedBezier = inner is BezierCurve3D && (t1 > first || t2 < last);
        if (lo >= t1 && hi <= t2 && !trimmedBezier)
        {
            // Written as before: the trim holds the face, and a B-spline cut to it keeps its parameter
            return null;
        }
        BSplineCurve3D spline = inner as BSplineCurve3D ?? GeomConvert.CurveToBSplineCurve(inner);
        if (lo < first || hi > last)
        {
            if (Continued(spline, Math.Min(lo, first), Math.Max(hi, last)) is not { } continued)
            {
                return null;
            }
            spline = continued;
        }
        return lo > spline.FirstParameter || hi < spline.LastParameter ? spline.Segmented(lo, hi) : spline;
    }

    // Whether the curve at reach (past bound) is further from it at bound than the model's resolution (Precision.Confusion)
    private static bool Past(Curve3D curve, double reach, double bound) =>
        reach != bound && curve.Value(reach).DistanceTo(curve.Value(bound)) > global::Kerf.Engine.Foundation.Precision.Confusion();

    /// <summary>
    /// A clamped, non-periodic B-spline carried on past its knots over [<paramref name="lo"/>, <paramref name="hi"/>]: each
    /// overhanging end's span continued as its own polynomial (the Bézier over the overhang, by blossoming, decision 2683)
    /// and joined at the old end as a knot of multiplicity the degree, so the curve is the same where it was and its
    /// evaluation past it everywhere else, in the same parameter. Null where an end isn't clamped or a continued weight
    /// isn't positive.
    /// </summary>
    internal static BSplineCurve3D? Continued(BSplineCurve3D g, double lo, double hi)
    {
        int p = g.Degree, n = g.ControlPointCount;
        IReadOnlyList<double> flat = g.KnotSequence;
        var knots = new List<double>(g.Knots);
        var mults = new List<int>(g.Multiplicities);
        if (g.IsPeriodic || mults[0] != p + 1 || mults[^1] != p + 1)
        {
            return null;
        }
        var poles = new List<Point3D>(n);
        var weights = new List<double>(n);
        for (int i = 1; i <= n; i++)
        {
            poles.Add(g.Pole(i));
            weights.Add(g.IsRational ? g.Weight(i) : 1);
        }
        var ends = new List<(KnotContinuation.Overhang Part, Point3D[] Poles, double[] Weights)>();
        foreach (KnotContinuation.Overhang part in KnotContinuation.Of(p, flat, n, lo, hi))
        {
            double[,] m = KnotContinuation.Weights(p, flat, part);
            var bp = new Point3D[p + 1];
            var bw = new double[p + 1];
            for (int i = 0; i <= p; i++)
            {
                double x = 0, y = 0, z = 0, w = 0;
                for (int r = 0; r <= p; r++)
                {
                    int k = part.Span - p + r;
                    double c = m[i, r] * weights[k];
                    (x, y, z, w) = (x + c * poles[k].X, y + c * poles[k].Y, z + c * poles[k].Z, w + c);
                }
                if (!(w > 0) || !double.IsFinite(x + y + z + w))
                {
                    return null;
                }
                (bp[i], bw[i]) = (new Point3D(x / w, y / w, z / w), w);
            }
            ends.Add((part, bp, bw));
        }
        double first = g.FirstParameter;
        foreach (var (part, bp, bw) in ends)
        {
            if (part.B <= first)
            {
                // Below the first knot: the Bézier over [lo, first], whose last pole is the curve's first
                poles.InsertRange(0, bp[..p]);
                weights.InsertRange(0, bw[..p]);
                mults[0] = p;
                knots.Insert(0, part.A);
                mults.Insert(0, p + 1);
            }
            else
            {
                poles.AddRange(bp[1..]);
                weights.AddRange(bw[1..]);
                mults[^1] = p;
                knots.Add(part.B);
                mults.Add(p + 1);
            }
        }
        var P = new NCollection_Array1<Point3D>(poles.ToArray(), 0, 1, poles.Count);
        var K = new NCollection_Array1<double>(knots.ToArray(), 0, 1, knots.Count);
        var M = new NCollection_Array1<int>(mults.ToArray(), 0, 1, mults.Count);
        BSplineCurve3D continued = g.IsRational
            ? new BSplineCurve3D(P, new NCollection_Array1<double>(weights.ToArray(), 0, 1, weights.Count), K, M, p)
            : new BSplineCurve3D(P, K, M, p);
        // The joining knots removed: the overhang is the end span's own polynomial, so each comes out exactly (to rounding),
        // leaving the curve as smooth there as it is, never C0 (a C0 knot made the read-back surface C0, which an Offset of
        // the part read back refused, and rewrites piled the knots up: review 1)
        double size = 1;
        foreach (Point3D q in poles)
        {
            size = Math.Max(size, Math.Abs(q.X) + Math.Abs(q.Y) + Math.Abs(q.Z));
        }
        foreach (var (part, _, _) in ends)
        {
            double joint = part.B <= first ? first : g.LastParameter;
            for (int i = 2; i < continued.Knots.Count; i++)
            {
                if (continued.Knots[i - 1] == joint)
                {
                    continued.RemoveKnot(i, 0, 1e-12 * size);
                    break;
                }
            }
        }
        return continued;
    }
}
