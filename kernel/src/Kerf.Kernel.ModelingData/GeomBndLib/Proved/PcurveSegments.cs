// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// A 2D Bézier segment of a pcurve, homogeneous (x·w, y·w, w), with the box of its poles grown by <see cref="Grow"/>: the
/// curve lies in that box. <see cref="ObstacleOnly"/> marks a segment of an offset's basis, grown by the offset, whose hull
/// holds the curve but whose crossings can't be counted.
/// </summary>
internal sealed record UvSegment(BernsteinPatch Poles, double Grow, bool ObstacleOnly, double UMin, double VMin, double UMax, double VMax);

/// <summary>
/// Pcurves as 2D Bézier segments, for the trim oracle of the proved boxes (K-40b): B-spline and Bézier pcurves split by
/// blossoming, lines as one segment, conics converted exactly (Geom2dConvert's rational arcs), and an offset of a B-spline
/// or Bézier as its basis's segments grown by the offset (E). Null for any other kind, or where a segment's ends aren't
/// the curve's to rounding, or a weight isn't positive: the face then goes to the flagged path.
/// </summary>
internal static class PcurveSegments
{
    /// <summary>The segments of <paramref name="curve"/> over [<paramref name="first"/>, <paramref name="last"/>], or null.</summary>
    public static List<UvSegment>? Of(Curve2D curve, double first, double last)
    {
        if (!(last > first) || !double.IsFinite(first + last))
        {
            return null;
        }
        while (curve is TrimmedCurve2D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        if (curve is OffsetCurve2D offset)
        {
            Curve2D basis = offset.BasisCurve;
            while (basis is TrimmedCurve2D t)
            {
                basis = t.BasisCurve;
            }
            if (basis is not (BSplineCurve2D or BezierCurve2D))
            {
                return null;
            }
            var inner = Of(basis, first, last);
            double grow = Math.Abs(offset.Offset);
            return inner?.Select(s => Box(s.Poles, grow, obstacleOnly: true)).ToList();
        }
        try
        {
            List<CurvePiece>? pieces = curve switch
            {
                BSplineCurve2D spline => Pieces(spline, first, last),
                BezierCurve2D bezier when first < 0 || last > 1 => Continued(ProvedPieces.Of(bezier, first, last), first, last),
                BezierCurve2D bezier => BezierPieces.Of(bezier) is { } one
                    ? [new CurvePiece(first, last, one[0].Patch.RestrictU(first, last))]
                    : null,
                LineCurve2D line => [Line(line.Value(first), line.Value(last), first, last)],
                CircleCurve2D or EllipseCurve2D or HyperbolaCurve2D or ParabolaCurve2D =>
                    BezierPieces.Of(Geom2dConvert2D.CurveToBSplineCurve(new TrimmedCurve2D(curve, first, last))),
                _ => null,
            };
            if (pieces is null || pieces.Count == 0)
            {
                return null;
            }
            // The segments' ends are the curve's ends, to rounding
            if (!Near(Projected(pieces[0].Patch, 0), curve.Value(first))
                || !Near(Projected(pieces[^1].Patch, pieces[^1].Patch.Nu), curve.Value(last)))
            {
                return null;
            }
            var segments = new List<UvSegment>(pieces.Count);
            foreach (CurvePiece piece in pieces)
            {
                for (int at = 2; at < piece.Patch.C.Length; at += 3)
                {
                    if (!(piece.Patch.C[at] > 0))
                    {
                        return null;
                    }
                }
                segments.Add(Box(piece.Patch, 0, obstacleOnly: false));
            }
            return segments;
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return null;
        }
    }

    private static List<CurvePiece>? Pieces(BSplineCurve2D spline, double first, double last)
    {
        if (spline.HasEvalRepresentation)
        {
            return null;
        }
        // Past its knots the pcurve is continued (decision 12501): its end pieces blossomed over the range, whatever the
        // overhang, where it was refused past the parametric tolerance and clamped within it, leaving the sliver out
        if (!spline.IsPeriodic && (first < spline.FirstParameter || last > spline.LastParameter))
        {
            return Continued(ProvedPieces.Of(spline, first, last), first, last);
        }
        BSplineCurve2D part = spline.Segmented(first, last);
        return BezierPieces.Of(part);
    }

    // The pieces over [first, last] of a curve's pieces continued over it: each cut to the range
    private static List<CurvePiece>? Continued(List<ProvedPiece>? pieces, double first, double last)
    {
        if (pieces is null)
        {
            return null;
        }
        var cut = new List<CurvePiece>(pieces.Count);
        foreach (ProvedPiece piece in pieces)
        {
            double a = Math.Max(first, piece.U0), b = Math.Min(last, piece.U1);
            if (b > a)
            {
                double w = piece.U1 - piece.U0;
                cut.Add(new CurvePiece(a, b, piece.Patch.RestrictU((a - piece.U0) / w, (b - piece.U0) / w)));
            }
        }
        return cut;
    }

    private static CurvePiece Line(Point2D a, Point2D b, double first, double last) =>
        new(first, last, new BernsteinPatch(1, 0, 3, [a.X, a.Y, 1, b.X, b.Y, 1]));

    /// <summary>The segment with the box of its projected poles grown by <paramref name="grow"/>.</summary>
    internal static UvSegment Box(BernsteinPatch poles, double grow, bool obstacleOnly)
    {
        double u0 = double.PositiveInfinity, v0 = double.PositiveInfinity, u1 = double.NegativeInfinity, v1 = double.NegativeInfinity;
        for (int at = 0; at < poles.C.Length; at += 3)
        {
            double w = poles.C[at + 2], u = poles.C[at] / w, v = poles.C[at + 1] / w;
            (u0, u1, v0, v1) = (Math.Min(u0, u), Math.Max(u1, u), Math.Min(v0, v), Math.Max(v1, v));
        }
        return new UvSegment(poles, grow, obstacleOnly, u0 - grow, v0 - grow, u1 + grow, v1 + grow);
    }

    private static Point2D Projected(BernsteinPatch poles, int i)
    {
        int at = poles.At(i, 0);
        double w = poles.C[at + 2];
        return new Point2D(poles.C[at] / w, poles.C[at + 1] / w);
    }

    // A check on the conversion, 1e-9 of the point's size: a misread segment is out by about its own size; not a bound
    private static bool Near(Point2D a, Point2D b) =>
        a.DistanceTo(b) <= 1e-9 * Math.Max(1, Math.Sqrt(b.X * b.X + b.Y * b.Y));
}

/// <summary>
/// A bounding-volume hierarchy over the boxes of a face's pcurve segments (K-40b): which segments' boxes meet a rectangle
/// of parameters, without trying every one, for faces of many edges. Built once; read only after.
/// </summary>
internal sealed class SegmentIndex
{
    private readonly int[] _order;
    private readonly Node[] _nodes;
    private readonly IReadOnlyList<UvSegment> _segments;
    private int _count;

    private readonly record struct Node(double U0, double V0, double U1, double V1, int Left, int Right, int First, int Count);

    // A leaf holds at most this many segments
    private const int Leaf = 4;

    public SegmentIndex(IReadOnlyList<UvSegment> segments)
    {
        _segments = segments;
        _order = [.. Enumerable.Range(0, segments.Count)];
        _nodes = new Node[Math.Max(1, 2 * segments.Count)];
        if (segments.Count > 0)
        {
            Build(0, segments.Count);
        }
    }

    /// <summary>How many nodes the hierarchy has.</summary>
    public int NodeCount => _count;

    /// <summary>Adds to <paramref name="into"/> the indices of the segments whose boxes meet [u0, u1] × [v0, v1].</summary>
    public void Query(double u0, double u1, double v0, double v1, List<int> into)
    {
        if (_count == 0)
        {
            return;
        }
        Span<int> stack = stackalloc int[64];
        int top = 0;
        stack[top++] = 0;
        while (top > 0)
        {
            Node n = _nodes[stack[--top]];
            if (n.U0 > u1 || n.U1 < u0 || n.V0 > v1 || n.V1 < v0)
            {
                continue;
            }
            if (n.Count > 0)
            {
                for (int i = n.First; i < n.First + n.Count; i++)
                {
                    UvSegment s = _segments[_order[i]];
                    if (!(s.UMin > u1 || s.UMax < u0 || s.VMin > v1 || s.VMax < v0))
                    {
                        into.Add(_order[i]);
                    }
                }
                continue;
            }
            if (top + 2 > stack.Length)
            {
                // Deeper than any balanced tree of this size needs; fall back to trying every segment
                into.Clear();
                for (int i = 0; i < _segments.Count; i++)
                {
                    UvSegment s = _segments[i];
                    if (!(s.UMin > u1 || s.UMax < u0 || s.VMin > v1 || s.VMax < v0))
                    {
                        into.Add(i);
                    }
                }
                return;
            }
            stack[top++] = n.Left;
            stack[top++] = n.Right;
        }
    }

    // Builds the node for _order[first .. first + count), splitting at the median of the boxes' centres along the longer side
    private int Build(int first, int count)
    {
        double u0 = double.PositiveInfinity, v0 = double.PositiveInfinity, u1 = double.NegativeInfinity, v1 = double.NegativeInfinity;
        for (int i = first; i < first + count; i++)
        {
            UvSegment s = _segments[_order[i]];
            (u0, v0, u1, v1) = (Math.Min(u0, s.UMin), Math.Min(v0, s.VMin), Math.Max(u1, s.UMax), Math.Max(v1, s.VMax));
        }
        int index = _count++;
        if (count <= Leaf)
        {
            _nodes[index] = new Node(u0, v0, u1, v1, -1, -1, first, count);
            return index;
        }
        bool alongU = u1 - u0 >= v1 - v0;
        Array.Sort(_order, first, count, Comparer<int>.Create((a, b) =>
        {
            UvSegment sa = _segments[a], sb = _segments[b];
            double ca = alongU ? sa.UMin + sa.UMax : sa.VMin + sa.VMax, cb = alongU ? sb.UMin + sb.UMax : sb.VMin + sb.VMax;
            return ca.CompareTo(cb);
        }));
        int half = count / 2;
        int left = Build(first, half);
        int right = Build(first + half, count - half);
        _nodes[index] = new Node(u0, v0, u1, v1, left, right, 0, 0);
        return index;
    }
}
