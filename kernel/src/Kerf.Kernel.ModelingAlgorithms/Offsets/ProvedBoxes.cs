// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// A box that encloses a shape, refined past its loose box only where that is proved (decision 12101): for the size check of
/// an offset, which may refuse a result only where it truly reaches too far, and must never pass one that does.
/// </summary>
/// <remarks>
/// <para>
/// Each face is bounded by its loose box (<c>BRepBndLib::Add</c>, a bound from its surface's poles or its analytic form, as
/// the check always read it), and so is each edge and vertex that isn't on a face. Where a face's loose box reaches past the
/// limit, its tight box is read first: that is points of the face (sampled, grown by the sampling's allowance), so where it
/// reaches past the limit the face does, and the box returned is past it at once. Otherwise a face on a B-spline surface, a
/// surface of revolution of a B-spline or Bézier meridian, or a plane, or an offset of any of them, is bounded again by
/// control hulls, refined only where they reach past the limit:
/// </para>
/// <list type="bullet">
/// <item>A B-spline face: its surface cut to the face's parameters, made non-periodic, and split into its Bézier patches by
/// raising every inner knot to the degree, all at once. With every weight positive a rational Bézier patch lies in the hull
/// of its poles, so each patch whose hull lies within the limit is done; one that doesn't is halved by de Casteljau's
/// construction (on the weighted poles, so exactly) across its longer direction, its halves tried alike.</item>
/// <item>A face of revolution: its meridian split into Bézier segments alike, each bounded by the cylinder about the axis
/// whose radius is its furthest pole from the axis (the distance from a line is convex), between its poles' least and
/// greatest heights along it: the box of the two end circles.</item>
/// <item>A planar face: the hulls of its edges' curves, split alike (a region of a plane lies in the hull of its
/// boundary). Grown by any offset of its surface too, which its edges, lying on the face, don't need: conservative.</item>
/// </list>
/// <para>
/// An offset surface's points lie within its offset of its basis's, so the basis's bound is grown by it; every bound by the
/// largest tolerance of the face, its edges and vertices. A piece halved <see cref="Deepest"/> times stops with its hull's
/// box; a face whose pieces pass <see cref="MostPieces"/> keeps its loose box, which refuses as the check always did. The
/// box is an enclosure as far as the loose boxes are: those of B-spline and Bézier faces, analytic surfaces and planes are;
/// a face the kernel bounds by sampling (a surface it has no other bound for) is as it always was.
/// </para>
/// </remarks>
internal static class ProvedBoxes
{
    // The most halvings of one piece, and the most pieces tried for one face
    private const int Deepest = 12;
    private const int MostPieces = 4096;

    /// <summary>
    /// A box enclosing <paramref name="shape"/>: its faces', each refined where it reaches past <paramref name="limit"/>, and
    /// its free edges' and vertices'; or, where a face's own points or a piece's bound at its deepest reach past the limit, a
    /// box that reaches past it too, returned at once (it need not hold the rest). So the box lies within the limit only
    /// where an enclosure does.
    /// </summary>
    public static BoundingBox Enclosing(in Shape shape, in BoundingBox limit)
    {
        var box = BoundingBox.Empty;
        foreach (Face face in shape.AllFaces())
        {
            BoundingBox loose = face.BoundingBox();
            if (Within(loose, limit))
            {
                box = box.Union(loose);
                continue;
            }
            // Points of the face past the limit: no refinement can bring it within
            BoundingBox sampled = face.BoundingBox(optimal: true);
            if (!sampled.IsEmpty && !Within(sampled, limit))
            {
                return box.Union(loose);
            }
            box = box.Union(Refined(face, limit) ?? loose);
        }
        // The edges not on a face, then the vertices not on an edge, as the loose box counts them
        for (var edges = new Explorer(shape, ShapeType.Edge, ShapeType.Face); edges.More(); edges.Next())
        {
            box = box.Union(edges.Current().BoundingBox());
        }
        for (var vertices = new Explorer(shape, ShapeType.Vertex, ShapeType.Edge); vertices.More(); vertices.Next())
        {
            box = box.Union(vertices.Current().BoundingBox());
        }
        return box;
    }

    /// <summary>Whether <paramref name="box"/> lies inside <paramref name="limit"/>.</summary>
    public static bool Within(in BoundingBox box, in BoundingBox limit) =>
        !box.IsEmpty && !limit.IsEmpty
        && box.Min.X >= limit.Min.X && box.Min.Y >= limit.Min.Y && box.Min.Z >= limit.Min.Z
        && box.Max.X <= limit.Max.X && box.Max.Y <= limit.Max.Y && box.Max.Z <= limit.Max.Z;

    // The face's refined bound; null where the face isn't of a kind bounded here or the work ran out
    private static BoundingBox? Refined(in Face face, in BoundingBox limit)
    {
        Surface? surface = Tool.Surface(face);
        double grown = 0;
        while (true)
        {
            if (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }
            else if (surface is OffsetSurface offset)
            {
                grown += Math.Abs(offset.Offset);
                surface = offset.BasisSurface;
            }
            else
            {
                break;
            }
        }
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        if (!(u2 > u1) || !(v2 > v1) || !double.IsFinite(u1 + u2 + v1 + v2))
        {
            return null;
        }
        var work = new Work(limit, grown + Tolerance(face));
        try
        {
            return surface switch
            {
                BSplineSurface spline => Patches(spline, u1, u2, v1, v2, work),
                RevolutionSurface turned => Turned(turned, v1, v2, work),
                PlaneSurface => Bounded(face, work),
                _ => null,
            };
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return null;
        }
    }

    // The refinement's state for one face: the limit, the growth every bound gets, and the pieces tried
    private sealed class Work(BoundingBox limit, double grown)
    {
        private int _pieces;

        public BoundingBox Limit { get; } = limit;

        public double Grown { get; } = grown;

        public bool Spent => ++_pieces > MostPieces;
    }

    // The bound of a B-spline surface over [u1, u2] × [v1, v2]: its Bézier patches, each halved until its hull lies within the
    // limit; null where a weight isn't positive or the work ran out
    private static BoundingBox? Patches(BSplineSurface spline, double u1, double u2, double v1, double v2, Work work)
    {
        var copy = (BSplineSurface)spline.Copy();
        copy.ParameterBounds(out double a1, out double a2, out double b1, out double b2);
        // A face spanning a periodic direction whole (a turned face's circles) keeps the surface's own range there: segmenting
        // a whole period fails
        (u1, u2) = Range(u1, u2, a1, a2, copy.IsUPeriodic);
        (v1, v2) = Range(v1, v2, b1, b2, copy.IsVPeriodic);
        copy.CheckAndSegment(u1, u2, v1, v2);
        if (copy.IsUPeriodic)
        {
            copy.SetUNotPeriodic();
        }
        if (copy.IsVPeriodic)
        {
            copy.SetVNotPeriodic();
        }
        // Every inner knot raised to the degree at once: the poles fall into Bézier patches sharing their edges
        Raise(copy, inU: true);
        Raise(copy, inU: false);
        int du = copy.UDegree, dv = copy.VDegree;
        var poles = copy.Poles;
        var weights = copy.Weights;
        int nu = copy.UPoleCount, nv = copy.VPoleCount;
        var box = BoundingBox.Empty;
        for (int i = 0; i + du < nu; i += du)
        {
            for (int j = 0; j + dv < nv; j += dv)
            {
                var patch = new double[du + 1, dv + 1, 4];
                for (int a = 0; a <= du; a++)
                {
                    for (int b = 0; b <= dv; b++)
                    {
                        double w = weights.IsEmpty ? 1 : weights[i + a, j + b];
                        if (!(w > 0))
                        {
                            return null;
                        }
                        Point3D p = poles[i + a, j + b];
                        patch[a, b, 0] = w * p.X;
                        patch[a, b, 1] = w * p.Y;
                        patch[a, b, 2] = w * p.Z;
                        patch[a, b, 3] = w;
                    }
                }
                if (Patch(patch, 0, work) is not { } bound)
                {
                    return null;
                }
                box = box.Union(bound);
                if (!Within(bound, work.Limit))
                {
                    // Past the limit at the deepest: the face's bound is outside, whatever the rest
                    return box;
                }
            }
        }
        return box;
    }

    private static void Raise(BSplineSurface surface, bool inU)
    {
        var knots = inU ? surface.UKnots : surface.VKnots;
        var mults = inU ? surface.UMultiplicities : surface.VMultiplicities;
        int degree = inU ? surface.UDegree : surface.VDegree;
        if (Inner(knots, mults, degree) is not var (k, m))
        {
            return;
        }
        if (inU)
        {
            surface.InsertUKnots(k, m, 0.0, add: false);
        }
        else
        {
            surface.InsertVKnots(k, m, 0.0, add: false);
        }
    }

    // The inner knots below the degree, each to be raised to it; null where none is
    private static (NCollection_Array1<double>, NCollection_Array1<int>)? Inner(IReadOnlyList<double> knots, IReadOnlyList<int> mults, int degree)
    {
        var raise = new List<double>();
        for (int i = 1; i + 1 < knots.Count; i++)
        {
            if (mults[i] < degree)
            {
                raise.Add(knots[i]);
            }
        }
        if (raise.Count == 0)
        {
            return null;
        }
        var k = new NCollection_Array1<double>(1, raise.Count);
        var m = new NCollection_Array1<int>(1, raise.Count);
        for (int i = 0; i < raise.Count; i++)
        {
            k[i + 1] = raise[i];
            m[i + 1] = degree;
        }
        return (k, m);
    }

    // A rational Bézier patch's bound (weighted poles [u, v, xyzw]): its hull's box grown, or its halves' where that reaches
    // past the limit, until it doesn't or it is as deep as allowed (its hull's box then); null where the work ran out
    private static BoundingBox? Patch(double[,,] patch, int depth, Work work)
    {
        if (work.Spent)
        {
            return null;
        }
        BoundingBox hull = HullOf(patch).Enlarged(work.Grown);
        if (Within(hull, work.Limit) || depth >= Deepest)
        {
            return hull;
        }
        var (first, second) = Halve(patch, acrossU: Length(patch, alongU: true) >= Length(patch, alongU: false));
        if (Patch(first, depth + 1, work) is not { } a)
        {
            return null;
        }
        if (!Within(a, work.Limit))
        {
            return a;
        }
        return Patch(second, depth + 1, work) is { } b ? a.Union(b) : null;
    }

    private static Point3D Projected(double[,,] patch, int a, int b) =>
        new(patch[a, b, 0] / patch[a, b, 3], patch[a, b, 1] / patch[a, b, 3], patch[a, b, 2] / patch[a, b, 3]);

    private static BoundingBox HullOf(double[,,] patch)
    {
        int nu = patch.GetLength(0), nv = patch.GetLength(1);
        var points = new Point3D[nu * nv];
        for (int a = 0; a < nu; a++)
        {
            for (int b = 0; b < nv; b++)
            {
                points[a * nv + b] = Projected(patch, a, b);
            }
        }
        return BoundingBox.Of(points);
    }

    // The control net's length along one direction, summed over its rows that way
    private static double Length(double[,,] patch, bool alongU)
    {
        int nu = patch.GetLength(0), nv = patch.GetLength(1);
        double sum = 0;
        for (int a = 0; a < nu; a++)
        {
            for (int b = 0; b < nv; b++)
            {
                if (alongU && a + 1 < nu)
                {
                    sum += Projected(patch, a, b).DistanceTo(Projected(patch, a + 1, b));
                }
                else if (!alongU && b + 1 < nv)
                {
                    sum += Projected(patch, a, b).DistanceTo(Projected(patch, a, b + 1));
                }
            }
        }
        return sum;
    }

    // The patch halved at the middle of one direction by de Casteljau's construction on each of its rows that way
    private static (double[,,], double[,,]) Halve(double[,,] patch, bool acrossU)
    {
        int nu = patch.GetLength(0), nv = patch.GetLength(1);
        var first = new double[nu, nv, 4];
        var second = new double[nu, nv, 4];
        int rows = acrossU ? nv : nu, n = acrossU ? nu : nv;
        var row = new double[n][];
        for (int r = 0; r < rows; r++)
        {
            for (int s = 0; s < n; s++)
            {
                row[s] = new double[4];
                for (int c = 0; c < 4; c++)
                {
                    row[s][c] = acrossU ? patch[s, r, c] : patch[r, s, c];
                }
            }
            var (left, right) = Casteljau(row);
            for (int s = 0; s < n; s++)
            {
                for (int c = 0; c < 4; c++)
                {
                    if (acrossU)
                    {
                        first[s, r, c] = left[s][c];
                        second[s, r, c] = right[s][c];
                    }
                    else
                    {
                        first[r, s, c] = left[s][c];
                        second[r, s, c] = right[s][c];
                    }
                }
            }
        }
        return (first, second);
    }

    // A Bézier polygon of weighted points halved at its middle
    private static (double[][], double[][]) Casteljau(double[][] polygon)
    {
        int n = polygon.Length;
        var work = polygon.Select(p => (double[])p.Clone()).ToArray();
        var left = new double[n][];
        var right = new double[n][];
        for (int level = 0; level < n; level++)
        {
            left[level] = (double[])work[0].Clone();
            right[n - 1 - level] = (double[])work[n - 1 - level].Clone();
            for (int s = 0; s + 1 < n - level; s++)
            {
                for (int c = 0; c < 4; c++)
                {
                    work[s][c] = 0.5 * (work[s][c] + work[s + 1][c]);
                }
            }
        }
        return (left, right);
    }

    private static (double, double) Range(double from, double to, double first, double last, bool periodic) =>
        periodic && to - from >= last - first - 1e-9 ? (first, last) : periodic ? (from, to) : (Math.Max(from, first), Math.Min(to, last));

    /// <summary>
    /// The Bézier segments of a B-spline or Bézier curve over [<paramref name="first"/>, <paramref name="last"/>], as weighted
    /// polygons (x·w, y·w, z·w, w): a periodic curve's range is taken as it is, past its period too, never clamped; null for
    /// any other curve, an empty range, or a weight that isn't positive.
    /// </summary>
    internal static List<double[][]>? Segments(Curve3D curve, double first, double last)
    {
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        BSplineCurve3D copy;
        if (curve is BSplineCurve3D spline)
        {
            copy = (BSplineCurve3D)spline.Copy();
        }
        else if (curve is BezierCurve3D bezier)
        {
            // A Bézier is the B-spline of one span on [0, 1] with its poles
            int n = bezier.Degree + 1;
            copy = new BSplineCurve3D([.. bezier.Poles], [0, 1], [n, n], bezier.Degree, weights: bezier.IsRational ? [.. bezier.Weights] : []);
        }
        else
        {
            return null;
        }
        double from = first, to = last;
        if (!copy.IsPeriodic)
        {
            from = Math.Max(first, copy.FirstParameter);
            to = Math.Min(last, copy.LastParameter);
        }
        if (!(to > from))
        {
            return null;
        }
        copy.Segment(from, to);
        if (copy.IsPeriodic)
        {
            copy.SetNotPeriodic();
        }
        int degree = copy.Degree;
        if (Inner(copy.Knots, copy.Multiplicities, degree) is var (k, m))
        {
            copy.InsertKnots(k, m, 0.0, add: false);
        }
        var poles = copy.Poles;
        var weights = copy.Weights;
        var segments = new List<double[][]>();
        for (int i = 0; i + degree < poles.Count; i += degree)
        {
            var polygon = new double[degree + 1][];
            for (int a = 0; a <= degree; a++)
            {
                double w = weights.Count == 0 ? 1 : weights[i + a];
                if (!(w > 0))
                {
                    return null;
                }
                Point3D p = poles[i + a];
                polygon[a] = [w * p.X, w * p.Y, w * p.Z, w];
            }
            segments.Add(polygon);
        }
        return segments;
    }

    private static Point3D Point(double[] weighted) => new(weighted[0] / weighted[3], weighted[1] / weighted[3], weighted[2] / weighted[3]);

    /// <summary>The box of a weighted polygon's points.</summary>
    internal static BoundingBox PolygonBox(double[][] polygon) => BoundingBox.Of([.. polygon.Select(Point)]);

    // A curve's bound: its Bézier segments, each halved until its bound (by `bound`) lies within the limit; null where the
    // curve isn't one bounded here or the work ran out
    private static BoundingBox? Curve(Curve3D curve, double first, double last, Func<double[][], BoundingBox> bound, Work work)
    {
        if (Segments(curve, first, last) is not { } segments)
        {
            return null;
        }
        var box = BoundingBox.Empty;
        foreach (var segment in segments)
        {
            if (Segment(segment, 0, bound, work) is not { } b)
            {
                return null;
            }
            box = box.Union(b);
            if (!Within(b, work.Limit))
            {
                return box;
            }
        }
        return box;
    }

    private static BoundingBox? Segment(double[][] polygon, int depth, Func<double[][], BoundingBox> bound, Work work)
    {
        if (work.Spent)
        {
            return null;
        }
        BoundingBox box = bound(polygon).Enlarged(work.Grown);
        if (Within(box, work.Limit) || depth >= Deepest)
        {
            return box;
        }
        var (left, right) = Casteljau(polygon);
        if (Segment(left, depth + 1, bound, work) is not { } a)
        {
            return null;
        }
        if (!Within(a, work.Limit))
        {
            return a;
        }
        return Segment(right, depth + 1, bound, work) is { } b ? a.Union(b) : null;
    }

    // A surface of revolution: each Bézier segment of its meridian over [v1, v2] bounded by the cylinder about the axis through
    // its furthest pole between its poles' heights, whose box is that of its two end circles (a circle of radius R square to
    // the unit d spans R·√(1 − dᵢ²) either side of its centre along each axis i)
    private static BoundingBox? Turned(RevolutionSurface surface, double v1, double v2, Work work)
    {
        Axis3D axis = surface.Axis;
        Vector3D d = new(axis.Direction);
        Point3D origin = axis.Location;
        BoundingBox Cylinder(double[][] polygon)
        {
            double low = double.PositiveInfinity, high = double.NegativeInfinity, far = 0;
            foreach (var weighted in polygon)
            {
                Vector3D v = Point(weighted) - origin;
                double along = v.Dot(d);
                low = Math.Min(low, along);
                high = Math.Max(high, along);
                far = Math.Max(far, (v - along * d).Magnitude);
            }
            var spread = new Vector3D(far * Math.Sqrt(Math.Max(0, 1 - d.X * d.X)), far * Math.Sqrt(Math.Max(0, 1 - d.Y * d.Y)),
                                      far * Math.Sqrt(Math.Max(0, 1 - d.Z * d.Z)));
            Point3D a = origin.Translated(low * d), b = origin.Translated(high * d);
            return BoundingBox.Of(a.Translated(-1.0 * spread), a.Translated(spread), b.Translated(-1.0 * spread), b.Translated(spread));
        }
        return Curve(surface.BasisCurve, v1, v2, Cylinder, work);
    }

    // A planar face by its edges: a region of a plane lies in the hull of its boundary; an edge whose curve isn't a B-spline
    // or a Bézier by its loose box
    private static BoundingBox? Bounded(in Face face, Work work)
    {
        var box = BoundingBox.Empty;
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            Curve3D? curve = Tool.Curve(edge, out double first, out double last);
            if (curve is null)
            {
                return null;
            }
            BoundingBox edgeBox = Segments(curve, first, last) is null ? edge.BoundingBox()
                : Curve(curve, first, last, PolygonBox, work) is { } refined ? refined : edge.BoundingBox();
            box = box.Union(edgeBox);
            if (!Within(box, work.Limit))
            {
                return box;
            }
        }
        return box.IsEmpty ? null : box;
    }

    // The largest tolerance of the face, its edges and its vertices: each lies within its own of the surface
    private static double Tolerance(in Face face)
    {
        double most = Tool.Tolerance(face);
        foreach (Edge edge in face.AllEdges())
        {
            most = Math.Max(most, Tool.Tolerance(edge));
        }
        foreach (Vertex vertex in face.AllVertices())
        {
            most = Math.Max(most, Tool.Tolerance(vertex));
        }
        return most;
    }
}
