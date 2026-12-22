// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// A box that encloses a shape, refined past its loose box only where that is proved (decision 2826): for the size check of
/// an offset, which may refuse a result only where it truly reaches too far, and must never pass one that does.
/// </summary>
/// <remarks>
/// <para>
/// Each face is bounded by its loose box (<c>BRepBndLib::Add</c>, a bound from its surface's poles or its analytic form, as
/// the check always read it), and so is each edge and vertex that isn't on a face. Where a face's loose box reaches past the
/// limit, its tight box is read first: that is points of the face's surface over the rectangle of the face's parameters
/// (sampled, grown by the sampling's allowance), so where it reaches past the limit the surface there does, and the box
/// returned is past it at once. For a face trimmed well inside that rectangle this can refuse a right result: loudly, never
/// a wrong one passed. Otherwise a face on a B-spline surface, a
/// surface of revolution of a B-spline or Bézier meridian, or a plane, or an offset of any of them, is bounded again by
/// control hulls, refined only where they reach past the limit:
/// </para>
/// <list type="bullet">
/// <item>A B-spline face: its surface made non-periodic, cut to the face's parameters and split into its Bézier patches by
/// the kernel's own conversion (GeomConvert's), each patch's corner poles checked against the surface at its knots, so a
/// misread patch keeps the face's loose box. With every weight positive a rational Bézier patch lies in the hull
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
/// a face the kernel bounds by sampling (a surface it has no other bound for) is as it always was. A face with an edge it
/// can't read (decision 2748) is accepted by its surface's kind alone, conservatively, where its loose box encloses it (a
/// ruled surface bounded by its edges, an untrimmed sphere, torus or offset sphere); for any other the box returned reaches
/// past every limit.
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
    public static BoundingBox Enclosing(in Shape shape, in BoundingBox limit) => Enclosing(shape, limit, sampledFirst: true);

    /// <summary>As <see cref="Enclosing(in Shape, in BoundingBox)"/>; without <paramref name="sampledFirst"/> no face is
    /// refused on its sampled points first, so a test can try the refinement alone.</summary>
    internal static BoundingBox Enclosing(in Shape shape, in BoundingBox limit, bool sampledFirst)
    {
        s_lastPieces = 0;
        var box = BoundingBox.Empty;
        foreach (Face face in shape.AllFaces())
        {
            // Kerf (decision 2748): a face with an edge it can't read is accepted by its kind alone, conservatively, only
            // where its loose box is an enclosure (EnclosesUnread), and then by that box alone: its range of parameters is
            // sampled where it is known at all, so no refinement over it is a proof. Any other is unproven, so the box
            // returned reaches past every limit, refusing the result loudly
            if (BrepTools.HasUnreadEdge(face))
            {
                BoundingBox enclosure = face.BoundsOrThrow(optimal: false);
                if (!EnclosesUnread(face) || !Within(enclosure, limit))
                {
                    double far = global::Kerf.Engine.Foundation.Precision.Infinite();
                    return box.Union(enclosure).Union(new BoundingBox(new Point3D(-far, -far, -far), new Point3D(far, far, far)));
                }
                box = box.Union(enclosure);
                continue;
            }
            BoundingBox loose = face.BoundsOrThrow(optimal: false);
            if (Within(loose, limit))
            {
                box = box.Union(loose);
                continue;
            }
            // Points of the face's surface over its parameters' rectangle past the limit: no refinement of that rectangle's
            // patches can bring it within (for a face trimmed well inside it, a loud refusal of what may be right)
            BoundingBox sampled = sampledFirst ? face.BoundsOrThrow(optimal: true) : BoundingBox.Empty;
            if (!sampled.IsEmpty && !Within(sampled, limit))
            {
                return box.Union(loose);
            }
            box = box.Union(Refined(face, limit) ?? loose);
        }
        // The edges not on a face, then the vertices not on an edge, as the loose box counts them
        for (var edges = new Explorer(shape, ShapeKind.Edge, ShapeKind.Face); edges.More(); edges.Next())
        {
            box = box.Union(edges.Current().BoundsOrThrow(optimal: false));
        }
        for (var vertices = new Explorer(shape, ShapeKind.Vertex, ShapeKind.Edge); vertices.More(); vertices.Next())
        {
            box = box.Union(vertices.Current().BoundsOrThrow(optimal: false));
        }
        return box;
    }

    // Whether a face with an edge it can't read has a loose box that encloses it, by its surface's kind (decision 2748): a
    // surface ruled along a parameter over the face (Bounds.EdgesBound, decision 2977),
    // bounded by its edges and the other pcurves'
    // reach; or an untrimmed sphere, torus or offset of an untrimmed sphere, bounded over its whole range. Every other kind is refused: a trimmed surface or a swept trimmed
    // curve is evaluated on past its trim, and a spline continued past its knots is held only as far as a projection found
    private static bool EnclosesUnread(in Face face)
    {
        Surface? surface = Tool.Surface(face);
        if (Kerf.Engine.Measurement.Bounds.EdgesBound(face))
        {
            return true;
        }
        return surface is SphericalSurface or ToroidalSurface || (surface is OffsetSurface { BasisSurface: SphericalSurface });
    }

    /// <summary>Whether <paramref name="box"/> lies inside <paramref name="limit"/>.</summary>
    public static bool Within(in BoundingBox box, in BoundingBox limit) =>
        !box.IsEmpty && !limit.IsEmpty
        && box.Minimum.X >= limit.Minimum.X && box.Minimum.Y >= limit.Minimum.Y && box.Minimum.Z >= limit.Minimum.Z
        && box.Maximum.X <= limit.Maximum.X && box.Maximum.Y <= limit.Maximum.Y && box.Maximum.Z <= limit.Maximum.Z;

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
        // The range the face's pcurves reach, past a spline's knots too (decision 2683)
        BrepTools.ReachedUVBounds(face, out double u1, out double u2, out double v1, out double v2);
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
        finally
        {
            s_lastPieces = work.Pieces;
        }
    }

    // The refinement's state for one face: the limit, the growth every bound gets, and the pieces tried
    private sealed class Work(BoundingBox limit, double grown)
    {
        public BoundingBox Limit { get; } = limit;

        public double Grown { get; } = grown;

        public int Pieces { get; private set; }

        public bool Spent => ++Pieces > MostPieces;
    }

    /// <summary>How many pieces the last face refined on this thread took, for tests and the record of what it costs.</summary>
    [ThreadStatic]
    internal static int s_lastPieces;

    // The bound of a B-spline surface over [u1, u2] × [v1, v2]: its Bézier patches, each halved until its hull lies within the
    // limit; null where a patch fails its check, a weight isn't positive, or the work ran out
    private static BoundingBox? Patches(BSplineSurface spline, double u1, double u2, double v1, double v2, Work work)
    {
        // A periodic direction made non-periodic first, then every direction cut to the face's range, so each patch is read
        // from its own poles whatever the knots (the review of e7bf4b290: kept whole, a periodic direction's patches were
        // read from the wrong poles); the split is the kernel's own, GeomConvert's, which the ray proof uses too
        var copy = (BSplineSurface)spline.Copy();
        double uPeriod = copy.IsUPeriodic ? copy.UPeriod : 0, vPeriod = copy.IsVPeriodic ? copy.VPeriod : 0;
        if (copy.IsUPeriodic)
        {
            copy.SetUNotPeriodic();
        }
        if (copy.IsVPeriodic)
        {
            copy.SetVNotPeriodic();
        }
        copy.ParameterBounds(out double a1, out double a2, out double b1, out double b2);
        if ((uPeriod == 0 && (u1 < a1 || u2 > a2)) || (vPeriod == 0 && (v1 < b1 || v2 > b2)))
        {
            // Past a non-periodic direction's knots the surface is continued (decision 2683): its pieces continued over
            // the range. A periodic direction beside it keeps the loose box, which holds the continuation too
            return uPeriod == 0 && vPeriod == 0 ? Continued(spline, u1, u2, v1, v2, work) : null;
        }
        if (Ranges(u1, u2, a1, a2, uPeriod) is not { } uRanges || Ranges(v1, v2, b1, b2, vPeriod) is not { } vRanges)
        {
            return null;
        }
        var box = BoundingBox.Empty;
        foreach (var (us, ue) in uRanges)
        {
            foreach (var (vs, ve) in vRanges)
            {
                if (!(ue > us) || !(ve > vs))
                {
                    return null;
                }
                var converter = new BSplineSurfaceToBezierSurface(copy, us, ue, vs, ve, Precision.PConfusion());
                int nu = converter.UPatchCount, nv = converter.VPatchCount;
                var uKnots = new NCollection_Array1<double>(1, nu + 1);
                var vKnots = new NCollection_Array1<double>(1, nv + 1);
                converter.UKnots(uKnots);
                converter.VKnots(vKnots);
                for (int i = 1; i <= nu; i++)
                {
                    for (int j = 1; j <= nv; j++)
                    {
                        if (Weighted(converter.Patch(i, j)) is not { } patch
                            || !Corners(patch, spline, uKnots[i], uKnots[i + 1], vKnots[j], vKnots[j + 1]))
                        {
                            return null;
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
            }
        }
        return box;
    }

    // The bound of a B-spline surface over a range past its knots: its Bézier pieces with the end ones continued over the
    // range (ProvedPieces, by blossoming), each cut to the range, checked at its corners and refined as Patches' are
    private static BoundingBox? Continued(BSplineSurface spline, double u1, double u2, double v1, double v2, Work work)
    {
        if (global::Kerf.Engine.Geometry.Bounds.Computation.ProvedPieces.Of(spline, u1, u2, v1, v2) is not { } pieces)
        {
            return null;
        }
        var box = BoundingBox.Empty;
        foreach (var piece in pieces)
        {
            double s0 = Math.Max(u1, piece.U0), s1 = Math.Min(u2, piece.U1), t0 = Math.Max(v1, piece.V0), t1 = Math.Min(v2, piece.V1);
            if (!(s1 > s0) || !(t1 > t0))
            {
                continue;
            }
            double du = piece.U1 - piece.U0, dv = piece.V1 - piece.V0;
            var cut = piece.Patch.RestrictU((s0 - piece.U0) / du, (s1 - piece.U0) / du).RestrictV((t0 - piece.V0) / dv, (t1 - piece.V0) / dv);
            int nu = cut.Nu + 1, nv = cut.Nv + 1;
            var patch = new double[nu, nv, 4];
            for (int a = 0; a < nu; a++)
            {
                for (int b = 0; b < nv; b++)
                {
                    int at = cut.At(a, b);
                    if (!(cut.C[at + 3] > 0))
                    {
                        return null;
                    }
                    for (int c = 0; c < 4; c++)
                    {
                        patch[a, b, c] = cut.C[at + c];
                    }
                }
            }
            if (!Corners(patch, spline, s0, s1, t0, t1) || Patch(patch, 0, work) is not { } bound)
            {
                return null;
            }
            box = box.Union(bound);
            if (!Within(bound, work.Limit))
            {
                return box;
            }
        }
        return box;
    }

    // A Bézier patch's weighted poles [u, v, xyzw]; null where a weight isn't positive (the hull then proves nothing)
    private static double[,,]? Weighted(BezierSurface bezier)
    {
        var poles = bezier.ControlPoints;
        var weights = bezier.IsURational || bezier.IsVRational ? bezier.Weights : default;
        int nu = poles.RowCount, nv = poles.ColumnCount;
        var patch = new double[nu, nv, 4];
        for (int a = 0; a < nu; a++)
        {
            for (int b = 0; b < nv; b++)
            {
                double w = weights.IsEmpty ? 1 : weights[a, b];
                if (!(w > 0))
                {
                    return null;
                }
                Point3D p = poles[a, b];
                (patch[a, b, 0], patch[a, b, 1], patch[a, b, 2], patch[a, b, 3]) = (w * p.X, w * p.Y, w * p.Z, w);
            }
        }
        return patch;
    }

    // Whether the patch's corner poles are the surface at its knots' corners, as a Bézier patch's corners are its corner
    // points: a check that catches any misreading of which poles make which patch, which then keeps the loose box
    private static bool Corners(double[,,] patch, Surface surface, double u1, double u2, double v1, double v2)
    {
        int lu = patch.GetLength(0) - 1, lv = patch.GetLength(1) - 1;
        foreach (var (a, b, u, v) in new[] { (0, 0, u1, v1), (lu, 0, u2, v1), (0, lv, u1, v2), (lu, lv, u2, v2) })
        {
            Point3D at = surface.Evaluate(u, v);
            if (Projected(patch, a, b).DistanceTo(at) > CornerTolerance * Math.Max(1, at.DistanceTo(Point3D.Origin)))
            {
                return false;
            }
        }
        return true;
    }

    // How far a patch's or segment's end pole may be from the surface or curve there, as a fraction of that point's distance
    // from the origin (of 1 nearer than 1): rounding only. Relative to the coordinates' size, not the patch's, because the
    // conversion's rounding grows with the coordinates; a misread patch's corner is out by about the patch's own size
    private const double CornerTolerance = 1e-9;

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

    // A face's range in a direction of the surface, made non-periodic over [first, last], as one range or two: as it is where
    // it lies within that, the whole where it spans a period, moved by whole periods where that brings it within, and where
    // it still crosses the seam its two parts either side, [from, last] and [first, to − period] once moved (K-40: [7.5, 8.5]
    // on [0, 8] is [7.5, 8] and [0, 0.5], which hold exactly its points; OCCT's whole period would hold them too, but bounds
    // the whole ring, never within a limit about the face); null for a non-periodic range past [first, last], by any amount
    private static List<(double, double)>? Ranges(double from, double to, double first, double last, double period)
    {
        double slack = 1e-9 * (Math.Abs(first) + Math.Abs(last) + 1);
        if (!(period > 0))
        {
            // A non-periodic range past the knots is continued by the caller (decision 2683), never clamped here
            return from >= first && to <= last ? [(from, to)] : null;
        }
        if (from >= first - slack && to <= last + slack)
        {
            return [(Math.Max(from, first), Math.Min(to, last))];
        }
        if (period > 0 && to - from >= period - slack)
        {
            return [(first, last)];
        }
        if (period > 0)
        {
            double shift = Math.Floor((from - first + slack) / period) * period;
            (double a, double b) = (from - shift, to - shift);
            if (a >= first - slack && b <= last + slack)
            {
                return [(Math.Max(a, first), Math.Min(b, last))];
            }
            // Across the seam: a lies in [first, last) and b past last by less than a period
            var parts = new List<(double, double)>(2);
            if (last - a > slack)
            {
                parts.Add((Math.Max(a, first), last));
            }
            if (b - period - first > slack)
            {
                parts.Add((first, Math.Min(b - period, last)));
            }
            return parts.Count > 0 ? parts : null;
        }
        return null;
    }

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
            copy = new BSplineCurve3D([.. bezier.ControlPoints], [0, 1], [n, n], bezier.Degree, weights: bezier.IsRational ? [.. bezier.Weights] : []);
        }
        else
        {
            return null;
        }
        var original = (BSplineCurve3D)copy.Copy();
        double from = first, to = last;
        if (!(to > from))
        {
            return null;
        }
        if (!copy.IsPeriodic && (from < copy.FirstParameter || to > copy.LastParameter))
        {
            // Past its knots the curve is continued (decision 2683), where it was clamped by any amount, leaving out
            // part of the edge or meridian: its pieces continued over the range, each cut to it
            return ContinuedSegments(original, from, to);
        }
        // Cut to the range (a periodic curve's taken as it is, past its period too) and made non-periodic, then split by the
        // kernel's own conversion, GeomConvert's
        copy.Segment(from, to);
        if (copy.IsPeriodic)
        {
            copy.SetNotPeriodic();
        }
        var converter = new BSplineCurveToBezierCurve(copy);
        int count = converter.ArcCount;
        var knots = new NCollection_Array1<double>(1, count + 1);
        converter.Knots(knots);
        var segments = new List<double[][]>();
        for (int i = 1; i <= count; i++)
        {
            BezierCurve3D arc = converter.Arc(i);
            var poles = arc.ControlPoints;
            var weights = arc.Weights;
            var polygon = new double[poles.Count][];
            for (int a = 0; a < poles.Count; a++)
            {
                double w = arc.IsRational ? weights[a] : 1;
                if (!(w > 0))
                {
                    return null;
                }
                Point3D p = poles[a];
                polygon[a] = [w * p.X, w * p.Y, w * p.Z, w];
            }
            // Its end poles the curve at its knots, as a Bézier's ends are its end points
            foreach (var (a, u) in new[] { (0, knots[i]), (poles.Count - 1, knots[i + 1]) })
            {
                Point3D at = original.Evaluate(u);
                if (Point(polygon[a]).DistanceTo(at) > CornerTolerance * Math.Max(1, at.DistanceTo(Point3D.Origin)))
                {
                    return null;
                }
            }
            segments.Add(polygon);
        }
        return segments;
    }

    // A non-periodic B-spline's Bézier segments over a range past its knots, the end ones continued by blossoming, each
    // checked at its ends; null where a weight isn't positive or an end isn't the curve's
    private static List<double[][]>? ContinuedSegments(BSplineCurve3D curve, double from, double to)
    {
        if (global::Kerf.Engine.Geometry.Bounds.Computation.ProvedPieces.Of(curve, from, to) is not { } pieces)
        {
            return null;
        }
        var segments = new List<double[][]>();
        foreach (var piece in pieces)
        {
            double a = Math.Max(from, piece.U0), b = Math.Min(to, piece.U1);
            if (!(b > a))
            {
                continue;
            }
            double width = piece.U1 - piece.U0;
            var cut = piece.Patch.RestrictU((a - piece.U0) / width, (b - piece.U0) / width);
            var polygon = new double[cut.Nu + 1][];
            for (int i = 0; i <= cut.Nu; i++)
            {
                int at = cut.At(i, 0);
                if (!(cut.C[at + 3] > 0))
                {
                    return null;
                }
                polygon[i] = [cut.C[at], cut.C[at + 1], cut.C[at + 2], cut.C[at + 3]];
            }
            foreach (var (i, u) in new[] { (0, a), (cut.Nu, b) })
            {
                Point3D on = curve.Evaluate(u);
                if (Point(polygon[i]).DistanceTo(on) > CornerTolerance * Math.Max(1, on.DistanceTo(Point3D.Origin)))
                {
                    return null;
                }
            }
            segments.Add(polygon);
        }
        return segments.Count > 0 ? segments : null;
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
        Point3D origin = axis.Origin;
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
            BoundingBox edgeBox = Segments(curve, first, last) is null ? edge.BoundsOrThrow(optimal: false)
                : Curve(curve, first, last, PolygonBox, work) is { } refined ? refined : edge.BoundsOrThrow(optimal: false);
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
