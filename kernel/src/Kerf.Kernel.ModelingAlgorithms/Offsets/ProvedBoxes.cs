// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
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
/// the check always read it). Where that box reaches past the limit, a face on a B-spline surface, a surface of revolution
/// of a B-spline or Bézier meridian, or a plane, or an offset of any of them, is bounded again by a control hull. A B-spline
/// face: its surface cut to the face's parameters and each knot span split into equal pieces
/// by knot insertion, which changes no point of the surface; with its weights all positive every point lies in the hull of
/// its poles, and an offset surface's points lie within the offset of its basis's, so that hull grown by the offset and by
/// the largest tolerance of the face, its edges and its vertices encloses the face. The pieces double, from 2 to 64 a span,
/// until the face's box comes within the limit; the last is kept where none does. A turned spline made a B-spline has its
/// circles as three rational arcs, whose poles lie twice the radius out; split 16 ways each arc's poles lie within
/// 1/cos(3.75°), 1.002 of the radius. A face of revolution: its meridian's hull, split alike, turned (<see cref="Turned"/>).
/// A planar face: the hulls of its edges' curves, split alike (a region of a plane lies in the hull of its boundary), as the
/// rim a shell leaves is bounded by a circle the Boolean fitted as a B-spline, whose poles lie twice its radius out.
/// </para>
/// <para>
/// A face on any other surface keeps its loose box, so a result whose loose box fails there is refused as before. The box is
/// an enclosure as far as the loose boxes are: those of B-spline and Bézier faces, of analytic surfaces and of planes (by
/// their edges' curves) are; a face the kernel bounds by sampling (a surface it has no other bound for) is as it always was.
/// </para>
/// </remarks>
internal static class ProvedBoxes
{
    // The most pieces a knot span is split into
    private const int MostPieces = 64;

    /// <summary>
    /// A box enclosing <paramref name="shape"/>'s faces, each face's loose box refined by its control hull where it reaches
    /// past <paramref name="limit"/> and the face is on a B-spline surface, a surface of revolution of a B-spline, or an offset
    /// of either.
    /// </summary>
    public static BoundingBox Enclosing(in Shape shape, in BoundingBox limit)
    {
        var box = BoundingBox.Empty;
        foreach (Face face in shape.AllFaces())
        {
            BoundingBox loose = face.BoundingBox();
            box = box.Union(Within(loose, limit) ? loose : Refined(face, limit) ?? loose);
        }
        return box;
    }

    /// <summary>Whether <paramref name="box"/> lies inside <paramref name="limit"/>.</summary>
    public static bool Within(in BoundingBox box, in BoundingBox limit) =>
        !box.IsEmpty && !limit.IsEmpty
        && box.Min.X >= limit.Min.X && box.Min.Y >= limit.Min.Y && box.Min.Z >= limit.Min.Z
        && box.Max.X <= limit.Max.X && box.Max.Y <= limit.Max.Y && box.Max.Z <= limit.Max.Z;

    // The face's control hull, refined until it lies within the limit, grown by the offset and the tolerances; null where the
    // face isn't on a B-spline surface (or an offset of one) or the hull can't be made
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
        if (surface is not (BSplineSurface or RevolutionSurface or PlaneSurface))
        {
            return null;
        }
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        if (!(u2 > u1) || !(v2 > v1) || !double.IsFinite(u1 + u2 + v1 + v2))
        {
            return null;
        }
        grown += Tolerance(face);
        BoundingBox? last = null;
        for (int pieces = 2; pieces <= MostPieces; pieces *= 2)
        {
            BoundingBox? hull;
            try
            {
                hull = surface switch
                {
                    BSplineSurface spline => Hull(spline, u1, u2, v1, v2, pieces),
                    RevolutionSurface turned => Turned(turned, v1, v2, pieces),
                    _ => Bounded(face, pieces),
                };
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
                return last;
            }
            if (hull is not { } made)
            {
                return last;
            }
            last = made.Enlarged(grown);
            if (Within(last.Value, limit))
            {
                return last;
            }
        }
        return last;
    }

    // The box of the poles of the surface cut to [u1, u2] × [v1, v2] with each knot span split into equal pieces; null where a
    // weight isn't positive (the hull then proves nothing)
    private static BoundingBox? Hull(BSplineSurface spline, double u1, double u2, double v1, double v2, int pieces)
    {
        var copy = (BSplineSurface)spline.Copy();
        // A face spanning a periodic direction whole (a turned face's circles) is the surface's own range there, which is
        // left as it is: segmenting a whole period fails; elsewhere the face's range, within the surface's
        copy.ParameterBounds(out double a1, out double a2, out double b1, out double b2);
        (u1, u2) = Within(u1, u2, a1, a2, copy.IsUPeriodic);
        (v1, v2) = Within(v1, v2, b1, b2, copy.IsVPeriodic);
        copy.CheckAndSegment(u1, u2, v1, v2);
        foreach (bool inU in new[] { true, false })
        {
            var knots = inU ? copy.UKnots : copy.VKnots;
            var added = new List<double>();
            for (int k = 0; k + 1 < knots.Count; k++)
            {
                for (int i = 1; i < pieces; i++)
                {
                    added.Add(knots[k] + (knots[k + 1] - knots[k]) * i / pieces);
                }
            }
            foreach (double knot in added)
            {
                if (inU)
                {
                    copy.InsertUKnot(knot, 1, 0.0);
                }
                else
                {
                    copy.InsertVKnot(knot, 1, 0.0);
                }
            }
        }
        var weights = copy.Weights;
        if (!weights.IsEmpty)
        {
            foreach (double w in weights.Values.Span)
            {
                if (!(w > 0))
                {
                    return null;
                }
            }
        }
        var poles = copy.Poles;
        return BoundingBox.Of(poles.Values.Span);
    }

    private static (double, double) Within(double from, double to, double first, double last, bool periodic) =>
        periodic && to - from >= last - first - 1e-9 ? (first, last) : periodic ? (from, to) : (Math.Max(from, first), Math.Min(to, last));

    // A surface of revolution of a B-spline (its meridian cut to [v1, v2] and each span split): every point of the meridian lies
    // in the hull of its poles, so no nearer the axis's ends nor further from the axis than the furthest pole (the distance
    // from a line is convex), and turned it lies in the cylinder about the axis of that radius between those heights, whose
    // box is its two end circles' (a circle of radius R square to the unit d spans R·√(1 − dᵢ²) either side of its centre
    // along each axis i); null for any other meridian, or a weight that isn't positive
    private static BoundingBox? Turned(RevolutionSurface surface, double v1, double v2, int pieces)
    {
        if (RefinedPoles(surface.BasisCurve, v1, v2, pieces) is not { } refined)
        {
            return null;
        }
        Axis3D axis = surface.Axis;
        Vector3D d = new(axis.Direction);
        Point3D origin = axis.Location;
        double low = double.PositiveInfinity, high = double.NegativeInfinity, far = 0;
        foreach (Point3D pole in refined)
        {
            Vector3D v = pole - origin;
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

    // A planar face by its edges: a region of a plane lies in the hull of its boundary, so in the union of its edges' hulls (each
    // edge's curve refined as a meridian is, or its loose box where it isn't a B-spline or a Bézier); a face with no edge has none
    private static BoundingBox? Bounded(in Face face, int pieces)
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
            box = RefinedPoles(curve, first, last, pieces) is { } poles ? box.Union(BoundingBox.Of([.. poles])) : box.Union(edge.BoundingBox());
        }
        return box.IsEmpty ? null : box;
    }

    // The poles of a B-spline or Bézier curve cut to [first, last], each knot span split into equal pieces; null for any other
    // curve or a weight that isn't positive (the hull of the poles then proves nothing)
    private static IReadOnlyList<Point3D>? RefinedPoles(Curve3D curve, double first, double last, int pieces)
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
            copy = new BSplineCurve3D([.. bezier.Poles], [0, 1], [n, n], bezier.Degree, weights: bezier.IsRational ? [.. bezier.Weights] : null);
        }
        else
        {
            return null;
        }
        double from = Math.Max(first, copy.FirstParameter), to = Math.Min(last, copy.LastParameter);
        if (!(to > from))
        {
            return null;
        }
        copy.Segment(from, to);
        var knots = copy.Knots;
        var added = new List<double>();
        for (int k = 0; k + 1 < knots.Count; k++)
        {
            for (int i = 1; i < pieces; i++)
            {
                added.Add(knots[k] + (knots[k + 1] - knots[k]) * i / pieces);
            }
        }
        foreach (double knot in added)
        {
            copy.InsertKnot(knot);
        }
        foreach (double w in copy.Weights)
        {
            if (!(w > 0))
            {
                return null;
            }
        }
        return copy.Poles;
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
