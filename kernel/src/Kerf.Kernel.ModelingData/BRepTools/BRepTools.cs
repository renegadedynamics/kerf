// Port of: src/ModelingData/TKBRep/BRepTools/BRepTools.hxx
// Port of: src/ModelingData/TKBRep/BRepTools/BRepTools.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1993-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Library;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Topology.Tools;

/// <summary>
/// Tools on BRep shapes: the UV bounds of faces, wires and edges, the outer wire of a face, comparisons, the update
/// of cached data, and the cleaning of meshes and geometry.
/// </summary>
/// <remarks>
/// <para>
/// A partial class: Read, Write and Dump, which use BRepTools_ShapeSet, are in BRepTools.IO.cs.
/// </para>
/// <para>
/// The statics that change the shape they are given (Update, UpdateFaceUVPoints, Clean, CleanGeometry,
/// RemoveUnusedPCurves, the triangulation loaders, RemoveInternals, EvalAndUpdateTol) are internal: they work on
/// unfrozen shapes inside Kerf, and throw on frozen ones as BRep_Builder does. Their public functional twins,
/// which return a changed copy (<see cref="Cleaned(in Shape, bool)"/>, <see cref="Updated(in Shape)"/>,
/// ...), are in BRepTools.Twins.cs (docs/phase3-design.md, section 4.6).
/// </para>
/// </remarks>
internal static partial class BrepTools
{
    /// <summary>The UV bounds of the face (zeros if it has none).</summary>
    public static void UVBounds(in Face f, out double uMin, out double uMax, out double vMin, out double vMax)
    {
        Box2d b = new Box2d();
        AddUVBounds(f, ref b);
        if (!b.IsVoid)
        {
            b.Get(out uMin, out vMin, out uMax, out vMax);
        }
        else
        {
            uMin = uMax = vMin = vMax = 0.0;
        }
    }

    /// <summary>
    /// The UV bounds of the face as its pcurves reach, for the boxes (decision 2683): as <see cref="UVBounds(in Face, out
    /// double, out double, out double, out double)"/>, but on a B-spline or Bézier surface a pcurve reaching past the knots
    /// isn't clipped back to them, as the face there is the surface continued, which the boxes bound. With
    /// <paramref name="roundingOnKnot"/>, a pcurve whose own range passes its knots by no more than its parameter's
    /// rounding (<see cref="Kerf.Engine.Geometry.Bounds.Computation.KnotContinuation.RoundingUlps"/>) is read over the part
    /// inside them, as OCCT reads it: what a range written to a file reaches, for a caller that proves the sliver so left
    /// out within its box's growth (decision 2685). On a face with an edge it can't read (<see cref="HasUnreadEdge"/>),
    /// as <see cref="UnreadUVBounds"/> gives it (decision 2748).
    /// </summary>
    internal static void ReachedUVBounds(in Face ff, out double uMin, out double uMax, out double vMin, out double vMax,
                                         bool roundingOnKnot = false)
    {
        if (HasUnreadEdge(ff))
        {
            // No caller reaches this now: the size check takes such a face's loose box alone, the ray proof refuses it first,
            // and the helicoids' strip has no pcurve to bound by. It is the range for the boxes, for any later reader
            UnreadUVBounds(ff, out uMin, out uMax, out vMin, out vMax);
            return;
        }
        if (!PcurvesReach(ff, out uMin, out uMax, out vMin, out vMax, roundingOnKnot))
        {
            UVBounds(ff, out uMin, out uMax, out vMin, out vMax);
        }
    }

    /// <summary>
    /// The range the face's pcurves reach, as <see cref="ReachedUVBounds"/> reads them, but nothing besides: false, and
    /// zeros, where the face has no pcurve to read.
    /// </summary>
    internal static bool PcurvesReach(in Face ff, out double uMin, out double uMax, out double vMin, out double vMax,
                                      bool roundingOnKnot = false)
    {
        Face f = ff;
        f.Orient(Forward);
        Box2d box = new Box2d();
        for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
        {
            AddUVBounds(f, ShapeCasts.Edge(ex.Current()), ref box, reached: true, roundingOnKnot);
        }
        if (box.IsVoid)
        {
            uMin = uMax = vMin = vMax = 0.0;
            return false;
        }
        box.Get(out uMin, out vMin, out uMax, out vMax);
        return true;
    }

    /// <summary>
    /// Whether the face lies on a surface other than a plane and has an edge it can't read (decision 2748): one with no
    /// pcurve on it, or a seam with one pcurve where it needs two (an edge met both ways round on a periodic surface, not
    /// closed on it, whose one pcurve runs along the period's bound and serves for both sides). A damaged shape's, which the shape check reports
    /// (<c>NoCurveOnSurface</c>). The face's region is then bounded in part by a 3D curve alone, so its parameters' range
    /// read from its pcurves (<see cref="UVBounds(in Face, out double, out double, out double, out double)"/>, OCCT's) can
    /// fall short of it. On a plane an edge's pcurve is made from its 3D curve whenever it is asked for; one with neither
    /// has nothing to read, and the plane's own path reads its edges' 3D curves.
    /// </summary>
    internal static bool HasUnreadEdge(in Face f)
    {
        Surface? s = Tool.Surface(f, out Placement _);
        if (s is null || (s is TrimmedSurface trimmed ? trimmed.BasisSurface : s) is PlaneSurface)
        {
            return false;
        }
        return UnreadEdges.Answer(f, s);
    }

    // HasUnreadEdge's answer, kept with a frozen face (decision 3026): the boxes ask it of a face every time they bound it.
    // It reads only the face's own graph (its edges' pcurves, its surface and seams), its placement and its orientation; a
    // frozen TShape, its children and their geometry never change again, so the answer worked again, at the same placement
    // (by its datums, Placement.IsEqual) and orientation, is the same. Nothing is kept or read inside an open working
    // overlay, where a frozen TShape can read as its working copy, nor for a face that isn't frozen. As ValidMemory: the
    // table holds nothing alive (an entry goes with its TShape), and a face's list is of nodes that never change, read and
    // published with Volatile, so threads share it safely; two adding at once can lose one, which is only an answer worked
    // again
    internal static class UnreadEdges
    {
        private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<TShape, Node?[]> Kept = new();

        // At most this many placements and orientations of one face: a face moved about as a tool has one a move
        private const int Most = 4;

        // The answers worked out on this thread, kept or not (for the tests)
        [ThreadStatic]
        internal static int s_worked;

        internal static bool Answer(in Face f, Surface s)
        {
            if (f.TShape() is not { IsFrozen: true } tShape || WorkingOverlay.Current is not null)
            {
                s_worked++;
                return Worked(f, s);
            }

            Node?[] kept = Kept.GetValue(tShape, static _ => new Node?[1]);
            Node? head = Volatile.Read(ref kept[0]);
            for (Node? node = head; node is not null; node = node.Next)
            {
                if (node.Orientation == f.Orientation && node.Placement.IsEqual(f.Placement))
                {
                    return node.Unread;
                }
            }

            s_worked++;
            bool unread = Worked(f, s);
            if ((head?.Count ?? 0) < Most)
            {
                Volatile.Write(ref kept[0], new Node(f.Placement, f.Orientation, unread, head));
            }
            return unread;
        }

        private sealed class Node(Placement placement, Orientation orientation, bool unread, Node? next)
        {
            public readonly Placement Placement = placement;
            public readonly Orientation Orientation = orientation;
            public readonly bool Unread = unread;
            public readonly Node? Next = next;
            public readonly int Count = (next?.Count ?? 0) + 1;
        }
    }

    // HasUnreadEdge worked out, for a face on a surface other than a plane
    private static bool Worked(in Face f, Surface s)
    {
        // A seam needs a pcurve for each side: an edge met both ways round on the face, not closed on it, whose one pcurve is
        // an iso-line of a periodic direction at one end of the period-wide span the face's pcurves reach that way, wherever
        // that span starts, is one with a pcurve for one side alone. A slit, met both ways round with its one pcurve inside
        // the span, is valid and isn't taken; a surface closed but not periodic isn't asked (that would compare a spline's
        // poles). The few iso-line candidates are kept in a pooled array (nothing allocated once it is warm) and compared in
        // pairs; only a pair found reads the face's span
        bool periodicU = s.IsUPeriodic, periodicV = s.IsVPeriodic;
        (Edge Edge, bool AlongV, double At)[]? open = null;
        int count = 0;
        // One tolerance for a seam, the same for telling an iso-line and for the span's ends (SeamTolerance), worked once
        double tolU = double.NaN, tolV = double.NaN;
        Face face = f;
        double TolU() => double.IsNaN(tolU) ? tolU = SeamTolerance(face, s, alongV: false) : tolU;
        double TolV() => double.IsNaN(tolV) ? tolV = SeamTolerance(face, s, alongV: true) : tolV;
        try
        {
            for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
            {
                Edge e = ShapeCasts.Edge(ex.Current());
                if (Tool.CurveOnSurfaceToRead(e, f, out double t1, out double t2) is not { } pcurve)
                {
                    return true;
                }
                if ((periodicU || periodicV) && !Tool.IsClosed(e, f) && IsoLine(pcurve, t1, t2, s, TolU, TolV, out bool alongV, out double at))
                {
                    open ??= System.Buffers.ArrayPool<(Edge, bool, double)>.Shared.Rent(16);
                    if (count == open.Length)
                    {
                        var larger = System.Buffers.ArrayPool<(Edge, bool, double)>.Shared.Rent(2 * count);
                        Array.Copy(open, larger, count);
                        System.Buffers.ArrayPool<(Edge, bool, double)>.Shared.Return(open, clearArray: true);
                        open = larger;
                    }
                    open[count++] = (e, alongV, at);
                }
            }
            if (count < 2)
            {
                return false;
            }
            for (int i = 0; i < count; i++)
            {
                for (int j = i + 1; j < count; j++)
                {
                    if (open![i].Edge.IsSame(open[j].Edge) && open[i].Edge.Orientation != open[j].Edge.Orientation
                        && AtSpanEnd(f, s, open[i].AlongV, open[i].At, open[i].AlongV ? TolV() : TolU()))
                    {
                        return true;
                    }
                }
            }
            return false;
        }
        finally
        {
            if (open is not null)
            {
                System.Buffers.ArrayPool<(Edge, bool, double)>.Shared.Return(open, clearArray: true);
            }
        }
    }

    // Whether a pcurve is an iso-line of a periodic direction (both its ends at one value of it, to the seam's tolerance), and
    // of which (alongV: v is constant) and at what value. Kerf (decision 2977): to the seam's tolerance (SeamTolerance), as
    // STEP files' seams carry noise of 1e-7 where PConfusion (1e-9) was asked
    private static bool IsoLine(Curve2D pcurve, double t1, double t2, Surface s, Func<double> tolU, Func<double> tolV, out bool alongV, out double at)
    {
        Point2D a = pcurve.Value(t1), b = pcurve.Value(t2);
        (alongV, at) = (false, a.X);
        if (s.IsUPeriodic && Math.Abs(a.X - b.X) <= tolU())
        {
            return true;
        }
        (alongV, at) = (true, a.Y);
        return s.IsVPeriodic && Math.Abs(a.Y - b.Y) <= tolV();
    }

    // The one tolerance of a seam in a periodic direction (decision 2977): the larger of the face's edges' tolerances as a
    // parameter (the surface's resolution), a millionth of the period, and PConfusion. Both the iso-line's test and the
    // span's ends read it, so they can't disagree
    private static double SeamTolerance(in Face f, Surface s, bool alongV)
    {
        double edges = 0;
        for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
        {
            edges = Math.Max(edges, Tool.Tolerance(ShapeCasts.Edge(ex.Current())));
        }
        var adaptor = new global::Kerf.Engine.Geometry.Adaptors.SurfaceAdaptor(s);
        double resolution = alongV ? adaptor.VResolution(edges) : adaptor.UResolution(edges);
        double period = alongV ? s.VPeriod : s.UPeriod;
        return Math.Max(global::Kerf.Engine.Foundation.Precision.PConfusion(), Math.Max(resolution, 1e-6 * period));
    }

    // Whether the face's pcurves span a period in the iso-line's periodic direction, to the seam's tolerance, and the
    // iso-line lies at either end of that span, to it too, where a seam lies; a slit lies inside the span. Kerf (decision
    // 2977): the span may fall short of the period by the seam's noise (neighbouring arcs' pcurves ending at 2π − 1e-7) or
    // overshoot it by as much, but no more: a face reaching further than a period by more (2π + 1) has no seam there, and a
    // slit inside it stays a slit. OCCT's exact |high − low − period| missed a seam whose arcs carried STEP's noise, so its
    // face was read
    private static bool AtSpanEnd(in Face f, Surface s, bool alongV, double at, double tol)
    {
        if (!PcurvesReach(f, out double u1, out double u2, out double v1, out double v2))
        {
            return false;
        }
        double period = alongV ? s.VPeriod : s.UPeriod;
        (double low, double high) = alongV ? (v1, v2) : (u1, u2);
        if (!(Math.Abs(high - low - period) <= tol))
        {
            return false;
        }
        return Math.Abs(at - low) <= 2 * tol || Math.Abs(at - high) <= 2 * tol;
    }

    /// <summary>
    /// The range of parameters that holds a face with an edge it can't read (<see cref="HasUnreadEdge"/>; decision 2748):
    /// the range its pcurves reach (past a spline's knots too), and its surface's whole range, read through any trim to the
    /// surface beneath (a trimmed surface, or a revolution's or extrusion's trimmed curve, is evaluated on past its trim). On
    /// a surface continued past its knots (a B-spline or Bézier patch, or an offset of one, decision 2683), which no range
    /// bounds, each unread edge's 3D curve is projected on the surface at 129 points, each verified to lie within the edge's
    /// tolerance (and Confusion) of its point, and the range they reach, widened by the largest step between neighbours, is
    /// joined: a sampled reading, as a curve's optimal box is (decision 2747). False where a projection fails or doesn't
    /// verify: the face's reach is then unknown, and the range given is the rest alone.
    /// </summary>
    internal static bool UnreadUVBounds(in Face ff, out double uMin, out double uMax, out double vMin, out double vMax)
    {
        Face f = ff;
        f.Orient(Forward);
        Surface s = Tool.Surface(f, out Placement placed)!;
        bool continues = Beneath(s, out double a1, out double a2, out double b1, out double b2);
        if (PcurvesReach(f, out uMin, out uMax, out vMin, out vMax))
        {
            (uMin, uMax, vMin, vMax) = (Math.Min(uMin, a1), Math.Max(uMax, a2), Math.Min(vMin, b1), Math.Max(vMax, b2));
        }
        else
        {
            (uMin, uMax, vMin, vMax) = (a1, a2, b1, b2);
        }
        if (!continues)
        {
            return true;
        }
        Transform3D toSurface = placed.Transform.Inverted();
        double[] range = [uMin, uMax, vMin, vMax];
        for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Edge e = ShapeCasts.Edge(ex.Current());
            if (Tool.CurveOnSurfaceToRead(e, f, out _, out _) is not null || Tool.Degenerated(e) || !Tool.IsGeometric(e))
            {
                continue;
            }
            if (!ProjectedReach(f, e, s, toSurface, range))
            {
                return false;
            }
        }
        (uMin, uMax, vMin, vMax) = (range[0], range[1], range[2], range[3]);
        return true;
    }

    // Kerf (decision 2748): what lies beneath every trim of a face's surface, as it is evaluated: a trimmed surface's basis,
    // an offset's basis, and a revolution's or extrusion's curve beneath its trims and offsets (an offset curve's parameters
    // are its basis's). Gives that surface's whole range of parameters, the curve's own range along it for a swept surface,
    // and whether a face of it may reach past that range, so the two answers come from one reading and can't disagree. The
    // answer is no only for a list of kinds known not to: the analytic surfaces (plane, cylinder, cone, sphere, torus), a
    // B-spline periodic in both directions, and a sweep of an analytic curve (line, circle, ellipse, hyperbola, parabola),
    // with any trims and offsets over them, as the range is then their whole period or line. Every other kind, wrapper or
    // nesting, and any kind added later, is taken to continue, so its unread edges are projected, which verifies or gives
    // the whole space: safe and loud. A list of the ones that continue missed a wrapper three times (a swept surface's
    // trimmed curve, then an offset curve), each leaving a face's box short without a word. A valid face reads no list at
    // all: its range is its pcurves' reach, whatever the kind (decision 2977)
    private static bool Beneath(Surface s, out double u1, out double u2, out double v1, out double v2)
    {
        while (true)
        {
            if (s is TrimmedSurface trimmed)
            {
                s = trimmed.BasisSurface;
            }
            else if (s is OffsetSurface offset)
            {
                s = offset.BasisSurface;
            }
            else
            {
                break;
            }
        }
        s.ParameterBounds(out u1, out u2, out v1, out v2);
        if (s is SweptSurface swept)
        {
            Curve3D c = swept.BasisCurve;
            while (true)
            {
                if (c is TrimmedCurve3D t)
                {
                    c = t.BasisCurve;
                }
                else if (c is OffsetCurve3D o)
                {
                    c = o.BasisCurve;
                }
                else
                {
                    break;
                }
            }
            if (s is RevolutionSurface)
            {
                (v1, v2) = (c.FirstParameter, c.LastParameter);
            }
            else
            {
                (u1, u2) = (c.FirstParameter, c.LastParameter);
            }
            return c is not (LineCurve3D or CircleCurve3D or EllipseCurve3D or HyperbolaCurve3D or ParabolaCurve3D);
        }
        return s is not (PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface)
               && !(s is BSplineSurface { IsUPeriodic: true, IsVPeriodic: true });
    }

    // Projects the edge's 3D curve on the surface (in the surface's own frame) at 129 points along it, each found by Newton's
    // method on the distance from the last (the first from its vertex's parameters on a neighbouring edge's pcurve, or where
    // none has one from a grid over the range so far, grown by its span each way), and verified within the edge's tolerance
    // and Confusion of the curve's point; widens `range` (u min, u max, v min, v max) to hold them, grown by the largest step
    // between neighbours. False where a point doesn't converge or verify
    private static bool ProjectedReach(in Face f, in Edge e, Surface s, in Transform3D toSurface, double[] range)
    {
        var curve = new global::Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e);
        double t1 = curve.FirstParameter(), t2 = curve.LastParameter();
        double allowed = Tool.Tolerance(e) + global::Kerf.Engine.Foundation.Precision.Confusion();
        const int n = 128;
        double u = 0, v = 0, stepU = 0, stepV = 0, lo = double.PositiveInfinity, hi = double.NegativeInfinity, low = double.PositiveInfinity, high = double.NegativeInfinity;
        for (int i = 0; i <= n; i++)
        {
            Point3D p = curve.Value(t1 + (t2 - t1) * i / n).Transformed(toSurface);
            double pu = u, pv = v;
            if (i == 0 && !AtVertex(f, e, curve.Value(t1), out u, out v) && !Nearest(s, p, range, out u, out v))
            {
                return false;
            }
            if (!Projected(s, p, ref u, ref v) || !(s.Value(u, v).DistanceTo(p) <= allowed))
            {
                return false;
            }
            if (i > 0)
            {
                (stepU, stepV) = (Math.Max(stepU, Math.Abs(u - pu)), Math.Max(stepV, Math.Abs(v - pv)));
            }
            (lo, hi, low, high) = (Math.Min(lo, u), Math.Max(hi, u), Math.Min(low, v), Math.Max(high, v));
        }
        range[0] = Math.Min(range[0], lo - stepU);
        range[1] = Math.Max(range[1], hi + stepU);
        range[2] = Math.Min(range[2], low - stepV);
        range[3] = Math.Max(range[3], high + stepV);
        return true;
    }

    // The parameters on the face of the edge's vertex at `start` (the one nearer it), read from another edge's pcurve through
    // that vertex: Newton's start for the first point. False where no other edge through it has a pcurve
    private static bool AtVertex(in Face f, in Edge e, in Point3D start, out double u, out double v)
    {
        (u, v) = (0, 0);
        Exploration.Vertices(e, out Vertex first, out Vertex last);
        Vertex vertex = first.IsDefault || (!last.IsDefault && Tool.Pnt(last).DistanceSquaredTo(start) < Tool.Pnt(first).DistanceSquaredTo(start)) ? last : first;
        if (vertex.IsDefault)
        {
            return false;
        }
        for (var ex = new Explorer(f, ShapeKind.Edge); ex.More(); ex.Next())
        {
            Edge other = ShapeCasts.Edge(ex.Current());
            if (other.IsSame(e) || Tool.Degenerated(other) || Tool.CurveOnSurfaceToRead(other, f, out _, out _) is not { } pcurve)
            {
                continue;
            }
            for (var vx = new Explorer(other, ShapeKind.Vertex); vx.More(); vx.Next())
            {
                if (vx.Current().IsSame(vertex))
                {
                    Point2D q = pcurve.Value(Tool.Parameter(ShapeCasts.Vertex(vx.Current()), other, f));
                    (u, v) = (q.X, q.Y);
                    return double.IsFinite(u) && double.IsFinite(v);
                }
            }
        }
        return false;
    }

    // The grid point nearest p over the range grown by its span each way, 41 × 41, as Newton's start
    private static bool Nearest(Surface s, in Point3D p, double[] range, out double u, out double v)
    {
        double du = range[1] - range[0], dv = range[3] - range[2];
        (u, v) = (0, 0);
        if (!double.IsFinite(du) || !double.IsFinite(dv))
        {
            return false;
        }
        double best = double.PositiveInfinity;
        for (int i = 0; i <= 40; i++)
        {
            for (int j = 0; j <= 40; j++)
            {
                double a = range[0] - du + 3 * du * i / 40, b = range[2] - dv + 3 * dv * j / 40;
                double d = s.Value(a, b).DistanceSquaredTo(p);
                if (d < best)
                {
                    (best, u, v) = (d, a, b);
                }
            }
        }
        return double.IsFinite(best);
    }

    // Newton's method (Gauss–Newton) on the squared distance from p to the surface at (u, v), the surface continued past its
    // bounds as its evaluation runs on, until its step is within rounding, the point is degenerate there, or 64 steps;
    // the caller verifies the point it reaches. False only where it runs off to no number
    private static bool Projected(Surface s, in Point3D p, ref double u, ref double v)
    {
        for (int k = 0; k < 64; k++)
        {
            s.D1(u, v, out Point3D at, out Vector3D su, out Vector3D sv);
            var r = new Vector3D(at, p);
            double a = su.Dot(su), b = su.Dot(sv), c = sv.Dot(sv), g1 = su.Dot(r), g2 = sv.Dot(r);
            double det = a * c - b * b;
            if (!(det > 1e-24 * a * c))
            {
                break;
            }
            double du = (c * g1 - b * g2) / det, dv = (a * g2 - b * g1) / det;
            if (!double.IsFinite(u + du) || !double.IsFinite(v + dv))
            {
                return false;
            }
            (u, v) = (u + du, v + dv);
            if (Math.Abs(du) + Math.Abs(dv) <= 1e-13 * (1 + Math.Abs(u) + Math.Abs(v)))
            {
                break;
            }
        }
        return true;
    }

    // A pcurve's proved box over [t1, t2] (u min, v min, u max, v max), then the rounding allowance it was grown by, where it
    // is a B-spline or Bézier (trimmed or not); null for any other kind, whose box from Add2dCurve is already its own, or
    // where the proof is refused
    private static double[]? PcurveReach(Curve2D c, double t1, double t2, double scale)
    {
        // Refined to a few units in the last place of the surface's parameters, not the default ε (Confusion), so a pcurve
        // that touches a bound isn't read past it by the search's slack (decision 2685)
        var budget = new global::Kerf.Engine.Geometry.Bounds.Computation.ProvedBudget(Epsilon: 4 * (Math.BitIncrement(scale) - scale));
        // Kerf (decision 89402): a face's box asks every pcurve of the face, and a pcurve of thousands of spans takes a
        // tenth of a second: a Boolean's classifying of such faces stops when asked, between two of them
        Cancellation.ThrowIfRequested();
        while (c is TrimmedCurve2D trimmed)
        {
            c = trimmed.BasisCurve;
        }
        var box = c switch
        {
            BSplineCurve2D spline => global::Kerf.Engine.Geometry.Bounds.Computation.ProvedBounds.Curve(spline, t1, t2, budget),
            BezierCurve2D bezier => global::Kerf.Engine.Geometry.Bounds.Computation.ProvedBounds.Curve(bezier, t1, t2, budget),
            _ => null,
        };
        return box is null ? null : [.. box.Outer, box.Allowance];
    }

    /// <summary>The UV bounds of the wire on the face (zeros if it has none).</summary>
    public static void UVBounds(in Face f,
                                in Wire w,
                                out double uMin,
                                out double uMax,
                                out double vMin,
                                out double vMax)
    {
        Box2d b = new Box2d();
        AddUVBounds(f, w, ref b);
        if (!b.IsVoid)
        {
            b.Get(out uMin, out vMin, out uMax, out vMax);
        }
        else
        {
            uMin = uMax = vMin = vMax = 0.0;
        }
    }

    /// <summary>The UV bounds of the edge on the face (zeros if it has none).</summary>
    public static void UVBounds(in Face f,
                                in Edge e,
                                out double uMin,
                                out double uMax,
                                out double vMin,
                                out double vMax)
    {
        Box2d b = new Box2d();
        AddUVBounds(f, e, ref b);
        if (!b.IsVoid)
        {
            b.Get(out uMin, out vMin, out uMax, out vMax);
        }
        else
        {
            uMin = uMax = vMin = vMax = 0.0;
        }
    }

    /// <summary>
    /// Adds the UV bounds of the face to <paramref name="b"/>: those of its edges' pcurves, or the surface's natural
    /// bounds if there are none.
    /// </summary>
    public static void AddUVBounds(in Face ff, ref Box2d b)
    {
        Face f = ff;
        f.Orient(Forward);
        var ex = new Explorer(f, ShapeKind.Edge);

        // fill box for the given face
        Box2d box = new Box2d();
        for (; ex.More(); ex.Next())
        {
            BrepTools.AddUVBounds(f, ShapeCasts.Edge(ex.Current()), ref box);
        }

        // if the box is empty (face without edges or without pcurves),
        // get natural bounds
        if (box.IsVoid)
        {
            Surface? surf = Tool.Surface(f, out Placement l);
            if (surf is null)
            {
                return;
            }

            surf.ParameterBounds(out double uMin, out double uMax, out double vMin, out double vMax);
            box.Update(uMin, vMin, uMax, vMax);
        }

        // add face box to result
        b.Add(box);
    }

    /// <summary>Adds the UV bounds of the wire on the face to <paramref name="b"/>.</summary>
    public static void AddUVBounds(in Face f, in Wire w, ref Box2d b)
    {
        var ex = new Explorer();
        for (ex.Init(w, ShapeKind.Edge); ex.More(); ex.Next())
        {
            BrepTools.AddUVBounds(f, ShapeCasts.Edge(ex.Current()), ref b);
        }
    }

    /// <summary>
    /// Adds the UV bounds of the edge's pcurve on the face to <paramref name="aB"/>, clipped to the surface's bounds in
    /// a non-periodic direction.
    /// </summary>
    public static void AddUVBounds(in Face aF, in Edge aE, ref Box2d aB) => AddUVBounds(aF, aE, ref aB, reached: false, false);

    // As the public overload; reached: a spline surface's pcurve past its knots is kept as it reaches (ReachedUVBounds), and
    // roundingOnKnot: a pcurve's own range past its knots within its rounding read over the part inside them
    private static void AddUVBounds(in Face aF, in Edge aE, ref Box2d aB, bool reached, bool roundingOnKnot)
    {
        double xmin = 0.0, ymin = 0.0, xmax = 0.0, ymax = 0.0;
        double umin, umax, vmin, vmax;
        Box2d boxC = new Box2d(), boxS = new Box2d();
        //
        Curve2D? c2D = Tool.CurveOnSurfaceToRead(aE, aF, out double t1, out double t2);
        if (c2D is null)
        {
            return;
        }
        if (roundingOnKnot)
        {
            (t1, t2) = global::Kerf.Engine.Geometry.Bounds.Computation.KnotContinuation.RoundedOntoKnots(c2D, t1, t2);
        }

        // Kerf (decision 2686): the face's reach for a proof reads the pcurve's box that holds it past its knots by any
        // overhang; OCCT's range, and every other reader, the loose box, which takes a rounding overhang as on the knot
        if (reached && !roundingOnKnot)
        {
            boxC = global::Kerf.Engine.Geometry.Bounds.Computation.KnotContinuation.ContinuedBox(c2D, t1, t2);
        }
        else
        {
            Add2dCurve.Add(c2D, t1, t2, 0.0, ref boxC);
        }
        if (!boxC.IsVoid)
        {
            boxC.Get(out xmin, out ymin, out xmax, out ymax);
        }

        //
        Surface s = Tool.Surface(aF, out Placement loc)!;
        s.ParameterBounds(out umin, out umax, out vmin, out vmax);

        if (s.DynamicType() == typeof(TrimmedSurface))
        {
            TrimmedSurface st = (TrimmedSurface)s;
            s = st.BasisSurface;
        }

        // Kerf (decisions 2683 and 2977): for the boxes, a surface's range past its bounds is the surface evaluated
        // there (a spline continued past its knots, a trimmed surface or curve as its basis, an offset as its basis's
        // offset), so a pcurve that reaches past them is kept as it reaches, whatever the kind: no surface stops at its
        // bounds, so there is no list of those that continue, which missed a wrapper four times. Its box above is its
        // poles' hull, which may straddle a bound the pcurve itself doesn't pass; whether it does is read from its proved
        // box, and where it doesn't, the bound clips it as before
        bool continued = reached;
        double[]? reach = null;
        double[] Reach() => reach ??= PcurveReach(c2D, t1, t2, Math.Max(Math.Max(Math.Abs(umin), Math.Abs(umax)), Math.Max(Math.Abs(vmin), Math.Abs(vmax)))) ?? [xmin, ymin, xmax, ymax, 0];
        // Past a bound only where the reach passes it by more than the proof's own rounding allowance: a pcurve that only
        // touches a bound is clipped to it as before, not read past it by its proof's growth (decision 2685)
        bool Below(int side, double bound) => continued && Reach()[side] + Reach()[4] < bound;
        bool Above(int side, double bound) => continued && Reach()[side] - Reach()[4] > bound;

        //
        if (!s.IsUPeriodic)
        {
            bool isUPeriodic = false;

            // Additional verification for U-periodicity for B-spline surfaces
            // 1. Verify that the surface is U-closed (if such flag is false). Verification uses 2 points
            // 2. Verify periodicity of surface inside UV-bounds of the edge. Verification uses 3 or 6
            // points.
            if (s.DynamicType() == typeof(BSplineSurface) && (xmin < umin || xmax > umax))
            {
                double tol2 = 100 * global::Kerf.Engine.Foundation.Precision.Confusion() * global::Kerf.Engine.Foundation.Precision.Confusion();
                isUPeriodic = true;
                Point3D p1, p2;
                // 1. Verify that the surface is U-closed
                if (!s.IsUClosed)
                {
                    double vStep = vmax - vmin;
                    for (double v = vmin; v <= vmax; v = StepLimit.Moved(v, v + vStep))
                    {
                        p1 = s.Value(umin, v);
                        p2 = s.Value(umax, v);
                        if (p1.DistanceSquaredTo(p2) > tol2)
                        {
                            isUPeriodic = false;
                            break;
                        }
                    }
                }

                // 2. Verify periodicity of surface inside UV-bounds of the edge
                if (isUPeriodic) // the flag still not changed
                {
                    double v = (vmin + vmax) * 0.5;
                    Span<double> u = stackalloc double[6];   // values of U lying out of surface boundaries
                    Span<double> upp = stackalloc double[6]; // corresponding U-values plus/minus period
                    int nbPnt = 0;
                    if (xmin < umin)
                    {
                        u[0] = xmin;
                        u[1] = (xmin + umin) * 0.5;
                        u[2] = umin;
                        upp[0] = u[0] + umax - umin;
                        upp[1] = u[1] + umax - umin;
                        upp[2] = u[2] + umax - umin;
                        nbPnt += 3;
                    }

                    if (xmax > umax)
                    {
                        u[nbPnt] = umax;
                        u[nbPnt + 1] = (xmax + umax) * 0.5;
                        u[nbPnt + 2] = xmax;
                        upp[nbPnt] = u[nbPnt] - umax + umin;
                        upp[nbPnt + 1] = u[nbPnt + 1] - umax + umin;
                        upp[nbPnt + 2] = u[nbPnt + 2] - umax + umin;
                        nbPnt += 3;
                    }

                    for (int ind = 0; ind < nbPnt; ind++)
                    {
                        p1 = s.Value(u[ind], v);
                        p2 = s.Value(upp[ind], v);
                        if (p1.DistanceSquaredTo(p2) > tol2)
                        {
                            isUPeriodic = false;
                            break;
                        }
                    }
                }
            }

            if (!isUPeriodic)
            {
                if ((xmin < umin) && (umin < xmax))
                {
                    xmin = Below(0, umin) ? Reach()[0] : umin;
                }

                if ((xmin < umax) && (umax < xmax))
                {
                    xmax = Above(2, umax) ? Reach()[2] : umax;
                }
            }
        }

        if (!s.IsVPeriodic)
        {
            bool isVPeriodic = false;

            // Additional verification for V-periodicity for B-spline surfaces
            // 1. Verify that the surface is V-closed (if such flag is false). Verification uses 2 points
            // 2. Verify periodicity of surface inside UV-bounds of the edge. Verification uses 3 or 6
            // points.
            if (s.DynamicType() == typeof(BSplineSurface) && (ymin < vmin || ymax > vmax))
            {
                double tol2 = 100 * global::Kerf.Engine.Foundation.Precision.Confusion() * global::Kerf.Engine.Foundation.Precision.Confusion();
                isVPeriodic = true;
                Point3D p1, p2;
                // 1. Verify that the surface is V-closed
                if (!s.IsVClosed)
                {
                    double uStep = umax - umin;
                    for (double u = umin; u <= umax; u = StepLimit.Moved(u, u + uStep))
                    {
                        p1 = s.Value(u, vmin);
                        p2 = s.Value(u, vmax);
                        if (p1.DistanceSquaredTo(p2) > tol2)
                        {
                            isVPeriodic = false;
                            break;
                        }
                    }
                }

                // 2. Verify periodicity of surface inside UV-bounds of the edge
                if (isVPeriodic) // the flag still not changed
                {
                    double u = (umin + umax) * 0.5;
                    Span<double> v = stackalloc double[6];   // values of V lying out of surface boundaries
                    Span<double> vpp = stackalloc double[6]; // corresponding V-values plus/minus period
                    int nbPnt = 0;
                    if (ymin < vmin)
                    {
                        v[0] = ymin;
                        v[1] = (ymin + vmin) * 0.5;
                        v[2] = vmin;
                        vpp[0] = v[0] + vmax - vmin;
                        vpp[1] = v[1] + vmax - vmin;
                        vpp[2] = v[2] + vmax - vmin;
                        nbPnt += 3;
                    }

                    if (ymax > vmax)
                    {
                        v[nbPnt] = vmax;
                        v[nbPnt + 1] = (ymax + vmax) * 0.5;
                        v[nbPnt + 2] = ymax;
                        vpp[nbPnt] = v[nbPnt] - vmax + vmin;
                        vpp[nbPnt + 1] = v[nbPnt + 1] - vmax + vmin;
                        vpp[nbPnt + 2] = v[nbPnt + 2] - vmax + vmin;
                        nbPnt += 3;
                    }

                    for (int ind = 0; ind < nbPnt; ind++)
                    {
                        p1 = s.Value(u, v[ind]);
                        p2 = s.Value(u, vpp[ind]);
                        if (p1.DistanceSquaredTo(p2) > tol2)
                        {
                            isVPeriodic = false;
                            break;
                        }
                    }
                }
            }

            if (!isVPeriodic)
            {
                if ((ymin < vmin) && (vmin < ymax))
                {
                    ymin = Below(1, vmin) ? Reach()[1] : vmin;
                }

                if ((ymin < vmax) && (vmax < ymax))
                {
                    ymax = Above(3, vmax) ? Reach()[3] : vmax;
                }
            }
        }

        boxS.Update(xmin, ymin, xmax, ymax);

        aB.Add(boxS);
    }

    /// <summary>Updates the cached data of a vertex: nothing to do.</summary>
    internal static void Update(in Vertex v)
    {
    }

    /// <summary>Updates the cached data of an edge: nothing to do.</summary>
    internal static void Update(in Edge e)
    {
    }

    /// <summary>Updates the cached data of a wire: nothing to do.</summary>
    internal static void Update(in Wire w)
    {
    }

    /// <summary>Updates the UV points of the face's edges, unless the face is checked, and marks it checked.</summary>
    internal static void Update(in Face f) => Update(f, hearCancel: false);

    /// <summary>
    /// <see cref="Update(in Face)"/>, hearing the cancellation every 4,096 edge uses and curves compared if
    /// <paramref name="hearCancel"/> (Kerf, decision 2696: a read's face, which is dropped if the read is cancelled).
    /// </summary>
    internal static void Update(in Face f, bool hearCancel)
    {
        // Kerf: frozen: a frozen face can't have changed since it was frozen, and can't be marked (but inside a working
        // overlay it is written, as OCCT's)
        if (WorkingOverlay.IsReadOnly(f.TShape()!))
        {
            return;
        }

        if (!f.Checked())
        {
            UpdateFaceUVPoints(f, hearCancel);
            f.TShape()!.Checked(true);
        }
    }

    /// <summary>Updates the faces of the shell.</summary>
    internal static void Update(in Shell s)
    {
        var ex = new Explorer(s, ShapeKind.Face);
        while (ex.More())
        {
            Update(ShapeCasts.Face(ex.Current()));
            ex.Next();
        }
    }

    /// <summary>Updates the faces of the solid.</summary>
    internal static void Update(in Solid s)
    {
        var ex = new Explorer(s, ShapeKind.Face);
        while (ex.More())
        {
            Update(ShapeCasts.Face(ex.Current()));
            ex.Next();
        }
    }

    /// <summary>Updates the faces of the composite solid.</summary>
    internal static void Update(in CompositeSolid cs)
    {
        var ex = new Explorer(cs, ShapeKind.Face);
        while (ex.More())
        {
            Update(ShapeCasts.Face(ex.Current()));
            ex.Next();
        }
    }

    /// <summary>Updates the faces of the compound.</summary>
    internal static void Update(in Compound c)
    {
        var ex = new Explorer(c, ShapeKind.Face);
        while (ex.More())
        {
            Update(ShapeCasts.Face(ex.Current()));
            ex.Next();
        }
    }

    /// <summary>Updates the shape according to its type.</summary>
    internal static void Update(in Shape s)
    {
        switch (s.Type)
        {
            case ShapeKind.Vertex:
                Update(ShapeCasts.Vertex(s));
                break;

            case ShapeKind.Edge:
                Update(ShapeCasts.Edge(s));
                break;

            case ShapeKind.Wire:
                Update(ShapeCasts.Wire(s));
                break;

            case ShapeKind.Face:
                Update(ShapeCasts.Face(s));
                break;

            case ShapeKind.Shell:
                Update(ShapeCasts.Shell(s));
                break;

            case ShapeKind.Solid:
                Update(ShapeCasts.Solid(s));
                break;

            case ShapeKind.CompositeSolid:
                Update(ShapeCasts.CompSolid(s));
                break;

            case ShapeKind.Compound:
                Update(ShapeCasts.Compound(s));
                break;

            default:
                break;
        }
    }

    /// <summary>
    /// Resets the UV points of the face's edges to the end points of their pcurves on it. Stops at the first locked
    /// (in the port: also frozen) edge.
    /// </summary>
    internal static void UpdateFaceUVPoints(in Face f) => UpdateFaceUVPoints(f, hearCancel: false);

    // As above, hearing the cancellation if asked (decision 2696)
    private static void UpdateFaceUVPoints(in Face f, bool hearCancel)
    {
        // For each edge of the face <F> reset the UV points to the bounding
        // points of the parametric curve of the edge on the face.

        // Get surface of the face
        Surface? surf = Tool.Surface(f, out Placement loc);
        // Iterate on edges and reset UV points
        var expE = new Explorer(f, ShapeKind.Edge, ShapeKind.Shape, hearCancel);
        int walked = 0;
        for (; expE.More(); expE.Next())
        {
            Edge e = ShapeCasts.Edge(expE.Current());

            BrepTEdge te = (BrepTEdge)e.TShape()!;
            if (te.Locked())
            {
                // OCCT (occt-issues.md): returns at the first locked edge instead of skipping it
                return;
            }

            if (hearCancel && (++walked & 0xFFF) == 0)
            {
                Cancellation.ThrowIfRequested();
            }

            Placement eLoc = loc.LeftDivided(e.Placement);
            // Edge representations
            NCollection_List<CurveRepresentation> lcr = te.ChangeCurves();
            var itLCR = new NCollection_List<CurveRepresentation>.Iterator(lcr);
            for (; itLCR.More(); itLCR.Next())
            {
                // Kerf: an edge use and a curve compared count alike (decision 2696)
                if (hearCancel && (++walked & 0xFFF) == 0)
                {
                    Cancellation.ThrowIfRequested();
                }

                GCurve? gc = itLCR.Value() as GCurve;
                if (gc is not null && gc.IsCurveOnSurface(surf, eLoc))
                {
                    // Update UV points
                    gc.Update();
                    break;
                }
            }
        }
    }

    /// <summary>True if the vertices are the same, or closer than either's tolerance.</summary>
    public static bool Compare(in Vertex v1, in Vertex v2)
    {
        if (v1.IsSame(v2))
        {
            return true;
        }

        Point3D p1 = Tool.Pnt(v1);
        Point3D p2 = Tool.Pnt(v2);
        double l = p1.DistanceTo(p2);
        if (l <= Tool.Tolerance(v1))
        {
            return true;
        }

        if (l <= Tool.Tolerance(v2))
        {
            return true;
        }

        return false;
    }

    /// <summary>True if the edges are the same (IsSame).</summary>
    public static bool Compare(in Edge e1, in Edge e2) => e1.IsSame(e2);

    /// <summary>
    /// The outer wire of the face: the one whose UV bounds contain all the others' (the first wire if there is one
    /// wire), or a null wire.
    /// </summary>
    public static Wire OuterWire(in Face f)
    {
        Wire wres = new Wire();
        var expw = new Explorer(f, ShapeKind.Wire);

        if (expw.More())
        {
            wres = ShapeCasts.Wire(expw.Current());
            expw.Next();
            if (expw.More())
            {
                BrepTools.UVBounds(f, wres, out double uMin, out double uMax, out double vMin, out double vMax);
                while (expw.More())
                {
                    Wire w = ShapeCasts.Wire(expw.Current());
                    BrepTools.UVBounds(f, w, out double umin, out double umax, out double vmin, out double vmax);
                    if (((umin - uMin) <= global::Kerf.Engine.Foundation.Precision.PConfusion()) && ((umax - uMax) >= -global::Kerf.Engine.Foundation.Precision.PConfusion())
                        && ((vmin - vMin) <= global::Kerf.Engine.Foundation.Precision.PConfusion()) && ((vmax - vMax) >= -global::Kerf.Engine.Foundation.Precision.PConfusion()))
                    {
                        wres = w;
                        uMin = umin;
                        uMax = umax;
                        vMin = vmin;
                        vMax = vmax;
                    }

                    expw.Next();
                }
            }
        }

        return wres;
    }

    /// <summary>Adds the non-degenerated edges of the shape to <paramref name="m"/>.</summary>
    public static void Map3DEdges(in Shape s, IndexedSet<Shape> m)
    {
        var ex = new Explorer();
        for (ex.Init(s, ShapeKind.Edge); ex.More(); ex.Next())
        {
            if (!Tool.Degenerated(ShapeCasts.Edge(ex.Current())))
            {
                m.Add(ex.Current());
            }
        }
    }

    /// <summary>
    /// Removes the triangulations of the faces that have a surface, and the polygons of the edges that have geometry
    /// (with <paramref name="force"/>, all the polygons on triangulations).
    /// </summary>
    internal static void Clean(in Shape shape, bool force = false)
    {
        if (shape.IsDefault)
        {
            return;
        }

        BrepBuilder builder = new BrepBuilder();
        Triangulation? nullTriangulation = null;
        PolygonOnTriangulation? nullPoly = null;

        var shapeMap = new HashSet<Shape>(ShapeHasher.Instance);
        Placement emptyLoc = new Placement();

        var faceIt = new Explorer(shape, ShapeKind.Face);
        for (; faceIt.More(); faceIt.Next())
        {
            Shape faceNoLoc = faceIt.Value();
            faceNoLoc.Location(emptyLoc);
            if (!shapeMap.Add(faceNoLoc))
            {
                // the face has already been processed
                continue;
            }

            Face face = ShapeCasts.Face(faceIt.Current());
            if (!Tool.IsGeometric(face))
            {
                // Do not remove triangulation as there is no surface to recompute it.
                continue;
            }

            Triangulation? triangulation = Tool.Triangulation(face, out Placement loc);
            if (triangulation is null)
            {
                continue;
            }

            // Nullify edges
            // Theoretically, the edges on the face (with surface) may have no geometry
            // (no curve 3d or 2d or both). Such faces should be considered as invalid and
            // are not supported by current implementation. So, both triangulation of the face
            // and polygon on triangulation of the edges are removed unconditionally.
            var edgeIt = new Explorer(face, ShapeKind.Edge);
            for (; edgeIt.More(); edgeIt.Next())
            {
                Edge edge = ShapeCasts.Edge(edgeIt.Current());
                builder.UpdateEdge(edge, nullPoly, triangulation, loc);
            }

            builder.UpdateFace(face, nullTriangulation);
        }

        // Iterate over all edges seeking for 3d polygons
        Polygon3D? nullPoly3d = null;
        var edgeIt2 = new Explorer(shape, ShapeKind.Edge);
        for (; edgeIt2.More(); edgeIt2.Next())
        {
            Edge edge = ShapeCasts.Edge(edgeIt2.Value());
            edge.Location(emptyLoc);

            if (!shapeMap.Add(edge))
            {
                // the edge has already been processed
                continue;
            }

            if (!Tool.IsGeometric(ShapeCasts.Edge(edge)))
            {
                // Do not remove polygon 3d as there is no curve to recompute it.
                continue;
            }

            Polygon3D? poly3d = Tool.Polygon3D(edge, out Placement loc);
            if (poly3d is not null)
            {
                builder.UpdateEdge(edge, nullPoly3d);
            }

            if (force)
            {
                CurveRepresentation cr;
                BrepTEdge te = (BrepTEdge)edge.TShape()!;
                NCollection_List<CurveRepresentation> lcr = te.ChangeCurves();
                var iterCR = new NCollection_List<CurveRepresentation>.Iterator(lcr);
                // find and remove all representations
                while (iterCR.More())
                {
                    cr = iterCR.Value();
                    if (cr.IsPolygonOnTriangulation())
                    {
                        lcr.Remove(iterCR);
                    }
                    else
                    {
                        iterCR.Next();
                    }
                }

                te.Modified(true);
            }
        }
    }

    /// <summary>Removes the surfaces of the faces, the curves of the edges and the unused pcurves.</summary>
    internal static void CleanGeometry(in Shape shape)
    {
        if (shape.IsDefault)
        {
            return;
        }

        BrepBuilder builder = new BrepBuilder();

        for (var faceIt = new Explorer(shape, ShapeKind.Face); faceIt.More(); faceIt.Next())
        {
            Face face = ShapeCasts.Face(faceIt.Current());

            Surface? surface = Tool.Surface(face, out Placement location);

            for (var edgeIt = new Explorer(face, ShapeKind.Edge); edgeIt.More(); edgeIt.Next())
            {
                Edge edge = ShapeCasts.Edge(edgeIt.Current());
                builder.UpdateEdge(edge, (Curve2D?)null, surface, location, Tool.Tolerance(edge));
            }

            builder.UpdateFace(face, (Surface?)null, face.Placement, Tool.Tolerance(face));
        }

        for (var edgeIt2 = new Explorer(shape, ShapeKind.Edge); edgeIt2.More(); edgeIt2.Next())
        {
            Edge edge = ShapeCasts.Edge(edgeIt2.Current());

            builder.UpdateEdge(edge, (Curve3D?)null, new Placement(), Tool.Tolerance(edge));
        }

        RemoveUnusedPCurves(shape);
    }

    /// <summary>Removes the pcurves and continuities on surfaces that none of the shape's faces uses.</summary>
    internal static void RemoveUnusedPCurves(in Shape s)
    {
        var usedSurfaces = new HashSet<object>(ReferenceEqualityComparer.Instance);

        var explo = new Explorer(s, ShapeKind.Face);
        for (; explo.More(); explo.Next())
        {
            Face face = ShapeCasts.Face(explo.Current());
            Surface? surf = Tool.Surface(face, out Placement loc);
            // OCCT's map of handles holds the null handle too; a .NET set doesn't take null, and no curve
            // representation compares its surface with a null surface below except as "not used"
            if (surf is not null)
            {
                usedSurfaces.Add(surf);
            }
            else
            {
                usedSurfaces.Add(NullSurface);
            }
        }

        var emap = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(s, ShapeKind.Edge, emap);

        int i;
        for (i = 1; i <= emap.Count; i++)
        {
            BrepTEdge te = (BrepTEdge)emap[i - 1].TShape()!;
            NCollection_List<CurveRepresentation> lcr = te.ChangeCurves();
            var itrep = new NCollection_List<CurveRepresentation>.Iterator(lcr);
            while (itrep.More())
            {
                bool toRemove = false;

                CurveRepresentation curveRep = itrep.Value();
                if (curveRep.IsCurveOnSurface())
                {
                    Surface? surface = curveRep.Surface();
                    if (!usedSurfaces.Contains((object?)surface ?? NullSurface))
                    {
                        toRemove = true;
                    }
                }
                else if (curveRep.IsRegularity())
                {
                    Surface? surf1 = curveRep.Surface();
                    Surface? surf2 = curveRep.Surface2();
                    toRemove = (!usedSurfaces.Contains((object?)surf1 ?? NullSurface)
                                || !usedSurfaces.Contains((object?)surf2 ?? NullSurface));
                }

                if (toRemove)
                {
                    lcr.Remove(itrep);
                }
                else
                {
                    itrep.Next();
                }
            }
        }
    }

    // Stands for OCCT's null handle in the set of used surfaces
    private static readonly object NullSurface = new();

    /// <summary>
    /// True if every face of the shape has a triangulation with a deflection at most <paramref name="linDefl"/> and
    /// every edge a polygon on it; with <paramref name="toCheckFreeEdges"/>, also every free edge a 3D polygon (or a
    /// polygon on a triangulation) with such a deflection.
    /// </summary>
    public static bool Triangulation(in Shape shape, double linDefl, bool toCheckFreeEdges = false)
    {
        var edgeIter = new Explorer();
        Placement dummyLoc;
        for (var faceIter = new Explorer(shape, ShapeKind.Face); faceIter.More(); faceIter.Next())
        {
            Face face = ShapeCasts.Face(faceIter.Current());
            Triangulation? tri = Tool.Triangulation(face, out dummyLoc);
            if (tri is null || tri.Deflection() > linDefl)
            {
                return false;
            }

            for (edgeIter.Init(face, ShapeKind.Edge); edgeIter.More(); edgeIter.Next())
            {
                Edge edge = ShapeCasts.Edge(edgeIter.Current());
                PolygonOnTriangulation? poly = Tool.PolygonOnTriangulation(edge, tri, dummyLoc);
                if (poly is null)
                {
                    return false;
                }
            }
        }

        if (!toCheckFreeEdges)
        {
            return true;
        }

        Triangulation? edgeTri;
        for (edgeIter.Init(shape, ShapeKind.Edge, ShapeKind.Face); edgeIter.More(); edgeIter.Next())
        {
            Edge edge = ShapeCasts.Edge(edgeIter.Current());
            Polygon3D? polygon = Tool.Polygon3D(edge, out dummyLoc);
            if (polygon is not null)
            {
                if (polygon.Deflection() > linDefl)
                {
                    return false;
                }
            }
            else
            {
                Tool.PolygonOnTriangulation(edge, out PolygonOnTriangulation? poly, out edgeTri, out dummyLoc);
                if (poly is null || edgeTri is null || edgeTri.Deflection() > linDefl)
                {
                    return false;
                }
            }
        }

        return true;
    }

    /// <summary>
    /// Loads the deferred data of the faces' triangulations (the active one if <paramref name="triangulationIdx"/>
    /// is -1, else the one of that index, from 0), activating them if asked. True if any was loaded.
    /// </summary>
    /// <remarks>OCCT's file-system argument is left out, as Poly_Triangulation's (decision 69).</remarks>
    internal static bool LoadTriangulation(in Shape shape, int triangulationIdx = -1, bool toSetAsActive = false)
    {
        Standard_ProgramError_Raise_if(!(triangulationIdx >= -1), "Invalid negative triangulation index!");

        bool wasLoaded = false;
        BrepBuilder builder = new BrepBuilder();
        for (var faceIter = new Explorer(shape, ShapeKind.Face); faceIter.More(); faceIter.Next())
        {
            Face face = ShapeCasts.Face(faceIter.Current());
            Triangulation? triangulation = null;
            if (triangulationIdx == -1)
            {
                // load an active triangulation
                triangulation = Tool.Triangulation(face, out _);
            }
            else
            {
                NCollection_List<Triangulation> triangulations = Tool.Triangulations(face, out _);
                if (triangulationIdx >= triangulations.Extent())
                {
                    // triangulation index is out of range
                    continue;
                }

                int aTriangulationIdx = 0;
                for (var iter = new NCollection_List<Triangulation>.Iterator(triangulations);
                     iter.More();
                     iter.Next(), aTriangulationIdx++)
                {
                    if (aTriangulationIdx != triangulationIdx)
                    {
                        continue;
                    }

                    triangulation = iter.Value();
                    break;
                }
            }

            if (triangulation is null || !triangulation.HasDeferredData)
            {
                // NULL triangulation, already loaded triangulation or triangulation without deferred storage
                // cannot be loaded
                continue;
            }

            if (triangulation.LoadDeferredData())
            {
                wasLoaded = true;
                if (toSetAsActive && (triangulationIdx != -1)) // triangulation is already active
                {
                    builder.UpdateFace(face, triangulation, false);
                }
            }
        }

        return wasLoaded;
    }

    /// <summary>Loads the deferred data of all the faces' triangulations. True if any was loaded.</summary>
    /// <remarks>OCCT's file-system argument is left out, as Poly_Triangulation's (decision 69).</remarks>
    internal static bool LoadAllTriangulations(in Shape shape)
    {
        bool wasLoaded = false;
        for (var faceIter = new Explorer(shape, ShapeKind.Face); faceIter.More(); faceIter.Next())
        {
            Face face = ShapeCasts.Face(faceIter.Current());
            for (var iter = new NCollection_List<Triangulation>.Iterator(Tool.Triangulations(face, out _));
                 iter.More();
                 iter.Next())
            {
                Triangulation triangulation = iter.Value();
                if (triangulation is null || !triangulation.HasDeferredData)
                {
                    // NULL triangulation, already loaded triangulation or triangulation without deferred
                    // storage cannot be loaded
                    continue;
                }

                wasLoaded = triangulation.LoadDeferredData();
            }
        }

        return wasLoaded;
    }

    /// <summary>
    /// Releases the data of the faces' triangulations that have deferred storage (the active one if
    /// <paramref name="triangulationIdx"/> is -1, else the one of that index). True if any was unloaded.
    /// </summary>
    internal static bool UnloadTriangulation(in Shape shape, int triangulationIdx = -1)
    {
        Standard_ProgramError_Raise_if(!(triangulationIdx >= -1), "Invalid negative triangulation index!");

        bool wasUnloaded = false;
        for (var faceIter = new Explorer(shape, ShapeKind.Face); faceIter.More(); faceIter.Next())
        {
            Face face = ShapeCasts.Face(faceIter.Current());
            Triangulation? triangulation = null;
            if (triangulationIdx == -1)
            {
                // unload an active triangulation
                triangulation = Tool.Triangulation(face, out _);
            }
            else
            {
                int aTriangulationIdx = 0;
                NCollection_List<Triangulation> triangulations = Tool.Triangulations(face, out _);
                if (triangulationIdx >= triangulations.Extent())
                {
                    // triangulation index is out of range
                    continue;
                }

                for (var iter = new NCollection_List<Triangulation>.Iterator(triangulations);
                     iter.More();
                     iter.Next(), aTriangulationIdx++)
                {
                    if (aTriangulationIdx != triangulationIdx)
                    {
                        continue;
                    }

                    triangulation = iter.Value();
                    break;
                }
            }

            if (triangulation is null || !triangulation.HasDeferredData)
            {
                // NULL triangulation or triangulation without deferred storage cannot be unloaded
                continue;
            }

            wasUnloaded = triangulation.UnloadDeferredData();
        }

        return wasUnloaded;
    }

    /// <summary>Releases the data of all the faces' triangulations that have deferred storage. True if any was unloaded.</summary>
    internal static bool UnloadAllTriangulations(in Shape shape)
    {
        bool wasUnloaded = false;
        for (var faceIter = new Explorer(shape, ShapeKind.Face); faceIter.More(); faceIter.Next())
        {
            Face face = ShapeCasts.Face(faceIter.Current());
            Triangulation? triangulation;
            for (var iter = new NCollection_List<Triangulation>.Iterator(Tool.Triangulations(face, out _));
                 iter.More();
                 iter.Next())
            {
                triangulation = iter.Value();
                if (triangulation is null || !triangulation.HasDeferredData)
                {
                    // NULL triangulation or triangulation without deferred storage cannot be unloaded
                    continue;
                }

                wasUnloaded = triangulation.UnloadDeferredData();
            }
        }

        return wasUnloaded;
    }

    /// <summary>
    /// Activates the triangulation of index <paramref name="triangulationIdx"/> (from 0) of each face; without
    /// <paramref name="toActivateStrictly"/>, the last one of a face with fewer. True if any was changed.
    /// </summary>
    internal static bool ActivateTriangulation(in Shape shape, int triangulationIdx, bool toActivateStrictly = false)
    {
        Standard_ProgramError_Raise_if(!(triangulationIdx > -1), "Invalid negative triangulation index!");

        bool wasActivated = false;
        BrepBuilder builder = new BrepBuilder();
        for (var faceIter = new Explorer(shape, ShapeKind.Face); faceIter.More(); faceIter.Next())
        {
            Face face = ShapeCasts.Face(faceIter.Current());
            int aTriangulationIdx = triangulationIdx;
            NCollection_List<Triangulation> triangulations = Tool.Triangulations(face, out _);
            int triangulationsNb = triangulations.Extent();
            if (triangulationIdx >= triangulationsNb)
            {
                // triangulation index is out of range
                if (toActivateStrictly)
                {
                    // skip activation
                    continue;
                }

                // use last available
                aTriangulationIdx = triangulationsNb - 1;
            }

            Triangulation? activeTriangulation = null;
            int triangulationIter = 0;
            for (var iter = new NCollection_List<Triangulation>.Iterator(triangulations);
                 iter.More();
                 iter.Next(), triangulationIter++)
            {
                if (triangulationIter != aTriangulationIdx)
                {
                    continue;
                }

                activeTriangulation = iter.Value();
                break;
            }

            if (activeTriangulation is null)
            {
                continue;
            }

            builder.UpdateFace(face, activeTriangulation, false);
            wasActivated = true;
        }

        return wasActivated;
    }

    /// <summary>True if the edge is closed on the face (a seam) and appears twice in it.</summary>
    public static bool IsReallyClosed(in Edge e, in Face f)
    {
        if (!Tool.IsClosed(e, f))
        {
            return false;
        }

        int nbocc = 0;
        var exp = new Explorer();
        for (exp.Init(f, ShapeKind.Edge); exp.More(); exp.Next())
        {
            if (exp.Current().IsSame(e))
            {
                nbocc++;
            }
        }

        return nbocc == 2;
    }

    /// <summary>Whether the face is closed in U and in V: it has a seam along V (U-closed) or along U (V-closed).</summary>
    public static void DetectClosedness(in Face face, out bool uclosed, out bool vclosed)
    {
        uclosed = vclosed = false;

        var explo = new Explorer(face, ShapeKind.Edge);
        for (; explo.More(); explo.Next())
        {
            Edge edge = ShapeCasts.Edge(explo.Current());
            if (Tool.IsClosed(edge, face) && BrepTools.IsReallyClosed(edge, face))
            {
                Curve2D pCurve1 = Tool.CurveOnSurface(edge, face, out double fpar, out double lpar)!;
                Curve2D pCurve2 =
                    Tool.CurveOnSurface(ShapeCasts.Edge(edge.Reversed()), face, out fpar, out lpar)!;
                Point2D point1 = pCurve1.Value(fpar);
                Point2D point2 = pCurve2.Value(fpar);
                bool isUiso = (Math.Abs(point1.X - point2.X) > Math.Abs(point1.Y - point2.Y));
                if (isUiso)
                {
                    uclosed = true;
                }
                else
                {
                    vclosed = true;
                }
            }
        }
    }

    /// <summary>
    /// The deviation of the edge's pcurve on the surface from its 3D curve over [f, l]; raises the edge's tolerance to
    /// it if larger. Returns the tolerance.
    /// </summary>
    internal static double EvalAndUpdateTol(in Edge e,
                                            Curve3D c3d,
                                            Curve2D c2d,
                                            Surface s,
                                            double f,
                                            double l)
    {
        double newtol = 0.0;
        double first = f, last = l;
        // Set first, last to avoid ErrosStatus = 2 because of
        // too strong checking of limits in class CheckCurveOnSurface
        //
        if (!c3d.IsPeriodic)
        {
            first = Max(first, c3d.FirstParameter);
            last = Min(last, c3d.LastParameter);
        }
        if (!c2d.IsPeriodic)
        {
            first = Max(first, c2d.FirstParameter);
            last = Min(last, c2d.LastParameter);
        }
        CurveAdaptorBase geomAdaptorCurve = new CurveAdaptor(c3d, first, last);

        Curve2DAdaptorBase geom2dAdaptorCurve = new CurveAdaptor2D(c2d, first, last);
        SurfaceAdaptor geomAdaptorSurface = new SurfaceAdaptor(s);

        CurveOnSurface adaptor3dCurveOnSurface =
            new CurveOnSurface(geom2dAdaptorCurve, geomAdaptorSurface);

        CheckCurveOnSurface ct = new CheckCurveOnSurface(geomAdaptorCurve);
        ct.Perform(adaptor3dCurveOnSurface);
        if (ct.IsDone)
        {
            newtol = ct.MaxDistance();
        }
        else
        {
            if (ct.ErrorStatus() == 3
                || (ct.ErrorStatus() == 2 && (c3d.IsPeriodic || c2d.IsPeriodic)))
            {
                // Try to estimate by sample points
                int nbint = 22;
                double dt = (last - first) / nbint;
                dt = Max(dt, global::Kerf.Engine.Foundation.Precision.Confusion());
                double d, dmax = 0.0;
                Point2D p2d;
                Point3D pc, ps;
                int cnt = 0;
                double t = first;
                for (; t <= last; t = StepLimit.Moved(t, t + dt))
                {
                    cnt++;
                    c2d.D0(t, out p2d);
                    c3d.D0(t, out pc);
                    s.D0(p2d.X, p2d.Y, out ps);
                    d = ps.DistanceSquaredTo(pc);
                    if (d > dmax)
                    {
                        dmax = d;
                    }
                }
                if (cnt < nbint + 1)
                {
                    t = last;
                    c2d.D0(t, out p2d);
                    c3d.D0(t, out pc);
                    s.D0(p2d.X, p2d.Y, out ps);
                    d = ps.DistanceSquaredTo(pc);
                    if (d > dmax)
                    {
                        dmax = d;
                    }
                }

                newtol = 1.2 * Math.Sqrt(dmax);
            }
        }
        double tol = Tool.Tolerance(e);
        if (newtol > tol)
        {
            tol = newtol;
            BrepBuilder b = new BrepBuilder();
            b.UpdateEdge(e, tol);
        }

        return tol;
    }

    /// <summary>The orientation of the edge in the face.</summary>
    /// <exception cref="ConstructionErrorException">The edge isn't in the face.</exception>
    public static Orientation OriEdgeInFace(in Edge e, in Face f)
    {
        var exp = new Explorer(f.Oriented(Forward), ShapeKind.Edge);

        for (; exp.More(); exp.Next())
        {
            if (exp.Current().IsSame(e))
            {
                return exp.Current().Orientation;
            }
        }

        throw new ConstructionErrorException("BRepTools::OriEdgeInFace");
    }

    // Looks for internal sub-shapes which has to be kept to preserve topological connectivity.
    private static void FindInternalsToKeep(in Shape s,
                                            HashSet<Shape> allNonInternals,
                                            HashSet<Shape> allInternals,
                                            HashSet<Shape> shapesToKeep)
    {
        for (var it = new Iterator(s, true); it.More(); it.Next())
        {
            Shape ss = it.Value();
            FindInternalsToKeep(ss, allNonInternals, allInternals, shapesToKeep);

            if (ss.Orientation == Internal)
            {
                allInternals.Add(ss);
            }
            else
            {
                allNonInternals.Add(ss);
            }

            if (allNonInternals.Contains(ss) && allInternals.Contains(ss))
            {
                shapesToKeep.Add(ss);
            }
        }
    }

    // Removes sub-shapes from the shape
    private static void RemoveShapes(in Shape s, NCollection_List<Shape> ls)
    {
        BrepBuilder bb = new BrepBuilder();
        bool isFree = s.Free();
        s.Free(true);

        for (var it = new NCollection_List<Shape>.Iterator(ls); it.More(); it.Next())
        {
            bb.Remove(s, it.Value());
        }

        s.Free(isFree);
    }

    // Removes recursively all internal sub-shapes from the given shape.
    // Returns true if all sub-shapes have been removed from the shape.
    private static bool RemoveInternalsCore(in Shape s, HashSet<Shape>? shapesToKeep)
    {
        var lRemove = new NCollection_List<Shape>();
        for (var it = new Iterator(s, true); it.More(); it.Next())
        {
            Shape ss = it.Value();
            if (ss.Orientation == Internal)
            {
                if (shapesToKeep is null || !shapesToKeep.Contains(ss))
                {
                    lRemove.Append(ss);
                }
            }
            else
            {
                // OCCT passes the iterator's current shape by non-const reference; only its TShape changes
                if (RemoveInternalsCore(ss, shapesToKeep))
                {
                    lRemove.Append(ss);
                }
            }
        }

        int nbSToRemove = lRemove.Extent();
        if (nbSToRemove != 0)
        {
            RemoveShapes(s, lRemove);
            return (s.ChildCount == 0);
        }

        return false;
    }

    /// <summary>
    /// Removes the INTERNAL sub-shapes of the shape, recursively; without <paramref name="force"/>, keeps those
    /// that connect the remaining sub-shapes.
    /// </summary>
    /// <remarks>Takes the shape by <c>in</c> (OCCT: a non-const reference): only its TShape changes.</remarks>
    internal static void RemoveInternals(in Shape s, bool force = false)
    {
        HashSet<Shape>? pMKeep = null;
        var mKeep = new HashSet<Shape>(ShapeHasher.Instance);
        if (!force)
        {
            // Find all internal sub-shapes which has to be kept to preserve topological connectivity.
            // Note that if the multi-connected shape is not directly contained in some shape,
            // but as a part of bigger sub-shape which will be removed, the multi-connected
            // shape is going to be removed also, breaking topological connectivity.
            // For instance, <theS> is a compound of the face and edge, which does not
            // belong to the face. The face contains internal wire and the edge shares
            // the vertex with one of the vertices of that wire. The vertex is not directly
            // contained in the face, thus will be removed as part of internal wire, and topological
            // connectivity between edge and face will be lost.
            var allNonInternals = new HashSet<Shape>(ShapeHasher.Instance);
            var allInternals = new HashSet<Shape>(ShapeHasher.Instance);
            FindInternalsToKeep(s, allNonInternals, allInternals, mKeep);
            if (mKeep.Count != 0)
            {
                pMKeep = mKeep;
            }
        }

        RemoveInternalsCore(s, pMKeep);
    }

    /// <summary>
    /// Adds to <paramref name="problemShapes"/> the sub-shapes (the shape included) whose own location has a scale
    /// or is negative.
    /// </summary>
    public static void CheckLocations(in Shape s, NCollection_List<Shape> problemShapes)
    {
        if (s.IsDefault)
        {
            return;
        }

        var mapS = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(s, mapS, false, false);

        int i;
        for (i = 1; i <= mapS.Count; ++i)
        {
            Shape anS = mapS[i - 1];
            Placement loc = anS.Placement;
            Transform3D trsf = loc.Transform;
            bool isBadTrsf = trsf.IsNegative
                             || (Math.Abs(Math.Abs(trsf.ScaleFactor) - 1.0) > Placement.ScalePrec());

            if (isBadTrsf)
            {
                problemShapes.Append(anS);
            }
        }
    }
}
