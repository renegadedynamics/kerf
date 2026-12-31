// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// Whether a face or an edge is clear of a curvature-continuous round's space, told piece by piece (lane FSH, decision 195404). The kernel's search for the nearest points places a foot in or out
// of a face by places along the outline, and misses a narrow finger of one trimmed by a spline; of a spline surface it can also be a little too large with nothing said. So nothing
// here is measured: a piece is clear by a box proved to hold it, or dropped as proved outside the face, or halved
internal static partial class FilletLimits
{
    // The most pieces one face or edge is cut into. Past that it isn't shown to be clear, and the round is refused
    private const int MostPieces = 1 << 14;

    // A piece this small that is still not clear is taken to be in the way
    private const double LeastPiece = 0.002;

    // The boxes of small pieces are tightened by no more than this many of their own
    private static readonly ProvedBudget PieceBudget = new(MaxPieces: 16);

    // clear: whether a box is clear of the space. across: how far apart two places are as the space sees them, which way to halve
    private static bool PiecesClear(Shape shape, Func<Box, bool> clear, Func<Point3D, Point3D, double> across) => shape.Type switch
    {
        ShapeKind.Face => PiecesClear(ShapeCasts.Face(shape), clear, across),
        ShapeKind.Edge => PiecesClear(ShapeCasts.Edge(shape), clear, across),
        _ => false,
    };

    private static bool PiecesClear(Edge edge, Func<Box, bool> clear, Func<Point3D, Point3D, double> across)
    {
        double loose = edge.AllVertices().Select(static v => Tool.Tolerance(v)).Append(Tool.Tolerance(edge)).Max();
        if (Tool.Degenerated(edge) || Tool.Curve(edge, out Placement at, out double first, out double last) is not { } given || at.Transform.ScaleFactor != 1 || !(last > first))
        {
            return false;
        }
        var curve = (Curve3D)given.Transformed(at.Transform);
        var pieces = new Stack<(double From, double To)>([(first, last)]);
        for (int made = 0; pieces.TryPop(out (double From, double To) piece); made++)
        {
            if (made >= MostPieces || HeldCurve(curve, piece.From, piece.To, out _, PieceBudget) is not { } box)
            {
                return false;
            }
            box.Enlarge(box.GetGap() + loose);
            if (clear(box))
            {
                continue;
            }
            double middle = (piece.From + piece.To) / 2;
            Point3D m = curve.EvalD0(middle);
            if (!(Math.Max(across(curve.EvalD0(piece.From), m), across(m, curve.EvalD0(piece.To))) > LeastPiece))
            {
                return false;
            }
            pieces.Push((piece.From, middle));
            pieces.Push((middle, piece.To));
        }
        return true;
    }

    private static bool PiecesClear(Face face, Func<Box, bool> clear, Func<Point3D, Point3D, double> across)
    {
        // The range is that of the proved boxes of the outline's curves in the surface's parameters, which the face is within
        if (Tool.Surface(face, out Placement at) is not { } given || at.Transform.ScaleFactor != 1
            || !Kerf.Engine.Measurement.Bounds.ProvedReach(face, out double u0, out double u1, out double v0, out double v1) || !double.IsFinite(u1 - u0 + v1 - v0)
            || Math.Max(Math.Max(Math.Abs(u0), Math.Abs(u1)), Math.Max(Math.Abs(v0), Math.Abs(v1))) >= 1e50)
        {
            return false;
        }
        var surface = (Surface)given.Transformed(at.Transform);
        double loose = face.AllEdges().Select(static e => Tool.Tolerance(e)).Concat(face.AllVertices().Select(static v => Tool.Tolerance(v))).Append(Tool.Tolerance(face)).Max();
        while (surface is TrimmedSurface or OffsetSurface)
        {
            loose += surface is OffsetSurface offset ? Math.Abs(offset.Offset) : 0;
            surface = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : ((OffsetSurface)surface).BasisSurface;
        }
        // Where the outline can't be read so, none of the range is dropped. It is a finite region where the side of the outline that the edges' own sense says is the face's is
        // the side that crossings count as in; one that is all but what its outline holds isn't told here. One place proved in says which side it is, as crossings part the parameters
        // into two sides only; a place that close to the outline may not be told at all, in a narrow finger above all, and that says nothing
        TrimPoints? trim = TrimPoints.Of(face, surface.IsUPeriodic ? surface.UPeriod : 0, surface.IsVPeriodic ? surface.VPeriod : 0);
        if (trim is not null && (trim.ReferencePoints().Select(p => trim.Classify(p.U, p.V)).ToArray() is var sides && (sides.Contains(RegionAnswer.Out) || !sides.Contains(RegionAnswer.In))))
        {
            return false;
        }
        SurfaceBounds? closed = surface is PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface ? new SurfaceBounds(surface) : null;
        var pieces = new Stack<(double U0, double U1, double V0, double V1, bool In)>([(u0, u1, v0, v1, trim is null)]);
        for (int made = 0; pieces.TryPop(out (double U0, double U1, double V0, double V1, bool In) p); made++)
        {
            if (made >= MostPieces || PieceBox(surface, closed, p.U0, p.U1, p.V0, p.V1) is not { } box || box.IsVoid || box.IsOpen)
            {
                return false;
            }
            box.Enlarge(box.GetGap() + loose);
            if (clear(box))
            {
                continue;
            }
            if (!p.In)
            {
                // Outside only where no box of the outline comes near the piece, and a line from it crosses the outline cleanly an even number of times; else it stays
                RegionAnswer where = trim!.Classify(p.U0, p.U1, p.V0, p.V1);
                if (where == RegionAnswer.Out)
                {
                    continue;
                }
                p.In = where == RegionAnswer.In;
            }
            double u = (p.U0 + p.U1) / 2, v = (p.V0 + p.V1) / 2;
            Point3D m = surface.Value(u, v);
            double along = Math.Max(across(surface.Value(p.U0, v), m), across(m, surface.Value(p.U1, v))), over = Math.Max(across(surface.Value(u, p.V0), m), across(m, surface.Value(u, p.V1)));
            if (!(Math.Max(along, over) > LeastPiece))
            {
                return false;
            }
            if (along >= over)
            {
                pieces.Push((p.U0, u, p.V0, p.V1, p.In));
                pieces.Push((u, p.U1, p.V0, p.V1, p.In));
            }
            else
            {
                pieces.Push((p.U0, p.U1, p.V0, v, p.In));
                pieces.Push((p.U0, p.U1, v, p.V1, p.In));
            }
        }
        return true;
    }

    // A box proved to hold a piece of a surface
    private static Box? PieceBox(Surface surface, SurfaceBounds? closed, double u0, double u1, double v0, double v1) => closed is not null ? closed.Box(u0, u1, v0, v1, 0) : surface switch
    {
        BSplineSurface spline => Of(ProvedBounds.Surface(spline, u0, u1, v0, v1, budget: PieceBudget)),
        BezierSurface bezier => Of(ProvedBounds.Surface(bezier, u0, u1, v0, v1, budget: PieceBudget)),
        ExtrusionSurface swept => Along(swept, u0, u1, v0, v1, PieceBudget),
        RevolutionSurface turned => Turned(turned, u0, u1, v0, v1),
        _ => null,
    };

    // The outline's box at the middle of the turn, and as much more as its furthest corner from the axis moves in half the turn
    private static Box? Turned(RevolutionSurface surface, double u0, double u1, double v0, double v1)
    {
        double half = (u1 - u0) / 2;
        if (!(half < Math.PI / 2))
        {
            return Round(surface, v0, v1);
        }
        var outline = (Curve3D)surface.BasisCurve.Transformed(Transform3D.Rotation(surface.Axis, (u0 + u1) / 2));
        if (HeldCurve(outline, v0, v1, out _, PieceBudget) is not { } box)
        {
            return null;
        }
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        Vector3D along = new(surface.Axis.Direction);
        double furthest = 0;
        foreach (double x in new[] { x0, x1 })
        {
            foreach (double y in new[] { y0, y1 })
            {
                foreach (double z in new[] { z0, z1 })
                {
                    furthest = Math.Max(furthest, new Vector3D(surface.Axis.Origin, new Point3D(x, y, z)).Cross(along).Magnitude);
                }
            }
        }
        box.Enlarge(box.GetGap() + 2 * furthest * Math.Sin(half / 2) * (1 + 1e-12));
        return box;
    }

    // Whether a shape's faces and edges are all of the kinds that the kernel's search is believed for: flat, cylinders, cones, balls and rings, trimmed by lines and circles
    private static bool Plain(Shape shape) =>
        shape.AllFaces().All(static f => Untrimmed(Tool.Surface(f, out _)) is PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface
                && f.AllEdges().All(e => PlainOn(e, f) && PlainOn(ShapeCasts.Edge(e.Reversed()), f)))
            && shape.AllEdges().All(static e => Tool.Degenerated(e) || Unbound(Tool.Curve(e, out _, out _, out _)) is LineCurve3D or CircleCurve3D or EllipseCurve3D);

    private static bool PlainOn(Edge edge, Face face)
    {
        Curve2D? curve = Tool.CurveOnSurface(edge, face, out _, out _);
        while (curve is TrimmedCurve2D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        return curve is LineCurve2D or CircleCurve2D;
    }

    private static Surface? Untrimmed(Surface? surface)
    {
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return surface;
    }

    private static Curve3D? Unbound(Curve3D? curve)
    {
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        return curve;
    }
}
