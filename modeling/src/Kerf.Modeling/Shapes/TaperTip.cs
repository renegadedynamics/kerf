// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling;

/// <summary>
/// A taper that ends in a point: a profile every side of which is as far from one point of it (a square, a triangle, a
/// disc), tapered over just the length that brings them there. Its far end has no outline to be drafted or lofted to, so it
/// was refused, though a hair less was made (decision 87607): it is the pyramid or the cone.
/// </summary>
internal static class TaperTip
{
    /// <summary>The point, in the coordinates <paramref name="wire"/> is in, that its sides moved in by <paramref name="moved"/> all come to; null if they don't.</summary>
    /// <param name="wire">The outline.</param>
    /// <param name="moved">How far its sides move in.</param>
    /// <param name="rounded">Whether corners are rounded: those that point in grow a round as the sides move, so there is no point.</param>
    internal static Point3D? Of(Wire wire, double moved, bool rounded)
    {
        var edges = wire.OrderedEdges().ValueOrFailure().ToList();
        if (!(moved > 0) || edges.Count == 0)
            return null;
        if (edges is [var only])
            return only.GeometryKind == GeometryKind.Circle && wire.IsClosed && only.Radius is { } r && Near(r, moved) ? only.ArcCenter : null;
        if (edges.Count < 3 || edges.Any(e => e.GeometryKind != GeometryKind.Line))
            return null;

        // The corners in turn: each the one an edge shares with the next
        var corners = new List<Point3D>();
        for (int i = 0; i < edges.Count; i++)
        {
            var (a, b) = (edges[i].PositionAt(0), edges[i].PositionAt(1));
            var next = edges[(i + 1) % edges.Count];
            double From(Point3D p) => Math.Min(p.DistanceTo(next.PositionAt(0)), p.DistanceTo(next.PositionAt(1)));
            corners.Add(From(a) < From(b) ? a : b);
        }
        double twice = 0, perimeter = 0;
        for (int i = 0; i < corners.Count; i++)
        {
            var (p, q) = (corners[i], corners[(i + 1) % corners.Count]);
            twice += p.X * q.Y - p.Y * q.X;
            perimeter += p.DistanceTo(q);
        }
        // Moved in, a corner that points inwards is the one a round grows at
        if (rounded)
            for (int i = 0; i < corners.Count; i++)
            {
                var (a, b) = (corners[(i + 1) % corners.Count] - corners[i], corners[(i + 2) % corners.Count] - corners[(i + 1) % corners.Count]);
                if ((a.X * b.Y - a.Y * b.X) * twice < 0)
                    return null;
            }
        // Where every side touches one circle, its radius is twice the area over the length round
        var radius = Math.Abs(twice) / perimeter;
        if (!Near(radius, moved))
            return null;
        (double X, double Y, double C) Side(int i)
        {
            var (p, q) = (corners[i % corners.Count], corners[(i + 1) % corners.Count]);
            var (dx, dy, d) = (q.X - p.X, q.Y - p.Y, p.DistanceTo(q));
            var (nx, ny) = (-dy / d * Math.Sign(twice), dx / d * Math.Sign(twice));
            return (nx, ny, nx * p.X + ny * p.Y + radius);
        }
        var (s, t) = (Side(0), Side(1));
        var cross = s.X * t.Y - s.Y * t.X;
        if (Math.Abs(cross) < 1e-9)
            return null;
        var (x, y) = ((s.C * t.Y - t.C * s.Y) / cross, (s.X * t.C - t.X * s.C) / cross);
        return Enumerable.Range(0, corners.Count).Select(Side).All(e => Math.Abs(e.X * x + e.Y * y - e.C) <= Tolerances.Linear)
            ? new Point3D(x, y, corners[0].Z) : null;
    }

    private static bool Near(double radius, double moved) => Math.Abs(radius - moved) <= Tolerances.Linear;

    /// <summary>The profile's solid to the point: its outline ruled to it.</summary>
    internal static Solid Solid(Face profile, Point3D tip)
    {
        var wire = profile.OuterWire().ValueOrFailure();
        var made = (Solid)TopoUtil.MakeLoft([wire.AsShape(), Kerf.Construction.ShapeFactory.VertexAt(tip).AsShape()], true, true, false, out var history);
        return history is null ? made : made.MadeBy(ModelHistory.FromAlgorithm(history, [(Shape)profile], made));
    }
}
