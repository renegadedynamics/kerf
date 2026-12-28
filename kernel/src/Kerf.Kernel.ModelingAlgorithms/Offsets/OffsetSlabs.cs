// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Engine.Booleans.Algo;
using Kerf.Engine.Foundation;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// The wall inwards of a solid opened at flat faces, made without the engine's own way of opening one (decision 89302): for the
/// solids whose whole offset it builds, but not the one with a face left out.
/// </summary>
/// <remarks>
/// <para>A slab thicker than the wall is laid on each opening, and the solid with its slabs is moved inwards whole. The slabs keep the
/// void a wall away from their own outsides, so where an opening was the void comes right through it, and everywhere else it is
/// what it was: a point beneath an opening is within the wall's thickness of a slab's side only if it is of the opening's edge,
/// which the face beside it has too. The wall is the solid less that void.</para>
/// <para>That holds of a face beside an opening that goes straight in from its edge, or in beneath the opening. One that falls away
/// from the edge, as a frustum's side does from its small end, has its wall carried on to the opening's plane, which a slab
/// doesn't do; it is served only with round joins, where its offset never comes to that plane, and the wall is then round about the edge. So it
/// is where a hollow round runs on smoothly from the edge.</para>
/// <para>One that rises from the edge, as the top of a step does beside the riser, is covered by the slab, whose void
/// would then be wrong above the opening's plane: there the void is the solid's own, moved inwards with nothing laid on it, and
/// that of the solid with its slabs only below the plane.</para>
/// </remarks>
internal static class OffsetSlabs
{
    // How far a slab reaches out, in walls: past one, so that the void goes on out of the opening
    private const double Thick = 1.5;

    // Points along an edge at which the face beside it is looked at
    private const int Steps = 8;

    // The sine of the angle by which a face beside an opening may be off straight in, or straight up, and count as that
    private const double Square = 1e-6;

    // The sine of the angle from an opening's plane under which the face beside it runs level with it
    private const double Level = 0.05;

    // Of a solid made, the least part of the thickness cubed for it to be one, and not what is left of two faces that nearly match
    private const double Crumb = 1e-3;

    private static readonly BooleanOptions AsMade = new() { CheckResult = false };

    /// <summary>The wall, or null where it can't be made so. It is still to be checked as any other is.</summary>
    internal static EngineOutcome? Open(Shape given, IReadOnlyList<Face> openings, double distance, OffsetOptions options, CancellationToken cancellationToken)
    {
        double wall = -distance, height = Thick * wall;
        if (!(wall > 0) || openings.Count == 0 || given.AllSolids() is not [var solid] || given.AllFaces().Length != solid.AllFaces().Length
            || openings.Any(static o => new FaceSurfaceAdaptor(o, false).GetType() != SurfaceKind.Plane))
        {
            return null;
        }
        Shape input = solid;
        Dictionary<Shape, List<Face>> beside = OffsetPlugs.Beside(input);
        BoundingBox around = input.BoundsOrThrow(optimal: false);
        // Whether some of the solid is above an opening's plane, where a slab may cover it
        bool above = false;
        var corners = new List<(Edge Edge, Vector3D One, Vector3D Other)>();
        for (int i = 0; i < openings.Count; i++)
        {
            Vector3D up = OffsetPlugs.Normal(openings[i]);
            Point3D on = openings[i].AllVertices().First().Point;
            above |= Corners(around).Any(c => new Vector3D(on, c).Dot(up) > wall / 100);
            foreach (Edge edge in openings[i].AllEdges())
            {
                if (Tool.Degenerated(edge))
                {
                    continue;
                }
                if (beside[edge] is not { Count: 2 } two)
                {
                    return null;
                }
                Face next = two[0].IsSame(openings[i]) ? two[1] : two[0];
                int other = openings.ToList().FindIndex(o => o.IsSame(next));
                if (other < 0)
                {
                    if (!Serves(edge, openings[i], next, up, wall, options.Join))
                    {
                        return options.Join == JoinKind.Intersection ? Kept(input, openings, distance, options) : null;
                    }
                }
                else if (other > i)
                {
                    Vector3D across = OffsetPlugs.Normal(openings[other]);
                    if (!Convex(edge, openings[i], next, up) || !(up.Cross(across).Magnitude > 0.05))
                    {
                        return null;
                    }
                    corners.Add((edge, up, across));
                }
            }
        }
        // Three openings at a corner leave a gap there that no slab fills
        if (corners.SelectMany(static c => c.Edge.AllVertices()).GroupBy(static v => (Shape)v, ShapeComparer.Same).Any(static g => g.Count() > 1))
        {
            return null;
        }
        // Each opening must be on its own, but those that share an edge, for the void below one's plane not to be asked for above another's
        for (int i = 0; above && i < openings.Count; i++)
        {
            for (int j = i + 1; j < openings.Count; j++)
            {
                if (!corners.Exists(c => openings[i].AllEdges().Any(e => e.IsSame(c.Edge)) && openings[j].AllEdges().Any(e => e.IsSame(c.Edge)))
                    && !(((Shape)openings[i]).Distance(openings[j]).TryGetValue(out DistanceResult? gap) && gap.Value > 4 * height))
                {
                    return null;
                }
            }
        }

        OffsetOptions careful = options with { CheckResult = true, IntersectAllFaces = true, RemoveInternalEdges = true };
        // Asked first where it is needed, as the solid with its slabs seldom has an offset where the solid has none
        ShapeWithHistory<Shape>? own = null;
        if (above && !OffsetOperations.OffsetOnce(input, distance, careful, scaledToo: false, cancellationToken).TryGetValue(out own))
        {
            return null;
        }
        var slabs = new List<Shape>();
        foreach (Face opening in openings)
        {
            if (!opening.AsShape().Extrude(OffsetPlugs.Normal(opening) * height, null, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? slab))
            {
                return null;
            }
            slabs.Add(slab.Shape);
        }
        foreach ((Edge edge, Vector3D one, Vector3D other) in corners)
        {
            if (!edge.AsShape().Extrude(one * height, null, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? side)
                || !side.Shape.Extrude(other * height, null, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? block))
            {
                return null;
            }
            slabs.Add(block.Shape);
        }
        // Faces that run on from the solid's own made one with them, so that nothing is left of the opening's edge
        if (!BooleanOperations.Fuse([input], slabs, AsMade, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? laid)
            || laid.Shape.AllSolids() is not [var whole])
        {
            return null;
        }
        if (!OffsetOperations.OffsetOnce(whole, distance, careful, scaledToo: false, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? through))
        {
            return null;
        }
        Func<Shape, IEnumerable<Shape>> throughImages = OffsetOperations.Images(through.History);
        Func<Shape, IEnumerable<Shape>> images = of => OffsetPlugs.After(laid.History, of).SelectMany(throughImages);
        Shape hollow = through.Shape;
        var joined = new List<ShapeHistory>();
        if (own is not null)
        {
            // Below the openings' planes only, and beside it the solid's own offset, where it has one
            var lids = new List<Shape>();
            foreach (Face opening in openings)
            {
                if (Over(opening, height) is not { } lid)
                {
                    return null;
                }
                lids.Add(lid);
            }
            if (!BooleanOperations.Cut([hollow], lids, AsMade with { Simplify = false }, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? below)
                || !BooleanOperations.Fuse([own.Shape], [below.Shape], AsMade, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? both))
            {
                return null;
            }
            Func<Shape, IEnumerable<Shape>> before = images, ownImages = OffsetOperations.Images(own.History);
            images = of => ownImages(of).Concat(before(of).SelectMany(x => OffsetPlugs.After(below.History, x)));
            joined.Add(both.History);
            hollow = both.Shape;
        }
        return Cut(input, openings, distance, hollow, joined, images);
    }

    // The solid less its void
    private static EngineOutcome? Cut(Shape input, IReadOnlyList<Face> openings, double distance, Shape hollow, List<ShapeHistory> joined, Func<Shape, IEnumerable<Shape>> images)
    {
        double wall = -distance;
        if (hollow.AllSolids() is not { Length: > 0 } rooms
            || !BooleanOperations.Cut([input], [.. rooms.Select(static r => (Shape)r)], AsMade with { Simplify = false }, null).TryGetValue(out ShapeWithHistory<Shape>? cut)
            || cut.Shape.AllSolids() is not { Length: > 0 } walls)
        {
            return null;
        }
        if (walls.Length > 1 && walls.Any(w => !(w.AsShape().IntegrateVolume().TryGetValue(out double volume) && volume > Crumb * wall * wall * wall)))
        {
            return null;
        }
        Shape result = walls is [var single] ? single : cut.Shape;
        var history = OffsetPlugs.Recorded(input, openings, images, [], joined, cut.History, result, wall).ToEngine();
        return new EngineOutcome(true, () => result, history);
    }

    // With mitred joins, the solid moved inwards whole but for its openings, which are moved by nothing: the void is what is left. The
    // faces beside them are carried on to them, whichever way they go. Only where a slab doesn't serve, as beside a face that rises
    // from an opening the engine can put the void wrongly
    private static EngineOutcome? Kept(Shape input, IReadOnlyList<Face> openings, double distance, OffsetOptions options)
    {
        if (OffsetLimits.PointUnread(input, distance, openings, "") is not null || OffsetLimits.NotStraight(input, distance, options.Join, options.Tolerance, openings, "") is not null)
        {
            return null;
        }
        var offset = new MakeOffset();
        offset.Initialize(input, distance, options.Tolerance, OffsetMode.Skin, inter: true, selfInter: false, options.Join, thickening: false, removeIntEdges: true);
        foreach (Face opening in openings)
        {
            offset.SetOffsetOnFace(opening, 0);
        }
        try
        {
            offset.MakeOffsetShape();
        }
        catch (Kerf.Engine.Geometry.Library.StraightNotExactException)
        {
            return null;
        }
        if (!offset.IsDone || offset.Shape() is not { IsDefault: false } hollow || Validity.Problem(hollow, "") is not null
            || hollow.AllSolids() is not { Length: > 0 } rooms || rooms.Any(static r => !(r.AsShape().IntegrateVolume().TryGetValue(out double volume) && volume > 0))
            || OffsetRooms.Lost(input, openings, distance, options.Join, offset.DroppedFaces, hollow, isWall: false, "") is not null)
        {
            return null;
        }
        ShapeImage faces = offset.OffsetFacesFromShapes(), edges = offset.OffsetEdgesFromShapes();
        return Cut(input, openings, distance, hollow, [], of => Images(of.Type == ShapeKind.Face ? faces : edges, of));

        static IEnumerable<Shape> Images(ShapeImage from, Shape of)
        {
            var last = new NCollection_List<Shape>();
            if (from.HasImage(of))
            {
                from.LastImage(of, last);
            }
            return last;
        }
    }

    // Whether the wall of the face beside an opening's edge ends there as a slab has it: straight in from the edge or in beneath
    // the opening; straight up, or leaning over it; or round about the edge, as its offset never comes to the opening's plane
    private static bool Serves(Edge edge, Face opening, Face next, Vector3D up, double wall, JoinKind join)
    {
        double least = double.PositiveInfinity;
        bool level = false;
        foreach ((Vector3D into, Vector3D away) in Across(edge, opening, next, up))
        {
            if (double.IsNaN(into.X))
            {
                return false;
            }
            level |= Math.Abs(away.Dot(up)) < Level;
            least = Math.Min(least, away.Dot(into));
        }
        // With mitred joins a face is carried on straight, which comes to the opening's plane sooner or later
        return !level && least >= -Square || join == JoinKind.Arc && double.IsFinite(least) && (level ? RisesFrom(edge, opening, next, up) : NeverReaches(edge, opening, next, up, wall));
    }

    // Whether a face that falls away from an opening's edge is a round wall square to the solid's own, across the opening, whose
    // offset lies all below the opening's plane
    private static bool NeverReaches(Edge edge, Face opening, Face next, Vector3D up, double wall)
    {
        FaceSurfaceAdaptor surface = new(next, false);
        if (surface.GetType() != SurfaceKind.Cylinder || next.Orientation == Orientation.Reversed == surface.Cylinder().CoordinateSystem.IsRightHanded)
        {
            return false;
        }
        Cylinder3D cylinder = surface.Cylinder();
        Point3D on = opening.AllVertices().First().Point;
        return Math.Abs(new Vector3D(cylinder.Axis.Direction).Dot(up)) <= Square
            && -new Vector3D(on, cylinder.Axis.Origin).Dot(up) - (cylinder.Radius - wall) > wall / 100
            && Across(edge, opening, next, up).All(x => x.Away.Dot(up) < 0);
    }

    // Whether a hollow round runs on smoothly from an opening's edge and rises from it, as the round in the corner of a pocket does beside its wall
    private static bool RisesFrom(Edge edge, Face opening, Face next, Vector3D up)
    {
        FaceSurfaceAdaptor surface = new(next, false);
        if (surface.GetType() != SurfaceKind.Cylinder)
        {
            return false;
        }
        Point3D on = opening.AllVertices().First().Point;
        Axis3D axis = surface.Cylinder().Axis;
        return Math.Abs(new Vector3D(axis.Direction).Dot(up)) <= Square && Math.Abs(new Vector3D(on, axis.Origin).Dot(up) - surface.Cylinder().Radius) <= 1e-6 * surface.Cylinder().Radius + 10 * Tolerances.Linear
            && Across(edge, opening, next, up).All(static x => x.Away.Dot(x.Into) < 0);
    }

    // Whether two openings meet at an edge that stands out
    private static bool Convex(Edge edge, Face opening, Face next, Vector3D up) => Across(edge, opening, next, up).All(static x => !double.IsNaN(x.Into.X)) && Across(edge, opening, next, up).All(x => x.Away.Dot(up) < -Square);

    // At points along an edge, the way into the opening, in its plane, and the way into the face beside it, both square to the edge
    private static IEnumerable<(Vector3D Into, Vector3D Away)> Across(Edge edge, Face opening, Face next, Vector3D up)
    {
        var unread = new Vector3D(double.NaN, double.NaN, double.NaN);
        if (Tool.Curve(edge, out double first, out double last) is not { } curve)
        {
            yield return (unread, unread);
            yield break;
        }
        // An edge runs with each of its faces on its left
        double here = opening.AllEdges().First(e => e.IsSame(edge)).Orientation == Orientation.Reversed ? -1 : 1, there = next.AllEdges().First(e => e.IsSame(edge)).Orientation == Orientation.Reversed ? -1 : 1;
        for (int k = 0; k < Steps; k++)
        {
            double at = first + (last - first) * (k + 0.5) / Steps;
            curve.D1(at, out _, out Vector3D along);
            if (!(along.Magnitude > 1e-12) || OffsetPlugs.NormalAt(edge, next, at) is not { } normal)
            {
                yield return (unread, unread);
                yield break;
            }
            along /= along.Magnitude;
            yield return (up.Cross(along * here), normal.Cross(along * there));
        }
    }

    // A box on an opening's plane that holds its slab, and all that is within the slab's height of it, above the plane
    private static Shape? Over(Face opening, double height)
    {
        Vector3D up = OffsetPlugs.Normal(opening), x = new(new FaceSurfaceAdaptor(opening, false).Plane().CoordinateSystem.XDirection), y = up.Cross(x);
        Point3D from = opening.AllVertices().First().Point;
        (double x0, double x1, double y0, double y1) = (double.PositiveInfinity, double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity);
        foreach (Point3D corner in Corners(opening.BoundsOrThrow(optimal: false)))
        {
            Vector3D to = new(from, corner);
            (x0, x1, y0, y1) = (Math.Min(x0, to.Dot(x)), Math.Max(x1, to.Dot(x)), Math.Min(y0, to.Dot(y)), Math.Max(y1, to.Dot(y)));
        }
        double more = 2 * height;
        var frame = new Frame3D(from + x * (x0 - more) + y * (y0 - more), new Direction3D(up), new Direction3D(x));
        return Solid.Box(x1 - x0 + 2 * more, y1 - y0 + 2 * more, 2 * height, frame).TryGetValue(out ShapeWithHistory<Solid>? box) ? box.Shape.AsShape() : null;
    }

    private static IEnumerable<Point3D> Corners(BoundingBox box)
    {
        for (int k = 0; k < 8; k++)
        {
            yield return new Point3D((k & 1) == 0 ? box.Minimum.X : box.Maximum.X, (k & 2) == 0 ? box.Minimum.Y : box.Maximum.Y, (k & 4) == 0 ? box.Minimum.Z : box.Maximum.Z);
        }
    }
}
