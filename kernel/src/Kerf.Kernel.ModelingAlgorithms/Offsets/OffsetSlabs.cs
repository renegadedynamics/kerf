// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Engine.Booleans.Algo;
using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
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
/// doesn't do; it is served only with round joins, where its offset never comes to that plane, and the wall is then round about the edge.</para>
/// <para>Where a hollow round runs on smoothly from the edge, its wall ends square to the opening at that edge, as an opened face stays open (decision
/// 89313). The slab alone would have it round about the edge and beneath the opening. So there the round is covered too, and of that void what is
/// straight beneath the opening is added.</para>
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

    // Points a side of a moved face at which it is asked whether it strays past its own
    private const int Looks = 12;

    // The sine of the angle by which a face beside an opening may be off straight in, or straight up, and count as that
    private const double Square = 1e-6;

    // The sine of the angle from an opening's plane under which the face beside it runs level with it
    private const double Level = 0.05;

    // Of a solid made, the least part of the thickness cubed for it to be one, and not what is left of two faces that nearly match
    private const double Crumb = 1e-3;

    // How far apart two solids of a wall must be, in the solid's own tolerances, not to be taken to touch; and that many thicknesses are always enough
    private const double Touching = 10, Apart = 1e-3;

    /// <summary>Why no mitred wall is made beside a curved face that rises from an opening at a hollow edge (decision 89305).</summary>
    internal static readonly Diagnostic KnifeEdge = Diagnostic.Error(OffsetDiagnostics.Failed,
        "The hollow solid isn't made with mitred joins: a curved face rises from an opening at a hollow edge, not square to it, so its wall would end there in a knife edge.");

    private static readonly BooleanOptions AsMade = new() { CheckResult = false };

    /// <summary>The wall, or null where it can't be made so. It is still to be checked as any other is.</summary>
    internal static EngineOutcome? Open(Shape given, IReadOnlyList<Face> openings, double distance, OffsetOptions options, List<Face> dropped, CancellationToken cancellationToken)
    {
        double wall = -distance, height = Thick * wall;
        if (!(wall > 0) || openings.Count == 0 || given.AllSolids() is not [var solid] || given.AllFaces().Length != solid.AllFaces().Length
            || openings.Any(static o => new FaceSurfaceAdaptor(o, false).GetType() != SurfaceKind.Plane))
        {
            return null;
        }
        Shape input = solid;
        if (options.Join == JoinKind.Intersection && openings.Any(o => Bends(input, o, wall)))
        {
            return new EngineOutcome(false, static () => default, Failure: KnifeEdge);
        }
        Dictionary<Shape, List<Face>> beside = OffsetPlugs.Beside(input);
        BoundingBox around = input.BoundsOrThrow(optimal: false);
        // Whether some of the solid is above an opening's plane, where a slab may cover it
        bool above = false;
        var corners = new List<(Edge Edge, Vector3D One, Vector3D Other)>();
        var rounds = new List<(Face Round, Vector3D Up)>();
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
                        return options.Join == JoinKind.Intersection ? Kept(input, openings, distance, options, dropped) : null;
                    }
                    if (options.Join == JoinKind.Arc && RisesFrom(edge, openings[i], next, up) && !rounds.Exists(r => r.Round.IsSame(next)))
                    {
                        rounds.Add((next, up));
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
        // Each opening must be on its own, for the void below one's plane not to be asked for above another's; those that share an edge
        // may be together where each lies wholly on or beneath the other's plane
        for (int i = 0; above && i < openings.Count; i++)
        {
            for (int j = i + 1; j < openings.Count; j++)
            {
                bool share = corners.Exists(c => openings[i].AllEdges().Any(e => e.IsSame(c.Edge)) && openings[j].AllEdges().Any(e => e.IsSame(c.Edge)));
                if (share ? !(Beneath(openings[i], openings[j]) && Beneath(openings[j], openings[i]))
                    : !(((Shape)openings[i]).Distance(openings[j]).TryGetValue(out DistanceResult? gap) && gap.Value > 4 * height))
                {
                    return options.Join == JoinKind.Intersection ? Kept(input, openings, distance, options, dropped) : null;
                }
            }
        }

        var slabs = new List<Shape>();
        foreach (Face opening in openings)
        {
            if (!opening.AsShape().Extrude(OffsetPlugs.Normal(opening) * height, null, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? slab))
            {
                return null;
            }
            // A mitred face is carried on past a hollow edge, so the slab may make none but with the faces beside it
            if (options.Join == JoinKind.Intersection && Touches(slab.Shape, input, opening, openings))
            {
                return Kept(input, openings, distance, options, dropped);
            }
            slabs.Add(slab.Shape);
        }
        OffsetOptions careful = options with { CheckResult = true, IntersectAllFaces = true, RemoveInternalEdges = true };
        // Asked first where it is needed, as the solid with its slabs seldom has an offset where the solid has none
        ShapeWithHistory<Shape>? own = null;
        if (above && !OffsetOperations.OffsetOnce(input, distance, careful, scaledToo: false, cancellationToken).TryGetValue(out own))
        {
            return null;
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
            if (rounds.Count > 0)
            {
                // Each round covered as high as the slabs, and of the void beneath only what is straight under an opening
                var covers = new List<Shape>();
                foreach ((Face round, Vector3D up) in rounds)
                {
                    if (!round.AsShape().Extrude(up * height, null, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? cover))
                    {
                        return null;
                    }
                    covers.Add(cover.Shape);
                }
                double deep = around.Minimum.DistanceTo(around.Maximum);
                var beneath = new List<Shape>();
                foreach (Face opening in openings)
                {
                    if (!opening.AsShape().Extrude(OffsetPlugs.Normal(opening) * -deep, null, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? shaft))
                    {
                        return null;
                    }
                    beneath.Add(shaft.Shape);
                }
                if (!BooleanOperations.Fuse([input], [.. slabs, .. covers], AsMade, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? covered)
                    || covered.Shape.AllSolids() is not [var under]
                    || !OffsetOperations.OffsetOnce(under, distance, careful, scaledToo: false, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? open)
                    || !BooleanOperations.Intersect([open.Shape], beneath, AsMade with { Simplify = false }, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? straight)
                    || !BooleanOperations.Fuse([hollow], [straight.Shape], AsMade, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? all))
                {
                    return null;
                }
                Func<Shape, IEnumerable<Shape>> first = images, openImages = OffsetOperations.Images(open.History);
                images = of => first(of).Concat(OffsetPlugs.After(covered.History, of).SelectMany(openImages).SelectMany(x => OffsetPlugs.After(straight.History, x)));
                joined.Add(all.History);
                hollow = all.Shape;
            }
        }
        return Cut(input, openings, distance, hollow, joined, images);
    }

    // Whether an opening lies on or beneath another's plane
    private static bool Beneath(Face opening, Face other)
    {
        Vector3D up = OffsetPlugs.Normal(other);
        Point3D on = other.AllVertices().First().Point;
        return Corners(opening.BoundsOrThrow(optimal: true)).All(c => new Vector3D(on, c).Dot(up) <= 10 * Tolerances.Linear) || opening.AllEdges().All(e =>
            Tool.Curve(e, out double first, out double last) is { } curve && Enumerable.Range(0, Steps + 1).All(k => new Vector3D(on, curve.Value(first + (last - first) * k / Steps)).Dot(up) <= 10 * Tolerances.Linear));
    }

    // Whether a slab touches a kept face that shares no edge with its opening, but at the opening itself, of those nearer the opening than that
    // (a face across a slot or a hole narrower than the wall may be: behind the opening it has no wall, decision 89308)
    private static bool Touches(Shape slab, Shape input, Face opening, IReadOnlyList<Face> openings, double nearer = double.PositiveInfinity)
    {
        Edge[] rim = [.. opening.AllEdges()];
        Vector3D up = OffsetPlugs.Normal(opening);
        Point3D on = opening.AllVertices().First().Point;
        BoundingBox around = slab.BoundsOrThrow(optimal: false).Enlarged(Tolerances.Linear);
        foreach (Face face in input.AllFaces())
        {
            if (openings.Any(o => o.IsSame(face)) || face.AllEdges().Any(e => rim.Any(r => r.IsSame(e))) || !around.Intersects(face.BoundsOrThrow(optimal: false)))
            {
                continue;
            }
            if (double.IsFinite(nearer) && ((Shape)opening).Distance(face).TryGetValue(out DistanceResult? gap) && gap.Value >= nearer)
            {
                continue;
            }
            if (!slab.Distance(face).TryGetValue(out DistanceResult? near) || near.Value <= Tolerances.Linear && Corners(face.BoundsOrThrow(optimal: false)).Any(c => new Vector3D(on, c).Dot(up) > 10 * Tolerances.Linear))
            {
                return true;
            }
        }
        return false;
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
        // An opening the void never comes to is still shut, and the wall would be thin beneath it for nothing
        if (openings.Any(o => !cut.History.IsRemoved(o) && cut.History.Modified(o).Count == 0))
        {
            return null;
        }
        Shape result = walls is [var single] ? single : cut.Shape;
        var history = OffsetPlugs.Recorded(input, openings, images, [], joined, cut.History, result, wall).ToEngine();
        return new EngineOutcome(true, () => result, history);
    }

    // Why a wall of more solids than the input isn't one that was asked for, or null (decision 89307), however it was made. The wall of faces that meet at edges is one solid, so each
    // solid has the whole of one such group of the faces kept, or of more: one that has none is a sliver the cutting left, and a group in two is
    // cut through. And solids that touch, at an edge or a corner or all over a face, are neither one solid nor two
    internal static Diagnostic? Unfounded(Shape input, IReadOnlyCollection<Face> openings, Shape result, ShapeHistory history, double distance, string what)
    {
        IReadOnlyList<Solid> walls = result.AllSolids();
        if (openings.Count == 0 || walls.Count <= Math.Max(1, input.AllSolids().Length))
        {
            return null;
        }
        if (distance > 0)
        {
            return Diagnostic.Error(OffsetDiagnostics.NotConnectedShell, Outwards(what)).WithValue("solids", walls.Count);
        }
        var of = new Dictionary<Shape, int>(ShapeComparer.Same);
        for (int i = 0; i < walls.Count; i++)
        {
            foreach (Face face in walls[i].AsShape().AllFaces())
            {
                of.TryAdd(face, i);
            }
        }
        var held = new bool[walls.Count];
        foreach (Face[] group in Groups(input, openings))
        {
            int[] at = [.. group.SelectMany(f => OffsetPlugs.After(history, f)).Select(f => of.GetValueOrDefault(f, -1)).Distinct()];
            if (at.Length == 0 || at[0] < 0)
            {
                return Refused("one that was asked for isn't among them");
            }
            if (at is not [var only])
            {
                return Refused("the wall of faces that meet at their edges came out in pieces");
            }
            held[only] = true;
        }
        if (Array.IndexOf(held, false) >= 0)
        {
            return Refused("one of them is of no face kept, so it is a sliver and no wall");
        }
        // A corner recorded loosely says nothing of how far apart the solids are: no more than a thousandth of the thickness is taken for touching
        double least = Math.Min(Touching * input.AllVertices().Select(static v => Tool.Tolerance(v)).Append(Tolerances.Linear).Max(), Math.Max(Touching * Tolerances.Linear, Apart * -distance));
        // By their faces, and only those whose boxes come so near: from solid to solid eight bosses on a plate took seconds
        (Face Face, BoundingBox Near)[][] faces = [.. walls.Select(w => w.AsShape().AllFaces().Select(f => (f, f.BoundsOrThrow(optimal: false).Enlarged(least))).ToArray())];
        for (int i = 0; i < walls.Count; i++)
        {
            for (int j = i + 1; j < walls.Count; j++)
            {
                if (faces[i].Any(a => faces[j].Any(b => a.Near.Intersects(b.Near) && !(((Shape)a.Face).Distance(b.Face).TryGetValue(out DistanceResult? gap) && gap.Value > least)))
                    || Within(i, j) || Within(j, i))
                {
                    return Refused("two of them touch, so it is neither one solid nor several");
                }
            }
        }
        return null;

        // Whether one solid lies in the other's material, where their faces may be far apart
        bool Within(int inner, int outer) => walls[inner].AsShape().AllVertices().First().Point is var at && walls[outer].AsShape().BoundsOrThrow(optimal: false).Contains(at)
            && KeptClassifiers.Decided(walls[outer], at, Tolerances.Linear) == Containment.In;

        Diagnostic Refused(string why) => Diagnostic.Error(OffsetDiagnostics.NotConnectedShell,
            $"{what} came out as {walls.Count} solids, and {why}. A slightly different thickness may work.").WithValue("solids", walls.Count);
    }

    /// <summary>Why no wall of several solids is made outwards (decision 89307).</summary>
    internal static string Outwards(string what) =>
        $"{what} couldn't be made: with its openings taken away, the faces kept don't hang together, so the wall would be several solids. Kerf makes such a wall inwards, but not outwards.";

    /// <summary>The faces kept, in groups that share no edge with each other.</summary>
    internal static Face[][] Groups(Shape input, IReadOnlyCollection<Face> openings)
    {
        Face[] kept = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))];
        int[] group = [.. Enumerable.Range(0, kept.Length)];
        int Root(int i)
        {
            while (group[i] != i)
            {
                i = group[i] = group[group[i]];
            }
            return i;
        }
        var first = new Dictionary<Shape, int>(ShapeComparer.Same);
        for (int i = 0; i < kept.Length; i++)
        {
            foreach (Edge edge in kept[i].AllEdges())
            {
                if (!first.TryAdd(edge, i))
                {
                    group[Root(i)] = Root(first[edge]);
                }
            }
        }
        return [.. Enumerable.Range(0, kept.Length).GroupBy(Root).Select(g => g.Select(i => kept[i]).ToArray()).OrderBy(static g => g.Length)];
    }

    // With mitred joins, the solid moved inwards whole but for its openings, which are moved by nothing: the void is what is left. The
    // faces beside them are carried on to them, whichever way they go. Only where a slab doesn't serve, as beside a face that rises
    // from an opening the engine can put the void wrongly
    private static EngineOutcome? Kept(Shape input, IReadOnlyList<Face> openings, double distance, OffsetOptions options, List<Face> dropped)
    {
        if (OffsetLimits.PointUnread(input, distance, openings, "") is not null || OffsetLimits.NotStraight(input, distance, options.Join, options.Tolerance, openings, "") is not null)
        {
            return null;
        }
        // Nor where a face runs on smoothly from an opening and falls away: its wall came out without what lies next to it, after seconds of making and checking it
        Dictionary<Shape, List<Face>> beside = OffsetPlugs.Beside(input);
        if (openings.Any(o => o.AllEdges().Any(e => !Tool.Degenerated(e) && beside[e] is { Count: 2 } two && (two[0].IsSame(o) ? two[1] : two[0]) is var next
            && !openings.Any(x => x.IsSame(next)) && FallsSmoothly(e, o, next, OffsetPlugs.Normal(o)))))
        {
            return null;
        }
        foreach (Face opening in openings)
        {
            if (!opening.AsShape().Extrude(OffsetPlugs.Normal(opening) * (Thick * -distance), null, null).TryGetValue(out ShapeWithHistory<Shape>? slab) || Touches(slab.Shape, input, opening, openings, nearer: -distance))
            {
                return null;
            }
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
            || hollow.AllSolids() is not { Length: > 0 } rooms || rooms.Any(static r => !(r.AsShape().IntegrateVolume().TryGetValue(out double volume) && volume > 0)))
        {
            return null;
        }
        dropped.AddRange(offset.DroppedFaces);
        ShapeImage faces = offset.OffsetFacesFromShapes();
        if (input.AllFaces().Any(f => !openings.Any(o => o.IsSame(f)) && Strays(f, Images(faces, f), input, wall: -distance)))
        {
            return null;
        }
        return Cut(input, openings, distance, hollow, [], of => offset.Generated(of).Concat(offset.Modified(of)));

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

    // Whether a curved face rises from an opening at a hollow edge, and not square to it. Its wall ends at the opening's plane (decision 89306),
    // so there it stands on a wedge, a knife edge at the opening's rim. Until it is said whether that is wanted, no such wall is made (decision 89305)
    private static bool Bends(Shape input, Face opening, double wall)
    {
        Dictionary<Shape, List<Face>> beside = OffsetPlugs.Beside(input);
        Vector3D up = OffsetPlugs.Normal(opening);
        foreach (Edge edge in opening.AllEdges().Where(static e => !Tool.Degenerated(e)))
        {
            Face next = beside[edge].Find(f => !f.IsSame(opening));
            if (next.IsDefault || Tool.Surface(next) is not { } surface || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                return true;
            }
            int k = 0;
            foreach ((Vector3D into, Vector3D away) in Across(edge, opening, next, up))
            {
                Point3D on = curve.Value(first + (last - first) * (k++ + 0.5) / Steps), off = on + away * (wall / 2);
                if (double.IsNaN(into.X) || Math.Abs(away.Dot(into)) > Square && away.Dot(up) > Square
                    && !(surface.TryProjectNearest(off, out var foot) && foot.Point.DistanceTo(off) <= 1e-6 * wall + 10 * Tolerances.Linear))
                {
                    return true;
                }
            }
        }
        return false;
    }

    // Whether a kept face's offset runs on past an edge of the face that stands out, where the next face's offset should have ended it. The
    // engine leaves such a piece where that next face is so short that its own offset came to nothing, and it can shut the opening. Past
    // a hollow edge the offset is rightly carried on
    private static bool Strays(Face face, IEnumerable<Shape> images, Shape input, double wall)
    {
        if (Tool.Surface(face) is not { } surface)
        {
            return true;
        }
        var within = new FClass2d(face, Tolerances.Linear);
        Dictionary<Shape, List<Face>>? beside = null;
        Edge[]? edges = null;
        foreach (Face image in images.Where(static i => i.Type == ShapeKind.Face).Select(static i => (Face)i))
        {
            FaceSurfaceAdaptor moved = new(image, false);
            var inside = new FClass2d(image, Tolerances.Linear);
            BrepTools.UVBounds(image, out double u0, out double u1, out double v0, out double v1);
            for (int k = 0; k < Looks * Looks; k++)
            {
                var at = new Point2D(u0 + (u1 - u0) * (k % Looks + 0.5) / Looks, v0 + (v1 - v0) * (k / Looks + 0.5) / Looks);
                if (inside.Perform(at) != Containment.In || !surface.TryProjectNearest(moved.Value(at.X, at.Y), out var foot) || within.Perform(new Point2D(foot.U, foot.V)) != Containment.Out)
                {
                    continue;
                }
                Vertex mark = ShapeFactory.VertexAt(foot.Point);
                double[] away = [.. (edges ??= [.. face.AllEdges().Where(static e => !Tool.Degenerated(e))]).Select(e => e.Distance(mark).TryGetValue(out DistanceResult? near) ? near.Value : double.PositiveInfinity)];
                double least = away.Min(), close = least + wall / 1000;
                if (least <= wall / 100)
                {
                    continue;
                }
                beside ??= OffsetPlugs.Beside(input);
                if (!edges.Where((e, i) => away[i] <= close).Any(e => beside[e] is not { Count: 2 } two || Hollow(e, face, two[0].IsSame(face) ? two[1] : two[0])))
                {
                    return true;
                }
            }
        }
        return false;

        // Whether two faces meet at an edge that doesn't stand out: a hollow one, one they run on smoothly from, or one that can't be read
        static bool Hollow(Edge edge, Face face, Face next)
        {
            if (Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                return true;
            }
            double at = first + (last - first) * 0.45;
            curve.D1(at, out _, out Vector3D along);
            if (!(along.Magnitude > 1e-12) || OffsetPlugs.NormalAt(edge, face, at) is not { } up || OffsetPlugs.NormalAt(edge, next, at) is not { } normal)
            {
                return true;
            }
            along *= (next.AllEdges().First(e => e.IsSame(edge)).Orientation == Orientation.Reversed ? -1 : 1) / along.Magnitude;
            return normal.Cross(along).Dot(up) >= -Square;
        }
    }

    // Whether the wall of the face beside an opening's edge ends there as a slab has it: straight in from the edge or in beneath
    // the opening; straight up, or leaning over it; round about the edge, as its offset never comes to the opening's plane; or a hollow round, covered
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

    // Whether a face runs on smoothly from an opening's edge and doesn't rise from it, as a rounded top edge's round does
    private static bool FallsSmoothly(Edge edge, Face opening, Face next, Vector3D up) =>
        Across(edge, opening, next, up).All(static x => !double.IsNaN(x.Into.X)) && Across(edge, opening, next, up).All(x => Math.Abs(x.Away.Dot(up)) < Level && x.Away.Dot(x.Into) < 0)
        && !RisesFrom(edge, opening, next, up);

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
