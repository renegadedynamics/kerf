// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// The scraps an offset inwards leaves beside what it should make (decision 96152): closed solids of moved faces that lie wholly nearer the
/// solid's surface than the distance.
/// </summary>
/// <remarks>
/// The engine keeps every shell of the moved faces that closes. Past a round face's far side, or where the faces moved past each other, some
/// close where there is no room at all: a castellated bar moved in by 7.124 kept its core and seven slivers of its turrets' rounds. No point of a solid
/// moved inwards is nearer its surface than the distance, whichever the join, so one with no point as far in as that is no part of it. That is proved over
/// the whole of it, by boxes: every box that covers it is either in the reach of one point of the surface, which a distance from its middle shows, or
/// clear of it. The boxes are counted, never timed. What isn't proved is kept, and answers to the checks there are.
/// </remarks>
internal static class OffsetScraps
{
    // How much nearer than the distance every point must be, in distances: far over what a distance is measured to, so a room only just deeper than
    // the wall is never taken for a scrap. And the least of that, in the shapes' own tolerances
    private const double Short = 1e-3, InTolerances = 10;

    // How much wider than the solid's own box the first one is, in distances
    private const double Wider = 0.01;

    // The boxes looked at, at most, for each solid
    private const int Most = 20_000;

    // The smallest box that is parted, half its longest side in reaches. One so small that still isn't decided holds a point just as deep as the reach, about
    // which the boxes would be halved until they ran out. Of 119 scraps proved, none came near it: the smallest was some fifty times as large
    private const double Least = 1e-4;

    /// <summary>The boxes this thread's last proof looked at, for the tests.</summary>
    [ThreadStatic]
    internal static int s_boxes;

    /// <summary>The solids of <paramref name="result"/>, <paramref name="input"/> moved in by <paramref name="distance"/>, that are proved to be scraps:
    /// none where it holds only one.</summary>
    internal static List<Solid> Find(Shape input, double distance, Shape result, CancellationToken cancellationToken)
    {
        // Of several solids, the surface of one may run through another
        if (distance >= 0 || result.Type != ShapeKind.Compound || result.AllSolids() is not { Length: > 1 } solids || input.AllSolids().Length != 1)
        {
            return [];
        }
        Face[] skin = [.. input.AllFaces()];
        // A face within the solid isn't its surface
        if (Array.Exists(skin, static f => f.Orientation is Orientation.Internal or Orientation.External))
        {
            return [];
        }
        var from = new FaceDistances(skin);
        double loose = input.AllVertices().Concat(result.AllVertices()).Select(static v => v.Tolerance).Append(0).Max();
        double reach = Math.Abs(distance) - Math.Max(Short * Math.Abs(distance), InTolerances * loose);
        return reach > 0 ? [.. solids.Where(s => Proved(s, from, reach, cancellationToken))] : [];
    }

    private static bool Proved(Solid solid, FaceDistances from, double reach, CancellationToken cancellationToken)
    {
        try
        {
            return IsScrap(solid, from, reach, cancellationToken);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ExpectedFailures.Is(e) || e is UndecidedPointException)
        {
            // A distance or a side that couldn't be had proves nothing
            return false;
        }
    }

    // Whether every point of a solid is proved to be within reach of the surface
    private static bool IsScrap(Solid solid, FaceDistances from, double reach, CancellationToken cancellationToken)
    {
        s_boxes = 0;
        // A room's own corners say so at once
        if (solid.AllVertices().Any(v => !(from.To(v.Point) < reach)))
        {
            return false;
        }
        // The boxes lie along the longest edge: the way a scrap of a prism runs the surface is as far all along, and it needs no parting that way
        Vector3D along = solid.AllEdges().Where(static e => !e.IsDegenerate).Select(static e => e.AllVertices()).Where(static v => v.Length > 0)
                              .Select(static v => v[^1].Point - v[0].Point).Append(default).MaxBy(static w => w.Magnitude);
        along = along.Magnitude > Tolerances.Linear ? along / along.Magnitude : new Vector3D(0, 0, 1);
        Vector3D aside = along.Cross(Math.Abs(along.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0));
        Vector3D[] ways = [aside / aside.Magnitude, along.Cross(aside / aside.Magnitude), along];
        // Its box in those ways, about its middle and a little larger than it is measured. A box in the world's own would be mostly empty about a scrap that lies
        // across them, and more than can be looked at
        var turn = Transform3D.ChangeOfCoordinates(new CoordinateSystem(new Point3D(), new Direction3D(ways[2]), new Direction3D(ways[0])));
        BoundingBox all = solid.AsShape().Moved(new Placement(turn)).BoundsOrThrow(optimal: true);
        if (all.IsEmpty)
        {
            return false;
        }
        Vector3D reaches = (all.Maximum - all.Minimum) / 2, at = all.Minimum - new Point3D() + reaches;
        double[] whole = [reaches.X + Wider * reach, reaches.Y + Wider * reach, reaches.Z + Wider * reach];
        FaceDistances? own = null;
        var boxes = new Stack<(Point3D Middle, double[] Half)>();
        boxes.Push((new Point3D() + ways[0] * at.X + ways[1] * at.Y + ways[2] * at.Z, whole));
        while (boxes.TryPop(out (Point3D Middle, double[] Half) box))
        {
            if (++s_boxes > Most)
            {
                return false;
            }
            cancellationToken.ThrowIfCancellationRequested();
            if (from.To(box.Middle, out _, out Point3D foot) is not { } away)
            {
                return false;
            }
            // Every point of the box is within reach of one point of the surface where its corners are: how far they are, squared, a way at a time
            double[] off = [.. ways.Select(w => Math.Abs((box.Middle - foot).Dot(w)))];
            double furthest = 0, round = 0;
            for (int i = 0; i < 3; i++)
            {
                furthest += (off[i] + box.Half[i]) * (off[i] + box.Half[i]);
                round += box.Half[i] * box.Half[i];
            }
            if (furthest < reach * reach)
            {
                continue;
            }
            if (away >= reach)
            {
                // Deep enough to be a room: in the solid it is one, and clear of the solid the box is nothing to it
                Containment side = KeptClassifiers.Decided(solid, box.Middle, Tolerances.Linear);
                if (side == Containment.In)
                {
                    return false;
                }
                if (side == Containment.Out && (own ??= new FaceDistances(solid.AsShape().AllFaces())).AllPast(box.Middle, Math.Sqrt(round)))
                {
                    continue;
                }
            }
            if (box.Half.Max() < Least * reach)
            {
                return false;
            }
            // In two, across the way that most puts its corners out of reach
            int across = Enumerable.Range(0, 3).MaxBy(i => box.Half[i] * (2 * off[i] + box.Half[i]));
            double[] half = [.. box.Half];
            half[across] /= 2;
            boxes.Push((box.Middle - ways[across] * half[across], half));
            boxes.Push((box.Middle + ways[across] * half[across], half));
        }
        return true;
    }

    /// <summary>What was made without its scraps, its history with them removed: the one solid where one is left, else a compound of the others. Null where there
    /// are none, or nothing else is left.</summary>
    internal static (ShapeWithHistory<T> Made, List<Solid> Scraps)? Cleared<T>(Shape input, double distance, ShapeWithHistory<T> made, CancellationToken cancellationToken)
        where T : struct, IShape<T>
    {
        Shape result = made.Shape.AsShape();
        List<Solid> scraps = Find(input, distance, result, cancellationToken);
        if (scraps.Count == 0)
        {
            return null;
        }
        Shape[] kept = [.. result.AllSolids().Where(s => !scraps.Any(x => x.IsSame(s))).Select(static s => (Shape)s)];
        var held = new HashSet<Shape>(kept.SelectMany(Parts), ShapeComparer.Same);
        ShapeHistory gone = ShapeHistory.Create(scraps.SelectMany(static s => Parts(s)).Where(p => !held.Contains(p)).Distinct(ShapeComparer.Same)
                                                      .Select(static p => new ShapeHistoryEntry(p, ShapeHistoryKind.Removed, [])));
        return kept.Length > 0 && (kept.Length == 1 ? kept[0] : Compound.Create(kept)).TryAs(out T left) ? (new ShapeWithHistory<T>(left, made.History.Then(gone)), scraps) : null;

        static IEnumerable<Shape> Parts(Shape of) =>
            of.AllFaces().Select(static f => (Shape)f).Concat(of.AllEdges().Select(static e => (Shape)e)).Concat(of.AllVertices().Select(static v => (Shape)v));
    }
}
