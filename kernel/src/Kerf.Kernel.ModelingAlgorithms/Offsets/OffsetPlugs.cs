// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// The wall inwards of a solid opened at a flat face with rounded edges (decision 75003), which the engine can't build: the
/// offsets of the rounds run beneath the opening, tangent to the plane the wall's thickness below it, and never meet it.
/// </summary>
/// <remarks>
/// The void of the wall is the whole solid offset inwards, nothing left open, and, over each opening, the offset's own flat
/// face beneath it carried straight out to the opening's plane. Where the wall is thinner than the round that face has the
/// opening's outline, so the opening is the whole flat face and its walls go straight in from its edge; where it is thicker the
/// rounds are gone from the offset and the walls go on up as they are, leaving a flat rim. The wall is the solid less that void.
/// It is built only where every side of what is carried out is shown to be one of the two (<see cref="Continues"/>), the
/// volumes add up and no other face comes within the wall of it; anything else is left to the engine, whose lid is then refused.
/// </remarks>
internal static class OffsetPlugs
{
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // How close to tangent an edge's faces are along a round: a fitted fillet's are off by its tolerance
    private const double Smooth = 1e-6;

    // Steps along an edge and up a side at which what is claimed of them is measured
    private const int Steps = 8;

    /// <summary>The wall, or null where no opening is a flat face with a rounded edge, or it can't be shown right.</summary>
    internal static EngineOutcome? Open(Shape given, IReadOnlyList<Face> openings, double distance, OffsetOptions options, CancellationToken cancellationToken)
    {
        // A fillet's result is a compound of its one solid, whose offset would be a shell
        if (distance >= 0 || openings.Count == 0 || given.AllSolids() is not [var solid] || given.AllFaces().Length != solid.AllFaces().Length)
        {
            return null;
        }
        Shape input = solid;
        Dictionary<Shape, List<Face>> beside = Beside(input);
        var rounded = new Dictionary<Shape, List<Edge>>(ShapeComparer.Same);
        bool any = false;
        foreach (Face opening in openings)
        {
            FaceSurfaceAdaptor surface = new(opening, false);
            Edge[] smooth = surface.GetType() != SurfaceKind.Plane ? [] : [.. opening.AllEdges().Where(e => Rounded(e, opening, beside, distance))];
            rounded[opening] = [.. smooth];
            any |= smooth.Length > 0;
        }
        if (!any || openings.Any(o => new FaceSurfaceAdaptor(o, false).GetType() != SurfaceKind.Plane))
        {
            return null;
        }
        foreach ((Solid inner, Func<Shape, IEnumerable<Shape>> images) in Within(input, distance, options with { CheckResult = true }, beside, cancellationToken))
        {
            if (Through(input, openings, -distance, options.Tolerance, inner, images, rounded, cancellationToken) is { } made)
            {
                return made;
            }
        }
        return null;
    }

    // The solid less its inside, let out through the openings, or null where that can't be shown right
    private static EngineOutcome? Through(Shape input, IReadOnlyList<Face> openings, double wall, double tolerance, Solid inner, Func<Shape, IEnumerable<Shape>> images,
                                          Dictionary<Shape, List<Edge>> rounded, CancellationToken cancellationToken)
    {
        Dictionary<Shape, List<Face>> sides = Beside(inner);
        var plugs = new List<(Face Opening, ShapeWithHistory<Shape> Plug)>();
        double expected = 0;
        foreach (Face opening in openings)
        {
            Vector3D up = Normal(opening);
            var under = images(opening).Where(static x => x.Type == ShapeKind.Face).Select(static x => (Face)x).ToList();
            if (under.Count == 0)
            {
                return null;
            }
            foreach (Face floor in under)
            {
                if (new FaceSurfaceAdaptor(floor, false).GetType() != SurfaceKind.Plane || !Raised(floor, opening, up * wall)
                    || !floor.AllEdges().All(e => Continues(e, floor, sides, rounded[opening], up * wall))
                    || !floor.AsShape().Extrude(up * wall, null, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? plug)
                    || !floor.IntegrateArea(Measured).TryGetValue(out double area))
                {
                    return null;
                }
                plugs.Add((opening, plug));
                expected += area * wall;
            }
        }
        // A face that meets no opening, nearer to what is carried out than the wall is thick, would be thinned by it
        foreach ((Face opening, ShapeWithHistory<Shape> plug) in plugs)
        {
            var corners = new HashSet<Shape>(opening.AllVertices().Select(static v => (Shape)v), ShapeComparer.Same);
            Shape[] apart = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)) && !f.AllVertices().Any(v => corners.Contains(v))).Select(static f => (Shape)f)];
            if (apart.Length > 0 && !(plug.Shape.Distance(Compound.Create(apart)).TryGetValue(out DistanceResult? near) && near.Value >= wall * (1 - 1e-3) - tolerance))
            {
                return null;
            }
        }

        BooleanOptions asMade = new() { CheckResult = false };
        // Joined with their coplanar and coaxial faces made one, as the inside of any other wall is; the solid's own are left alone
        if (!BooleanOperations.Fuse([inner], [.. plugs.Select(static p => p.Plug.Shape)], asMade, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? hollow)
            || !BooleanOperations.Cut([input], [hollow.Shape], asMade with { Simplify = false }, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? cut)
            || cut.Shape.AllSolids() is not { Length: 1 } walls)
        {
            return null;
        }
        // The void holds the offset and what is carried out, apart from each other, and all of it is in the solid
        if (!input.IntegrateVolume(Measured).TryGetValue(out double whole) || !inner.AsShape().IntegrateVolume(Measured).TryGetValue(out double inside)
            || !walls[0].AsShape().IntegrateVolume(Measured).TryGetValue(out double left)
            || !(Math.Abs(whole - inside - expected - left) <= 1e-5 * whole))
        {
            return null;
        }

        Shape result = walls[0];
        return new EngineOutcome(true, () => result, Recorded(input, openings, images, plugs, hollow.History, cut.History, result, wall).ToEngine());
    }

    // The solid offset inwards whole. The two joins make the same of a solid with no concave edge, and each fails on rounds the
    // other builds, so either serves there. At a round's own radius its offset closes to a line, which neither builds: the solid
    // is then offset a sixteenth further, where the round is gone, and back again with sharp corners, which is the same
    private static IEnumerable<(Solid Void, Func<Shape, IEnumerable<Shape>> Images)> Within(Shape input, double distance, OffsetOptions options, Dictionary<Shape, List<Face>> beside, CancellationToken cancellationToken)
    {
        (Solid Void, Func<Shape, IEnumerable<Shape>> Images)? Moved(Shape of, double by, JoinKind join) =>
            of.Offset(by, options with { Join = join }, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? made) && made.Shape.AllSolids() is [var one]
            && made.Shape.AllFaces().All(f => f.IntegrateArea().TryGetValue(out double area) && area > Math.Abs(distance) * options.Tolerance)
                ? (one, OffsetOperations.Images(made.History)) : null;

        JoinKind[] joins = Concave(input, beside) ? [options.Join] : [options.Join, options.Join == JoinKind.Arc ? JoinKind.Intersection : JoinKind.Arc];
        foreach (JoinKind join in joins)
        {
            if (Moved(input, distance, join) is { } made)
            {
                yield return made;
            }
        }
        double further = distance / 16;
        foreach (JoinKind join in joins)
        {
            if (Moved(input, distance + further, join) is { } deeper && Moved(deeper.Void, -further, JoinKind.Intersection) is { } back
                && OffsetVolumes.Check(input, distance, options.Join, back.Void, "The offset") is null
                && OffsetVolumes.CheckFaces(input, distance, options.Join, back.Void, [], "The offset", cancellationToken) is null)
            {
                yield return (back.Void, of => deeper.Images(of).SelectMany(back.Images));
            }
        }
    }

    // Whether the solid has an edge where its faces meet hollow, or one that can't be told
    private static bool Concave(Shape input, Dictionary<Shape, List<Face>> beside)
    {
        foreach (Edge edge in input.AllEdges())
        {
            if (Tool.Degenerated(edge) || beside[edge].Count < 2)
            {
                continue;
            }
            if (beside[edge] is not [var one, var other] || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                return true;
            }
            for (int k = 1; k < 4; k++)
            {
                double at = first + (last - first) * k / 4;
                curve.D1(at, out Point3D p, out Vector3D along);
                if (NormalAt(edge, one, at) is not { } n || NormalAt(edge, other, at) is not { } m)
                {
                    return true;
                }
                // The way the first face lies from the edge, which runs with that face on its left
                Orientation runs = one.AllEdges().First(e => e.IsSame(edge)).Orientation;
                Vector3D into = n.Cross(runs == Orientation.Reversed ? -along : along);
                if (n.Dot(m) < 1 - Smooth && m.Dot(into) > 0)
                {
                    return true;
                }
            }
        }
        return false;
    }

    private static Vector3D? NormalAt(Edge edge, Face face, double at)
    {
        if (Tool.CurveOnSurface(edge, face, out _, out _) is not { } curve)
        {
            return null;
        }
        Point2D uv = curve.Value(at);
        new FaceSurfaceAdaptor(face, false).D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return normal.Magnitude > 1e-12 ? normal / (face.Orientation == Orientation.Reversed ? -normal.Magnitude : normal.Magnitude) : null;
    }

    // The solid's own faces, edges and vertices, whole or cut; the inside's as made from the faces they are the offset of, as the
    // engine records a wall; and the walls of an opening that go straight in from its edge as made from the opening
    private static ShapeHistory Recorded(Shape input, IReadOnlyList<Face> openings, Func<Shape, IEnumerable<Shape>> offset, List<(Face Opening, ShapeWithHistory<Shape> Plug)> plugs,
                                         ShapeHistory joined, ShapeHistory cut, Shape result, double wall)
    {
        var present = new HashSet<Shape>(ShapeComparer.Same);
        var given = new HashSet<Shape>(ShapeComparer.Same);
        Hold(result, present);
        Hold(input, given);
        IEnumerable<Shape> After(ShapeHistory history, Shape of) => history.IsRemoved(of) ? [] : history.Modified(of) is { Count: > 0 } parts ? parts : [of];
        IEnumerable<Shape> Inside(Shape of) => After(joined, of).SelectMany(x => After(cut, x)).Where(present.Contains);

        var entries = new List<ShapeHistoryEntry>();
        var said = new HashSet<Shape>(given, ShapeComparer.Same);
        foreach (Shape of in given)
        {
            if (of.Type is not (ShapeKind.Face or ShapeKind.Edge or ShapeKind.Vertex))
            {
                continue;
            }
            Shape[] kept = [.. After(cut, of).Where(present.Contains)];
            if (kept.Length == 0)
            {
                entries.Add(new ShapeHistoryEntry(of, ShapeHistoryKind.Removed, []));
            }
            else if (kept is not [var one] || !one.IsSame(of))
            {
                entries.Add(new ShapeHistoryEntry(of, ShapeHistoryKind.Modified, [.. kept]));
            }
            if (!openings.Any(o => o.IsSame(of)))
            {
                Shape[] inside = [.. offset(of).SelectMany(Inside).Distinct(ShapeComparer.Same).Where(x => !given.Contains(x) && !kept.Contains(x, ShapeComparer.Same))];
                said.UnionWith(inside);
                if (inside.Length > 0)
                {
                    entries.Add(new ShapeHistoryEntry(of, ShapeHistoryKind.Generated, [.. inside]));
                }
            }
        }
        foreach (IGrouping<Shape, (Face Opening, ShapeWithHistory<Shape> Plug)> of in plugs.GroupBy(static p => (Shape)p.Opening, ShapeComparer.Same))
        {
            Shape[] straight = [.. of.SelectMany(static p => p.Plug.Shape.AllFaces()).SelectMany(f => Inside(f)).Distinct(ShapeComparer.Same).Where(x => !said.Contains(x) && !OnOpening((Face)x))];
            if (straight.Length > 0)
            {
                entries.Add(new ShapeHistoryEntry(of.Key, ShapeHistoryKind.Generated, [.. straight]));
                said.UnionWith(straight);
            }
            // The rim's inner edges and corners: each made from the opening's own that the offset's below it was made from, as the
            // engine records them, or where the round took that one with it, from the opening
            (Shape From, Shape Under)[] below = [.. of.Key.AllEdges().Select(static e => (Shape)e).Concat(of.Key.AllVertices().Select(static v => (Shape)v))
                .SelectMany(x => offset(x).Where(y => y.Type == x.Type).Select(y => (x, y)))];
            Vector3D rise = Normal((Face)of.Key) * wall;
            foreach (Shape inner in cut.Modified(of.Key).Where(present.Contains).SelectMany(static f => f.AllEdges().Select(static e => (Shape)e).Concat(f.AllVertices().Select(static v => (Shape)v))).Distinct(ShapeComparer.Same))
            {
                if (said.Add(inner))
                {
                    Shape from = below.FirstOrDefault(x => x.Under.Type == inner.Type && Middle(x.Under) is { } low && Middle(inner) is { } high && (low + rise).DistanceTo(high) <= 1e-5 + Tolerances.Linear).From;
                    entries.Add(new ShapeHistoryEntry(from.IsDefault ? of.Key : from, ShapeHistoryKind.Generated, [inner]));
                }
            }

            // The rim is the opening's, said above
            bool OnOpening(Face x) => cut.Modified(of.Key).Contains(x, ShapeComparer.Same);
        }
        return ShapeHistory.Create(entries);

        static void Hold(Shape shape, HashSet<Shape> held)
        {
            if (held.Add(shape))
            {
                for (var it = new Iterator(shape); it.More(); it.Next())
                {
                    Hold(it.Value(), held);
                }
            }
        }
    }

    private static Point3D? Middle(Shape of) =>
        of.Type == ShapeKind.Vertex ? ((Vertex)of).Point : Tool.Curve((Edge)of, out double first, out double last) is { } curve ? curve.Value((first + last) / 2) : null;

    private static Dictionary<Shape, List<Face>> Beside(Shape shape)
    {
        var beside = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        foreach (Face face in shape.AllFaces())
        {
            foreach (Edge edge in face.AllEdges())
            {
                if (!beside.TryGetValue(edge, out List<Face>? faces))
                {
                    beside.Add(edge, faces = []);
                }
                if (!faces.Any(f => f.IsSame(face)))
                {
                    faces.Add(face);
                }
            }
        }
        return beside;
    }

    // Whether an opening's edge is that of a round: the face beside it runs on from the opening all along it, and falls away from
    // the opening's plane into the solid
    private static bool Rounded(Edge edge, Face opening, Dictionary<Shape, List<Face>> beside, double distance)
    {
        if (beside[edge].Find(f => !f.IsSame(opening)) is not { IsDefault: false } next
            || new FaceSurfaceAdaptor(next, false).GetType() == SurfaceKind.Plane
            || Tool.CurveOnSurface(edge, next, out double first, out double last) is not { } on || Tool.Curve(edge, out _, out _) is not { } curve)
        {
            return false;
        }
        Vector3D up = Normal(opening);
        FaceSurfaceAdaptor surface = new(next, false);
        Surface plane = Tool.Surface(opening)!, away = Tool.Surface(next)!;
        var inside = new FClass2d(opening, Tolerances.Linear);
        for (int k = 0; k <= Steps; k++)
        {
            double at = first + (last - first) * k / Steps;
            Point2D uv = on.Value(at);
            surface.D1(uv.X, uv.Y, out Point3D p, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            if (!(normal.Magnitude > 1e-12))
            {
                // A pole, at an end of the edge: the rest of it says
                continue;
            }
            normal = normal / (next.Orientation == Orientation.Reversed ? -normal.Magnitude : normal.Magnitude);
            if (!(normal.Dot(up) > 1 - Smooth))
            {
                return false;
            }
            // A step across the edge, away from the opening
            curve.D1(at, out _, out Vector3D along);
            Vector3D across = up.Cross(along);
            if (!(across.Magnitude > 1e-12))
            {
                continue;
            }
            across = across * (Math.Abs(distance) / 100 / across.Magnitude);
            if (plane.TryProjectNearest(p + across, out var q) && inside.Perform(new Point2D(q.U, q.V)) == Containment.In)
            {
                across = -across;
            }
            if (!away.TryProjectNearest(p + across, out var fallen) || !((fallen.Point - p).Dot(up) < 0))
            {
                return false;
            }
        }
        return true;
    }

    // Whether a face lies on the opening's plane moved in by the wall, looking the same way
    private static bool Raised(Face floor, Face opening, Vector3D rise)
    {
        Surface plane = Tool.Surface(opening)!;
        return floor.AllVertices().All(v => plane.TryProjectNearest(v.Point + rise, out var on) && on.Point.DistanceTo(v.Point + rise) <= Tolerances.Linear + 2 * Tool.Tolerance(v))
            && Normal(floor).Dot(rise) > 0;
    }

    // Whether the side carried out from an edge of the offset's face beneath an opening is right: it comes to a rounded edge of the
    // opening, where the wall is to end; or the offset's own side at that edge goes on up it, the wall's thickness from the face
    // it is the offset of
    private static bool Continues(Edge edge, Face floor, Dictionary<Shape, List<Face>> beside, List<Edge> rounded, Vector3D rise)
    {
        if (Tool.Degenerated(edge))
        {
            return true;
        }
        if (Tool.Curve(edge, out double first, out double last) is not { } curve)
        {
            return false;
        }
        double tolerance = Math.Max(1e-5 * rise.Magnitude, 10 * Tolerances.Linear + 2 * Tool.Tolerance(edge));
        Point3D[] along = [.. Enumerable.Range(0, Steps + 1).Select(k => curve.Value(first + (last - first) * k / Steps))];
        if (along.All(p => rounded.Exists(e => e.Distance(ShapeFactory.VertexAt(p + rise)).TryGetValue(out DistanceResult? near) && near.Value <= tolerance)))
        {
            return true;
        }
        return beside[edge].Find(f => !f.IsSame(floor)) is { IsDefault: false } side && Tool.Surface(side) is { } surface
            && along.All(p => Enumerable.Range(1, Steps).All(k => p + rise * ((double)k / Steps) is var up && surface.TryProjectNearest(up, out var on) && on.Point.DistanceTo(up) <= tolerance));
    }

    private static Vector3D Normal(Face plane)
    {
        FaceSurfaceAdaptor surface = new(plane, false);
        BrepTools.UVBounds(plane, out double u0, out double u1, out double v0, out double v1);
        surface.D1((u0 + u1) / 2, (v0 + v1) / 2, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return normal / (plane.Orientation == Orientation.Reversed ? -normal.Magnitude : normal.Magnitude);
    }
}
