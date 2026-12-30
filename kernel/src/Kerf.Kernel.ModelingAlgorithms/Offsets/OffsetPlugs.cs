// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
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

    // How near a round's radius is to the wall, as a part of it, for the round's offset to close to next to nothing
    private const double Near = 1e-2;

    // Points measured of a curved face before the whole of it is
    private const int Measures = 100;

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
        if (openings.Any(o => NeverOpens(input, openings, o, beside, rounded[o], options.Join, -distance)))
        {
            return null;
        }
        // The whole offset is built the careful way whatever was asked for: the quick one fails on rounds the wall is as thick as, and
        // can miss that a face moved in crosses one it doesn't meet
        OffsetOptions careful = options with { CheckResult = true, IntersectAllFaces = true, RemoveInternalEdges = true };
        foreach ((Solid inner, Func<Shape, IEnumerable<Shape>> images, Func<bool> right) in Within(input, openings, distance, careful, beside, cancellationToken))
        {
            if (Through(input, openings, -distance, options, inner, images, rounded, cancellationToken) is { } made && right())
            {
                return made;
            }
        }
        return null;
    }

    // The solid less its inside, let out through the openings, or null where that can't be shown right
    private static EngineOutcome? Through(Shape input, IReadOnlyList<Face> openings, double wall, OffsetOptions options, Solid inner, Func<Shape, IEnumerable<Shape>> images,
                                          Dictionary<Shape, List<Edge>> rounded, CancellationToken cancellationToken)
    {
        var kept = new FaceDistances(input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f))));
        BooleanOptions asMade = new() { CheckResult = false };
        var plugs = new List<(Face Opening, Face Floor, ShapeWithHistory<Shape> Plug)>();
        var joined = new List<ShapeHistory>();
        double carried = 0;
        Shape hollow = inner;
        // One opening after another: where two share a sharp edge, the side of what the first carried out runs on from the face
        // beneath the second and is made one with it, so the second is carried out over the corner between them too
        foreach (Face opening in openings)
        {
            Vector3D up = Normal(opening);
            // Only the openings that share an edge with this one: past a round between two, what the first carried out runs on from
            // the face beneath the second all the same, and there the wall is to stay
            var edges = new HashSet<Shape>(opening.AllEdges().Select(static e => (Shape)e), ShapeComparer.Same);
            Shape[] beside = [.. plugs.Where(p => p.Opening.AllEdges().Any(e => edges.Contains(e))).Select(static p => p.Plug.Shape)];
            (Shape from, List<ShapeHistory> steps) = (hollow, joined);
            if (beside.Length < plugs.Count)
            {
                (from, steps) = (inner, []);
                if (beside.Length > 0)
                {
                    if (!BooleanOperations.Fuse([inner], beside, asMade, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? these))
                    {
                        return null;
                    }
                    (from, steps) = (these.Shape, [these.History]);
                }
            }
            // As they lie in the void, which a history needn't say
            var beneath = new HashSet<Shape>(After(steps, images(opening)), ShapeComparer.Same);
            // The faces of the void that open or will: those beneath the openings, and those already carried out to one's plane
            var opened = new HashSet<Shape>(openings.SelectMany(o => After(steps, images(o))), ShapeComparer.Same);
            Face[] under = [.. from.AllFaces().Where(f => beneath.Contains(f))];
            if (under.Length == 0)
            {
                return null;
            }
            Dictionary<Shape, List<Face>> sides = Beside(from);
            var over = new List<Shape>();
            foreach (Face floor in under)
            {
                if (new FaceSurfaceAdaptor(floor, false).GetType() != SurfaceKind.Plane || !Raised(floor, opening, up * wall)
                    || !floor.AllEdges().All(e => Continues(e, floor, sides, rounded[opening], kept, opened, openings, up * wall))
                    || !floor.AsShape().Extrude(up * wall, null, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? plug)
                    || !floor.IntegrateArea(Measured).TryGetValue(out double area)
                    || !ComesUpIn(floor, opening, up * wall))
                {
                    return null;
                }
                plugs.Add((opening, floor, plug));
                over.Add(plug.Shape);
                carried += area * wall;
            }
            // Joined with their coplanar and coaxial faces made one, as the inside of any other wall is; the solid's own are left alone
            if (!BooleanOperations.Fuse([hollow], over, asMade, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? more))
            {
                return null;
            }
            joined.Add(more.History);
            hollow = more.Shape;
        }
        // A face nearer to what is carried out than the wall is thick would be thinned by it: any but the rounds beside an opening,
        // from which the solid falls away there. One that meets the opening at an angle can come nearer too, where it follows a round
        // down past the opening's edge
        IEnumerable<Face> apart = input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f) || RunsOnFrom(o, f, rounded[o])));
        if (!Apart([.. plugs.Select(static p => (p.Floor, Normal(p.Opening), p.Plug.Shape))], apart, wall * (1 - 1e-3) - options.Tolerance))
        {
            return null;
        }

        // One solid, and no void shut in it that the solid given didn't have
        if (!BooleanOperations.Cut([input], [hollow], asMade with { Simplify = false }, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? cut)
            || cut.Shape.AllSolids() is not { Length: 1 } walls || walls[0].AllShells().Length > input.AllShells().Length)
        {
            return null;
        }
        // The void holds the offset and what is carried out, apart from each other, and all of it is in the solid
        if (!input.IntegrateVolume(Measured).TryGetValue(out double whole) || !inner.AsShape().IntegrateVolume(Measured).TryGetValue(out double inside)
            || !walls[0].AsShape().IntegrateVolume(Measured).TryGetValue(out double left)
            || !(Math.Abs(whole - inside - carried - left) <= 1e-5 * whole))
        {
            return null;
        }

        Shape result = walls[0];
        if (!Parted(result, input, openings, kept, wall))
        {
            return null;
        }
        // Held to what any wall is (decisions 3740 and 3741): no lid to take off an opening, and nothing left on one
        // where no wall reaches, as where the mitred offset beside a hollow edge comes out wrong
        var made = new EngineOutcome(true, () => result, Recorded(input, openings, images, plugs, joined, cut.History, result, wall).ToEngine());
        return OffsetLids.Open(made, input, openings, -wall, options.Join, "") is { IsDone: true } asItIs && ReferenceEquals(asItIs.History, made.History) && OffsetLids.Clear(result, input, openings, -wall, options.Join)
            ? made : null;
    }

    // Whether every face is at least so far from every solid carried out from a floor. Measuring one from a curved face can take half
    // a second, so it is asked only where the solid's box doesn't settle it, nor the two seen along the way it is carried, nor points
    // of the face; the first face that is nearer settles it all
    private static bool Apart(IReadOnlyList<(Face Floor, Vector3D Up, Shape Solid)> solids, IEnumerable<Face> faces, double least)
    {
        Face[] others = [.. faces.OrderBy(static f => new FaceSurfaceAdaptor(f, false).GetType() == SurfaceKind.Plane ? 0 : 1)];
        BoundingBox[] around = [.. others.Select(static f => f.BoundsOrThrow(optimal: false))];
        foreach ((Face floor, Vector3D up, Shape solid) in solids)
        {
            BoundingBox box = solid.BoundsOrThrow(optimal: false);
            for (int k = 0; k < others.Length; k++)
            {
                if (Gap(box, around[k]) < least && !(OffsetProfiles.Between(floor, up, others[k]) >= least)
                    && !(Sampled(solid, box, others[k], least) ?? solid.Distance((Shape)others[k]).TryGetValue(out DistanceResult? near) && near.Value >= least))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // How far two boxes are apart
    private static double Gap(in BoundingBox a, in BoundingBox b)
    {
        static double Between(double from, double to, double start, double end) => Math.Max(0, Math.Max(start - to, from - end));
        double x = Between(a.Minimum.X, a.Maximum.X, b.Minimum.X, b.Maximum.X), y = Between(a.Minimum.Y, a.Maximum.Y, b.Minimum.Y, b.Maximum.Y),
               z = Between(a.Minimum.Z, a.Maximum.Z, b.Minimum.Z, b.Maximum.Z);
        return Math.Sqrt(x * x + y * y + z * z);
    }

    // The same of a curved face by points of it: none of a piece of it is nearer than its middle, less the furthest the piece
    // reaches from there. Null where that doesn't settle it in few enough points, or the surface isn't one whose reach is known
    private static bool? Sampled(Shape solid, in BoundingBox box, Face face, double least)
    {
        FaceSurfaceAdaptor surface = new(face, false);
        double perU, perV;
        switch (surface.GetType())
        {
            case SurfaceKind.Cylinder:
                (perU, perV) = (surface.Cylinder().Radius, 1);
                break;
            case SurfaceKind.Sphere:
                (perU, perV) = (surface.Sphere().Radius, surface.Sphere().Radius);
                break;
            case SurfaceKind.Torus:
                (perU, perV) = (surface.Torus().MajorRadius + surface.Torus().MinorRadius, surface.Torus().MinorRadius);
                break;
            default:
                return null;
        }
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        var pieces = new Stack<(double U, double V, double Du, double Dv)>([((u0 + u1) / 2, (v0 + v1) / 2, (u1 - u0) / 2, (v1 - v0) / 2)]);
        for (int measured = 0; pieces.TryPop(out var piece);)
        {
            (double u, double v, double du, double dv) = piece;
            Point3D p = surface.Value(u, v);
            double reach = Math.Min(perU * du, 2 * perU) + perV * dv;
            if (Gap(box, new BoundingBox(p, p)) - reach >= least)
            {
                continue;
            }
            if (reach < least)
            {
                if (++measured > Measures || !solid.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? near))
                {
                    return null;
                }
                if (near.Value - reach >= least)
                {
                    continue;
                }
            }
            if (reach <= Tolerances.Linear)
            {
                return null;
            }
            pieces.Push(perU * du > perV * dv ? (u - du / 2, v, du / 2, dv) : (u, v - dv / 2, du, dv / 2));
            pieces.Push(perU * du > perV * dv ? (u + du / 2, v, du / 2, dv) : (u, v + dv / 2, du, dv / 2));
        }
        return true;
    }

    // What became of shapes in one step after another, those a step doesn't name staying as they are
    private static IEnumerable<Shape> After(IEnumerable<ShapeHistory> steps, IEnumerable<Shape> of) =>
        steps.Aggregate(of, static (shapes, step) => [.. shapes.SelectMany(x => After(step, x))]);

    internal static IEnumerable<Shape> After(ShapeHistory step, Shape of) => step.IsRemoved(of) ? [] : step.Modified(of) is { Count: > 0 } parts ? parts : [of];

    // Whether a face runs on smoothly from an opening, at one of its rounded edges or at a corner of it
    private static bool RunsOnFrom(Face opening, Face face, List<Edge> rounded)
    {
        if (rounded.Count == 0 || new FaceSurfaceAdaptor(face, false).GetType() == SurfaceKind.Plane)
        {
            return false;
        }
        if (face.AllEdges().Any(e => rounded.Exists(o => o.IsSame(e))))
        {
            return true;
        }
        Vector3D up = Normal(opening);
        Surface surface = Tool.Surface(face)!;
        foreach (Vertex corner in face.AllVertices().Where(v => opening.AllVertices().Any(o => o.IsSame(v))))
        {
            if (surface.TryProjectNearest(corner.Point, out var on))
            {
                new FaceSurfaceAdaptor(face, false).D1(on.U, on.V, out _, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                // No normal at a pole, which is where a round corner comes to the opening's corner
                if (normal.Magnitude <= 1e-12 || Math.Abs(normal.Dot(up)) > (1 - Smooth) * normal.Magnitude)
                {
                    return true;
                }
            }
        }
        return false;
    }

    // Whether what is carried out from a face comes up all within its opening. Beside a hollow edge the mitred offset runs on past
    // the opening's edge, and carried straight out it would cut into the wall there, or come up under a kept face and shut a void in
    private static bool ComesUpIn(Face floor, Face opening, Vector3D rise)
    {
        Surface plane = Tool.Surface(opening)!;
        var inside = new FClass2d(opening, Tolerances.Linear);
        foreach (Edge edge in floor.AllEdges())
        {
            if (Tool.Degenerated(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            for (int k = 0; k <= Steps; k++)
            {
                Point3D p = curve.Value(first + (last - first) * k / Steps) + rise;
                if (!plane.TryProjectNearest(p, out var on) || inside.Perform(new Point2D(on.U, on.V)) == Containment.Out
                    && !((Shape)opening).DistanceWithin(p, 1e-5 * rise.Magnitude + 10 * Tolerances.Linear + 2 * Tool.Tolerance(edge)))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // Whether nothing is left along an edge two openings share, but where the wall of a kept face comes to it
    private static bool Parted(Shape result, Shape input, IReadOnlyList<Face> openings, FaceDistances kept, double wall)
    {
        foreach (Edge edge in input.AllEdges())
        {
            if (Tool.Degenerated(edge) || openings.Count(o => o.AllEdges().Any(e => e.IsSame(edge))) < 2 || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            for (int k = 0; k <= 2 * Steps; k++)
            {
                Point3D p = curve.Value(first + (last - first) * k / (2 * Steps));
                if (result.DistanceWithin(p, 10 * Tolerances.Linear + 2 * Tool.Tolerance(edge)) && !(kept.To(p) <= 2 * wall))
                {
                    return false;
                }
            }
        }
        return true;
    }

    private static bool DistanceWithin(this Shape of, Point3D p, double most) => of.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? near) && near.Value <= most;

    // Whether no offset beneath an opening can be let out through it, which is told before one is made: where a kept face doesn't go
    // straight in from the opening's edge, nor falls away from it as a round, the offset's face beneath doesn't end in a side that
    // goes straight up (Continues), or it runs on past the edge (ComesUpIn). So it is enough that the void does come to such an
    // edge: that a point beneath the edge, or beside a face that slopes the one where its offset meets that of the opening, is in
    // the solid and the wall's thickness from all of it
    private static bool NeverOpens(Shape input, IReadOnlyList<Face> openings, Face opening, Dictionary<Shape, List<Face>> beside, List<Edge> rounded, JoinKind join, double wall)
    {
        Vector3D up = Normal(opening);
        FaceDistances? all = null;
        foreach (Edge edge in opening.AllEdges())
        {
            if (Tool.Degenerated(edge) || rounded.Exists(e => e.IsSame(edge)) || beside[edge].Find(f => !f.IsSame(opening)) is not { IsDefault: false } next
                || openings.Any(o => o.IsSame(next)) || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            double at = first + 0.5 * (last - first);
            curve.D1(at, out Point3D p, out Vector3D along);
            if (NormalAt(edge, next, at) is not { } normal || !(along.Magnitude > 1e-12))
            {
                continue;
            }
            // Into the opening from its edge, which runs with the opening on its left
            Orientation runs = opening.AllEdges().First(e => e.IsSame(edge)).Orientation;
            Vector3D into = up.Cross(runs == Orientation.Reversed ? -along : along) / along.Magnitude;
            double lean = normal.Dot(up), out0 = -normal.Dot(into);
            // Up from the edge, or level with the opening and no round: the void comes beneath it. It is asked a little inside, where the
            // opening alone is near
            Point3D beneath;
            if (out0 < Sloped)
            {
                beneath = p + into * (wall / 20) - up * (wall * (1 + 1e-6));
            }
            else if (Math.Abs(lean) > Sloped && Tool.Surface(next) is { } surface && Meets(surface, normal, p - up * wall, into, wall, lean, out0) is { } there)
            {
                beneath = there;
            }
            else
            {
                continue;
            }
            if ((all ??= new FaceDistances(input.AllFaces())).To(beneath) >= wall * (1 - 1e-6) - Tolerances.Linear
                && input.ClassifyPoint(beneath, Tolerances.Linear).TryGetValue(out Containment state) && state == Containment.In)
            {
                return true;
            }
        }
        return false;
    }

    // How far from straight in, as a sine, a face beside an opening leans before it can't be the side of a wall that goes straight in
    private const double Sloped = 1e-3;

    // Where, across an opening's edge at the wall's depth, a sloping face beside it is the wall's thickness away
    private static Point3D? Meets(Surface surface, Vector3D normal, Point3D from, Vector3D into, double wall, double lean, double away)
    {
        double at = wall * (1 - lean) / away;
        for (int k = 0; k < 8 && Math.Abs(at) < 20 * wall; k++)
        {
            Point3D p = from + into * at;
            if (!surface.TryProjectNearest(p, out var on))
            {
                return null;
            }
            double off = on.Point.DistanceTo(p) - wall;
            if (Math.Abs(off) <= 1e-7 * wall)
            {
                return p;
            }
            at -= off / away;
        }
        return null;
    }

    // The solid offset inwards whole. The two joins make the same of a solid with no concave edge, and each fails on rounds the
    // other builds, so either serves there. At a round's own radius its offset closes to a line, which neither builds: the solid
    // is then offset a little further, where the round is gone, and back again with sharp corners, which is the same
    private static IEnumerable<(Solid Void, Func<Shape, IEnumerable<Shape>> Images, Func<bool> Right)> Within(Shape input, IReadOnlyList<Face> openings, double distance, OffsetOptions options, Dictionary<Shape, List<Face>> beside, CancellationToken cancellationToken)
    {
        ShapeWithHistory<Shape>? Made(Shape of, double by, JoinKind join, bool scaledToo = false) =>
            OffsetOperations.OffsetOnce(of, by, options with { Join = join }, scaledToo, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? made)
            && made.Shape.AllFaces().All(f => f.IntegrateArea().TryGetValue(out double area) && area > Math.Abs(distance) * options.Tolerance) ? made : null;
        (Solid Void, Func<Shape, IEnumerable<Shape>> Images)? Moved(Shape of, double by, JoinKind join) =>
            Made(of, by, join) is { } made && made.Shape.AllSolids() is [var one] ? (one, OffsetOperations.Images(made.History)) : null;

        JoinKind[] joins = Concave(input, beside) ? [options.Join] : [options.Join, options.Join == JoinKind.Arc ? JoinKind.Intersection : JoinKind.Arc];
        // Whether each opening has something of the offset left beneath it
        bool Beneath(Solid inside, Func<Shape, IEnumerable<Shape>> images)
        {
            var faces = new HashSet<Shape>(inside.AsShape().AllFaces().Select(static f => (Shape)f), ShapeComparer.Same);
            return openings.All(o => images(o).Any(faces.Contains));
        }
        // Made again on a scaled copy only where a wall wider than a round takes it away beside a hollow edge: nowhere else did that make
        // one, and it is twice the cost
        bool scaled = joins.Length == 1 && input.AllFaces().Any(f => OffsetLimits.Of(f, distance, sample: false) is { } bend && bend.Radius < -distance);
        bool gone = false;
        foreach (JoinKind join in joins)
        {
            if (Made(input, distance, join, scaled) is { } made)
            {
                if (made.Shape.AllSolids() is not [var one])
                {
                    // Several hollows, of which the smaller would be lost further in
                    yield break;
                }
                Func<Shape, IEnumerable<Shape>> images = OffsetOperations.Images(made.History);
                gone |= !Beneath(one, images);
                yield return (one, images, static () => true);
            }
        }
        // Twice the work and more, and of no use but for such a round, or where a hollow edge leaves one join, which can come out wrong
        // beside a groove; nor there if nothing was left beneath an opening
        if ((gone || joins.Length > 1) && !input.AllFaces().Any(f => OffsetLimits.Of(f, distance) is { } bend && (bend.Whole || !bend.Exact) && Math.Abs(bend.Radius + distance) <= -Near * distance))
        {
            yield break;
        }
        foreach (JoinKind join in joins)
        {
            (Solid Void, Func<Shape, IEnumerable<Shape>> Images)? In(double further) => Moved(input, distance + further, join) is { } there && Beneath(there.Void, there.Images) ? there : null;
            if (In(distance / 16) is not { } deeper || Moved(deeper.Void, -distance / 16, JoinKind.Intersection) is not { } back)
            {
                continue;
            }
            // A hollow too small to be there further in would be lost, and the wall too thick there: so it is done again from a
            // sixteenth as far, which would keep it. Only asked of a hollow that serves otherwise, as it is most of the work
            yield return (back.Void, of => deeper.Images(of).SelectMany(back.Images), () =>
                OffsetVolumes.Check(input, distance, options.Join, back.Void, "The offset", isWall: false, openings: null) is null
                && OffsetVolumes.FacesChecked(input, distance, options.Join, back.Void, [], "The offset", rooms: false, cancellationToken) is null
                && In(distance / 256) is { } less && Holds(back.Void, less.Void)
                && Moved(less.Void, -distance / 256, JoinKind.Intersection) is { } near
                && back.Void.AsShape().IntegrateVolume(Measured).TryGetValue(out double one) && near.Void.AsShape().IntegrateVolume(Measured).TryGetValue(out double other)
                && Math.Abs(one - other) <= 1e-5 * Math.Abs(one));
        }
    }

    // Whether no corner of a void is outside another, which would then have lost a part of it: told before the void is offset back, the
    // slowest step
    private static bool Holds(Solid outer, Solid inner)
    {
        var solid = new SolidClassifier(outer.AsShape());
        FaceDistances? faces = null;
        foreach (Vertex corner in inner.AsShape().AllVertices())
        {
            solid.Perform(corner.Point, 10 * Tolerances.Linear + Tool.Tolerance(corner));
            // A loose corner's own place isn't known
            if (solid.State() == Containment.Out && (faces ??= new FaceDistances(outer.AsShape().AllFaces())).To(corner.Point) > 10 * Tolerances.Linear + 2 * Tool.Tolerance(corner))
            {
                return false;
            }
        }
        return true;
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

    /// <summary>A face's outward unit normal at a point of an edge of it.</summary>
    internal static Vector3D? NormalAt(Edge edge, Face face, double at)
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
    internal static ShapeHistory Recorded(Shape input, IReadOnlyList<Face> openings, Func<Shape, IEnumerable<Shape>> offset, List<(Face Opening, Face Floor, ShapeWithHistory<Shape> Plug)> plugs,
                                         List<ShapeHistory> joined, ShapeHistory cut, Shape result, double wall)
    {
        var present = new HashSet<Shape>(ShapeComparer.Same);
        var given = new HashSet<Shape>(ShapeComparer.Same);
        Hold(result, present);
        Hold(input, given);
        IEnumerable<Shape> Inside(Shape of) => After(joined, [of]).SelectMany(x => After(cut, x)).Where(present.Contains);

        var entries = new List<ShapeHistoryEntry>();
        var said = new HashSet<Shape>(given, ShapeComparer.Same);
        // Of the inside's faces, the face each is the offset of
        var makers = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        foreach (Shape of in given)
        {
            if (of.Type is not (ShapeKind.Face or ShapeKind.Edge or ShapeKind.Vertex))
            {
                continue;
            }
            Shape[] kept = [.. After(cut, of).Where(present.Contains)];
            said.UnionWith(kept);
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
                if (of.Type == ShapeKind.Face)
                {
                    foreach (Shape face in inside.Where(static x => x.Type == ShapeKind.Face))
                    {
                        makers.TryAdd(face, of);
                    }
                }
                if (inside.Length > 0)
                {
                    entries.Add(new ShapeHistoryEntry(of, ShapeHistoryKind.Generated, [.. inside]));
                }
            }
        }
        Dictionary<Shape, List<Face>> round = Beside(result);
        foreach (Shape key in openings.Select(static o => (Shape)o).Distinct(ShapeComparer.Same))
        {
            Shape[] straight = [.. plugs.Where(p => p.Opening.IsSame(key)).SelectMany(static p => p.Plug.Shape.AllFaces()).SelectMany(f => Inside(f)).Distinct(ShapeComparer.Same).Where(x => !said.Contains(x) && !OnOpening((Face)x))];
            if (straight.Length > 0)
            {
                entries.Add(new ShapeHistoryEntry(key, ShapeHistoryKind.Generated, [.. straight]));
                said.UnionWith(straight);
            }
            // The rim's inner edges and corners: each made from the opening's own that the offset's below it was made from, as the
            // engine records them, or where the round took that one with it, from the opening
            (Shape From, Shape Under)[] below = [.. key.AllEdges().Select(static e => (Shape)e).Concat(key.AllVertices().Select(static v => (Shape)v))
                .SelectMany(x => offset(x).Where(y => y.Type == x.Type).Select(y => (x, y)))];
            Vector3D rise = Normal((Face)key) * wall;
            // What the wall ends with on the opening's plane past its edge, as beneath a step's riser: where the opening went
            Plane3D level = new FaceSurfaceAdaptor((Face)key, false).Plane();
            Shape[] past = [.. present.Where(x => x.Type == ShapeKind.Face && !said.Contains(x) && InPlane((Face)x, level))];
            if (past.Length > 0)
            {
                entries.Add(new ShapeHistoryEntry(key, ShapeHistoryKind.Generated, [.. past]));
                said.UnionWith(past);
            }
            foreach (Shape inner in cut.Modified(key).Where(present.Contains).Concat(past).SelectMany(static f => f.AllEdges().Select(static e => (Shape)e).Concat(f.AllVertices().Select(static v => (Shape)v))).Distinct(ShapeComparer.Same))
            {
                if (said.Add(inner))
                {
                    Shape from = below.FirstOrDefault(x => x.Under.Type == inner.Type && Middle(x.Under) is { } low && Middle(inner) is { } high && (low + rise).DistanceTo(high) <= 1e-5 + Tolerances.Linear).From;
                    // Or where the plane meets the offset of the face beside one of its edges, from that edge
                    if (from.IsDefault && inner.Type == ShapeKind.Edge
                        && round[inner].Select(f => makers.GetValueOrDefault(f)).FirstOrDefault(m => !m.IsDefault) is { IsDefault: false } maker
                        && key.AllEdges().Where(e => maker.AllEdges().Any(o => o.IsSame(e))).ToArray() is [var only])
                    {
                        from = only;
                    }
                    entries.Add(new ShapeHistoryEntry(from.IsDefault ? key : from, ShapeHistoryKind.Generated, [inner]));
                }
            }

            // The rim is the opening's, said above
            bool OnOpening(Face x) => cut.Modified(key).Contains(x, ShapeComparer.Same);
        }
        return ShapeHistory.Create(entries);

        static bool InPlane(Face face, Plane3D level) =>
            new FaceSurfaceAdaptor(face, false) is var surface && surface.GetType() == SurfaceKind.Plane
            && face.AllVertices().All(v => Math.Abs(new Vector3D(level.Origin, v.Point).Dot(new Vector3D(level.Axis.Direction))) <= 10 * Tolerances.Linear)
            && new Vector3D(surface.Plane().Axis.Direction).Cross(new Vector3D(level.Axis.Direction)).Magnitude <= 1e-6;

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

    /// <summary>The faces at each edge of a shape.</summary>
    internal static Dictionary<Shape, List<Face>> Beside(Shape shape)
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

    /// <summary>The faces that run on smoothly from a flat opening, falling away from it (<see cref="Rounded"/>).</summary>
    internal static HashSet<Shape> Rounds(Shape input, Face opening, double distance)
    {
        var rounds = new HashSet<Shape>(ShapeComparer.Same);
        if (new FaceSurfaceAdaptor(opening, false).GetType() == SurfaceKind.Plane)
        {
            Dictionary<Shape, List<Face>> beside = Beside(input);
            foreach (Edge edge in opening.AllEdges())
            {
                if (Rounded(edge, opening, beside, distance))
                {
                    rounds.UnionWith(beside[edge].Where(f => !f.IsSame(opening)).Select(static f => (Shape)f));
                }
            }
        }
        return rounds;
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
    // it is the offset of: no further up there than below, as it is past the end of a hole that stops short of the opening
    private static bool Continues(Edge edge, Face floor, Dictionary<Shape, List<Face>> beside, List<Edge> rounded, FaceDistances kept, HashSet<Shape> opened, IReadOnlyList<Face> openings, Vector3D rise)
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
        if (beside[edge].Find(f => !f.IsSame(floor)) is not { IsDefault: false } side || Tool.Surface(side) is not { } surface
            || !along.All(p => Enumerable.Range(1, Steps).All(k => p + rise * ((double)k / Steps) is var up && surface.TryProjectNearest(up, out var on) && on.Point.DistanceTo(up) <= tolerance)))
        {
            return false;
        }
        // Beside another opening there is no wall to measure: its own offset, or its plane where it was carried out before
        if (opened.Contains(side) || openings.Any(o => along.All(p => ((Shape)o).DistanceWithin(p, tolerance) && ((Shape)o).DistanceWithin(p + rise, tolerance))))
        {
            return true;
        }
        return along.All(p => kept.To(p) is { } below && kept.To(p + rise) is { } above && above <= Math.Max(below, rise.Magnitude) * (1 + 1e-3) + tolerance);
    }

    /// <summary>A flat face's outward unit normal.</summary>
    internal static Vector3D Normal(Face plane)
    {
        FaceSurfaceAdaptor surface = new(plane, false);
        BrepTools.UVBounds(plane, out double u0, out double u1, out double v0, out double v1);
        surface.D1((u0 + u1) / 2, (v0 + v1) / 2, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return normal / (plane.Orientation == Orientation.Reversed ? -normal.Magnitude : normal.Magnitude);
    }
}
