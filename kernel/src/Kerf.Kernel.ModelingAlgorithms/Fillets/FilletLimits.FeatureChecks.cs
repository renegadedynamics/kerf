// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

// The checks of a blend beside features that need no blend of the part without them (lane PIN; decisions 86106 and 86107).
internal static partial class FilletLimits
{
    // An edge a ball rolled along, its faces' whole surfaces, and which way it turns
    private sealed record Roll(Edge Edge, int Turn, (Face Face, FaceSurfaceAdaptor Surface)[] Supports);

    // A face the ball made, between the parameters it has
    private sealed record BallFace(FaceSurfaceAdaptor Surface, bool Reversed, (double U1, double U2, double V1, double V2) Bounds, BoundingBox Box, Roll Roll);

    private static bool IsElementary(FaceSurfaceAdaptor surface) =>
        surface.GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus;

    // Points' feet on a surface that isn't elementary. Its projector keeps its grid of samples from one point to the next (decision 84202), and the same
    // point is asked about for several blended edges with a face in common
    private sealed class SurfaceFeet(Surface surface)
    {
        private readonly Dictionary<Point3D, (double U, double V)?> _known = [];
        private readonly Profile? _profile = Profile.Of(surface);
        private Kerf.Engine.Geometry.Api.ProjectPointOnSurface? _projector;

        public (double U, double V)? Nearest(in Point3D at)
        {
            if (!_known.TryGetValue(at, out (double U, double V)? known))
            {
                known = _profile?.Nearest(at) ?? Whole(at);
                _known[at] = known;
            }
            return known;
        }

        private (double U, double V)? Whole(in Point3D at)
        {
            _projector ??= Of(surface);
            _projector.Perform(at);
            if (_projector.NbPoints() == 0)
            {
                return null;
            }
            _projector.LowerDistanceParameters(out double u, out double v);
            return (u, v);
        }

        private static Kerf.Engine.Geometry.Api.ProjectPointOnSurface Of(Surface surface)
        {
            surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
            var projector = new Kerf.Engine.Geometry.Api.ProjectPointOnSurface();
            projector.Init(surface, u1, u2, v1, v2, Kerf.Engine.Foundation.Precision.Confusion());
            return projector;
        }

        // A spline profile extruded: seen along the direction it's one curve, and the nearest point of that is the foot's. A tenth of the search over both parameters
        private sealed class Profile(ExtrusionSurface surface, Curve3D seen, double first, double last)
        {
            private readonly Kerf.Engine.Geometry.Api.ProjectPointOnCurve _projector = Of(seen, first, last);

            public static Profile? Of(Surface surface)
            {
                if (surface is not ExtrusionSurface { BasisCurve: BSplineCurve3D or BezierCurve3D } extruded)
                {
                    return null;
                }
                extruded.ParameterBounds(out double first, out double last, out _, out _);
                var across = new PlaneSurface(Point3D.Origin, extruded.Direction);
                return Kerf.Engine.Geometry.Projection.GeomProjLib.ProjectOnPlane(extruded.BasisCurve, across, extruded.Direction, true) is { } seen ? new Profile(extruded, seen, first, last) : null;
            }

            // Of the curve's ends too, as the whole surface's search has its borders
            public (double U, double V)? Nearest(in Point3D at)
            {
                Vector3D way = surface.Direction.ToVector();
                Point3D flat = at - (at - Point3D.Origin).Dot(way) * way;
                double u = (seen.EvalD0(first) - flat).Magnitude <= (seen.EvalD0(last) - flat).Magnitude ? first : last;
                _projector.Perform(flat);
                if (_projector.NbPoints() > 0 && _projector.LowerDistance() <= (seen.EvalD0(u) - flat).Magnitude)
                {
                    u = _projector.LowerDistanceParameter();
                }
                return (u, (at - surface.BasisCurve.EvalD0(u)).Dot(way));
            }

            private static Kerf.Engine.Geometry.Api.ProjectPointOnCurve Of(Curve3D seen, double first, double last)
            {
                var projector = new Kerf.Engine.Geometry.Api.ProjectPointOnCurve();
                projector.Init(seen, first, last);
                return projector;
            }
        }
    }

    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<FaceSurfaceAdaptor, SurfaceFeet> FeetOn = [];

    // The foot of the perpendicular from a point on a face's surface, taken whole where it's elementary, and the surface's normal there, not
    // turned as the face is. False where there's none
    private static bool Foot(FaceSurfaceAdaptor surface, in Point3D at, out Point2D uv, out Point3D foot, out Vector3D normal)
    {
        double u, v;
        (uv, foot, normal) = (default, default, default);
        switch (surface.GetType())
        {
            case SurfaceKind.Plane:
                ElSLib.Parameters(surface.Plane(), at, out u, out v);
                break;
            case SurfaceKind.Cylinder:
                ElSLib.Parameters(surface.Cylinder(), at, out u, out v);
                break;
            case SurfaceKind.Cone:
                ElSLib.Parameters(surface.Cone(), at, out u, out v);
                break;
            case SurfaceKind.Sphere:
                ElSLib.Parameters(surface.Sphere(), at, out u, out v);
                break;
            case SurfaceKind.Torus:
                ElSLib.Parameters(surface.Torus(), at, out u, out v);
                break;
            default:
                if (FeetOn.GetValue(surface, static s => new SurfaceFeet(Tool.Surface(s.Face())!)).Nearest(at) is not { } nearest)
                {
                    return false;
                }
                (u, v) = nearest;
                break;
        }
        uv = new Point2D(u, v);
        surface.D1(u, v, out foot, out Vector3D du, out Vector3D dv);
        normal = du.Cross(dv);
        double length = normal.Magnitude;
        if (length <= 1e-12)
        {
            return false;
        }
        normal *= 1 / length;
        return true;
    }

    // Outward, for a face as it lies in its shape
    private static Vector3D Outward(Face face, in Vector3D normal) => face.Orientation == Orientation.Reversed ? normal.Reversed() : normal;

    /// <summary>
    /// Whether a fillet of one radius is what the ball makes of the part without its features, by the ball itself, so with no second blend: every
    /// point looked at of the faces it made is on a ball that touches the whole surfaces of both faces of one edge blended, on the edge's own
    /// side, or of one of them and an end of the other's that isn't a feature's, but for faces that touch no feature; nothing is left of the
    /// edges; and every point the features are known by is on the result, or was in the corner the ball cleared or filled. A ball at rest on the
    /// rim of a hole that is cut through the round touches one of the two and the feature, and doesn't pass; against a pin beside a convex edge
    /// it does, as that stands (decision 86105), if the faces it left meet. False says only that it isn't known (decision 86107).
    /// Beside another round it's held to a distance given (within) and not to what ChFi3d fits, as the ball just gone on up that round is less
    /// off than that (decision 87103). The hollows whose rim a ball rests on are added to a list given (decision 95007): where the ball is off the face
    /// by no more than is allowed it only grazes the rim, and none is.
    /// </summary>
    private static bool Rolled(Shape shape, Shape made, List<Feature> features, Neighbours neighbours, Asked blend, double? within, List<Feature>? hollows = null)
    {
        if (blend.Size is not { } radius || blend.ReachesOf is not RoundKind kind)
        {
            return false;
        }

        // The faces ChFi3d fits are off the ball by more than the tolerance asked, 1.5e-4 of 2.83 on a part of 121 faces
        double allowed = within ?? Math.Max(Math.Max(kind.Options.Tolerances.Approximation3D, 2 * Target(radius)), FitOff * radius);
        var there = new Made(made);
        var rolls = new List<Roll>();
        foreach ((Edge edge, _) in blend.Reaches)
        {
            IReadOnlyList<Face> faces = neighbours.Faces(edge);
            if (Turn(neighbours, edge) is not (var turn and not 0))
            {
                return false;
            }
            rolls.Add(new Roll(edge, turn, [.. faces.Select(static f => (f, new FaceSurfaceAdaptor(f)))]));
            Tool.Range(edge, out double first, out double last);
            foreach (Face face in faces)
            {
                Curve2D along = Tool.CurveOnSurface(edge, face, out _, out _)!;
                for (int i = 0; i < 16; i++)
                {
                    if (there.OnSurface(face, along.Value(first + (last - first) * (i + 0.5) / 16)))
                    {
                        return false;
                    }
                }
            }
        }

        var before = new HashSet<Surface?>(shape.AllFaces().Select(static f => Tool.Surface(f, out _)), ReferenceEqualityComparer.Instance);
        var strips = new List<BallFace>();
        bool rested = false;
        (Shape Face, BoundingBox Box)[] beside = [.. features.SelectMany(static f => f.Faces).Select(f => (f, f.BoundsOrThrow(optimal: false).Enlarged(1e-2 * radius)))];
        var ends = new Dictionary<Shape, List<(Edge Edge, BoundingBox Box)>>(ShapeHasher.Instance);
        var skipped = new HashSet<Shape>(features.SelectMany(static f => f.FootEdges.Concat(f.Faces.SelectMany(static x => x.AllEdges()).Select(static e => (Shape)e))), ShapeHasher.Instance);
        skipped.UnionWith(rolls.Select(static r => (Shape)r.Edge));
        foreach (Face face in made.AllFaces().Where(f => !before.Contains(Tool.Surface(f, out _))))
        {
            Cancellation.ThrowIfRequested();
            var surface = new FaceSurfaceAdaptor(face);
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            BoundingBox box = face.BoundsOrThrow(optimal: false).Enlarged(radius);

            Roll? rolled = null;
            foreach (Point2D uv in Across(face, 3))
            {
                surface.D1(uv.X, uv.Y, out Point3D at, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                if (normal.Magnitude <= 1e-12)
                {
                    continue;
                }
                normal = Outward(face, normal * (1 / normal.Magnitude));
                if (rolled is not null && Touches(rolled, at, normal, face))
                {
                    continue;
                }
                rolled = rolls.Find(r => Touches(r, at, normal, face));
                if (rolled is null)
                {
                    break;
                }
            }
            if (rolled is null)
            {
                // A face the ball left at rest against a feature has a side along it. One that has none, a corner's patch or the ball gone on
                // to a face past the edge's own two, isn't the features' doing
                if (within is not null || face.AllEdges().Any(e => Along(e).Any(p => beside.Any(b => b.Box.Contains(p) && Distance(p, b.Face) <= 1e-2 * radius))))
                {
                    return false;
                }
                continue;
            }
            strips.Add(new BallFace(surface, face.Orientation == Orientation.Reversed, (u1, u2, v1, v2), box, rolled));
        }
        if (strips.Count == 0)
        {
            return false;
        }

        foreach (Feature feature in features)
        {
            if (feature.Spots is not { Count: > 0 } spots)
            {
                return false;
            }
            foreach (Spot spot in spots)
            {
                Containment state = there.State(spot);
                bool cleared = strips.Any(s => s.Box.Contains(spot.At) && Cleared(s, spot.At, allowed));
                if (state == Containment.On ? cleared
                    : !cleared && !strips.Any(s => s.Box.Contains(spot.At) && Cleared(s, spot.At, -allowed)))
                {
                    return false;
                }
            }
        }
        return !rested || Meets(shape, made, blend);

        static IEnumerable<Point3D> Along(Edge edge)
        {
            if (Tool.Degenerated(edge))
            {
                yield break;
            }
            Tool.Range(edge, out double first, out double last);
            var curve = new EdgeCurveAdaptor(edge);
            for (int i = 0; i <= 32; i++)
            {
                yield return curve.Value(first + (last - first) * i / 32);
            }
        }

        // A face's edges that aren't a feature's or blended, or all of a foot's
        List<(Edge Edge, BoundingBox Box)> Ends(in Shape of)
        {
            if (!ends.TryGetValue(of, out List<(Edge Edge, BoundingBox Box)>? own))
            {
                bool foot = of.Type == ShapeKind.Wire;
                ends[of] = own = [.. of.AllEdges().Where(e => (foot || !skipped.Contains(e)) && !Tool.Degenerated(e))
                    .Select(e => (e, e.BoundsOrThrow(optimal: false).Enlarged(radius + allowed)))];
            }
            return own;
        }

        // Whether the ball that made a point, on the edge's side of it, touches both faces' surfaces. The blend's face looks where the ball is not at a
        // convex edge, and into the ball at a concave one
        bool Touches(Roll roll, in Point3D at, in Vector3D outward, Face made)
        {
            Point3D center = at + outward * (roll.Turn * radius);
            Face? off = null;
            foreach ((Face face, FaceSurfaceAdaptor surface) in roll.Supports)
            {
                if (!Foot(surface, center, out _, out Point3D foot, out Vector3D normal)
                    || (center - foot - Outward(face, normal) * (roll.Turn * radius)).Magnitude > allowed)
                {
                    if (off is not null)
                    {
                        return false;
                    }
                    off = face;
                }
            }

            // Where one face is too narrow for its contact, the ball goes on round the face's own end, with or without the features. The end is where
            // the section square to the edge blended meets it, so it can be inside the ball, and is known as a side of the ball's face
            if (off is not { } narrow || Ends(narrow).Any(e => Rests(e)))
            {
                return true;
            }

            // Or it came to rest against what stands beside a convex edge, or a hollow beside a concave one, for which no other answer is known
            // (decisions 3186 and 86105): not on a foot that slopes or is rounded, as the ball rests above it
            if (features.Find(f => f.Volume > 0 == roll.Turn < 0 && f.Leaning.Count == 0
                && f.Feet.Any(x => x.Support.IsSame(narrow) && Ends(x.Foot).Any(e => Rests(e)))) is not { } on)
            {
                return false;
            }
            rested = true;
            if (on.Volume < 0 && hollows?.Contains(on) == false)
            {
                hollows.Add(on);
            }
            return true;

            bool Rests((Edge Edge, BoundingBox Box) e) => e.Box.Contains(center) && Distance(center, e.Edge) <= radius + allowed
                && made.AllEdges().Any(own => !Tool.Degenerated(own) && Distance(Along(own).ElementAt(16), e.Edge) <= allowed);
        }

        // Whether a point is in the corner between a strip and its two faces, by more than a margin off the strip
        bool Cleared(BallFace strip, in Point3D at, double margin)
        {
            if (!Foot(strip.Surface, at, out Point2D uv, out Point3D foot, out Vector3D normal))
            {
                return false;
            }
            Vector3D off = at - foot;
            double beyond = -strip.Roll.Turn * off.Dot(strip.Reversed ? normal.Reversed() : normal);
            if (!(beyond > margin) || !Within(uv.X, strip.Bounds.U1, strip.Bounds.U2, strip.Surface.IsUPeriodic ? strip.Surface.UPeriod() : 0)
                || !Within(uv.Y, strip.Bounds.V1, strip.Bounds.V2, strip.Surface.IsVPeriodic ? strip.Surface.VPeriod() : 0))
            {
                return false;
            }
            foreach ((Face face, FaceSurfaceAdaptor surface) in strip.Roll.Supports)
            {
                if (!Foot(surface, at, out _, out Point3D on, out Vector3D up) || strip.Roll.Turn * (at - on).Dot(Outward(face, up)) < -allowed)
                {
                    return false;
                }
            }
            return true;
        }

        static bool Within(double t, double low, double high, double period)
        {
            double slack = 1e-9 * Math.Max(1, high - low);
            if (period > 0)
            {
                t = low - slack + (((t - low + slack) % period) + period) % period;
            }
            return t >= low - slack && t <= high + slack;
        }
    }

    /// <summary>
    /// Whether the faces a ball at rest against a feature left meet: no corner or edge of what it made is looser than a small part of the ball, or
    /// than the shape was. Where two pins run into each other the ball stops against one and starts against the other further on, and the two faces
    /// were joined at a corner 0.3 wide; the solid checks as valid, and is open there, so points over the top were inside it (decision 86106).
    /// </summary>
    private static bool Meets(Shape shape, Shape made, Asked blend) => Loose(shape, made, blend).Count == 0;

    // The corners and the edges' middles of what the blend made that are looser than that, and how loose
    private static List<(Point3D At, double Wide)> Loose(Shape shape, Shape made, Asked blend)
    {
        var before = new HashSet<Shape>(shape.AllVertices().Select(static v => (Shape)v).Concat(shape.AllEdges().Select(static e => (Shape)e)), ShapeHasher.Instance);
        // Nor than ChFi3d makes any: it gives its corners 1e-5 at the least, and what it fits its tolerance, whatever the ball
        double made3D = blend.ReachesOf is RoundKind kind ? Math.Max(1e-5, kind.Options.Tolerances.Approximation3D) : 1e-5;
        double most = Math.Max(Math.Max(Loosest * blend.Largest, 2 * made3D), before.Max(static s => LoosenessOf(s)));
        return [.. made.AllVertices().Select(static v => (Shape)v).Concat(made.AllEdges().Select(static e => (Shape)e)).Where(s => !before.Contains(s) && !(LoosenessOf(s) <= most))
            .Select(static s => (Middle(s), LoosenessOf(s)))];

        static Point3D Middle(Shape s)
        {
            if (s.Type == ShapeKind.Vertex)
            {
                return Tool.Pnt(ShapeCasts.Vertex(s));
            }
            Edge edge = ShapeCasts.Edge(s);
            if (Tool.Degenerated(edge))
            {
                return Tool.Pnt(edge.AllVertices()[0]);
            }
            Tool.Range(edge, out double first, out double last);
            return new EdgeCurveAdaptor(edge).Value((first + last) / 2);
        }

        static double LoosenessOf(Shape s) => s.Type == ShapeKind.Vertex ? Tool.Tolerance(ShapeCasts.Vertex(s)) : Tool.Tolerance(ShapeCasts.Edge(s));
    }

    /// <summary>
    /// A failure where a fillet's faces don't meet beside what its ball came to rest against: a corner or an edge it made, looser than <see
    /// cref="Meets"/> takes, on an edge at the foot of what stands beside a convex edge blended, or of what is sunk beside a concave one. For all of a
    /// part that isn't a feature that can be taken off, as two pins across a cylinder's seam, and where the results agreed: a post a
    /// thousandth of the radius nearer than clear leaves a corner 0.003 wide, too little for the volumes to tell (decision 86110).
    /// </summary>
    private static Diagnostic? OpenAtFoot(Shape shape, Shape made, Asked blend)
    {
        if (blend.What != "fillet" || Loose(shape, made, blend) is not { Count: > 0 } loose)
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        // An edge that ends where a blended one does isn't reached: the corner there is the blend's own, as wide as its patch was fitted
        var asked = new HashSet<Shape>(blend.Reaches.SelectMany(static r => r.Edge.AllVertices().Select(static v => (Shape)v).Append(r.Edge)), ShapeHasher.Instance);
        foreach ((Edge edge, _) in blend.Reaches)
        {
            int turn = Turn(neighbours, edge);
            if (turn == 0)
            {
                continue;
            }
            foreach (Face support in neighbours.Faces(edge))
            {
                foreach (Edge foot in support.AllEdges().Where(e => !asked.Contains(e) && !Tool.Degenerated(e) && !e.AllVertices().Any(v => asked.Contains(v))))
                {
                    Cancellation.ThrowIfRequested();
                    foreach ((Point3D at, double wide) in loose)
                    {
                        if (foot.BoundsOrThrow(optimal: false).Enlarged(wide).Contains(at) && Distance(at, foot) <= wide && Turn(neighbours, foot) == -turn)
                        {
                            return Diagnostic.Error(FilletDiagnostics.ReachesFeature,
                                $"{Start(blend)}: at the foot of the one {(turn < 0 ? "standing on" : "sunk in")} it at {At(at)}, the round's faces don't meet. A smaller {SizeName(blend)} may keep clear of it.")
                                .WithShapes([.. blend.Edges.Select(static e => (Shape)e), support]);
                        }
                    }
                }
            }
        }
        return null;
    }

    // A point of the foot of what a gone face is part of, where that stood on some face, beside the edges or not, and isn't a blend's to take; else
    // null (decision 81116). What the faces gone make up, taken apart at concave edges, stands where all it meets the rest at is concave edges
    // and smooth ones it rises from. A blend of convex edges takes material only from the corners behind both faces of an edge and
    // between the ends of its chain, so what stands there is its to take, as a post on the floor of a slot across the edge, if all of it is in one
    private static Point3D? StandsOut(Neighbours neighbours, HashSet<Shape> beside, HashSet<Shape> gone, Face from, Asked blend)
    {
        var none = new HashSet<Shape>(ShapeHasher.Instance);
        var group = new HashSet<Shape>(ShapeHasher.Instance) { from };
        var next = new Queue<Face>([from]);
        Point3D? foot = null;
        while (next.TryDequeue(out Face face))
        {
            Cancellation.ThrowIfRequested();
            foreach (Edge edge in face.AllEdges())
            {
                foreach (Face other in neighbours.Faces(edge).Where(f => !group.Contains(f)))
                {
                    int turn = Turn(neighbours, edge);
                    if (turn != 1 && gone.Contains(other) && !beside.Contains(other))
                    {
                        group.Add(other);
                        next.Enqueue(other);
                        continue;
                    }
                    if (turn == -1 || (turn == 0 && !(SpotsOn(face, none) is { } own && own.Any(s => Above(other, edge, s.At)))))
                    {
                        return null;
                    }
                    foot ??= Tool.Pnt(edge.AllVertices()[0]);
                }
            }
        }
        if (foot is null)
        {
            return null;
        }
        (Edge Edge, double Reach)[] convex = [.. blend.Reaches.Where(r => Turn(neighbours, r.Edge) != 1)];
        Dictionary<Shape, int> ends = convex.SelectMany(static r => r.Edge.AllVertices()).GroupBy(static v => (Shape)v, ShapeHasher.Instance)
            .ToDictionary(static v => v.Key, static v => v.Count(), ShapeHasher.Instance);
        return group.All(f => SpotsOn(ShapeCasts.Face(f), none) is { } spots && spots.All(s => convex.Any(r => Takes(r.Edge, r.Reach, s)))) || GoesIn(neighbours, beside, gone, group) ? null : foot;

        // Behind both faces of the edge, and not past an end of its chain
        bool Takes(Edge edge, double reach, in Spot spot)
        {
            Point3D at = spot.At;
            double near = 2 * spot.Tolerance;
            foreach (Face side in neighbours.Faces(edge))
            {
                if (Foot(new FaceSurfaceAdaptor(side), at, out _, out Point3D on, out Vector3D normal)
                    && (at - on).Dot(Outward(side, normal)) > near + 2 * Tool.Tolerance(side))
                {
                    return false;
                }
            }
            double distance = Distance(at, edge);
            if (distance > reach + near)
            {
                return false;
            }
            Tool.Range(edge, out double first, out double last);
            var curve = new EdgeCurveAdaptor(edge);
            foreach ((double t, int way) in new[] { (first, -1), (last, 1) })
            {
                curve.D1(t, out Point3D end, out Vector3D along);
                if (along.Magnitude > 0 && way * (at - end).Dot(along) / along.Magnitude > near && (at - end).Magnitude <= distance + near
                    && edge.AllVertices().MinBy(v => (Tool.Pnt(v) - end).Magnitude) is var vertex && ends[vertex] < 2)
                {
                    return false;
                }
            }
            return true;
        }
    }

    // Whether a face goes up from another over the edge between them
    private static bool Rises(Face from, Edge edge, Face face) =>
        SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) is not { } spots || spots.Any(s => Above(from, edge, s.At));

    // A hole's floor meets its wall as a boss's side meets the face it stands on. What is gone from rim to rim goes into the part, and its
    // hole with it, where it meets the rest at convex edges only, or smooth ones it goes down from (review 4; decision 88401)
    private static bool GoesIn(Neighbours neighbours, HashSet<Shape> beside, HashSet<Shape> gone, IReadOnlyCollection<Shape> group)
    {
        var all = new HashSet<Shape>(group, ShapeHasher.Instance);
        var ask = new Queue<Shape>(group);
        while (ask.TryDequeue(out Shape face))
        {
            foreach (Edge edge in face.AllEdges())
            {
                foreach (Face other in neighbours.Faces(edge).Where(f => !all.Contains(f)))
                {
                    if (gone.Contains(other) && !beside.Contains(other))
                    {
                        all.Add(other);
                        ask.Enqueue(other);
                    }
                    // A hole's wall that only just touches a face runs on from it, down and not up
                    else if (Turn(neighbours, edge) is var turn && (turn == 1 || (turn == 0 && Rises(other, edge, ShapeCasts.Face(face)))))
                    {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    // Of the ball's radius
    private const double Loosest = 2e-3;

    // The most of the blend's size a point of a face it fitted is taken to be off by the fit
    private const double FitOff = 3e-4;

    // Points across a face by its parameters: some inside it, and the middles of its edges
    private static IEnumerable<Point2D> Across(Face given, int each)
    {
        Face face = ShapeCasts.Face(given.Oriented(Orientation.Forward));
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        var inside = new FClass2d(face, 1e-9);
        for (int i = 0; i < each; i++)
        {
            for (int j = 0; j < each; j++)
            {
                var uv = new Point2D(u1 + (u2 - u1) * (i + 0.5) / each, v1 + (v2 - v1) * (j + 0.5) / each);
                if (inside.Perform(uv) == Containment.In)
                {
                    yield return uv;
                }
            }
        }
        foreach (Edge edge in face.AllEdges())
        {
            if (!Tool.Degenerated(edge) && Tool.CurveOnSurface(edge, face, out double first, out double last) is { } along)
            {
                yield return along.Value((first + last) / 2);
            }
        }
    }
}
