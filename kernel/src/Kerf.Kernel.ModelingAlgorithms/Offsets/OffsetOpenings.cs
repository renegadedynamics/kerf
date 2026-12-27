// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether a wall runs on over or across one of its openings (decision 75004). A wall ends at an opening's surface, within its
/// thickness of the faces kept, so wherever none of them reaches, nothing of it may lie on the opening. The engine can end an
/// offset face at the wrong one of two places where it meets the opening's surface (a rounded edge's, a cylinder, meets a flat
/// opening on both sides of the edge): the wall is closed and valid, and covers a strip of the opening.
/// </summary>
/// <remarks>
/// What is asked is of the opening's own points, so it doesn't matter which faces cover it or how they were made: the points
/// where edges of the wall lie on the opening (any part covered ends at some), and those of a coarse grid, which must lie
/// outside the wall. Which points the faces kept reach is judged generously, so a strip narrower than the wall is thick, beside
/// a face kept, can pass.
/// </remarks>
internal static class OffsetOpenings
{
    private const int Steps = 9;

    // Where along an edge it is tried
    private static readonly double[] Along = [0.5, 0.07, 0.93, 0.27, 0.73];

    /// <summary>The error naming an opening that <paramref name="made"/> covers where no wall of the faces kept can reach, or null.</summary>
    internal static Diagnostic? Covered(Shape made, Shape input, IReadOnlyCollection<Face> openings, double distance, JoinKind join, string what)
    {
        if (openings.Count == 0)
        {
            return null;
        }
        // As each face has them: an edge's tolerance can hide that one of its faces ends elsewhere
        Face[] faces = [.. made.AllFaces()];
        Point3D[][] ends = [.. faces.SelectMany(Ends)];
        var insides = new FClass2d?[faces.Length];
        double loose = Math.Max(Math.Abs(distance) / 10, 10 * input.AllVertices().Select(static v => Tool.Tolerance(v)).DefaultIfEmpty(0).Max());
        Vertex[] gaps = [.. made.AllVertices().Where(v => Tool.Tolerance(v) > loose)];
        // Made inwards the wall lies in the solid, whose outside the opening is, so on its surface it has only faces
        SolidClassifier[] solids = distance < 0 ? [] : [.. made.AllSolids().Select(static s => new SolidClassifier(s))];
        double slack = 10 * Tolerances.Linear + 2 * openings.Max(static o => Tool.Tolerance(o));
        BoundingBox[] around = [.. faces.Select(f => f.BoundsOrThrow(optimal: false).Enlarged(Tool.Tolerance(f) + slack))];
        bool? shown = null;
        foreach (Face opening in openings)
        {
            if (OutOfReach(ends, faces, around, insides, solids, input, openings, opening, distance, join) is { } at)
            {
                return Diagnostic.Error(OffsetDiagnostics.Failed, FormattableString.Invariant(
                        $"{what} couldn't be built: the wall runs on over an opening, at ({at.X:G6}, {at.Y:G6}, {at.Z:G6}), out of reach of the wall of every face kept, so the opening would be partly covered."))
                    .WithShapes([opening]);
            }
            // The wall's edges at the opening, one ended at each of the two places, held together by a corner's tolerance alone.
            // Outwards the wall ends on the opening's surface past the opening too, over a round beside it (decision 87906)
            Surface level = Tool.Surface(opening)!;
            bool At(Vertex v) => Within(opening, v.Point, Tool.Tolerance(v))
                || distance > 0 && level.TryProjectNearest(v.Point, out var on) && on.Point.DistanceTo(v.Point) <= 10 * (Tolerances.Linear + Tool.Tolerance(opening));
            if (Array.Find(gaps, v => At(v) && Array.Exists(faces, f => Missed(f, v) > loose)) is { IsDefault: false } gap)
            {
                return Diagnostic.Error(OffsetDiagnostics.Failed, FormattableString.Invariant(
                        $"{what} couldn't be built: its edges miss one another by {faces.Max(f => Missed(f, gap)):G3} where the wall ends at an opening, at ({gap.Point.X:G6}, {gap.Point.Y:G6}, {gap.Point.Z:G6})."))
                    .WithShapes([opening]);
            }
            if (distance > 0 && RunsPast(ends, input, openings, opening, distance, join) is { } past && !(shown ??= Shown(made, input, openings, distance, join)))
            {
                return Diagnostic.Error(OffsetDiagnostics.Failed, FormattableString.Invariant(
                        $"{what} couldn't be built: the wall runs on past an opening, at ({past.X:G6}, {past.Y:G6}, {past.Z:G6}), where it must end at the opening's surface."))
                    .WithShapes([opening]);
            }
        }
        return null;
    }

    private static Point3D? OutOfReach(Point3D[][] ends, Face[] faces, BoundingBox[] around, FClass2d?[] insides, SolidClassifier[] solids, Shape input, IReadOnlyCollection<Face> openings, Face opening,
                                       double distance, JoinKind join)
    {
        double wall = Math.Abs(distance), tolerance = 2 * (Tolerances.Linear + Tool.Tolerance(opening));
        Surface surface = Tool.Surface(opening)!;
        FaceSurfaceAdaptor own = new(opening, false);
        var within = new FClass2d(opening, Tolerances.Linear);
        Shape[] rim = [.. opening.AllEdges()];
        Lazy<Kept[]> walls = new(() => Walls(input, openings, opening, distance, join));
        bool Reached(Point3D p) => Array.Exists(walls.Value, k => k.Reaches(p));

        BoundingBox box = opening.BoundsOrThrow(optimal: false).Enlarged(tolerance);
        foreach (Point3D[] end in ends)
        {
            foreach (Point3D p in end)
            {
                if (!Holds(box, p) || !surface.TryProjectNearest(p, out var on) || !(on.Point.DistanceTo(p) <= tolerance))
                {
                    // An edge that isn't on the opening in its middle isn't one that ends something there
                    break;
                }
                if (within.Perform(new Point2D(on.U, on.V)) == Containment.In && !Reached(p)
                    && !Array.Exists(rim, r => Within(r, p, tolerance + wall / 100)))
                {
                    return p;
                }
            }
        }

        BrepTools.UVBounds(opening, out double u0, out double u1, out double v0, out double v1);
        for (int i = 0; i < Steps; i++)
        {
            for (int j = 0; j < Steps; j++)
            {
                var at = new Point2D(u0 + (i + 0.5) * (u1 - u0) / Steps, v0 + (j + 0.5) * (v1 - v0) / Steps);
                if (within.Perform(at) != Containment.In)
                {
                    continue;
                }
                Point3D p = own.Value(at.X, at.Y);
                if (OnAFace(p) && !Reached(p))
                {
                    return p;
                }
                foreach (SolidClassifier solid in solids)
                {
                    solid.Perform(p, tolerance);
                    // A loose edge has points on the wall that are only within its tolerance, and turns the rays of points about it
                    if (solid.State() == Containment.In && InBeside(solid, p, at) && Across(p, at) && !Reached(p))
                    {
                        return p;
                    }
                }
            }
        }
        return null;

        // The wall's two sides lie before and behind it, square to the opening. The faces by a corner that is loose, its edge missing, can
        // hide the void from every line the classifier takes, which all go one way, and not lie over the opening at all
        bool Across(Point3D p, Point2D at)
        {
            if (Way(own, at.X, at.Y, Orientation.Forward) is not { } normal)
            {
                return false;
            }
            foreach (Vector3D way in new[] { normal, -normal })
            {
                var line = new Line3D(p, new Direction3D(way));
                double nearest = double.PositiveInfinity;
                bool leaves = false;
                foreach (Face face in faces)
                {
                    var crossing = new CurveSurfaceIntersector(face, Tolerances.Linear);
                    crossing.Perform(line, tolerance, Precision.Infinite());
                    for (int i = 1; crossing.IsDone && i <= crossing.PntCount; i++)
                    {
                        if (crossing.WParameter(i) < nearest)
                        {
                            (nearest, leaves) = (crossing.WParameter(i), crossing.State(i) == Containment.In && crossing.Transition(i) == TransitionOnCurve.Out);
                        }
                    }
                }
                if (!leaves)
                {
                    return false;
                }
            }
            return true;
        }

        // Twelve points round it on the opening, a quarter of the wall away, must be in the wall as well
        bool InBeside(SolidClassifier solid, Point3D p, Point2D at)
        {
            own.D1(at.X, at.Y, out _, out Vector3D along, out Vector3D dv);
            Vector3D across = along.Cross(dv).Cross(along);
            if (!(along.Magnitude > 1e-12) || !(across.Magnitude > 1e-12))
            {
                return false;
            }
            (along, across) = (along / along.Magnitude, across / across.Magnitude);
            for (int k = 0; k < 12; k++)
            {
                double turn = 0.1 + k * Math.PI / 6;
                solid.Perform(p + (along * Math.Cos(turn) + across * Math.Sin(turn)) * (wall / 4), tolerance);
                if (solid.State() == Containment.Out)
                {
                    return false;
                }
            }
            return true;
        }

        bool OnAFace(Point3D p)
        {
            for (int i = 0; i < faces.Length; i++)
            {
                if (Holds(around[i], p) && Tool.Surface(faces[i])!.TryProjectNearest(p, out var on) && on.Point.DistanceTo(p) <= tolerance
                    && (insides[i] ??= new FClass2d(faces[i], Tolerances.Linear)).Perform(new Point2D(on.U, on.V)) == Containment.In)
                {
                    return true;
                }
            }
            return false;
        }
    }

    // Whether a wall made outwards holds just what it is to, which settles what only looks like running past (RunsPast). A wall runs
    // past an opening if it has any of the piece of the whole offset beyond the opening's plane that touches the opening: the rest
    // beyond the plane is the walls of other places. So it is to hold the whole offset less those pieces and the solid. False too
    // where the whole offset fails, or a piece can't be cut off
    private static bool Shown(Shape made, Shape input, IReadOnlyCollection<Face> openings, double distance, JoinKind join)
    {
        var options = new OffsetOptions { Tolerance = Exact, Join = join, CheckResult = true, IntersectAllFaces = true, RemoveInternalEdges = true };
        if (!OffsetOperations.OffsetOnce(input, distance, options, false, default).TryGetValue(out ShapeWithHistory<Shape>? whole)
            || !Volume(made, out double held) || !Volume(input, out double solid))
        {
            return false;
        }
        Shape left = whole.Shape;
        BoundingBox box = left.BoundsOrThrow(optimal: false);
        double size = 2 * box.Minimum.DistanceTo(box.Maximum);
        BooleanOptions asMade = new() { CheckResult = false };
        foreach (Face opening in openings)
        {
            FaceSurfaceAdaptor own = new(opening, false);
            if (own.GetType() != SurfaceKind.Plane || Way(own, 0, 0, opening.Orientation) is not { } up || opening.AllVertices() is not [var corner, ..])
            {
                return false;
            }
            var flat = new Frame3D(corner.Point, new Direction3D(up));
            var from = new Frame3D(corner.Point - (new Vector3D(flat.XDirection) + new Vector3D(flat.YDirection)) * size, flat.ZDirection, flat.XDirection);
            if (!Solid.Box(2 * size, 2 * size, size, from).TryGetValue(out ShapeWithHistory<Solid>? beyond)
                || !BooleanOperations.Intersect([left], [beyond.Shape], asMade).TryGetValue(out ShapeWithHistory<Shape>? pieces)
                || !BooleanOperations.Cut([pieces.Shape], [input], asMade).TryGetValue(out ShapeWithHistory<Shape>? walls))
            {
                return false;
            }
            // The space straight above the opening is all in one piece, so a point just over it tells which that is
            Point3D inside = default;
            if (!SolidExplorer.FindAPointInTheFace(opening, ref inside))
            {
                return false;
            }
            Point3D above = inside + new Vector3D(flat.ZDirection) * (distance / 100);
            Shape[] over = [.. walls.Shape.AllSolids().Where(s => Holds(s, above))];
            if (over.Length == 0 || !BooleanOperations.Cut([left], over, asMade).TryGetValue(out ShapeWithHistory<Shape>? rest))
            {
                return false;
            }
            left = rest.Shape;
        }
        return Volume(left, out double all) && Math.Abs(all - solid - held) <= Same * held;

        static bool Holds(Solid piece, in Point3D p)
        {
            var solid = new SolidClassifier(piece);
            solid.Perform(p, Tolerances.Linear);
            return solid.State() == Containment.In;
        }

        static bool Volume(Shape of, out double volume) => of.IntegrateVolume(new MassOptions { Tolerance = 1e-7 }).TryGetValue(out volume);
    }

    // The tolerance of the whole offset a wall is held to, and how near their volumes must be, as a part of the wall
    private const double Exact = 3e-6;
    private const double Same = 5e-6;

    // A place where a wall made outwards goes on past a flat opening: beyond its plane, where none can reach but those of the faces
    // that meet the opening and lie all behind it, which are to end there. The place must be beside the opening: a groove's far side is
    // the same face as the one that meets it, and beside a face there that has nothing to do with the opening its wall may rise past it
    private static Point3D? RunsPast(Point3D[][] ends, Shape input, IReadOnlyCollection<Face> openings, Face opening, double distance, JoinKind join)
    {
        FaceSurfaceAdaptor own = new(opening, false);
        if (own.GetType() != SurfaceKind.Plane || Way(own, 0, 0, opening.Orientation) is not { } up)
        {
            return null;
        }
        Point3D level = own.Value(0, 0);
        double least = distance / 50 + 10 * (Tolerances.Linear + Tool.Tolerance(opening));
        double Beyond(Point3D p) => (p - level).Dot(up);
        Point3D[] past = [.. ends.SelectMany(static e => e).Where(p => Beyond(p) > least)];
        if (past.Length == 0)
        {
            return null;
        }
        var corners = new HashSet<Shape>(opening.AllVertices().Select(static v => (Shape)v), ShapeComparer.Same);
        Kept[] walls = Walls(input, openings, opening, distance, join);
        Kept[] behind = [.. walls.Where(k => k.Face.AllVertices().Any(v => corners.Contains(v)) && Ends(k.Face).SelectMany(static e => e).All(p => Beyond(p) < least))];
        if (behind.Length == 0)
        {
            return null;
        }
        Kept[] others = [.. walls.Except(behind)];
        var beside = new FaceDistances.One(opening);
        foreach (Point3D p in past)
        {
            if (Array.Exists(behind, k => k.Surface.TryProjectNearest(p, out var on) && on.Point.DistanceTo(p) <= k.Slab) && !Array.Exists(others, k => k.Reaches(p))
                && beside.To(p, double.PositiveInfinity) is { } near && !Array.Exists(others, k => k.Distance.Within(p, near)))
            {
                return p;
            }
        }
        return null;
    }

    private static IEnumerable<Point3D[]> Ends(Face face)
    {
        FaceSurfaceAdaptor on = new(face, false);
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is { } curve)
            {
                yield return Array.ConvertAll(Along, part => curve.Value(first + part * (last - first)) is var at ? on.Value(at.X, at.Y) : default);
            }
        }
    }

    // How far apart a face's edges end at a corner they share
    private static double Missed(Face face, Vertex corner)
    {
        FaceSurfaceAdaptor on = new(face, false);
        var ends = new List<Point3D>();
        foreach (Edge edge in face.AllEdges())
        {
            Exploration.Vertices(edge, out Vertex from, out Vertex to);
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is { } curve)
            {
                if (from.IsSame(corner))
                {
                    ends.Add(On(curve.Value(first)));
                }
                if (to.IsSame(corner))
                {
                    ends.Add(On(curve.Value(last)));
                }
            }
        }
        return ends.Count == 0 ? 0 : ends.Max(p => p.DistanceTo(ends[0]));

        Point3D On(Point2D at) => on.Value(at.X, at.Y);
    }

    private static bool Holds(BoundingBox box, Point3D p) =>
        p.X >= box.Minimum.X && p.X <= box.Maximum.X && p.Y >= box.Minimum.Y && p.Y <= box.Maximum.Y && p.Z >= box.Minimum.Z && p.Z <= box.Maximum.Z;

    private static bool Within(Shape shape, Point3D p, double distance) =>
        !(shape.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? away) && away.Value > distance);

    // A kept face, and where its wall can lie: in the slab its thickness deep on its surface, on the side it was offset to, and no
    // further from the face than its wall reaches, or anywhere in the slab where the face is run on to the opening
    private sealed record Kept(Face Face, FaceDistances.One Distance, Surface Surface, FaceSurfaceAdaptor On, double Slab, double Reach, bool RunOn, bool Outwards, double Tolerance)
    {
        internal bool Reaches(Point3D p)
        {
            if (Surface.TryProjectNearest(p, out var foot))
            {
                double away = foot.Point.DistanceTo(p);
                if (away > Slab)
                {
                    return false;
                }
                // Outwards the wall lies before its face; inwards one beside a concave edge reaches round it
                if (Outwards && RunOn && away > Tolerance && Way(On, foot.U, foot.V, Face.Orientation) is { } normal && (p - foot.Point).Dot(normal) < 0)
                {
                    return false;
                }
            }
            return RunOn || Distance.Within(p, Reach);
        }
    }

    private static Kept[] Walls(Shape input, IReadOnlyCollection<Face> openings, Face opening, double distance, JoinKind join)
    {
        double wall = Math.Abs(distance) * 1.001 + Tool.Tolerance(opening), tolerance = 2 * (Tolerances.Linear + Tool.Tolerance(opening));
        Face[] kept = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))];
        double[] mitres = join == JoinKind.Arc ? [.. kept.Select(static _ => 1.0)] : OffsetLids.Mitres(kept);
        var corners = new HashSet<Shape>(opening.AllVertices().Select(static v => (Shape)v), ShapeComparer.Same);
        Edge[] rim = [.. opening.AllEdges()];
        return [.. kept.Select((face, i) =>
        {
            FaceSurfaceAdaptor on = new(face, false);
            bool elementary = on.GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus;
            bool meets = face.AllVertices().Any(v => corners.Contains(v)) && !OffsetLids.LiesOn(face, opening) && !FallsAway(face, on, opening, rim, wall);
            // A freeform surface can't be run on past its face here, though the engine does, so more is allowed for
            return meets && !elementary ? new Kept(face, new FaceDistances.One(face), Tool.Surface(face)!, on, 3 * wall, 3 * wall, false, distance > 0, tolerance)
                                        : new Kept(face, new FaceDistances.One(face), Tool.Surface(face)!, on, wall, wall * mitres[i], meets, distance > 0, tolerance);
        })];
    }

    // Whether a face runs on smoothly from the opening and falls away from it, as an edge's rounding does. It isn't run on past the
    // opening, whose surface it only touches, and its own surface, a whole cylinder, would seem to reach right across the opening
    private static bool FallsAway(Face face, FaceSurfaceAdaptor on, Face opening, Edge[] rim, double wall)
    {
        FaceSurfaceAdaptor own = new(opening, false);
        Surface surface = Tool.Surface(opening)!, falling = Tool.Surface(face)!;
        foreach (Edge edge in face.AllEdges().Where(e => Array.Exists(rim, r => r.IsSame(e))))
        {
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } curve || curve.Value((first + last) / 2) is var at
                && !(Way(on, at.X, at.Y, face.Orientation) is { } normal && on.Value(at.X, at.Y) is var p && surface.TryProjectNearest(p, out var below)
                     && Way(own, below.U, below.V, opening.Orientation) is { } up && normal.Dot(up) > 1 - 1e-6
                     && Tool.Curve(edge, out _, out _) is { } line && Falls(line, (first + last) / 2, up)))
            {
                continue;
            }
            return true;
        }
        return false;

        // A small step across the edge, either way, is beneath the opening's surface on the face's
        bool Falls(Curve3D line, double middle, Vector3D up)
        {
            line.D1(middle, out Point3D p, out Vector3D along);
            Vector3D across = up.Cross(along);
            if (!(across.Magnitude > 1e-12))
            {
                return false;
            }
            across = across * (wall / 100 / across.Magnitude);
            return Beneath(p + across) && Beneath(p - across);

            bool Beneath(Point3D step) =>
                falling.TryProjectNearest(step, out var there) && surface.TryProjectNearest(there.Point, out var over)
                && (there.Point - over.Point).Dot(up) < -1e-9 * across.Magnitude;
        }
    }

    // The way out of the part at a point of a face, or null at a pole
    private static Vector3D? Way(FaceSurfaceAdaptor on, double u, double v, Orientation orientation)
    {
        on.D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return normal.Magnitude > 1e-12 ? normal / (orientation == Orientation.Reversed ? -normal.Magnitude : normal.Magnitude) : null;
    }
}
