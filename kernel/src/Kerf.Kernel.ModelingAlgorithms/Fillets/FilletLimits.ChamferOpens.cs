// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

internal static partial class FilletLimits
{
    /// <summary>A chamfer that was built, with the warning <c>fillet.through-wall</c> where it opened the part into a space behind a wall and nothing said so
    /// (decision 89607): a closed cavity is open, or it took a wall, or the corner of two, that hides a space from both faces beside the edge.</summary>
    internal static Result<ShapeWithHistory<Shape>> SayingOpened(Shape shape, EdgeChamfer[] specs, Result<ShapeWithHistory<Shape>> chamfered)
    {
        if (!chamfered.IsSuccess || chamfered.Diagnostics.Any(static d => d.Code == FilletDiagnostics.ThroughWall))
        {
            return chamfered;
        }
        Shape made = chamfered.Value.Shape;
        return ClosedSpaces(shape) > ClosedSpaces(made) || WallTaken(shape, specs, made)
            ? Result<ShapeWithHistory<Shape>>.Success(chamfered.Value, [.. chamfered.Diagnostics,
                ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", "length")])
            : chamfered;
    }

    // The shells inside its solids
    private static int ClosedSpaces(Shape shape) => shape.AllSolids().Sum(static s => s.AllShells().Length - 1);

    // Whether a chamfer took some of a wall whose far side faces away from both faces beside its edge, or left nothing of it: a flat face of the part that is in what
    // the chamfer took, or in its plane. The space behind such a wall can't be seen from either face; one that can, as an upright slit, is only crossed
    private static bool WallTaken(Shape shape, EdgeChamfer[] specs, Shape made)
    {
        (HalfSpace Plane, Face Face)[] own = [.. shape.AllFaces().Select(Flat).OfType<(HalfSpace, Face)>()];
        var before = new HashSet<Shape>(own.Select(static o => (Shape)o.Face), ShapeHasher.Instance);
        HalfSpace[]? cut = null;
        foreach (Edge edge in specs.Select(static s => s.Edge))
        {
            Face[] beside = [.. own.Select(static o => o.Face).Where(f => f.AllEdges().Any(e => e.IsSame(edge)))];
            if (edge.AllVertices() is not { Length: 2 } ends || beside.Length != 2)
            {
                continue;
            }
            Point3D from = Tool.Pnt(ends[0]), to = Tool.Pnt(ends[1]);
            HalfSpace[] sides = [.. own.Where(o => beside.Contains(o.Face)).Select(o => new HalfSpace(o.Plane.Normal, from))];
            Face[] walls = [.. own.Where(o => sides.All(s => s.Normal.Dot(o.Plane.Normal) < -1e-9)).Select(static o => o.Face)];

            // Two walls that hide it between them, as the end and the roof of a T slot's arm: the corner they meet in, neither reaching a face beside the edge
            (HalfSpace Plane, Face Face)[] half = [.. own.Where(o => sides.All(s => s.Normal.Dot(o.Plane.Normal) <= 1e-9)
                && !o.Face.AllEdges().Any(e => beside.Any(f => f.AllEdges().Any(m => m.IsSame(e)))))];
            Edge[] corners = [.. half.SelectMany((a, i) => half[..i].Where(b => sides.All(s => Math.Min(s.Normal.Dot(a.Plane.Normal), s.Normal.Dot(b.Plane.Normal)) < -1e-9))
                .SelectMany(b => a.Face.AllEdges().Where(e => b.Face.AllEdges().Any(m => m.IsSame(e)))))];
            if (walls.Length == 0 && corners.Length == 0)
            {
                continue;
            }

            // The chamfer's plane: a flat face that wasn't there, the edge lying along it on the side taken away
            cut ??= [.. made.AllFaces().Where(f => !before.Contains(f)).Select(Flat).OfType<(HalfSpace Plane, Face)>().Select(static f => f.Plane)
                         .Where(p => !own.Any(o => o.Plane.Normal.Dot(p.Normal) > 0 && o.Face.AllVertices().All(v => Math.Abs(p.Height(Tool.Pnt(v))) <= Tolerance)))];
            Vector3D along = new Vector3D(from, to) * (1 / from.DistanceTo(to));
            foreach (HalfSpace plane in cut.Where(p => p.Height(from) > Tolerance && Math.Abs(p.Height(from) - p.Height(to)) <= Tolerance))
            {
                HalfSpace[] gone = [.. sides, new(along * -1, from), new(along, to), new(plane.Normal * -1, plane.On)];
                if (corners.Any(e => e.AllVertices() is [var a, var b] && Enters(Tool.Pnt(a), Tool.Pnt(b), gone)))
                {
                    return true;
                }

                // Behind both faces, between the edge's ends, and past the chamfer or, all of the wall, in its plane: one that only touches it, as an undercut
                // groove whose mouth starts at the contact, stands as it was
                foreach (Face wall in walls)
                {
                    bool level = wall.AllVertices().All(v => Math.Abs(plane.Height(Tool.Pnt(v))) <= Tolerance);
                    HalfSpace[] taken = [.. gone[..^1], new(plane.Normal * -1, plane.On.Translated(plane.Normal * (level ? -2 * Tolerance : 0)))];

                    // Not where the chamfer crosses the space's own mouth, in a face beside the edge, and leaves some of the wall: that opening was there to see
                    bool crossed = wall.AllVertices().Any(v => plane.Height(Tool.Pnt(v)) < -Tolerance)
                        && wall.AllEdges().Any(e => beside.Any(f => f.AllEdges().Any(m => m.IsSame(e))) && e.AllVertices() is [var a, var b] && Enters(Tool.Pnt(a), Tool.Pnt(b), taken[2..]));
                    if (!crossed && Lines(wall).Any(l => Enters(l.A, l.B, taken)))
                    {
                        return true;
                    }
                }
            }
        }
        return false;

        // A flat face's edges, and lines from its middle to its corners
        static IEnumerable<(Point3D A, Point3D B)> Lines(Face face)
        {
            Point3D[] corners = [.. face.AllVertices().Select(static v => Tool.Pnt(v))];
            var middle = new Point3D(corners.Average(static p => p.X), corners.Average(static p => p.Y), corners.Average(static p => p.Z));
            return face.AllEdges().Select(static e => e.AllVertices()).Where(static v => v.Length == 2).Select(static v => (Tool.Pnt(v[0]), Tool.Pnt(v[1])))
                       .Concat(corners.Select(c => (middle, c)));
        }

        // Whether more than a point of a line is behind all the planes
        static bool Enters(Point3D a, Point3D b, HalfSpace[] planes)
        {
            double low = 0, high = 1, length = a.DistanceTo(b);
            foreach (HalfSpace plane in planes)
            {
                double one = plane.Height(a) + Tolerance, two = plane.Height(b) + Tolerance;
                if (one > 0 && two > 0)
                {
                    return false;
                }
                if (one > 0)
                {
                    low = Math.Max(low, one / (one - two));
                }
                else if (two > 0)
                {
                    high = Math.Min(high, one / (one - two));
                }
            }
            return (high - low) * length > Tolerance;
        }

        // A flat face with its plane, facing out of the part
        static (HalfSpace Plane, Face Face)? Flat(Face face)
        {
            var surface = new FaceSurfaceAdaptor(face);
            return surface.GetType() == SurfaceKind.Plane && face.AllVertices() is [var on, ..]
                ? (new HalfSpace(new Vector3D(OutwardNormal(face, surface.Plane())), Tool.Pnt(on)), face) : null;
        }
    }
}
