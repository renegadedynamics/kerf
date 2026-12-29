// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

internal static partial class FilletLimits
{
    /// <summary>A chamfer that was built, with the warning <c>fillet.through-wall</c> where it opened the part into a space behind a wall and nothing said so
    /// (decision 89607): a closed cavity is open, or it took a wall, or the corner of two, that hides a space from both faces beside the edge.</summary>
    internal static Result<ShapeWithHistory<Shape>> SayingOpened(Shape shape, EdgeChamfer[] specs, ChamferMode mode, Result<ShapeWithHistory<Shape>> chamfered)
    {
        if (!chamfered.IsSuccess || chamfered.Diagnostics.Any(static d => d.Code == FilletDiagnostics.ThroughWall))
        {
            return chamfered;
        }
        Shape made = chamfered.Value.Shape;
        return ClosedSpaces(shape) > ClosedSpaces(made) || (mode == ChamferMode.ByDistances && WallTaken(shape, specs, made))
            ? Result<ShapeWithHistory<Shape>>.Success(chamfered.Value, [.. chamfered.Diagnostics,
                ThroughWallWarning([.. specs.Select(static s => s.Edge)], specs.Max(static s => Math.Max(s.Distance, s.SecondDistance ?? 0.0)), "chamfer", "length")])
            : chamfered;
    }

    private sealed record FlatFace(HalfSpace Plane, Face Face, HashSet<Shape> Edges);

    // The shells inside its solids
    private static int ClosedSpaces(Shape shape) => shape.AllSolids().Sum(static s => s.AllShells().Length - 1);

    // Whether a chamfer took some of a wall whose far side faces away from both faces beside its edge, or left nothing of it: a flat face of the part that is in what
    // the chamfer took, or in its plane. The space behind such a wall can't be seen from either face; one that can, as an upright slit, is only crossed
    private static bool WallTaken(Shape shape, EdgeChamfer[] specs, Shape made)
    {
        FlatFace[] own = [.. shape.AllFaces().Select(Flat).OfType<FlatFace>()];
        HalfSpace[]? cut = null;
        foreach (EdgeChamfer spec in specs)
        {
            FlatFace[] beside = [.. own.Where(o => o.Edges.Contains(spec.Edge))];
            if (spec.Edge.AllVertices() is not { Length: 2 } ends || beside.Length != 2)
            {
                continue;
            }
            Point3D from = Tool.Pnt(ends[0]), to = Tool.Pnt(ends[1]);
            Vector3D one = beside[0].Plane.Normal, two = beside[1].Plane.Normal;

            // Its own chamfer: a flat face that wasn't there, along the edge on the side taken away, that meets the faces beside it at the lengths asked
            cut ??= Cut(made, own);
            HalfSpace[] planes = [.. cut.Where(p => p.Height(from) > Tolerance && Math.Abs(p.Height(from) - p.Height(to)) <= Tolerance && AsAsked(spec, Reach(p, from, one, two), Reach(p, from, two, one)))];
            if (planes.Length == 0)
            {
                continue;
            }
            FlatFace[] walls = [.. own.Where(o => o.Plane.Normal.Dot(one) < -1e-9 && o.Plane.Normal.Dot(two) < -1e-9)];

            // Two walls that hide it between them, as the end and the roof of a T slot's arm: the corner they meet in, neither reaching a face beside the edge
            FlatFace[] half = [.. own.Where(o => o.Plane.Normal.Dot(one) <= 1e-9 && o.Plane.Normal.Dot(two) <= 1e-9 && !beside.Any(b => b.Edges.Overlaps(o.Edges)))];
            FlatFace[] roofs = [.. half.Where(o => o.Plane.Normal.Dot(one) < -1e-9)], backs = [.. half.Where(o => o.Plane.Normal.Dot(two) < -1e-9)];
            var roofEdges = new HashSet<Shape>(roofs.SelectMany(static o => o.Edges), ShapeHasher.Instance);
            Edge[] corners = [.. backs.SelectMany(static o => o.Face.AllEdges()).Where(e => roofEdges.Contains(e))];
            Vector3D along = new Vector3D(from, to) * (1 / from.DistanceTo(to));
            foreach (HalfSpace plane in planes)
            {
                HalfSpace[] gone = [new(one, from), new(two, from), new(along * -1, from), new(along, to), new(plane.Normal * -1, plane.On)];
                if (corners.Any(e => e.AllVertices() is [var a, var b] && Enters(Tool.Pnt(a), Tool.Pnt(b), gone)))
                {
                    return true;
                }

                // Behind both faces, between the edge's ends, and past the chamfer or, all of the wall, in its plane: one that only touches it, as an undercut
                // groove whose mouth starts at the contact, stands as it was
                foreach (FlatFace hiding in walls)
                {
                    Face wall = hiding.Face;
                    bool level = wall.AllVertices().All(v => Math.Abs(plane.Height(Tool.Pnt(v))) <= Tolerance);
                    HalfSpace[] taken = [.. gone[..^1], new(plane.Normal * -1, plane.On.Translated(plane.Normal * (level ? -2 * Tolerance : 0)))];

                    // Not where the chamfer crosses the space's own mouth, in a face beside the edge, and leaves some of the wall: that opening was there to see
                    bool crossed = wall.AllVertices().Any(v => plane.Height(Tool.Pnt(v)) < -Tolerance)
                        && wall.AllEdges().Any(e => beside.Any(b => b.Edges.Contains(e)) && e.AllVertices() is [var a, var b] && Enters(Tool.Pnt(a), Tool.Pnt(b), taken[2..]));
                    if (!crossed && Lines(hiding).Any(l => Enters(l.A, l.B, taken)))
                    {
                        return true;
                    }
                }
            }
        }
        return false;

        // The planes of the flat faces that weren't there, nor lie in one that was
        static HalfSpace[] Cut(Shape made, FlatFace[] own)
        {
            var before = new HashSet<Shape>(own.Select(static o => (Shape)o.Face), ShapeHasher.Instance);
            return [.. made.AllFaces().Where(f => !before.Contains(f)).Select(Flat).OfType<FlatFace>().Select(static f => f.Plane)
                .Where(p => !own.Any(o => o.Plane.Normal.Dot(p.Normal) > 1 - 1e-6 && o.Face.AllVertices().All(v => Math.Abs(p.Height(Tool.Pnt(v))) <= Tolerance)))];
        }

        // How far from the edge a plane along it meets the face beside it that faces this way, the other face facing that way
        static double Reach(HalfSpace plane, Point3D edge, Vector3D face, Vector3D other)
        {
            Vector3D inward = (face * face.Dot(other)) - other;
            return plane.Height(edge) * inward.Magnitude / -plane.Normal.Dot(inward);
        }

        static bool AsAsked(EdgeChamfer spec, double one, double two)
        {
            double second = spec.SecondDistance ?? spec.Distance;
            return spec.Angle is not null ? Near(one, spec.Distance) || Near(two, spec.Distance)
                : (Near(one, spec.Distance) && Near(two, second)) || (Near(one, second) && Near(two, spec.Distance));
            static bool Near(double reach, double asked) => Math.Abs(reach - asked) <= 1e-6 * Math.Max(1, asked);
        }

        // A flat face's edges, and lines from its middle to its corners where it is convex: they'd leave another, as over the opening of a tray's rim
        static IEnumerable<(Point3D A, Point3D B)> Lines(FlatFace wall)
        {
            Point3D[] corners = [.. wall.Face.AllVertices().Select(static v => Tool.Pnt(v))];
            (Point3D A, Point3D B)[] edges = [.. wall.Face.AllEdges().Select(static e => e.AllVertices()).Where(static v => v.Length == 2).Select(static v => (Tool.Pnt(v[0]), Tool.Pnt(v[1])))];
            bool convex = edges.All(e =>
            {
                Vector3D across = wall.Plane.Normal.Cross(new Vector3D(e.A, e.B));
                double[] off = [.. corners.Select(c => across.Dot(new Vector3D(e.A, c)) / across.Magnitude)];
                return off.Min() >= -Tolerance || off.Max() <= Tolerance;
            });
            var middle = new Point3D(corners.Average(static p => p.X), corners.Average(static p => p.Y), corners.Average(static p => p.Z));
            return convex ? edges.Concat(corners.Select(c => (middle, c))) : edges;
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
        static FlatFace? Flat(Face face)
        {
            Surface? surface = Tool.Surface(face);
            return (surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface) is PlaneSurface flat && face.AllVertices() is [var on, ..]
                ? new FlatFace(new HalfSpace(new Vector3D(OutwardNormal(face, flat.Plane)), Tool.Pnt(on)), face, new HashSet<Shape>(face.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance))
                : null;
        }
    }
}
