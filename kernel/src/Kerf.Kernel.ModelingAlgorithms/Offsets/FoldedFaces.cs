// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether two faces of a thickened sheet meet away from what they share where the general check of a result doesn't look
/// (<see cref="CrossingFaces"/>, decision 88205): two that share a corner, and two on one surface, lying over each other (decision 88806).
/// </summary>
/// <remarks>
/// Where a sheet's end turns back over a wall, as a round join's can, the two lie in one plane, back to back, and enclose nothing: the volume is right,
/// every face is valid, and the solid has a fin of no thickness. Told apart without more ado are two with a flat face that has the other all on one
/// side, and two straight-sided faces in one plane with an edge of one between them; the rest, few in most sheets, are asked by the Booleans' check, two at a time.
/// </remarks>
internal static class FoldedFaces
{
    // A face no further than this past a plane, or a line in it, is on the one side of it; boxes this near meet
    private const double Gap = 1e-6;

    // Two planes no further apart than this are one: past it, a face on one has the other's to one side
    private const double Loose = 1e-5;

    /// <summary>How the worst two of the faces meet, and what of them does.</summary>
    internal static MovedFacesMeet.Meeting Among(Face[] faces, CancellationToken cancellationToken, out Shape[] where)
    {
        where = [];
        int n = faces.Length;
        var boxes = new BoundingBox[n];
        var planes = new Plane3D?[n];
        var flats = new FlatFace?[n];
        var kinds = new FaceSurfaceAdaptor[n];
        var corners = new HashSet<Vertex>[n];
        for (int i = 0; i < n; i++)
        {
            kinds[i] = new FaceSurfaceAdaptor(faces[i], false);
            boxes[i] = ((Shape)faces[i]).BoundsOrThrow(optimal: false);
            planes[i] = kinds[i].GetType() == SurfaceKind.Plane ? kinds[i].Plane() : null;
            flats[i] = planes[i] is { } plane && FlatFace.Of(faces[i], plane) is { StraightSided: true } flat ? flat : null;
            corners[i] = new HashSet<Vertex>(faces[i].AllVertices(), ShapeComparer<Vertex>.Same);
        }
        var worst = MovedFacesMeet.Meeting.Apart;
        int[] order = [.. Enumerable.Range(0, n).Where(i => !boxes[i].IsEmpty).OrderBy(i => boxes[i].Minimum.X)];
        for (int x = 0; x < order.Length; x++)
        {
            int i = order[x];
            for (int y = x + 1; y < order.Length && boxes[order[y]].Minimum.X <= boxes[i].Maximum.X + Gap; y++)
            {
                int j = order[y];
                if (!Meet(boxes[i], boxes[j]))
                {
                    continue;
                }
                bool one = OneSurface(i, j);
                if (one ? Between(i, j) || Between(j, i) : !corners[i].Overlaps(corners[j]) || Beside(i, j) || Beside(j, i))
                {
                    continue;
                }
                cancellationToken.ThrowIfCancellationRequested();
                MovedFacesMeet.Meeting here = MovedFacesMeet.Among([faces[i], faces[j]], out Shape[] at);
                if (here > worst)
                {
                    (worst, where) = (here, at.Length > 0 ? at : [faces[i], faces[j]]);
                }
                if (worst == MovedFacesMeet.Meeting.Crossing)
                {
                    return worst;
                }
            }
        }
        return worst;

        // Whether two lie on one plane or one round surface, whichever way each looks
        bool OneSurface(int i, int j)
        {
            if (kinds[i].GetType() != kinds[j].GetType())
            {
                return false;
            }
            switch (kinds[i].GetType())
            {
                case SurfaceKind.Plane:
                    return Level(i, j);
                case SurfaceKind.Cylinder:
                    Cylinder3D a = kinds[i].Cylinder(), b = kinds[j].Cylinder();
                    var axis = new Vector3D(a.CoordinateSystem.ZDirection);
                    return Math.Abs(a.Radius - b.Radius) <= Gap && axis.Cross(new Vector3D(b.CoordinateSystem.ZDirection)).Magnitude <= 1e-9
                           && axis.Cross(new Vector3D(a.CoordinateSystem.Origin, b.CoordinateSystem.Origin)).Magnitude <= Gap;
                case SurfaceKind.Sphere:
                    return Math.Abs(kinds[i].Sphere().Radius - kinds[j].Sphere().Radius) <= Gap
                           && kinds[i].Sphere().CoordinateSystem.Origin.DistanceTo(kinds[j].Sphere().CoordinateSystem.Origin) <= Gap;
                default:
                    return false;
            }
        }

        // Whether two flat faces lie in one plane, as near as edges a little loose leave them
        bool Level(int i, int j)
        {
            Vector3D up = Up(i), other = Up(j);
            BoundingBox both = boxes[i].Union(boxes[j]);
            if (up.Cross(other).Magnitude * both.Minimum.DistanceTo(both.Maximum) > Loose)
            {
                return false;
            }
            Point3D middle = boxes[j].Minimum + 0.5 * new Vector3D(boxes[j].Minimum, boxes[j].Maximum);
            Point3D foot = middle - new Vector3D(planes[j]!.Value.Origin, middle).Dot(other) * other;
            return Math.Abs(new Vector3D(planes[i]!.Value.Origin, foot).Dot(up)) <= Loose;
        }

        Vector3D Up(int i) => new(planes[i]!.Value.CoordinateSystem.ZDirection);

        // Whether a flat face has the whole of another on one side of its plane
        bool Beside(int plane, int other)
        {
            if (planes[plane] is null)
            {
                return false;
            }
            (double low, double high) = Off(other, Up(plane), planes[plane]!.Value.Origin);
            return low >= -Gap || high <= Gap;
        }

        // How far a face reaches along a way from a point, both ways: by its corners, where straight edges bound it in a plane, else by its box
        (double Low, double High) Off(int face, Vector3D way, Point3D origin)
        {
            (double low, double high) = (double.PositiveInfinity, double.NegativeInfinity);
            foreach (Point3D corner in flats[face] is { } straight ? straight.Corners : BoxCorners(boxes[face]))
            {
                double at = new Vector3D(origin, corner).Dot(way);
                (low, high) = (Math.Min(low, at), Math.Max(high, at));
            }
            return (low, high);
        }

        // Whether an edge of one of two faces in one plane has the one on its one side and the other on its other
        bool Between(int one, int other)
        {
            if (flats[one] is not { } straight || flats[other] is null)
            {
                return false;
            }
            foreach ((Point3D from, Point3D to) in straight.Lines)
            {
                Vector3D across = straight.Normal.Cross(new Vector3D(from, to));
                if (!(across.Magnitude > Gap))
                {
                    continue;
                }
                across = 1 / across.Magnitude * across;
                (double low, double high) = Off(one, across, from);
                (double least, double most) = Off(other, across, from);
                if (low >= -Gap && most <= Gap || high <= Gap && least >= -Gap)
                {
                    return true;
                }
            }
            return false;
        }
    }

    private static bool Meet(in BoundingBox a, in BoundingBox b) =>
        a.Minimum.X <= b.Maximum.X + Gap && b.Minimum.X <= a.Maximum.X + Gap && a.Minimum.Y <= b.Maximum.Y + Gap && b.Minimum.Y <= a.Maximum.Y + Gap
        && a.Minimum.Z <= b.Maximum.Z + Gap && b.Minimum.Z <= a.Maximum.Z + Gap;

    private static IEnumerable<Point3D> BoxCorners(BoundingBox box)
    {
        for (int i = 0; i < 8; i++)
        {
            yield return new Point3D((i & 1) == 0 ? box.Minimum.X : box.Maximum.X, (i & 2) == 0 ? box.Minimum.Y : box.Maximum.Y, (i & 4) == 0 ? box.Minimum.Z : box.Maximum.Z);
        }
    }
}
