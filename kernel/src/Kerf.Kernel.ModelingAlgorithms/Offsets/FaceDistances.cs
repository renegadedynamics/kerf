// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// How far points are from a set of faces, asked of many points of the same faces (decision 75004's and 75003's checks): the same
/// answer as <c>Distance</c>, which starts again for every point, and costs most where a face is far away.
/// </summary>
internal sealed class FaceDistances(IEnumerable<Face> faces)
{
    private readonly One[] _faces = [.. faces.Select(static f => new One(f))];

    /// <summary>The distance from the nearest face, or null where one that could be the nearest can't be measured.</summary>
    public double? To(Point3D p) => To(p, out _);

    /// <summary>As <see cref="To(Point3D)"/>, with the nearest face, or one of them.</summary>
    public double? To(Point3D p, out Face at) => To(p, out at, out _);

    /// <summary>As <see cref="To(Point3D)"/>, with the nearest face, or one of them, and the point of it that is nearest.</summary>
    public double? To(Point3D p, out Face at, out Point3D foot)
    {
        at = default;
        foot = p;
        double nearest = double.PositiveInfinity;
        foreach (One face in _faces.OrderBy(f => f.AtLeast(p)))
        {
            if (face.AtLeast(p) >= nearest)
            {
                break;
            }
            if (face.To(p, nearest, out Point3D there) is not { } away)
            {
                return null;
            }
            if (away < nearest)
            {
                (nearest, at, foot) = (away, face.Face, there);
            }
        }
        return nearest;
    }

    // The face that was near the last point, asked first about the next
    private int _near;

    /// <summary>Whether every face is further from a point than <paramref name="distance"/>: false too where one can't be measured.</summary>
    public bool AllPast(Point3D p, double distance)
    {
        for (int k = 0; k < _faces.Length; k++)
        {
            int i = (_near + k) % _faces.Length;
            if (_faces[i].Within(p, distance))
            {
                _near = i;
                return false;
            }
        }
        return true;
    }

    /// <summary>The faces no further from a point than <paramref name="distance"/>.</summary>
    public IEnumerable<Face> Within(Point3D p, double distance) => _faces.Where(f => f.Within(p, distance)).Select(static f => f.Face);

    internal sealed class One(Face face)
    {
        public Face Face => face;

        // On an elementary surface the nearest point is known: where it is in the face, it is the face's nearest too
        private readonly bool _elementary = new FaceSurfaceAdaptor(face, false).GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus;
        private readonly Surface _surface = Tool.Surface(face)!;
        private readonly BoundingBox _box = face.BoundsOrThrow(optimal: false);
        private FClass2d? _within;

        /// <summary>At least how far the face is from a point, by its box.</summary>
        public double AtLeast(Point3D p)
        {
            if (_box.IsEmpty)
            {
                return 0;
            }
            double x = Math.Max(0, Math.Max(_box.Minimum.X - p.X, p.X - _box.Maximum.X)), y = Math.Max(0, Math.Max(_box.Minimum.Y - p.Y, p.Y - _box.Maximum.Y)),
                   z = Math.Max(0, Math.Max(_box.Minimum.Z - p.Z, p.Z - _box.Maximum.Z));
            return Math.Sqrt(x * x + y * y + z * z);
        }

        /// <summary>The distance from a point, or, where it is no less than <paramref name="most"/>, something no less than that; null where it can't be measured.</summary>
        public double? To(Point3D p, double most) => To(p, most, out _);

        /// <summary>As <see cref="To(Point3D, double)"/>, with the point of the face it is measured to.</summary>
        public double? To(Point3D p, double most, out Point3D at)
        {
            at = p;
            if (_elementary && _surface.TryProjectNearest(p, out var foot))
            {
                double away = foot.Point.DistanceTo(p);
                if (away >= most || (_within ??= new FClass2d(face, Tolerances.Linear)).Perform(new Point2D(foot.U, foot.V)) != Containment.Out)
                {
                    at = foot.Point;
                    return away;
                }
            }
            if (!face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? near))
            {
                return null;
            }
            at = near.Solutions.IsDefaultOrEmpty ? p : near.Solutions[0].PointOnA;
            return near.Value;
        }

        /// <summary>Whether the face is no further from a point than <paramref name="distance"/>, or can't be told to be.</summary>
        public bool Within(Point3D p, double distance) => AtLeast(p) <= distance && !(To(p, Math.BitIncrement(distance)) > distance);
    }
}
