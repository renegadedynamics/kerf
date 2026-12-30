// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Fillets;

/// <summary>
/// The distances from many points to a few faces, as <see cref="DistanceShapeShape"/> gives each (Kerf, decision 95903). A corner's patch is measured with
/// some 1,600 of them, and each made afresh boxes every edge of the face (of a slab with many posts, all the posts' feet) and searches the whole of a
/// spline. So a face is loaded once; one that is flat is asked where the point stands over it, which is its nearest point where that lies inside its edges;
/// and of another the foot can be followed from the last one, for a search that asks for the exact distance where it ends.
/// </summary>
/// <remarks>Made for one operation's measuring and dropped with it. For one thread.</remarks>
internal sealed class FaceDistances
{
    private readonly Dictionary<Face, Measurer> _faces = new(ShapeComparer<Face>.Equal);

    /// <summary>The distance from <paramref name="p"/> to <paramref name="face"/> and the point of it nearest to it; null where none is found.</summary>
    /// <param name="p">The point.</param>
    /// <param name="face">The face.</param>
    /// <param name="followed">Whether a foot followed from the last one will do, where it lies inside the face: a nearest point there, but not proved the
    /// nearest of the whole face.</param>
    public (double Value, Point3D Foot)? From(in Point3D p, in Face face, bool followed = false) => Of(face).From(p, followed);

    /// <summary>Whether the point of the face's surface at <paramref name="uv"/> is clearly inside its edges.</summary>
    public bool IsInside(in Point2D uv, in Face face) => Of(face).IsInside(uv);

    private Measurer Of(in Face face)
    {
        if (!_faces.TryGetValue(face, out Measurer? one))
        {
            _faces[face] = one = new Measurer(face);
        }
        return one;
    }

    private sealed class Measurer
    {
        private readonly Surface _surface;
        private readonly FClass2d _inside;
        private readonly DistanceShapeShape _distance = new();
        private Point2D? _last; // the foot last found inside the face, in its parameters

        public Measurer(in Face face)
        {
            _surface = Tool.Surface(face)!; // a face beside a round has one
            _inside = new FClass2d(face, Precision.Confusion());
            _distance.LoadS2(face);
            _distance.KeepS2();
        }

        public bool IsInside(in Point2D uv) => _inside.Perform(uv) == Containment.In;

        public (double Value, Point3D Foot)? From(in Point3D p, bool followed)
        {
            if (_surface is PlaneSurface plane)
            {
                ElSLib.Parameters(plane.Plane, p, out double u, out double v);
                if (IsInside(new Point2D(u, v)))
                {
                    Point3D foot = plane.Value(u, v);
                    return (p.DistanceTo(foot), foot);
                }
            }
            else if (followed && _last is { } from && Followed(p, from) is { } near)
            {
                return near;
            }
            _distance.LoadS1(new MakeVertex(p).InternalVertex());
            _distance.Perform();
            if (!_distance.IsDone || _distance.SolutionCount == 0)
            {
                return null;
            }
            if (_distance.SupportTypeShape2(1) == SupportType.IsInFace)
            {
                _distance.ParOnFaceS2(1, out double u, out double v);
                _last = new Point2D(u, v);
            }
            return (_distance.Value(), _distance.PointOnShape2(1));
        }

        // Newton's steps to where the surface is square to the way to the point, and nearest there; null where they don't settle inside the face
        private (double Value, Point3D Foot)? Followed(in Point3D p, Point2D from)
        {
            double u = from.X, v = from.Y;
            for (int i = 0; i < 12; i++)
            {
                _surface.D2(u, v, out Point3D foot, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D dvv, out Vector3D duv);
                Vector3D to = new(foot, p);
                double a = du.Dot(du) - to.Dot(duu), b = du.Dot(dv) - to.Dot(duv), c = dv.Dot(dv) - to.Dot(dvv), det = a * c - b * b;
                if (!(a > 0 && det > 1e-12 * a * c))
                {
                    return null;
                }
                double alongU = to.Dot(du), alongV = to.Dot(dv);
                double stepU = (alongU * c - alongV * b) / det, stepV = (alongV * a - alongU * b) / det;
                if ((stepU * du + stepV * dv).Magnitude < 1e-10 * to.Magnitude)
                {
                    if (!IsInside(new Point2D(u, v)))
                    {
                        return null;
                    }
                    _last = new Point2D(u, v);
                    return (to.Magnitude, foot);
                }
                u += stepU;
                v += stepV;
            }
            return null;
        }
    }
}
