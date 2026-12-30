// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Fillets;

/// <summary>
/// The distances from many points to a few faces, as <see cref="DistanceShapeShape"/> gives each (Kerf, decision 95903). A corner's patch is measured with
/// about 1,600 of them, and each made afresh boxes every edge of the face (of a slab with many posts, all the posts' feet) and searches the whole of a
/// spline. So a face is loaded once; one that is flat is asked where the point stands over it, which is its nearest point where that lies inside its edges;
/// and of the rest a search follows the foot from the last one, inside the face or along its edges, and asks where it ends whether the foot stands.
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

    /// <summary>Whether the followed foot of <paramref name="p"/> is the nearest point of the whole face, to within <paramref name="tolerance"/>.</summary>
    public bool Stands(in Point3D p, in Face face, double tolerance) => Of(face).Stands(p, tolerance);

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
        private readonly Face _face;
        private readonly List<Side> _sides = []; // its edges, once a foot has been on one
        private Point2D? _last; // the foot last found inside the face, in its parameters
        private (int Side, double T)? _edge; // or on an edge

        public Measurer(in Face face)
        {
            _face = face;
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
            if (followed && _edge is not null && AlongEdges(p) is { } beside)
            {
                return beside;
            }
            _distance.LoadS1(new MakeVertex(p).InternalVertex());
            _distance.Perform();
            if (!_distance.IsDone || _distance.SolutionCount == 0)
            {
                return null;
            }
            (_last, _edge) = (null, null);
            Point3D found = _distance.PointOnShape2(1);
            switch (_distance.SupportTypeShape2(1))
            {
                case SupportType.IsInFace:
                    _distance.ParOnFaceS2(1, out double u, out double v);
                    _last = new Point2D(u, v);
                    break;
                case SupportType.IsOnEdge:
                    _distance.ParOnEdgeS2(1, out double t);
                    Shape edge = _distance.SupportOnShape2(1);
                    int on = Sides().FindIndex(s => s.Edge.IsSame(edge));
                    _edge = on < 0 ? null : (on, t);
                    break;
                default:
                    int at = Sides().FindIndex(s => s.Ends(found) is not null);
                    _edge = at < 0 ? null : (at, _sides[at].Ends(found)!.Value);
                    break;
            }
            return (_distance.Value(), found);
        }

        public bool Stands(in Point3D p, double tolerance)
        {
            if (From(p, true) is not var (near, _))
            {
                return false;
            }
            return IsNearest(p, near, tolerance) || (From(p, false) is var (exact, _) && Math.Abs(near - exact) < tolerance);
        }

        // Whether it is proved that no point of the face is nearer than this one by more than the tolerance: each edge near enough to matter and the inside
        // are searched as the exact distance searches them, but for a nearer point alone
        private bool IsNearest(in Point3D p, double near, double tolerance)
        {
            Box at = new(p, p);
            foreach (Side side in Sides())
            {
                if (side.Box.Distance(at) >= near - tolerance)
                {
                    continue;
                }
                if (side.Curve.GetType() == CurveKind.Line)
                {
                    Line3D line = side.Curve.Line();
                    double t = Math.Clamp(ElCLib.Parameter(line, p), side.First, side.Last);
                    if (side.Curve.Value(t).DistanceTo(p) < near - tolerance)
                    {
                        return false;
                    }
                }
                else if (!(PairNearest.PointFloor(p, side.Edge, near, tolerance) is { } least && least.Floor >= near - tolerance && double.IsNaN(least.T)))
                {
                    return false;
                }
            }
            if (_surface is PlaneSurface plane)
            {
                ElSLib.Parameters(plane.Plane, p, out double u, out double v);
                return _inside.Perform(new Point2D(u, v)) == Containment.Out || plane.Value(u, v).DistanceTo(p) >= near - tolerance;
            }
            return FaceNearest.Search(_face, p, near, tolerance, 0.0) is { Proven: true, Nearest: null };
        }

        private List<Side> Sides()
        {
            if (_sides.Count == 0)
            {
                for (Explorer edges = new(_face, ShapeKind.Edge); edges.More(); edges.Next())
                {
                    Edge edge = ShapeCasts.Edge(edges.Current());
                    if (!Tool.Degenerated(edge) && !_sides.Exists(s => s.Edge.IsSame(edge)))
                    {
                        _sides.Add(new Side(edge));
                    }
                }
            }
            return _sides;
        }

        // Newton's steps along the edge the last foot was on, and on along the next from an end where that leads nearer; then into the face, where the
        // point of its surface square to the way to the point is in it. Null where they don't settle
        private (double Value, Point3D Foot)? AlongEdges(Point3D p)
        {
            (int on, double t) = _edge!.Value;
            for (int i = 0; i < 20; i++)
            {
                Side side = _sides[on];
                side.Curve.D2(t, out Point3D at, out Vector3D d1, out Vector3D d2);
                Vector3D from = new(p, at);
                double slope = from.Dot(d1), bend = d1.Dot(d1) + from.Dot(d2), away = from.Magnitude;
                bool settled;
                if (t <= side.First && slope >= 0 || t >= side.Last && slope <= 0)
                {
                    int next = _sides.FindIndex(s => s != side && s.Descends(p, at));
                    settled = next < 0;
                    if (!settled)
                    {
                        (on, t) = (next, _sides[next].Ends(at)!.Value);
                    }
                }
                else
                {
                    if (!(bend > 0))
                    {
                        return null;
                    }
                    double next = Math.Clamp(t - slope / bend, side.First, side.Last);
                    settled = Math.Abs(next - t) * d1.Magnitude < 1e-10 * away;
                    t = settled ? t : next;
                }
                if (settled)
                {
                    if (_surface is not PlaneSurface && side.OnFace(_face) is { } curve && Followed(p, curve.Value(t)) is { } inside && inside.Value < away)
                    {
                        return inside;
                    }
                    (_last, _edge) = (null, (on, t));
                    return (away, at);
                }
            }
            return null;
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
                    (_last, _edge) = (new Point2D(u, v), null);
                    return (to.Magnitude, foot);
                }
                u += stepU;
                v += stepV;
            }
            return null;
        }
    }

    // An edge of a face
    private sealed class Side
    {
        public readonly Edge Edge;
        public readonly EdgeCurveAdaptor Curve;
        public readonly double First, Last;
        public readonly Box Box;
        private readonly Point3D _start, _end;
        private Curve2D? _onFace;

        public Side(in Edge edge)
        {
            Edge = edge;
            Curve = new EdgeCurveAdaptor(edge);
            Tool.Range(edge, out First, out Last);
            (_start, _end) = (Curve.Value(First), Curve.Value(Last));
            var box = new Box();
            Bounds.Add(edge, ref box);
            Box = box;
        }

        public Curve2D? OnFace(in Face face) => _onFace ??= Tool.CurveOnSurface(Edge, face, out _, out _);

        /// <summary>The parameter of its end at this point; null where neither is there.</summary>
        public double? Ends(in Point3D at) => _start.DistanceTo(at) < 1e-6 ? First : _end.DistanceTo(at) < 1e-6 ? Last : null;

        /// <summary>Whether it leads from an end here towards the point.</summary>
        public bool Descends(in Point3D p, in Point3D at)
        {
            if (Ends(at) is not { } t)
            {
                return false;
            }
            Curve.D1(t, out Point3D end, out Vector3D along);
            double slope = new Vector3D(p, end).Dot(along);
            return (t == First ? -slope : slope) > 1e-9 * along.Magnitude * end.DistanceTo(p);
        }
    }
}
