// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// What a round or a chamfer may take away (lane VRF, review 3's H1; decision 81116). It changes a part only inside its own
// region: the space between the two faces of each edge of its chain and the surface the ball sweeps, cut off by the faces that
// end an open chain. A face of the part may vanish only where all of it lies in that region, as the walls of a dimple, a hole's
// blind end or a void do; nothing that stands outside it may, wherever on the part it stands. Asked of the result where ChFi3d
// deleted faces and no cut is known, in three parts, each one side of that region:
//   the ball's sweep: a vanished face lies outside the result (OutsideResult, as before);
//   the rest of the part's skin: no face of the result has grown over where a vanished feature stood (Healed);
//   the faces the region lies behind: no point of a vanished face is in front of the chain's faces where it is nearest the
//   chain, nor past the faces that end the chain there (BeyondFaces).
internal static partial class FilletLimits
{
    /// <summary>A chain of tangent edges that a round or a chamfer runs along, as ChFi3d laid it out.</summary>
    /// <param name="Edges">Its edges in order.</param>
    /// <param name="Closed">Whether it closes on itself, and so has no ends.</param>
    internal readonly record struct EdgeRun(Edge[] Edges, bool Closed);

    /// <summary>The chains a builder laid its edges out in.</summary>
    internal static EdgeRun[] EdgeRuns(LocalOperation made)
    {
        var runs = new EdgeRun[made.ContourCount];
        for (int ic = 1; ic <= runs.Length; ic++)
        {
            var edges = new Edge[made.NbEdges(ic)];
            for (int j = 1; j <= edges.Length; j++)
            {
                edges[j - 1] = made.Edge(ic, j);
            }
            runs[ic - 1] = new EdgeRun(edges, made.Closed(ic));
        }
        return runs;
    }

    // Why a vanished face isn't the round's to take
    private enum Standing
    {
        // It is: everything asked lies in the round's region
        Within,

        // A face of the result covers where it stood
        Healed,

        // It stands in front of a face the region lies behind
        Beyond,
    }

    // One edge of a chain with what bounds the region beside it: its two faces, and at an end of an open chain the faces that cut
    // the round off there
    private sealed record RegionLink(EdgeCurveAdaptor Curve, Face[] Sides, Point3D Start, Point3D End, Face[] StartCaps, Face[] EndCaps);

    // A face's surface, to ask how far in front of it a point is
    private sealed class Front
    {
        private readonly Face _face;
        private readonly FaceSurfaceAdaptor _adaptor;
        private readonly bool _flat;
        private readonly Point3D _origin;
        private readonly Vector3D _up;
        private readonly Surface? _surface;
        private readonly (Point3D On, Vector3D Along, double Radius, double Side)? _round;

        public Front(Face face)
        {
            _face = face;
            _adaptor = new FaceSurfaceAdaptor(face);
            _flat = _adaptor.GetType() == SurfaceKind.Plane;
            if (_flat)
            {
                _origin = _adaptor.Plane().Origin;
                _up = new Vector3D(OutwardNormal(face, _adaptor.Plane()));
            }
            else
            {
                _surface = Tool.Surface(face);
                if (_adaptor.GetType() == SurfaceKind.Cylinder)
                {
                    // A cylinder's nearest point is along its radius, and no projection is wanted. Which side is out, from the
                    // face's normal where its parameters start
                    Cylinder3D cylinder = _adaptor.Cylinder();
                    var along = new Vector3D(cylinder.Axis.Direction);
                    double u = _adaptor.FirstUParameter(), v = _adaptor.FirstVParameter();
                    if (double.IsFinite(u) && double.IsFinite(v) && Normal(u, v) is { } normal)
                    {
                        var radial = new Vector3D(cylinder.Axis.Origin, _adaptor.Value(u, v));
                        radial -= along * radial.Dot(along);
                        _round = (cylinder.Axis.Origin, along, cylinder.Radius, radial.Dot(normal) >= 0 ? 1 : -1);
                    }
                }
            }
        }

        public double Tolerance => Tool.Tolerance(_face);

        // The point's height over the surface on the side away from the part, at its nearest point of the surface; null where it
        // has none
        public double? Height(in Point3D p)
        {
            if (_flat)
            {
                return new Vector3D(_origin, p).Dot(_up);
            }
            if (_round is { } round)
            {
                var radial = new Vector3D(round.On, p);
                radial -= round.Along * radial.Dot(round.Along);
                return round.Side * (radial.Magnitude - round.Radius);
            }
            if (_surface is null)
            {
                return null;
            }
            var projection = new ProjectPointOnSurface(p, _surface);
            if (projection.NbPoints() == 0)
            {
                return null;
            }
            projection.LowerDistanceParameters(out double u, out double v);
            return Over(u, v, p);
        }

        // The outward unit normal at a point of the surface
        public Vector3D? Normal(double u, double v)
        {
            _adaptor.D1(u, v, out _, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            return normal.Magnitude > 0 ? normal / normal.Magnitude * (_face.Orientation == Orientation.Reversed ? -1 : 1) : null;
        }

        public Point3D Point(Point2D uv) => _adaptor.Value(uv.X, uv.Y);

        private double? Over(double u, double v, in Point3D p)
        {
            Point3D foot = _adaptor.Value(u, v);
            return Normal(u, v) is { } normal ? new Vector3D(foot, p).Dot(normal) : null;
        }
    }

    // Whether what vanished stands outside the round's region: see the head of this file. The faces are those ChFi3d deleted away
    // from the edges, each already shown to lie outside the result
    private static Standing OutsideRegion(Shape shape, IReadOnlyList<EdgeRun> runs, List<Face> lost, Shape result)
    {
        var neighbours = new Neighbours(shape);
        var fronts = new Dictionary<Shape, Front>(ShapeHasher.Instance);
        Front FrontOf(Face face)
        {
            if (!fronts.TryGetValue(face, out Front? front))
            {
                fronts[face] = front = new Front(face);
            }
            return front;
        }
        List<RegionLink>? links = null;
        Kerf.Engine.Classification.SolidClassifier[]? solids = null;
        var left = new HashSet<Shape>(lost.Select(static f => (Shape)f), ShapeHasher.Instance);
        while (left.Count > 0)
        {
            // One group of vanished faces joined to one another, and its foot: the edges it shares with faces that aren't of it
            var group = new List<Face>();
            var foot = new List<(Edge Edge, Face On)>();
            var open = new Queue<Face>();
            Face start = lost.First(f => left.Contains(f));
            left.Remove(start);
            open.Enqueue(start);
            var member = new HashSet<Shape>(ShapeHasher.Instance) { start };
            while (open.Count > 0)
            {
                Face face = open.Dequeue();
                group.Add(face);
                foreach (Edge edge in face.AllEdges())
                {
                    foreach (Face next in neighbours.Faces(edge))
                    {
                        if (left.Remove(next))
                        {
                            member.Add(next);
                            open.Enqueue(next);
                        }
                    }
                }
            }
            foreach (Face face in group)
            {
                foreach (Edge edge in neighbours.Edges(face))
                {
                    foreach (Face next in neighbours.Faces(edge))
                    {
                        if (!member.Contains(next) && !Tool.Degenerated(edge))
                        {
                            foot.Add((edge, next));
                        }
                    }
                }
            }
            // A void has no foot: its walls go with the material round it, which lying outside the result has shown
            if (foot.Count == 0)
            {
                continue;
            }
            solids ??= [.. result.AllSolids().Select(static s => new Kerf.Engine.Classification.SolidClassifier(s))];
            foreach ((Edge edge, Face on) in foot)
            {
                if (Healed(edge, on, FrontOf(on), solids))
                {
                    return Standing.Healed;
                }
            }
            links ??= RegionLinks(neighbours, runs);
            var touched = new HashSet<Shape>(foot.Select(static f => (Shape)f.On), ShapeHasher.Instance);
            foreach (Face face in group)
            {
                double own = Tool.Tolerance(face);
                foreach (Point3D p in PointsOf(face))
                {
                    if (BeyondFaces(p, own, links, touched, FrontOf))
                    {
                        return Standing.Beyond;
                    }
                }
            }
        }
        return Standing.Within;
    }

    // Whether the face beside a vanished feature's foot has grown across it: a point of that face's own surface just past the foot
    // edge, on the feature's side, is on the result's skin. A round makes no surface but its own, so skin there is the face
    // closed over where the feature stood. Asked a quarter, a half and three quarters along the edge
    private static bool Healed(Edge edge, Face on, Front front, Kerf.Engine.Classification.SolidClassifier[] solids)
    {
        if (Tool.CurveOnSurface(edge, on, out double first, out double last) is not { } curve)
        {
            return false;
        }
        var surface = new FaceSurfaceAdaptor(on);
        double tolerance = Math.Max(Tolerance, 2 * (Tool.Tolerance(edge) + front.Tolerance));
        // The edge's size: how far its points lie from its start
        Point2D from = curve.Value(first);
        Point3D head = surface.Value(from.X, from.Y);
        double size = 0;
        for (int i = 1; i <= 8; i++)
        {
            Point2D uv = curve.Value(first + (last - first) * i / 8);
            size = Math.Max(size, surface.Value(uv.X, uv.Y).DistanceTo(head));
        }
        foreach (double share in (ReadOnlySpan<double>)[0.5, 0.25, 0.75])
        {
            double t = first + (last - first) * share;
            curve.D1(t, out Point2D uv, out Vector2D along);
            surface.D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
            Vector3D tangent = along.X * du + along.Y * dv, normal = du.Cross(dv), across = normal.Cross(tangent);
            double a = du.Dot(du), b = du.Dot(dv), c = dv.Dot(dv), det = a * c - b * b;
            if (!(across.Magnitude > 0) || !(det > 1e-24 * a * c))
            {
                continue;
            }
            across /= across.Magnitude;
            // The step across in the surface's parameters, for each unit of length
            double p = across.Dot(du), q = across.Dot(dv);
            Vector2D step = new((c * p - b * q) / det, (a * q - b * p) / det);
            // From a thousandth of the edge's size down to ten tolerances: a foot narrower than the step has the face on its far side
            for (double reach = Math.Max(1e-3 * size, 100 * tolerance); reach >= 10 * tolerance; reach /= 10)
            {
                Point2D one = new(uv.X + reach * step.X, uv.Y + reach * step.Y), other = new(uv.X - reach * step.X, uv.Y - reach * step.Y);
                bool inOne = PointInFace(on, one), inOther = PointInFace(on, other);
                if (inOne == inOther)
                {
                    continue;
                }
                Point2D past = inOne ? other : one;
                Point3D beyond = surface.Value(past.X, past.Y);
                foreach (Kerf.Engine.Classification.SolidClassifier solid in solids)
                {
                    solid.Perform(beyond, tolerance);
                    if (solid.State() == Containment.On)
                    {
                        return true;
                    }
                }
                break;
            }
        }
        return false;
    }

    // The chains' edges with the faces that bound the region beside each
    private static List<RegionLink> RegionLinks(Neighbours neighbours, IReadOnlyList<EdgeRun> runs)
    {
        var links = new List<RegionLink>();
        foreach (EdgeRun run in runs)
        {
            for (int i = 0; i < run.Edges.Length; i++)
            {
                Edge edge = run.Edges[i];
                IReadOnlyList<Face> sides = neighbours.Faces(edge);
                if (Tool.Degenerated(edge) || sides.Count != 2)
                {
                    continue;
                }
                var curve = new EdgeCurveAdaptor(edge);
                double a = curve.FirstParameter(), b = curve.LastParameter();
                curve.D1(a, out Point3D start, out Vector3D startWay);
                curve.D1(b, out Point3D end, out Vector3D endWay);
                // An end of the chain is an end of its first or last edge that no other edge of the chain comes to
                bool startEnds = !run.Closed && (i == 0 || i == run.Edges.Length - 1) && !MeetsAnother(run, i, start);
                bool endEnds = !run.Closed && (i == 0 || i == run.Edges.Length - 1) && !MeetsAnother(run, i, end);
                links.Add(new RegionLink(curve, [sides[0], sides[1]], start, end,
                                         startEnds ? Caps(neighbours, edge, sides, start, -1 * startWay) : [],
                                         endEnds ? Caps(neighbours, edge, sides, end, endWay) : []));
            }
        }
        return links;

        static bool MeetsAnother(EdgeRun run, int index, Point3D at)
        {
            for (int j = 0; j < run.Edges.Length; j++)
            {
                if (j != index && run.Edges[j].AllVertices().Any(v => Tool.Pnt(v).DistanceTo(at) <= Tool.Tolerance(v) + Tolerance))
                {
                    return true;
                }
            }
            return false;
        }
    }

    // The faces that cut a round off at an open end of its chain: those at the end's vertex, other than the edge's own two, that
    // face the way the chain leaves by. One that faces back along the chain, as a wall the edge runs into, is no end of the
    // region: the region lies in front of it
    private static Face[] Caps(Neighbours neighbours, Edge edge, IReadOnlyList<Face> sides, Point3D at, Vector3D leaving)
    {
        var caps = new List<Face>();
        if (!(leaving.Magnitude > 0))
        {
            return [];
        }
        leaving /= leaving.Magnitude;
        foreach (Vertex vertex in edge.AllVertices())
        {
            if (Tool.Pnt(vertex).DistanceTo(at) > Tool.Tolerance(vertex) + Tolerance)
            {
                continue;
            }
            foreach (Face face in neighbours.Faces(vertex))
            {
                if (sides.Any(s => s.IsSame(face)) || caps.Any(c => c.IsSame(face)))
                {
                    continue;
                }
                // Its outward normal at the vertex
                var front = new Front(face);
                Vector3D? normal = null;
                foreach (Edge held in neighbours.Edges(face))
                {
                    if (held.AllVertices().Any(v => v.IsSame(vertex)) && Tool.CurveOnSurface(held, face, out double first, out double last) is { } curve)
                    {
                        Point2D head = curve.Value(first), tail = curve.Value(last);
                        Point2D uv = front.Point(head).DistanceTo(at) <= front.Point(tail).DistanceTo(at) ? head : tail;
                        normal = front.Normal(uv.X, uv.Y);
                        if (normal is not null)
                        {
                            break;
                        }
                    }
                }
                if (normal is { } outward && outward.Dot(leaving) > 1e-6)
                {
                    caps.Add(face);
                }
            }
        }
        return [.. caps];
    }

    // Whether a point of a vanished face is in front of a face the round's region lies behind, where the point is: the two faces of
    // the chain's edge nearest it, and the faces that end the chain where it is past that end or about it (no further back from
    // the end along the chain than twice its own distance from the chain, or the feature it is of stands on that face). Nearest
    // two edges alike, as beside the joint of two, it is in front only where it is by both
    private static bool BeyondFaces(Point3D p, double own, List<RegionLink> links, HashSet<Shape> touched, Func<Face, Front> frontOf)
    {
        if (links.Count == 0)
        {
            return false;
        }
        var nearest = new (double Distance, Point3D At)[links.Count];
        double least = double.PositiveInfinity;
        for (int i = 0; i < links.Count; i++)
        {
            nearest[i] = Nearest(links[i].Curve, p);
            least = Math.Min(least, nearest[i].Distance);
        }
        bool any = false;
        for (int i = 0; i < links.Count; i++)
        {
            if (nearest[i].Distance > least * (1 + 1e-9) + Tolerance)
            {
                continue;
            }
            any = true;
            RegionLink link = links[i];
            bool beyond = link.Sides.Any(InFront);
            foreach ((Point3D end, Face[] caps) in (ReadOnlySpan<(Point3D, Face[])>)[(link.Start, link.StartCaps), (link.End, link.EndCaps)])
            {
                foreach (Face cap in caps)
                {
                    beyond |= (nearest[i].At.DistanceTo(end) <= 2 * nearest[i].Distance || touched.Contains(cap)) && InFront(cap);
                }
            }
            if (!beyond)
            {
                return false;
            }
        }
        return any;

        bool InFront(Face face)
        {
            Front front = frontOf(face);
            return front.Height(p) is { } height && height > Math.Max(Tolerance, 2 * (own + front.Tolerance));
        }
    }

    // The point of an edge's curve nearest a point: the nearest of 48 along it, closed in on between its neighbours
    private static (double Distance, Point3D At) Nearest(EdgeCurveAdaptor curve, Point3D p)
    {
        const int count = 48;
        double a = curve.FirstParameter(), b = curve.LastParameter(), best = double.PositiveInfinity;
        // A line's and a circle's nearest point in closed form: the search below was most of this check's time
        CurveKind kind = curve.GetType();
        if (kind is CurveKind.Line or CurveKind.Circle && b > a)
        {
            double t;
            if (kind == CurveKind.Line)
            {
                curve.D1(a, out Point3D from, out Vector3D speed);
                t = Math.Clamp(a + new Vector3D(from, p).Dot(speed) / speed.Dot(speed), a, b);
            }
            else
            {
                t = Kerf.Engine.Geometry.ElCLib.Parameter(curve.Circle(), p);
                t += Math.Ceiling((a - t) / (2 * Math.PI)) * 2 * Math.PI;
                if (t > b)
                {
                    t = curve.Value(a).DistanceTo(p) <= curve.Value(b).DistanceTo(p) ? a : b;
                }
            }
            Point3D on = curve.Value(t);
            return (on.DistanceTo(p), on);
        }
        int at = 0;
        for (int i = 0; i <= count; i++)
        {
            double d = curve.Value(a + (b - a) * i / count).DistanceTo(p);
            if (d < best)
            {
                (best, at) = (d, i);
            }
        }
        double lo = a + (b - a) * Math.Max(at - 1, 0) / count, hi = a + (b - a) * Math.Min(at + 1, count) / count, g = (Math.Sqrt(5) - 1) / 2;
        for (int k = 0; k < 80 && hi - lo > 1e-14 * (Math.Abs(a) + Math.Abs(b) + (b - a)); k++)
        {
            double c = hi - g * (hi - lo), d = lo + g * (hi - lo);
            if (curve.Value(c).DistanceTo(p) < curve.Value(d).DistanceTo(p))
            {
                hi = d;
            }
            else
            {
                lo = c;
            }
        }
        Point3D found = curve.Value((lo + hi) / 2);
        return (found.DistanceTo(p), found);
    }

    // The points a vanished face is asked at: its vertices, seventeen along each of its edges and a 9 x 9 grid inside it
    private static IEnumerable<Point3D> PointsOf(Face face)
    {
        foreach (Vertex vertex in face.AllVertices())
        {
            yield return Tool.Pnt(vertex);
        }
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            for (int i = 1; i < 16; i++)
            {
                yield return curve.Value(a + (b - a) * i / 16);
            }
        }
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        var surface = new FaceSurfaceAdaptor(face);
        for (int i = 0; i <= 8; i++)
        {
            for (int j = 0; j <= 8; j++)
            {
                Point2D uv = new(u1 + (u2 - u1) * i / 8, v1 + (v2 - v1) * j / 8);
                if (PointInFace(face, uv))
                {
                    yield return surface.Value(uv.X, uv.Y);
                }
            }
        }
    }
}
