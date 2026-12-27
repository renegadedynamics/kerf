// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// How far a flat face carried straight out along its normal lies from another face that runs the same way, a plane's or a
/// cylinder's, measured in the flat face's plane (decision 75003).
/// </summary>
/// <remarks>
/// Seen along the way it is carried, the solid is the flat face and the other face a line or an arc, and nothing is further apart
/// seen so than it is. Both are lines and arcs where their edges are, so the distance is exact, and costs nothing beside that of a
/// solid from a curved face, half a second where the two are nearly as far apart all along, as a wall's two sides are.
/// </remarks>
internal static class OffsetProfiles
{
    // Slack in an angle or along a line, towards the nearer answer
    private const double Slack = 1e-9;

    /// <summary>At least how far <paramref name="other"/> is from <paramref name="floor"/> carried out along <paramref name="up"/>,
    /// its unit normal; null where the two aren't lines and arcs seen so, or it lies over the floor.</summary>
    public static double? Between(Face floor, Vector3D up, Face other)
    {
        Point3D origin = floor.AllVertices().First().Point;
        Vector3D x = Math.Abs(up.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        x -= up * x.Dot(up);
        x /= x.Magnitude;
        var frame = new Frame(origin, x, up.Cross(x), up);
        if (Seen(other, frame) is not { } line || Outline(floor, frame) is not { } outline)
        {
            return null;
        }
        // Over the floor the two could be apart seen from the side alone, and by more than its outline says
        Point3D on = origin + frame.X * line.A.X + frame.Y * line.A.Y;
        if (!Tool.Surface(floor)!.TryProjectNearest(on, out var foot)
            || new FClass2d(floor, Tolerances.Linear).Perform(new Point2D(foot.U, foot.V)) != Containment.Out)
        {
            return null;
        }
        return outline.Min(o => Apart(o, line));
    }

    private readonly record struct Frame(Point3D Origin, Vector3D X, Vector3D Y, Vector3D Up)
    {
        public Vector2D Of(Point3D p) => new((p - Origin).Dot(X), (p - Origin).Dot(Y));
    }

    // A line from A to B, or, with a radius, the arc of it about a centre from A, round by Turn to B
    private readonly record struct Piece(Vector2D A, Vector2D B, Vector2D Center = default, double Radius = 0, double From = 0, double Turn = 0)
    {
        public static Piece Arc(Vector2D center, double radius, double from, double turn) =>
            new(At(center, radius, from), At(center, radius, from + turn), center, radius, from, turn);

        public static Vector2D At(Vector2D center, double radius, double angle) => center + new Vector2D(Math.Cos(angle), Math.Sin(angle)) * radius;

        // Whether the arc goes through an angle
        public bool Holds(double angle)
        {
            double past = Math.IEEERemainder(angle - From - Turn / 2, 2 * Math.PI);
            return Math.Abs(past) <= Math.Abs(Turn) / 2 + Slack;
        }

        public double To(Vector2D p)
        {
            if (Radius > 0)
            {
                Vector2D way = p - Center;
                return way.Magnitude <= Slack * Radius || Holds(Math.Atan2(way.Y, way.X)) ? Math.Abs(way.Magnitude - Radius)
                    : Math.Min((p - A).Magnitude, (p - B).Magnitude);
            }
            Vector2D along = B - A;
            double length = along.Dot(along);
            double at = length > 0 ? Math.Clamp((p - A).Dot(along) / length, 0, 1) : 0;
            return (p - A - along * at).Magnitude;
        }
    }

    private static double Apart(Piece a, Piece b)
    {
        double least = Math.Min(Math.Min(a.To(b.A), a.To(b.B)), Math.Min(b.To(a.A), b.To(a.B)));
        if (a.Radius > 0 && b.Radius > 0)
        {
            return Math.Min(least, Arcs(a, b));
        }
        if (a.Radius > 0 || b.Radius > 0)
        {
            return Math.Min(least, a.Radius > 0 ? LineAndArc(b, a) : LineAndArc(a, b));
        }
        Vector2D u = a.B - a.A, v = b.B - b.A, w = b.A - a.A;
        double turned = Cross(u, v);
        if (Math.Abs(turned) <= Slack * u.Magnitude * v.Magnitude)
        {
            return least;
        }
        double s = Cross(w, v) / turned, t = Cross(w, u) / turned;
        return Between(s) && Between(t) ? 0 : least;
    }

    // Where the line crosses the arc, and where it comes nearest its centre
    private static double LineAndArc(Piece line, Piece arc)
    {
        Vector2D along = line.B - line.A;
        double length = along.Magnitude;
        if (!(length > 0))
        {
            return double.PositiveInfinity;
        }
        along /= length;
        double nearest = (arc.Center - line.A).Dot(along);
        Vector2D foot = line.A + along * nearest, way = foot - arc.Center;
        double from = way.Magnitude;
        if (from < arc.Radius)
        {
            double half = Math.Sqrt(arc.Radius * arc.Radius - from * from);
            foreach (double at in new[] { nearest - half, nearest + half })
            {
                Vector2D to = line.A + along * at - arc.Center;
                if (Between(at / length) && arc.Holds(Math.Atan2(to.Y, to.X)))
                {
                    return 0;
                }
            }
        }
        return Between(nearest / length) && (from <= Slack * arc.Radius || arc.Holds(Math.Atan2(way.Y, way.X))) ? Math.Abs(from - arc.Radius) : double.PositiveInfinity;
    }

    // Where the arcs cross, and where the line through their centres meets both
    private static double Arcs(Piece a, Piece b)
    {
        Vector2D between = b.Center - a.Center;
        double apart = between.Magnitude, least = double.PositiveInfinity;
        if (apart <= Slack * (a.Radius + b.Radius))
        {
            return least;
        }
        double way = Math.Atan2(between.Y, between.X);
        foreach (double one in new[] { way, way + Math.PI })
        {
            foreach (double other in new[] { way, way + Math.PI })
            {
                if (a.Holds(one) && b.Holds(other))
                {
                    least = Math.Min(least, (Piece.At(a.Center, a.Radius, one) - Piece.At(b.Center, b.Radius, other)).Magnitude);
                }
            }
        }
        double cosine = (apart * apart + a.Radius * a.Radius - b.Radius * b.Radius) / (2 * apart * a.Radius);
        if (Math.Abs(cosine) <= 1)
        {
            foreach (double at in new[] { way + Math.Acos(cosine), way - Math.Acos(cosine) })
            {
                Vector2D to = Piece.At(a.Center, a.Radius, at) - b.Center;
                if (a.Holds(at) && b.Holds(Math.Atan2(to.Y, to.X)))
                {
                    return 0;
                }
            }
        }
        return least;
    }

    private static bool Between(double part) => part >= -Slack && part <= 1 + Slack;

    private static double Cross(Vector2D a, Vector2D b) => a.X * b.Y - a.Y * b.X;

    // A face that runs along the way up, as it is seen along it
    private static Piece? Seen(Face face, Frame frame)
    {
        FaceSurfaceAdaptor on = new(face, false);
        switch (on.GetType())
        {
            case SurfaceKind.Cylinder when new Vector3D(on.Cylinder().CoordinateSystem.ZDirection).Cross(frame.Up).Magnitude <= Slack:
                BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out _);
                on.D1(u0, v0, out Point3D from, out Vector3D way, out _);
                Vector2D center = frame.Of(on.Cylinder().CoordinateSystem.Origin), start = frame.Of(from) - center;
                bool left = Cross(start, new Vector2D(way.Dot(frame.X), way.Dot(frame.Y))) > 0;
                return Piece.Arc(center, on.Cylinder().Radius, Math.Atan2(start.Y, start.X), left ? u1 - u0 : u0 - u1);
            case SurfaceKind.Plane when Math.Abs(new Vector3D(on.Plane().CoordinateSystem.ZDirection).Dot(frame.Up)) <= Slack:
                Vector3D level = frame.Up.Cross(new Vector3D(on.Plane().CoordinateSystem.ZDirection));
                (Point3D At, double Along)? least = null, most = null;
                foreach (Edge edge in face.AllEdges())
                {
                    if (Outermost(edge, level) is not { } ends)
                    {
                        return null;
                    }
                    foreach (Point3D p in ends)
                    {
                        double along = (p - frame.Origin).Dot(level);
                        least = least is { } l && l.Along <= along ? least : (p, along);
                        most = most is { } m && m.Along >= along ? most : (p, along);
                    }
                }
                return least is { } one && most is { } other ? new Piece(frame.Of(one.At), frame.Of(other.At)) : null;
            default:
                return null;
        }
    }

    // Points of an edge among which are its furthest each way along a direction in its plane; null where it is neither a line nor an
    // arc, or is loose
    private static List<Point3D>? Outermost(Edge edge, Vector3D along)
    {
        if (edge.IsDegenerate || Tool.Tolerance(edge) > 100 * Tolerances.Linear)
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        List<Point3D> points = [curve.Value(first), curve.Value(last)];
        if (curve.GetType() == CurveKind.Line)
        {
            return points;
        }
        if (curve.GetType() != CurveKind.Circle)
        {
            return null;
        }
        Circle3D circle = curve.Circle();
        double furthest = Math.Atan2(along.Dot(new Vector3D(circle.YAxis.Direction)), along.Dot(new Vector3D(circle.XAxis.Direction)));
        foreach (double at in new[] { furthest, furthest + Math.PI })
        {
            double past = first + Math.IEEERemainder(at - first, 2 * Math.PI);
            past += past < first ? 2 * Math.PI : 0;
            if (past < last)
            {
                points.Add(curve.Value(past));
            }
        }
        return points;
    }

    // A face's edges, seen in the frame; null where one is neither a line nor an arc square to the way up, or is loose
    private static List<Piece>? Outline(Face face, Frame frame)
    {
        var pieces = new List<Piece>();
        foreach (Edge edge in face.AllEdges())
        {
            if (edge.IsDegenerate || Tool.Tolerance(edge) > 100 * Tolerances.Linear)
            {
                return null;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            if (curve.GetType() == CurveKind.Line)
            {
                pieces.Add(new Piece(frame.Of(curve.Value(first)), frame.Of(curve.Value(last))));
            }
            else if (curve.GetType() == CurveKind.Circle && new Vector3D(curve.Circle().Axis.Direction) is var axis
                     && axis.Cross(frame.Up).Magnitude <= Slack)
            {
                Vector2D center = frame.Of(curve.Circle().Origin), start = frame.Of(curve.Value(first)) - center;
                pieces.Add(Piece.Arc(center, curve.Circle().Radius, Math.Atan2(start.Y, start.X), axis.Dot(frame.Up) > 0 ? last - first : first - last));
            }
            else
            {
                return null;
            }
        }
        return pieces;
    }
}
