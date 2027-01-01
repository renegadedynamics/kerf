// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>A flat face bounded by straight edges and circles, for telling another apart from it without a mesh (<see cref="RoundFace.IsClearOf(FlatFace)"/>).</summary>
internal sealed class FlatFace
{
    private readonly Face _face;
    private readonly Plane3D _plane;
    private readonly List<(Point3D From, Point3D To)> _lines;
    private readonly List<(Point3D Middle, double Radius)> _circles;
    private FClass2d? _classifier;

    private FlatFace(Face face, in Plane3D plane, List<(Point3D From, Point3D To)> lines, List<(Point3D Middle, double Radius)> circles)
    {
        (_face, _plane, _lines, _circles) = (face, plane, lines, circles);
        Normal = new Vector3D(plane.CoordinateSystem.ZDirection);
    }

    internal Vector3D Normal { get; }

    internal Point3D Origin => _plane.Origin;

    /// <summary>Whether only straight edges bound it, so that it lies within its corners.</summary>
    internal bool StraightSided => _circles.Count == 0;

    internal IReadOnlyList<(Point3D From, Point3D To)> Lines => _lines;

    internal IEnumerable<Point3D> Corners => _lines.Select(static l => l.From).Concat(_lines.Select(static l => l.To));

    /// <summary>The face, or null where an edge of it is neither a line nor a circle.</summary>
    internal static FlatFace? Of(Face face, in Plane3D plane)
    {
        var lines = new List<(Point3D, Point3D)>();
        var circles = new List<(Point3D, double)>();
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            var edge = (Edge)edges.Current().Oriented(Orientation.Forward);
            if (Tool.Degenerated(edge) || Tool.Curve(edge, out _, out _) is null)
            {
                return null;
            }
            var curve = new EdgeCurveAdaptor(edge);
            switch (curve.GetType())
            {
                case CurveKind.Line:
                    (double from, double to) = (curve.FirstParameter(), curve.LastParameter());
                    if (!(Math.Max(Math.Abs(from), Math.Abs(to)) < 1e50))
                    {
                        return null;
                    }
                    lines.Add((curve.Value(from), curve.Value(to)));
                    break;
                case CurveKind.Circle:
                    Circle3D circle = curve.Circle();
                    // Square to the face only by a fault
                    if (new Vector3D(circle.Axis.Direction).Cross(new Vector3D(plane.CoordinateSystem.ZDirection)).Magnitude > 1e-6)
                    {
                        return null;
                    }
                    circles.Add((circle.Origin, circle.Radius));
                    break;
                default:
                    return null;
            }
        }
        return lines.Count + circles.Count == 0 ? null : new FlatFace(face, plane, lines, circles);
    }

    /// <summary>How near its edges come to a point of its plane, and how far they go from it, an arc taken for its whole circle.</summary>
    internal (double Nearest, double Furthest) Reach(in Point3D point)
    {
        (double nearest, double furthest) = (double.PositiveInfinity, 0);
        foreach ((Point3D from, Point3D to) in _lines)
        {
            Vector3D along = new(from, to), off = new(from, point);
            double square = along.Dot(along), t = square > 0 ? Math.Clamp(off.Dot(along) / square, 0, 1) : 0;
            nearest = Math.Min(nearest, point.DistanceTo(from + t * along));
            furthest = Math.Max(furthest, Math.Max(point.DistanceTo(from), point.DistanceTo(to)));
        }
        foreach ((Point3D middle, double radius) in _circles)
        {
            double off = point.DistanceTo(middle);
            nearest = Math.Min(nearest, Math.Abs(off - radius));
            furthest = Math.Max(furthest, off + radius);
        }
        return (nearest, furthest);
    }

    /// <summary>Whether a point of its plane is anywhere but outside it.</summary>
    internal bool Holds(in Point3D point)
    {
        Vector3D off = new(Origin, point);
        CoordinateSystem at = _plane.CoordinateSystem;
        // What is known of a face is shared between threads, and a classifier isn't safe to be
        lock (_lines)
        {
            _classifier ??= new FClass2d(_face, Tolerances.Linear);
            return _classifier.Perform(new Point2D(off.Dot(new Vector3D(at.XDirection)), off.Dot(new Vector3D(at.YDirection)))) != Containment.Out;
        }
    }
}
