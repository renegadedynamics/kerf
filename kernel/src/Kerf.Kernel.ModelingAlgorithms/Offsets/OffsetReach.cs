// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Classification;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether an offset's result reaches every face of its input as far as the distance says, rather than leaving a face's offset
/// out. A point of the input's boundary carried along the face's normal by less than the distance is nearer the boundary than
/// the distance: moved inwards, no offset holds it, and moved outwards, every offset does. The engine can leave a face's offset
/// out and still make a valid solid of the right size: a box with a hole along it shrunk by 9 came out as the box shrunk, with
/// no hole, where nothing should have been left.
/// </summary>
/// <remarks>
/// <para>Each face of the input is sampled on a grid of its parameters (<see cref="Across"/> a side, the points inside it),
/// and from each point a segment goes along the face's normal, the way the face moves, from just behind the face to just short
/// of the distance. For a solid's offset, no face of the result may cross it: the result lies the distance away, so the segment
/// is outside it throughout moved inwards (as just behind the face is), and inside it throughout moved outwards. Near an edge
/// between two faces only the edge may be that near, so a solid's offset is tried along the sum of the two faces' normals at
/// points of each edge too. A face or shell thickened is crossed by the result only at the face. A wall (a solid hollowed) is
/// crossed where the input is and nowhere else: its skin is the input's faces, and its inner faces lie the distance in.</para>
/// <para>The rule holds for round and mitred joins alike: mitres take more away inwards and add more outwards. It needs no
/// record of what each face became, so a face that rightly goes (a rounded edge offset past its radius, a fin thinner than
/// twice the distance) passes, and a face whose offset was dropped doesn't. What isn't sampled isn't seen: a failure is a
/// proof, a pass is not. Each face of the result is tried only where its box (a torus's whole ring) meets the segment's, and a
/// plane only where the segment reaches it.</para>
/// <para>A wall made outwards is cut off at its openings, past which a segment proves nothing: a segment that comes within the
/// distance of an opening's box isn't tried.</para>
/// </remarks>
internal static class OffsetReach
{
    /// <summary>What was offset, which says what the result must hold along a segment.</summary>
    internal enum Kind
    {
        /// <summary>A solid's offset: none of a segment inwards, all of it outwards.</summary>
        Offset,

        /// <summary>A solid hollowed with openings: what the input holds of a segment.</summary>
        Wall,

        /// <summary>A face or shell thickened: all of a segment.</summary>
        Thickening,
    }

    /// <summary>Points a side of a face's parameters is sampled at.</summary>
    internal const int Across = 3;

    // Points along an edge
    private const int EdgePoints = 3;

    // Of the distance, how far short of it a segment stops: the result's faces lie at the distance, to its accuracy
    private const double Short = 0.02;

    /// <summary>The error naming the faces of <paramref name="input"/> whose offset <paramref name="result"/> left out, or null.</summary>
    internal static Diagnostic? Check(Shape input, double distance, Shape result, IReadOnlyCollection<Face> openings, Kind kind, string what,
                                      CancellationToken cancellationToken)
    {
        var missed = Missed(input, distance, result, openings, kind, cancellationToken);
        if (missed.Count == 0)
        {
            return null;
        }
        string asked = Number(Math.Abs(distance));
        (Shape first, double depth) = missed[0];
        bool edges = missed.Any(static m => m.Shape.Type == ShapeType.Edge);
        string which = missed.Count == 1
            ? Describe(first)
            : $"{missed.Count} of the input's {(edges ? "faces and edges" : "faces")}, {Describe(first)} among them";
        string why = kind switch
        {
            Kind.Wall => $"its wall lacks material {Number(depth)} from {which}, nearer than its thickness of {asked}",
            Kind.Thickening => $"it lacks material {Number(depth)} from {which}, nearer than the thickness of {asked}",
            _ when distance < 0 => $"it keeps material {Number(depth)} from {which}, nearer than the {asked} it was moved inwards",
            _ => $"it lacks material {Number(depth)} from {which}, nearer than the {asked} it was moved outwards",
        };
        string left = missed.Count > 1 ? "their offsets were left out" : first.Type == ShapeType.Edge ? "that edge's offset was left out" : "that face's offset was left out";
        return Diagnostic.Error(OffsetOperations.FaceLeftOut, $"{what} is wrong: {why}, so {left}.")
                         .WithShapes([.. missed.Select(static m => m.Shape)]);
    }

    /// <summary>The faces of <paramref name="input"/> whose offset <paramref name="result"/> doesn't reach, each with the depth
    /// along its normal at which that was found, or none.</summary>
    internal static List<(Shape Shape, double Depth)> Missed(Shape input, double distance, Shape result, IReadOnlyCollection<Face> openings,
                                                          Kind kind, CancellationToken cancellationToken)
    {
        var missed = new List<(Shape Shape, double Depth)>();
        if ((kind != Kind.Thickening && input.AllSolids().Length == 0) || result.AllSolids().Length == 0)
        {
            return missed;
        }
        cancellationToken = Cancellation.Effective(cancellationToken);
        double tolerance = Math.Max(MaxTolerance(result), MaxTolerance(input));
        double asked = Math.Abs(distance);
        double start = 10 * tolerance, length = asked - Math.Max(Short * asked, 100 * tolerance);
        if (length <= 2 * start)
        {
            return missed;
        }
        var judge = new Judge(kind, distance, start, length, tolerance, result, kind == Kind.Wall ? input : null);
        // Outwards a wall stops at its openings, so near them a segment proves nothing
        var openingBoxes = kind == Kind.Wall && distance > 0
            ? openings.Select(static o => o.BoundingBox()).Where(static b => !b.IsEmpty).Select(b => b.Enlarged(asked + tolerance)).ToList()
            : [];
        foreach (Face face in input.AllFaces())
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed) || openings.Any(o => o.IsSame(face)))
            {
                continue;
            }
            if (MissedAt(face, judge, openingBoxes) is { } depth)
            {
                missed.Add((face, depth));
            }
        }
        // A solid's offset near an edge, where only the edge is the distance away: points of it carried along the two faces'
        // normals together. A wall's ends at its openings, and a thickening's free edges, aren't the distance from anything
        if (kind == Kind.Offset)
        {
            foreach (var (edge, point, outward) in EdgeSamples(input))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (missed.Any(m => m.Shape.IsSame(edge)))
                {
                    continue;
                }
                if (judge.Wrong(new Line3D(point, new Direction3D(outward * Math.Sign(distance)))) is { } depth)
                {
                    missed.Add((edge, depth));
                }
            }
        }
        return missed;
    }

    // Points along each edge between two faces, with the sum of the faces' outward normals there, where they aren't opposed
    private static IEnumerable<(Edge Edge, Point3D Point, Vector3D Outward)> EdgeSamples(Shape input)
    {
        var normals = new Dictionary<Shape, (Vector3D[] Sum, int Faces)>(ShapeComparer.Same);
        foreach (Face face in input.AllFaces())
        {
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                continue;
            }
            var surface = new FaceSurfaceAdaptor(face);
            double sign = face.Orientation == Orientation.Reversed ? -1 : 1;
            var seen = new HashSet<Shape>(ShapeComparer.Same);
            foreach (Edge edge in face.AllEdges())
            {
                // A seam or a degenerate edge has no second face
                if (edge.IsDegenerated || !seen.Add(edge) || Tool.IsClosed(edge, face))
                {
                    continue;
                }
                Curve2D? curve = Tool.CurveOnSurface(edge, face, out double first, out double last);
                if (curve is null || !double.IsFinite(first) || !double.IsFinite(last))
                {
                    continue;
                }
                if (!normals.TryGetValue(edge, out var entry))
                {
                    entry = (new Vector3D[EdgePoints], 0);
                }
                for (int k = 0; k < EdgePoints; k++)
                {
                    Point2D uv = curve.Value(first + (last - first) * (k + 0.5) / EdgePoints);
                    surface.D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
                    Vector3D normal = du.Crossed(dv);
                    entry.Sum[k] = normal.Magnitude > 1e-12 ? entry.Sum[k] + normal * (sign / normal.Magnitude) : entry.Sum[k];
                }
                normals[edge] = (entry.Sum, entry.Faces + 1);
            }
        }
        foreach (var (shape, (sum, faces)) in normals)
        {
            Edge edge = (Edge)shape;
            if (faces != 2 || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            for (int k = 0; k < EdgePoints; k++)
            {
                if (sum[k].Magnitude > 0.1)
                {
                    yield return (edge, curve.Value(first + (last - first) * (k + 0.5) / EdgePoints), sum[k] * (1 / sum[k].Magnitude));
                }
            }
        }
    }

    // The depth along a segment from the face at which the result was found wrong, or null
    private static double? MissedAt(Face face, Judge judge, List<BoundingBox> openingBoxes)
    {
        var surface = new FaceSurfaceAdaptor(face);
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        if (!(double.IsFinite(u0) && double.IsFinite(u1) && double.IsFinite(v0) && double.IsFinite(v1)))
        {
            return null;
        }
        double faceTolerance = Math.Max(Tolerances.Confusion, Tool.Tolerance(face));
        // Along the face's outward normal outwards, against it inwards
        double way = Math.Sign(judge.Distance) * (face.Orientation == Orientation.Reversed ? -1 : 1);
        for (int i = 0; i < Across; i++)
        {
            for (int j = 0; j < Across; j++)
            {
                double u = u0 + (u1 - u0) * (i + 0.5) / Across, v = v0 + (v1 - v0) * (j + 0.5) / Across;
                if (new FaceClassifier(face, new Point2D(u, v), faceTolerance).State() != Containment.In)
                {
                    continue;
                }
                surface.D1(u, v, out Point3D point, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Crossed(dv);
                if (normal.Magnitude <= 1e-12)
                {
                    continue;
                }
                var direction = new Direction3D(normal * way);
                if (openingBoxes.Count > 0)
                {
                    var reach = BoundingBox.Of(point, point.Translated(new Vector3D(direction) * judge.Length));
                    if (openingBoxes.Any(b => b.Intersects(reach)))
                    {
                        continue;
                    }
                }
                if (judge.Wrong(new Line3D(point, direction)) is { } depth)
                {
                    return depth;
                }
            }
        }
        return null;
    }

    // What the result must hold along a segment, and the faces that look, each loaded once
    private sealed class Judge(Kind kind, double distance, double start, double length, double tolerance, Shape result, Shape? input)
    {
        private readonly Crossings _resultFaces = new(result, tolerance);
        private readonly Crossings? _inputFaces = input is { } s ? new Crossings(s, tolerance) : null;

        public double Distance => distance;

        public double Length => length;

        // The depth at which the result was found wrong along the segment, or null. The segment starts just behind the face, so
        // that its start's state is known: outside the input moved inwards, inside it moved outwards, outside the face thickened
        public double? Wrong(in Line3D line)
        {
            List<double>? crossings = _resultFaces.Along(line, -start, length);
            if (crossings is null)
            {
                return null;
            }
            switch (kind)
            {
                case Kind.Offset:
                    // A solid's offset lies the distance from the input's faces, inwards or outwards, so none of its faces
                    // cross the segment: the segment is outside it (inwards: outside it behind the face) or inside (outwards:
                    // inside it in front of the face) throughout
                    return crossings.Count > 0 ? Math.Max(0, crossings.Min()) : null;
                case Kind.Thickening:
                    // The face itself bounds the solid, and nothing else does along the segment
                    return crossings.Any(w => w > start) ? crossings.Where(w => w > start).Min() : crossings.Count == 0 ? 0 : null;
                default:
                {
                    // A wall's faces cross the segment where the input's do, and nowhere else: its skin is the input's faces
                    // and its inner faces are the distance from them
                    List<double>? own = _inputFaces!.Along(line, -start, length);
                    return own is null ? null : Unmatched(crossings, own) ?? Unmatched(own, crossings);
                }
            }
        }

        // The first crossing of one along the line that the other doesn't have
        private double? Unmatched(List<double> one, List<double> other)
        {
            double? first = null;
            foreach (double w in one)
            {
                if (!other.Any(v => Math.Abs(v - w) <= 10 * tolerance) && (first is null || w < first))
                {
                    first = Math.Max(0, w);
                }
            }
            return first;
        }
    }

    // Where a line meets a shape's faces, each face tried only where its box meets the segment's: OCCT's intersector of a shape
    // tries every face, and a torus (an offset's round join) with no box of its own at all
    private sealed class Crossings
    {
        private readonly (Face Face, BoundingBox Box, Plane3D? Plane)[] _faces;
        private readonly CurveSurfaceIntersector?[] _intersectors;
        private readonly double _tolerance;

        public Crossings(Shape shape, double tolerance)
        {
            _tolerance = tolerance;
            _faces = [.. shape.AllFaces().Select(f => (f, BoxOf(f, tolerance), PlaneOf(f)))];
            _intersectors = new CurveSurfaceIntersector?[_faces.Length];
        }

        private static Plane3D? PlaneOf(Face face)
        {
            var surface = new FaceSurfaceAdaptor(face);
            return surface.GetType() == SurfaceKind.Plane ? surface.Plane() : null;
        }

        // A box sure to hold the face: a torus's whole ring, as a face's own box can fall short of a torus's
        private static BoundingBox BoxOf(Face face, double tolerance)
        {
            var surface = new FaceSurfaceAdaptor(face);
            BoundingBox box = face.BoundingBox();
            if (surface.GetType() == SurfaceKind.Torus)
            {
                Torus3D torus = surface.Torus();
                double r = torus.MajorRadius + torus.MinorRadius;
                Point3D c = torus.Location;
                box = new BoundingBox(new Point3D(c.X - r, c.Y - r, c.Z - r), new Point3D(c.X + r, c.Y + r, c.Z + r));
            }
            if (box.IsEmpty)
            {
                return box;
            }
            return box.Enlarged(10 * tolerance + 1e-3 * box.Min.DistanceTo(box.Max));
        }

        // The parameters along the line at which it meets the faces between from and to, or null where one couldn't be found
        public List<double>? Along(in Line3D line, double from, double to)
        {
            Point3D a = line.Location.Translated(new Vector3D(line.Direction) * from), b = line.Location.Translated(new Vector3D(line.Direction) * to);
            var segment = BoundingBox.Of(a, b);
            var found = new List<double>();
            for (int i = 0; i < _faces.Length; i++)
            {
                if (!_faces[i].Box.IsEmpty && !_faces[i].Box.Intersects(segment))
                {
                    continue;
                }
                // A plane the segment doesn't reach: where a face has many edges, finding whether the point the line meets its
                // plane at is in it is the most of the work
                if (_faces[i].Plane is { } plane)
                {
                    var normal = new Vector3D(plane.Position.Direction);
                    double along = new Vector3D(line.Direction).Dot(normal);
                    double height = new Vector3D(plane.Location, line.Location).Dot(normal);
                    double slack = 10 * _tolerance;
                    if (Math.Abs(along) < 1e-12 ? Math.Abs(height) > slack
                                                : -height / along is var w && (w < from - (slack / Math.Abs(along)) || w > to + (slack / Math.Abs(along))))
                    {
                        continue;
                    }
                }
                CurveSurfaceIntersector intersector = _intersectors[i] ??= new CurveSurfaceIntersector(_faces[i].Face, _tolerance);
                intersector.Perform(line, from, to);
                if (!intersector.IsDone)
                {
                    return null;
                }
                for (int k = 1; k <= intersector.PntCount; k++)
                {
                    found.Add(intersector.WParameter(k));
                }
            }
            return found;
        }
    }

    // A face in words, by its surface, or an edge
    private static string Describe(Shape shape)
    {
        if (shape.Type != ShapeType.Face)
        {
            return "an edge";
        }
        Face face = (Face)shape;
        var surface = new FaceSurfaceAdaptor(face);
        return surface.GetType() switch
        {
            SurfaceKind.Plane => "a planar face",
            SurfaceKind.Cylinder => $"a cylindrical face of radius {Number(surface.Cylinder().Radius)}",
            SurfaceKind.Sphere => $"a spherical face of radius {Number(surface.Sphere().Radius)}",
            SurfaceKind.Cone => "a conical face",
            SurfaceKind.Torus => $"a toroidal face whose tube has a radius of {Number(surface.Torus().MinorRadius)}",
            _ => "a face",
        };
    }

    private static double MaxTolerance(Shape shape)
    {
        double most = Tolerances.Confusion;
        foreach (Vertex v in shape.AllVertices())
        {
            most = Math.Max(most, Tool.Tolerance(v));
        }
        foreach (Edge e in shape.AllEdges())
        {
            most = Math.Max(most, Tool.Tolerance(e));
        }
        return most;
    }

    private static string Number(double value) => value.ToString("G6", CultureInfo.CurrentCulture);
}
