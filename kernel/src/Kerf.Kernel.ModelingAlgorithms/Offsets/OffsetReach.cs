// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Data;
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
/// out, and, moved inwards, keeps the material deeper than the distance. A point of the input's boundary carried along the
/// face's normal by less than the distance is nearer the boundary than the distance: moved inwards, no offset holds it, and
/// moved outwards, every offset does. The engine can leave a face's offset out and still make a valid solid of the right size:
/// a box with a hole along it shrunk by 9 came out as the box shrunk, with no hole, where nothing should have been left.
/// </summary>
/// <remarks>
/// <para>Each face of the input is sampled on a grid of its parameters (<see cref="Across"/> a side, the points inside it),
/// and from each point a segment goes along the face's normal, the way the face moves, from just behind the face to just short
/// of the distance. For a solid's offset, no face of the result may cross it: the result lies the distance away. Near an edge
/// between two faces only the edge may be that near, so a solid's offset is tried along the sum of the two faces' normals at
/// points of each edge too. A wall (a solid hollowed) and a face or shell thickened are crossed where the input is and nowhere
/// else: a wall's skin is the input's faces and its inner faces lie the distance in, and a thickened shell's faces are faces
/// of its result (a shell folded at an acute angle is crossed by its own other face, short of the thickness).</para>
/// <para>The point the segment starts at, just behind the face, is classified against the result: outside it for an offset
/// inwards, a wall and a thickening, inside it for an offset outwards. A face left out far from the result's other faces
/// (a small hole in a large plate, shrunk past where the hole should take everything) is found so, where no face of the result
/// crosses its segments.</para>
/// <para>An offset inwards must keep every point at least the distance from every face of the input. With round joins that is
/// exactly what remains; with mitred joins it is too where no edge of the input is concave, since inwards a mitre differs from
/// a round join only at a concave edge, where it takes more away (by up to d / cos(φ / 2) from the edge, for an angle φ between
/// the faces' normals, and further at a concave corner, which no bound here covers). So each face's segment is carried on to a
/// little past the distance, and where that point is shown to be far enough from every face of the input (each face's box, and
/// for a plane, cylinder, cone, sphere or torus the distance to its surface, being at least the distance), and no face of the
/// input lies between it and the face, the result must hold it.</para>
/// <para>The sides of points are found from the crossings of a ray out past the result's box, their order and each one's
/// direction (into the solid or out of it) agreeing; where they don't, or a crossing is at a face's edge or tangent, the side
/// isn't known and nothing is said of it. A point found on the wrong side is classified again by the solid classifier
/// before the result is called wrong, so a failure is a proof; a pass is not, as only the points sampled are tried.</para>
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

        /// <summary>A face or shell thickened: what the input's faces bound of a segment.</summary>
        Thickening,
    }

    /// <summary>What was wrong at a point.</summary>
    internal enum Fault
    {
        /// <summary>The result has a face within the distance of the input's face, or lacks one the input has.</summary>
        Crossed,

        /// <summary>The point just behind the face is on the wrong side of the result.</summary>
        WrongSide,

        /// <summary>Moved inwards, a point the distance from every face of the input isn't in the result.</summary>
        Missing,

        /// <summary>A point past a wall's thickness from every face kept is in the result.</summary>
        Extra,
    }

    /// <summary>A face or edge of the input at which the result was found wrong, how far along the segment, and how.</summary>
    internal readonly record struct Finding(Shape Shape, double Depth, Fault Fault);

    /// <summary>Points a side of a face's parameters is sampled at.</summary>
    internal const int Across = 3;

    // Points along an edge
    private const int EdgePoints = 3;

    // Of the distance, how far short of it a segment stops, and how far past it the point that must be kept lies: the result's
    // faces lie at the distance, to its accuracy
    private const double Short = 0.02;

    /// <summary>
    /// The error naming the faces of <paramref name="input"/> whose offset <paramref name="result"/> left out (or past which
    /// it lacks material it must keep); <c>offset.unverified</c>, a warning, where nothing could be tried; or null.
    /// </summary>
    /// <remarks>With <paramref name="boundWall"/>, a wall is held to decision 3693's lower bound of volume too, as where
    /// <see cref="OffsetVolumes.Check(Shape, double, JoinKind, Shape, string, bool, IReadOnlyCollection{Face})"/> wasn't
    /// given its openings.</remarks>
    internal static Diagnostic? Check(Shape input, double distance, JoinKind join, Shape result, IReadOnlyCollection<Face> openings, Kind kind,
                                      string what, CancellationToken cancellationToken, bool boundWall = false)
    {
        try
        {
            return Checked(input, distance, join, result, openings, kind, what, cancellationToken, boundWall);
        }
        catch (Kerf.Engine.Foundation.UndecidedPointException e)
        {
            // A point the check must classify that the classifier couldn't decide: it can't vouch for the result (decision 2941)
            return e.Diagnostic;
        }
    }

    private static Diagnostic? Checked(Shape input, double distance, JoinKind join, Shape result, IReadOnlyCollection<Face> openings, Kind kind,
                                       string what, CancellationToken cancellationToken, bool boundWall)
    {
        var (missed, unverified, untried) = Missed(input, distance, join, result, openings, kind, cancellationToken);
        if (missed.Count == 0)
        {
            // A wall holds at least the distance times the area of its planar faces the distance from the input (decision
            // 3693), where the volume's check didn't have its openings to try that
            if (boundWall && kind == Kind.Wall && OffsetVolumes.TooLittleForItsFaces(input, distance, join, result, openings, kind == Kind.Wall, what) is { } tooLittle)
            {
                return tooLittle;
            }
            return unverified is null
                ? null
                : Diagnostic.Warning(OffsetDiagnostics.Unverified, $"{what} wasn't checked for a face whose offset was left out: {unverified}.")
                    .WithShapes([.. untried.Select(static f => (Shape)f)]);
        }
        string asked = Number(Math.Abs(distance));
        Finding first = missed[0];
        bool edges = false;
        var shapes = new Shape[missed.Count];
        for (int i = 0; i < missed.Count; i++)
        {
            edges |= missed[i].Shape.Type == ShapeKind.Edge;
            shapes[i] = missed[i].Shape;
        }
        string which = missed.Count == 1
            ? Describe(first.Shape)
            : $"{missed.Count} of the input's {(edges ? "faces and edges" : "faces")}, {Describe(first.Shape)} among them";
        // A depth too small to measure (the segment's start, behind the face) isn't printed as a number
        string from = first.Depth > 0 ? $"{Number(first.Depth)} from {which}" : $"next to {which}";
        string why = (first.Fault, kind) switch
        {
            (Fault.Extra, Kind.Offset) => $"it has material {Number(first.Depth)} from {which}, though that is further than the {asked} it was moved outwards from every face of the input",
            (Fault.Extra, _) => $"it has material {Number(first.Depth)} from {which}, though that is further than its thickness of {asked} from every face kept",
            (Fault.Missing, _) => $"it lacks material {Number(first.Depth)} in from {which}, though that is further than the {asked} it was moved inwards from every face of the input",
            (Fault.WrongSide, Kind.Wall) => $"it has material just behind {which}, on the side away from its wall",
            (Fault.WrongSide, Kind.Thickening) => $"it has material just behind {which}, on the side it wasn't thickened",
            (_, Kind.Wall) => $"its wall lacks material {from}, nearer than its thickness of {asked}",
            (_, Kind.Thickening) => $"it lacks material {from}, nearer than the thickness of {asked}",
            _ when distance < 0 => $"it keeps material {from}, nearer than the {asked} it was moved inwards",
            _ => $"it lacks material {from}, nearer than the {asked} it was moved outwards",
        };
        string left = first.Fault == Fault.Missing
            ? "so material an offset keeps is missing"
            : first.Fault == Fault.Extra ? "so it is filled in where it should be hollow"
            : missed.Count > 1 ? "so their offsets were left out"
            : first.Shape.Type == ShapeKind.Edge ? "so that edge's offset was left out" : "so that face's offset was left out";
        return Diagnostic.Error(OffsetDiagnostics.FaceLeftOut, $"{what} is wrong: {why}, {left}.").WithShapes(new ReadOnlySpan<Shape>(shapes));
    }

    /// <summary>The faces (and edges) of <paramref name="input"/> at which <paramref name="result"/> was found wrong, or none;
    /// with why nothing could be tried, where nothing could.</summary>
    internal static (List<Finding> Missed, string? Unverified, List<Face> Untried) Missed(Shape input, double distance, JoinKind join, Shape result,
                                                                     IReadOnlyCollection<Face> openings, Kind kind, CancellationToken cancellationToken)
    {
        var missed = new List<Finding>();
        if (kind != Kind.Thickening && input.AllSolids().Length == 0)
        {
            return (missed, "its input has no solid", []);
        }
        if (result.AllSolids().Length == 0)
        {
            return (missed, "it has no solid", []);
        }
        cancellationToken = Cancellation.Effective(cancellationToken);
        // The faces' tolerances, not the edges': the points tried are inside faces, and a repair can leave edges with
        // tolerances far larger than their faces', which would make every ordinary distance look too small to try
        double tolerance = Math.Max(FaceTolerance(result), FaceTolerance(input));
        double asked = Math.Abs(distance);
        double margin = Math.Max(Short * asked, 100 * tolerance), start = 10 * tolerance, length = asked - margin;
        if (length <= 2 * start)
        {
            return (missed, $"the distance of {Number(asked)} is too small beside the faces' tolerance of {Number(tolerance)}", []);
        }
        var edges = kind == Kind.Offset ? EdgesBetweenFaces(input) : [];
        // Inwards the material the distance from every face must be kept, but with mitred joins near a concave edge, where the
        // mitre takes more away (decision 87905)
        bool keeps = kind == Kind.Offset && distance < 0;
        var judge = new Judge(kind, distance, start, length, margin, tolerance, result, input, keeps,
                              keeps && join != JoinKind.Arc ? [.. edges.Where(static e => Concave(e))] : [],
                              kind != Kind.Wall && !(kind == Kind.Offset && distance > 0) ? null : new OffsetWalls([.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))], openings, distance, join));
        // Outwards a wall stops at its openings, where the offset faces are cut by each opening's surface, extended (OCCT
        // intersects them with the faces removed, kept in place): a segment that crosses that surface proves nothing. A planar
        // opening's surface is its whole plane, so a segment clear of the plane is tried however near the opening; any other
        // opening is kept clear of by its box grown by the distance (decision 3693)
        var cuts = new List<Cut>();
        var open = new HashSet<Shape>(ShapeComparer.Same);
        foreach (Face opening in openings)
        {
            open.Add(opening);
            if (kind == Kind.Wall && distance > 0 && Cut.Of(opening, asked, tolerance) is { } cut)
            {
                cuts.Add(cut);
            }
        }
        // A thickening is the solid bounded by the faces, their offsets and strips joining their edges, not every point the faces'
        // normals sweep (the owner's ruling, decision 2818): towards a cone's axis the normals from near its apex cross the axis
        // short of the thickness, and past it a part of a turn (half a cone) rightly holds nothing, so there they are tried
        // only up to the axis
        var apexes = kind == Kind.Thickening ? OffsetLimits.Apexes(input).ToList() : [];
        int judged = 0;
        var untried = new List<Face>();
        foreach (Face face in input.AllFaces())
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed) || open.Contains(face))
            {
                continue;
            }
            Axis3D? axis = apexes.FirstOrDefault(a => a.Face.IsSame(face)) is { Face.IsDefault: false } apex ? apex.Cone.Axis : null;
            switch (TryFace(face, judge, cuts, axis, out double depth, out Fault fault, out bool nearOpening))
            {
                case Verdict.Wrong:
                    missed.Add(new Finding(face, depth, fault));
                    break;
                case Verdict.Right:
                    judged++;
                    break;
                case Verdict.Unjudged when nearOpening:
                    untried.Add(face);
                    break;
            }
        }
        // A solid's offset near an edge, where only the edge is the distance away: points of it carried along the two faces'
        // normals together. A wall's ends at its openings, and a thickening's free edges, aren't the distance from anything
        foreach (var edge in edges)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            // An edge's tolerance can be far larger than its faces': it starts that much further behind, or isn't tried
            double edgeStart = 10 * Math.Max(tolerance, edge.Tolerance), edgeLength = asked - Math.Max(margin, 100 * edge.Tolerance);
            if (edgeLength <= 2 * edgeStart || !edge.Sampled)
            {
                continue;
            }
            for (int k = 0; k < EdgePoints; k++)
            {
                if (edge.Outward[k] is not { } outward)
                {
                    continue;
                }
                var line = new Line3D(edge.Points[k], new Direction3D(outward * Math.Sign(distance)));
                var verdict = judge.Try(line, edgeStart, edgeLength, null, out double depth, out Fault fault);
                if (verdict == Verdict.Wrong)
                {
                    missed.Add(new Finding(edge.Edge, depth, fault));
                    break;
                }
                judged += verdict == Verdict.Right ? 1 : 0;
            }
        }
        if (missed.Count > 0)
        {
            return (missed, null, []);
        }
        if (judged == 0)
        {
            return (missed, "no point of its input's faces could be tried", []);
        }
        // A face none of whose points could be tried for being within reach of an opening: its wall's thickness isn't
        // checked there, and that is said, naming it (decision 3693)
        return untried.Count == 0
            ? (missed, null, untried)
            : (missed, untried.Count == 1
                ? $"{Describe(untried[0])} of its input, within reach of an opening, couldn't be tried, so its wall's thickness there isn't known"
                : $"{untried.Count} of its input's faces, {Describe(untried[0])} among them, within reach of an opening, couldn't be tried, so its wall's thickness there isn't known", untried);
    }

    private enum Verdict
    {
        Unjudged,
        Right,
        Wrong,
    }

    // An edge between two faces of the input: the faces, its tolerance, and at points along it the sum of their outward
    // normals, made one long, where they aren't opposed
    private sealed class EdgeOfFaces(Edge edge)
    {
        public Edge Edge { get; } = edge;

        public Face First { get; set; }

        public Face Second { get; set; }

        public int Faces { get; set; }

        public Vector3D[] Sum { get; } = new Vector3D[EdgePoints];

        public Point3D[] Points { get; } = new Point3D[EdgePoints];

        public Vector3D?[] Outward { get; } = new Vector3D?[EdgePoints];

        public double Tolerance { get; set; }

        public bool Sampled { get; set; }
    }

    private static List<EdgeOfFaces> EdgesBetweenFaces(Shape input)
    {
        var byEdge = new Dictionary<Shape, EdgeOfFaces>(ShapeComparer.Same);
        var order = new List<EdgeOfFaces>();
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
                if (edge.IsDegenerate || !seen.Add(edge) || Tool.IsClosed(edge, face))
                {
                    continue;
                }
                Curve2D? curve = Tool.CurveOnSurface(edge, face, out double first, out double last);
                if (curve is null || !double.IsFinite(first) || !double.IsFinite(last))
                {
                    continue;
                }
                if (!byEdge.TryGetValue(edge, out var entry))
                {
                    entry = new EdgeOfFaces(edge);
                    byEdge.Add(edge, entry);
                    order.Add(entry);
                }
                for (int k = 0; k < EdgePoints; k++)
                {
                    Point2D uv = curve.Value(first + (last - first) * (k + 0.5) / EdgePoints);
                    surface.D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
                    Vector3D normal = du.Cross(dv);
                    entry.Sum[k] = normal.Magnitude > 1e-12 ? entry.Sum[k] + normal * (sign / normal.Magnitude) : entry.Sum[k];
                }
                if (entry.Faces == 0)
                {
                    entry.First = face;
                }
                else
                {
                    entry.Second = face;
                }
                entry.Faces++;
            }
        }
        var edges = new List<EdgeOfFaces>(order.Count);
        foreach (var entry in order)
        {
            if (entry.Faces != 2 || Tool.Curve(entry.Edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            entry.Tolerance = Tool.Tolerance(entry.Edge);
            for (int k = 0; k < EdgePoints; k++)
            {
                entry.Points[k] = curve.Value(first + (last - first) * (k + 0.5) / EdgePoints);
                if (entry.Sum[k].Magnitude > 0.1)
                {
                    entry.Outward[k] = entry.Sum[k] * (1 / entry.Sum[k].Magnitude);
                    entry.Sampled = true;
                }
            }
            edges.Add(entry);
        }
        return edges;
    }

    // Whether an edge between two faces is concave, or can't be shown convex or smooth: faces whose normals are nearly opposed
    // (a slit or a knife's edge, which the concavity's test calls convex either way) count as concave
    internal static bool AnyConcave(Shape input) => EdgesBetweenFaces(input).Exists(static e => Concave(e));

    private static bool Concave(EdgeOfFaces edge) =>
        Array.Exists(edge.Sum, static s => s.Magnitude <= 0.1)
        || ChFi3d.DefineConnectType(edge.Edge, edge.First, edge.Second, 1e-6, false) is not (TypeOfConcavity.Convex or TypeOfConcavity.Tangential);

    // Whether the result is right at the points of a face, or wrong, with the depth along a segment from it at which that was
    // found; unjudged where no point could be tried
    // An axis given is that of the cone the face is, coming to its apex: a segment that meets it stops short of it
    // Where every point of the face that could be tried was within reach of an opening, nearOpening
    private static Verdict TryFace(Face face, Judge judge, List<Cut> cuts, Axis3D? axis, out double depth, out Fault fault, out bool nearOpening)
    {
        depth = 0;
        fault = Fault.Crossed;
        nearOpening = false;
        var surface = new FaceSurfaceAdaptor(face);
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        if (!(double.IsFinite(u0) && double.IsFinite(u1) && double.IsFinite(v0) && double.IsFinite(v1)))
        {
            return Verdict.Unjudged;
        }
        double faceTolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(face));
        // One classifier of the face's parameters for all its points: it samples the wires once, where a classifier per point
        // walked every edge of every wire each time (a plate's face with 64 holes)
        FClass2d? inFace = null;
        // Along the face's outward normal outwards, against it inwards
        double way = Math.Sign(judge.Distance) * (face.Orientation == Orientation.Reversed ? -1 : 1);
        var verdict = Verdict.Unjudged;
        for (int i = 0; i < Across; i++)
        {
            for (int j = 0; j < Across; j++)
            {
                double u = u0 + (u1 - u0) * (i + 0.5) / Across, v = v0 + (v1 - v0) * (j + 0.5) / Across;
                inFace ??= new FClass2d(face, Math.Max(surface.UResolution(faceTolerance), surface.VResolution(faceTolerance)));
                if (inFace.Perform(new Point2D(u, v)) != Containment.In)
                {
                    continue;
                }
                surface.D1(u, v, out Point3D point, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                if (normal.Magnitude <= 1e-12)
                {
                    continue;
                }
                var direction = new Direction3D(normal * way);
                if (cuts.Count > 0 && NearAny(cuts, point.Translated(new Vector3D(direction) * -judge.Start),
                                              point.Translated(new Vector3D(direction) * judge.Length), judge.Margin))
                {
                    nearOpening = true;
                    continue;
                }
                double length = judge.Length;
                if (axis is { } towards && ToAxis(point, direction, towards, faceTolerance) is { } across && across - judge.Margin < length)
                {
                    length = across - judge.Margin;
                    if (length <= 2 * judge.Start)
                    {
                        continue;
                    }
                }
                switch (judge.Try(new Line3D(point, direction), judge.Start, length, face, out depth, out fault))
                {
                    case Verdict.Wrong:
                        return Verdict.Wrong;
                    case Verdict.Right:
                        verdict = Verdict.Right;
                        break;
                }
            }
        }
        return verdict;
    }

    // How far along the line from the point the way given it meets the axis, or null where it doesn't, or meets it behind
    private static double? ToAxis(Point3D point, Direction3D way, Axis3D axis, double tolerance)
    {
        Vector3D d = new(way), a = new(axis.Direction), w = new(point, axis.Origin);
        double cos = d.Dot(a), sin2 = 1 - cos * cos;
        if (sin2 <= 1e-12)
        {
            return null;
        }
        double along = (w.Dot(d) - cos * w.Dot(a)) / sin2;
        Point3D near = point.Translated(d * along);
        return along > 0 && new Line3D(axis).DistanceTo(near) <= 10 * tolerance ? along : null;
    }

    private static bool NearAny(List<Cut> cuts, in Point3D from, in Point3D to, double margin)
    {
        foreach (var cut in cuts)
        {
            if (cut.Near(from, to, margin))
            {
                return true;
            }
        }
        return false;
    }

    // Where a wall made outwards is cut at an opening: a planar opening's whole plane, or any other's box grown by the distance
    private readonly struct Cut
    {
        private readonly Point3D _origin;
        private readonly Vector3D _normal;
        private readonly BoundingBox _box;
        private readonly bool _planar;

        private Cut(in Point3D origin, in Vector3D normal, in BoundingBox box, bool planar) =>
            (_origin, _normal, _box, _planar) = (origin, normal, box, planar);

        public static Cut? Of(Face opening, double distance, double tolerance)
        {
            var surface = new FaceSurfaceAdaptor(opening);
            if (surface.GetType() == SurfaceKind.Plane)
            {
                Axis3D axis = surface.Plane().Axis;
                return new Cut(axis.Origin, new Vector3D(axis.Direction), BoundingBox.Empty, planar: true);
            }
            return opening.BoundsOrThrow(optimal: false) is { IsEmpty: false } box
                ? new Cut(default, default, box.Enlarged(distance + tolerance), planar: false)
                : null;
        }

        // Whether the segment between the two points crosses the plane, or ends within the margin of it, or meets the box.
        // One that starts on the plane and leaves it (from a face the wall keeps in the opening's plane) is clear of it: the
        // offset of such a face is parallel to the plane, which can't cut it
        public bool Near(in Point3D from, in Point3D to, double margin)
        {
            if (!_planar)
            {
                return _box.Intersects(BoundingBox.Of(from, to));
            }
            double a = _normal.Dot(new Vector3D(_origin, from)), b = _normal.Dot(new Vector3D(_origin, to));
            return Math.Abs(b) <= margin || a < -margin && b > margin || a > margin && b < -margin;
        }
    }

    // Which side of the result a point is on, where that's known
    private enum Side
    {
        Unknown,
        In,
        Out,
    }

    // What the result must hold along a segment, and the faces that look, each loaded once
    private sealed class Judge
    {
        private readonly Kind _kind;
        private readonly double _distance, _start, _length, _margin, _keptAt, _tolerance;
        private readonly Shape _result;
        private readonly BoundingBox _resultBox;
        private readonly Crossings _resultFaces;
        private readonly Shape _input;
        private Crossings? _inputFaces;
        private readonly FaceReach[]? _reach;
        private readonly EdgeOfFaces[] _mitred;
        private readonly OffsetWalls? _walls;
        private FaceDistances? _measured;

        public Judge(Kind kind, double distance, double start, double length, double margin, double tolerance, Shape result, Shape input, bool keeps, EdgeOfFaces[] mitred, OffsetWalls? walls)
        {
            (_mitred, _walls) = (mitred, walls);
            (_kind, _distance, _start, _length, _margin, _tolerance, _result, _input) = (kind, distance, start, length, margin, tolerance, result, input);
            _keptAt = Math.Abs(distance) + 2 * margin;
            _resultFaces = new Crossings(result, tolerance);
            BoundingBox box = result.BoundsOrThrow(optimal: false);
            _resultBox = box.IsEmpty ? box : box.Enlarged(10 * tolerance);
            _reach = keeps ? FaceReach.Of(input, tolerance) : null;
        }

        public double Distance => _distance;

        public double Start => _start;

        public double Length => _length;

        public double Margin => _margin;

        private Crossings InputFaces => _inputFaces ??= new Crossings(_input, _tolerance);

        // Whether the result is right along the line from a face (or an edge, with no face), or wrong, with the depth at which that
        // was found
        public Verdict Try(in Line3D line, double start, double length, Face? face, out double depth, out Fault fault)
        {
            depth = 0;
            fault = Fault.Crossed;
            // Inwards, the point a little past the distance must be kept where it's shown to be that far from every face
            bool unsure = false, keep = face is { } sampled && _reach is not null && FarFromEveryFace(line, sampled, out unsure);
            // A wall ends at its thickness, so a little past it nothing may be left (decision 87907)
            bool ends = face is not null && _walls is not null && length >= _length;
            double reach = keep || ends ? _keptAt : length;
            // The start is outside the result if it's outside the result's box. Otherwise its side is that of the nearest crossing
            // of the result past it (going in, it's outside): the segment is carried on by the distance again, where a right
            // result's face is met, and only if nothing is met that far on to the box's edge
            Point3D from = line.Origin.Translated(new Vector3D(line.Direction) * -start);
            bool startOutside = !Holds(_resultBox, from);
            double to = startOutside ? reach : _keptAt;
            if (!_resultFaces.Along(line, -start, to))
            {
                return Verdict.Unjudged;
            }
            var hits = _resultFaces.Hits;
            switch (_kind)
            {
                case Kind.Offset:
                    // A solid's offset lies the distance from the input's faces, inwards or outwards, so none of its faces
                    // cross the segment: the segment is outside it (inwards: outside it behind the face) or inside (outwards:
                    // inside it in front of the face) throughout
                    if (hits.Count > 0 && hits[0].W <= length)
                    {
                        depth = Measurable(hits[0].W, start);
                        return Verdict.Wrong;
                    }
                    break;
                default:
                {
                    // A wall's faces cross the segment where the input's do, and nowhere else: its skin is the input's faces
                    // and its inner faces are the distance from them. A thickened shell's faces are its result's
                    if (!InputFaces.Along(line, -start, length))
                    {
                        return Verdict.Unjudged;
                    }
                    if ((Unmatched(hits, InputFaces.Hits, length) ?? Unmatched(InputFaces.Hits, hits, length)) is { } w)
                    {
                        depth = Measurable(w, start);
                        return Verdict.Wrong;
                    }
                    break;
                }
            }
            // The side of the point to keep from either side of the start, then the start's side, which may need the line
            // carried on, replacing the hits
            Side keptIfOut = keep || ends ? Onwards(Side.Out, hits, -start, _keptAt) : Side.Unknown;
            Side keptIfIn = keep || ends ? Onwards(Side.In, hits, -start, _keptAt) : Side.Unknown;
            Side atStart = startOutside ? Side.Out : Nearest(hits);
            if (!startOutside && hits.Count == 0)
            {
                double exit = Exit(from, line.Direction) - start;
                atStart = exit <= to ? Side.Out : _resultFaces.Along(line, to, exit + 10 * _tolerance) ? Nearest(_resultFaces.Hits) : Side.Unknown;
            }
            Side atKept = atStart switch
            {
                Side.Out => keptIfOut,
                Side.In => keptIfIn,
                _ => Side.Unknown,
            };
            // Behind the face: outside a solid moved inwards, a wall or a thickening, inside a solid moved outwards
            Side expected = _kind == Kind.Offset && _distance > 0 ? Side.In : Side.Out;
            if (atStart != Side.Unknown && atStart != expected && Confirmed(line.Origin.Translated(new Vector3D(line.Direction) * -start), atStart))
            {
                fault = Fault.WrongSide;
                return Verdict.Wrong;
            }
            if (ends)
            {
                Point3D past = line.Origin.Translated(new Vector3D(line.Direction) * _keptAt);
                if (atKept == Side.In && _walls!.Beyond(past, _margin) is not null && Confirmed(past, Side.In)
                    // An offset outwards holds the solid too, and a point across a gap may be in that
                    && (_kind != Kind.Offset || KeptClassifiers.Decided(_input, past, _tolerance) == Containment.Out))
                {
                    depth = _keptAt;
                    fault = Fault.Extra;
                    return Verdict.Wrong;
                }
                return Verdict.Right;
            }
            if (atKept == Side.Out && line.Origin.Translated(new Vector3D(line.Direction) * _keptAt) is var missing && !Mitred(missing) && (!unsure || Deep(missing))
                && Confirmed(missing, Side.Out))
            {
                depth = _keptAt;
                fault = Fault.Missing;
                return Verdict.Wrong;
            }
            return Verdict.Right;
        }

        // Whether the point is further than the distance from every face of the input, measured (decision 87908)
        private bool Deep(Point3D p) => (_measured ??= new FaceDistances(_input.AllFaces())).To(p) > Math.Abs(_distance) + _margin;

        // Whether a mitre at a concave edge may reach the point: twice as far from the edge as the two faces' offsets meet, for
        // the corners, where three meet further off
        private bool Mitred(Point3D p) => Array.Exists(_mitred, edge =>
        {
            // The sum of two normals an angle apart is twice the cosine of half of it
            double least = edge.Sum.Min(static s => s.Magnitude);
            return least <= 0.1 || !(edge.Edge.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? away) && away.Value > 4 * Math.Abs(_distance) / least);
        });

        // A depth along the segment, or 0 where it's behind the start and too small to measure
        private static double Measurable(double w, double start) => w > start ? w : 0;

        // Whether the solid classifier agrees a point is on that side, not on the result's boundary, before the result is
        // called wrong: the rays above can miss where faces don't quite meet. A point it can't decide fails the offset with
        // its code (decision 2941): it can neither confirm the fault nor clear it
        private bool Confirmed(in Point3D point, Side side) =>
            KeptClassifiers.Decided(_result, point, _tolerance) == (side == Side.In ? Containment.In : Containment.Out);

        private static bool Holds(in BoundingBox box, in Point3D p) =>
            !box.IsEmpty && p.X >= box.Minimum.X && p.X <= box.Maximum.X && p.Y >= box.Minimum.Y && p.Y <= box.Maximum.Y && p.Z >= box.Minimum.Z && p.Z <= box.Maximum.Z;

        // How far from a point in the result's box, along a direction, the ray leaves it
        private double Exit(in Point3D p, in Direction3D d) =>
            Math.Min(Leaves(p.X, d.X, _resultBox.Minimum.X, _resultBox.Maximum.X),
                     Math.Min(Leaves(p.Y, d.Y, _resultBox.Minimum.Y, _resultBox.Maximum.Y), Leaves(p.Z, d.Z, _resultBox.Minimum.Z, _resultBox.Maximum.Z)));

        private static double Leaves(double o, double d, double min, double max) =>
            d > 1e-15 ? (max - o) / d : d < -1e-15 ? (min - o) / d : double.PositiveInfinity;

        // The side of a point from the nearest crossing past it, where that is clear: going in, the point is outside
        private static Side Nearest(List<Hit> hits) =>
            hits.Count == 0 ? Side.Out : !hits[0].Clear ? Side.Unknown : hits[0].Enters ? Side.Out : Side.In;

        // The side at to, from the side at from and the hits between
        private static Side Onwards(Side side, List<Hit> hits, double from, double to)
        {
            for (int i = 0; i < hits.Count && side != Side.Unknown; i++)
            {
                if (hits[i].W <= from || hits[i].W >= to)
                {
                    continue;
                }
                side = hits[i].Clear && (hits[i].Enters ? Side.Out : Side.In) == side ? (hits[i].Enters ? Side.In : Side.Out) : Side.Unknown;
            }
            return side;
        }

        // Whether the point a little past the distance along the line is shown to be further than the distance plus the margin
        // from every face of the input, with none of them between it and the face it starts from: then it's in the input,
        // and in any offset inwards. Unsure where a face of another kind, which only its box bounds here, could be nearer: that
        // is measured only if the point turns out to be missing
        private bool FarFromEveryFace(in Line3D line, in Face face, out bool unsure)
        {
            unsure = false;
            Point3D kept = line.Origin.Translated(new Vector3D(line.Direction) * _keptAt);
            double need = Math.Abs(_distance) + _margin;
            foreach (var reach in _reach!)
            {
                if (reach.AtLeast(kept) < need)
                {
                    if (!reach.BoxOnly)
                    {
                        return false;
                    }
                    unsure = true;
                }
            }
            // A face crossing the line between the two is nearer the point than the margin past it: only so near the start
            return InputFaces.Along(line, _start, _margin, face) && InputFaces.Hits.Count == 0;
        }

        // The first crossing of one along the line, up to its end, that the other doesn't have; one so near the end that its
        // match may lie past it isn't counted
        private double? Unmatched(List<Hit> one, List<Hit> other, double end)
        {
            foreach (var hit in one)
            {
                if (hit.W > end - 10 * _tolerance)
                {
                    break;
                }
                bool found = false;
                foreach (var o in other)
                {
                    if (Math.Abs(o.W - hit.W) <= 10 * _tolerance)
                    {
                        found = true;
                        break;
                    }
                }
                if (!found)
                {
                    return hit.W;
                }
            }
            return null;
        }
    }

    // How near a point a face of the input can be: at least the distance to its box (a torus's whole ring), and for a plane,
    // cylinder, cone, sphere or torus the distance to the whole surface
    private readonly struct FaceReach
    {
        private readonly BoundingBox _box;
        private readonly SurfaceKind _kind;
        private readonly Point3D _origin;
        private readonly Vector3D _axis;
        private readonly double _a, _b;

        private FaceReach(BoundingBox box, SurfaceKind kind, Point3D origin, Vector3D axis, double a, double b) =>
            (_box, _kind, _origin, _axis, _a, _b) = (box, kind, origin, axis, a, b);

        public static FaceReach[] Of(Shape input, double tolerance)
        {
            var faces = input.AllFaces();
            var reach = new FaceReach[faces.Length];
            for (int i = 0; i < faces.Length; i++)
            {
                var surface = new FaceSurfaceAdaptor(faces[i]);
                BoundingBox box = Crossings.BoxOf(faces[i], surface, tolerance);
                reach[i] = surface.GetType() switch
                {
                    SurfaceKind.Plane => From(box, SurfaceKind.Plane, surface.Plane().Axis, 0, 0),
                    SurfaceKind.Cylinder => From(box, SurfaceKind.Cylinder, surface.Cylinder().Axis, surface.Cylinder().Radius, 0),
                    SurfaceKind.Cone => From(box, SurfaceKind.Cone, new Axis3D(surface.Cone().Apex, surface.Cone().Axis.Direction),
                                             Math.Abs(surface.Cone().SemiAngle.Radians), 0),
                    SurfaceKind.Sphere => From(box, SurfaceKind.Sphere, surface.Sphere().CoordinateSystem.Axis, surface.Sphere().Radius, 0),
                    SurfaceKind.Torus => From(box, SurfaceKind.Torus, surface.Torus().Axis, surface.Torus().MajorRadius, surface.Torus().MinorRadius),
                    _ => new FaceReach(box, SurfaceKind.OtherSurface, box.Minimum, new Vector3D(0, 0, 0), 0, 0),
                };
            }
            return reach;
        }

        private static FaceReach From(BoundingBox box, SurfaceKind kind, in Axis3D axis, double a, double b) =>
            new(box, kind, axis.Origin, new Vector3D(axis.Direction), a, b);

        // Whether only its box says how near it can be
        public bool BoxOnly => _kind == SurfaceKind.OtherSurface;

        // At least how far the face is from the point
        public double AtLeast(in Point3D p)
        {
            if (_box.IsEmpty)
            {
                return 0;
            }
            double dx = Math.Max(0, Math.Max(_box.Minimum.X - p.X, p.X - _box.Maximum.X));
            double dy = Math.Max(0, Math.Max(_box.Minimum.Y - p.Y, p.Y - _box.Maximum.Y));
            double dz = Math.Max(0, Math.Max(_box.Minimum.Z - p.Z, p.Z - _box.Maximum.Z));
            double boxed = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            var r = new Vector3D(_origin, p);
            double h = r.Dot(_axis), radial = Math.Sqrt(Math.Max(0, r.MagnitudeSquared - h * h));
            double surface = _kind switch
            {
                SurfaceKind.Plane => Math.Abs(h),
                SurfaceKind.Cylinder => Math.Abs(radial - _a),
                SurfaceKind.Sphere => Math.Abs(r.Magnitude - _a),
                // Both nappes' lines through the apex, in the half-plane of the axis through the point
                SurfaceKind.Cone => Math.Min(Math.Abs(radial * Math.Cos(_a) - h * Math.Sin(_a)), Math.Abs(radial * Math.Cos(_a) + h * Math.Sin(_a))),
                SurfaceKind.Torus => Math.Abs(Math.Sqrt((radial - _a) * (radial - _a) + h * h) - _b),
                _ => 0,
            };
            return Math.Max(boxed, surface);
        }
    }

    // A crossing of a line with a face: where, whether its side can be told (inside the face, not tangent, the face bounding
    // material), and whether the line goes into the solid there
    internal readonly record struct Hit(double W, bool Clear, bool Enters);

    // Where a line meets a shape's faces, each face tried only where its box meets the segment's: OCCT's intersector of a shape
    // tries every face, and a torus (an offset's round join) with no box of its own at all. Its hits are kept for the next call
    internal sealed class Crossings
    {
        private readonly (Face Face, BoundingBox Box, Plane3D? Plane, bool Bounds)[] _faces;
        private readonly CurveSurfaceIntersector?[] _intersectors;
        private readonly double _tolerance;
        private static readonly Comparison<Hit> ByW = static (a, b) => a.W.CompareTo(b.W);

        public Crossings(Shape shape, double tolerance)
        {
            _tolerance = tolerance;
            var faces = shape.AllFaces();
            _faces = new (Face, BoundingBox, Plane3D?, bool)[faces.Length];
            for (int i = 0; i < faces.Length; i++)
            {
                var surface = new FaceSurfaceAdaptor(faces[i]);
                _faces[i] = (faces[i], BoxOf(faces[i], surface, tolerance), surface.GetType() == SurfaceKind.Plane ? surface.Plane() : null,
                             faces[i].Orientation is Orientation.Forward or Orientation.Reversed);
            }
            _intersectors = new CurveSurfaceIntersector?[_faces.Length];
        }

        /// <summary>The hits of the last call, in order along the line.</summary>
        public List<Hit> Hits { get; } = [];

        // A box sure to hold the face: a torus's whole ring, as a face's own box can fall short of a torus's
        public static BoundingBox BoxOf(Face face, FaceSurfaceAdaptor surface, double tolerance)
        {
            BoundingBox box = face.BoundsOrThrow(optimal: false);
            if (surface.GetType() == SurfaceKind.Torus)
            {
                Torus3D torus = surface.Torus();
                double r = torus.MajorRadius + torus.MinorRadius;
                Point3D c = torus.Origin;
                box = new BoundingBox(new Point3D(c.X - r, c.Y - r, c.Z - r), new Point3D(c.X + r, c.Y + r, c.Z + r));
            }
            if (box.IsEmpty)
            {
                return box;
            }
            return box.Enlarged(10 * tolerance + 1e-3 * box.Minimum.DistanceTo(box.Maximum));
        }

        // Where the line meets the faces between from and to, in Hits, but for the face it starts from if one is given (which it
        // meets at 0); false where a face couldn't be intersected
        public bool Along(in Line3D line, double from, double to, Face? except = null)
        {
            Hits.Clear();
            Point3D a = line.Origin.Translated(new Vector3D(line.Direction) * from), b = line.Origin.Translated(new Vector3D(line.Direction) * to);
            var segment = BoundingBox.Of(a, b);
            for (int i = 0; i < _faces.Length; i++)
            {
                if ((!_faces[i].Box.IsEmpty && !_faces[i].Box.Intersects(segment)) || (except is { } own && _faces[i].Face.IsSame(own)))
                {
                    continue;
                }
                // A plane the segment doesn't reach: where a face has many edges, finding whether the point the line meets its
                // plane at is in it is the most of the work
                if (_faces[i].Plane is { } plane)
                {
                    var normal = new Vector3D(plane.CoordinateSystem.ZDirection);
                    double along = new Vector3D(line.Direction).Dot(normal);
                    double height = new Vector3D(plane.Origin, line.Origin).Dot(normal);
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
                    Hits.Clear();
                    return false;
                }
                // The flag is this Perform's alone (decision 2701): a line in a planar face's plane before this one no longer
                // leaves this line's crossings of that face unclear
                bool parallel = intersector.IsParallel;
                for (int k = 1; k <= intersector.PntCount; k++)
                {
                    bool clear = !parallel && _faces[i].Bounds && intersector.State(k) == Containment.In
                                 && intersector.Transition(k) is TransitionOnCurve.In or TransitionOnCurve.Out;
                    Hits.Add(new Hit(intersector.WParameter(k), clear, intersector.Transition(k) == TransitionOnCurve.In));
                }
            }
            Hits.Sort(ByW);
            return true;
        }
    }

    // A face in words, by its surface, or an edge
    internal static string Describe(Shape shape)
    {
        if (shape.Type != ShapeKind.Face)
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

    // The largest tolerance of a shape's faces
    private static double FaceTolerance(Shape shape)
    {
        double most = Tolerances.Linear;
        foreach (Face f in shape.AllFaces())
        {
            most = Math.Max(most, Tool.Tolerance(f));
        }
        return most;
    }

    private static string Number(double value) => value.ToString("G6", CultureInfo.CurrentCulture);
}
