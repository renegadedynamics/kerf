// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>Whose a crossing found in a result is.</summary>
internal enum CrossingFrom
{
    /// <summary>What the result was made from has none there.</summary>
    Operation = 1,

    /// <summary>What it was made from has one near there, of faces that lie the same way, and an operation may have moved it (a wall's inner side); or there
    /// were too many to compare.</summary>
    NearInput = 2,

    /// <summary>What it was made from has it at that very place.</summary>
    Input = 3,
}

/// <summary>
/// Whether a crossing of two faces of a result was already in what the result was made from (decision 88203): the place is what is compared, not
/// whether an input crosses anywhere, so that one an operation made isn't excused by another an input had.
/// </summary>
/// <remarks>
/// <para>No input is meshed: how fine a mesh is goes by the size of what is meshed, and a crossing too shallow to be seen in a large input
/// can be plain in the small piece cut from it. The place is known, so the input's faces are asked there: whether two of them, or one with
/// itself, have a point in common within reach of it, inside both and at an angle, where they lie as the result's two do.</para>
/// <para>An operation may have moved an input too. The place is taken back through each move that carries a face of an input to one of the
/// result's with the same data, and, where the result has as many faces as the input, through the two faces in the same places in its list (a
/// mirrored or stretched copy, whose data is new).</para>
/// </remarks>
internal sealed class InheritedCrossings(Shape result, IReadOnlyList<Shape> inputs)
{
    // As shares of the result's size: what is the same place, and how far an operation may have moved a crossing
    private const double SamePlace = 1e-5, NearPlace = 0.1;

    // The least cosine of the angle between two faces that lie the same way
    private const double Alike = 0.95;

    // The most moves an input's faces are looked at through, and the most points put on faces in all: past them, a crossing is only said
    private const int MostMoves = 64, MostPoints = 2000;

    private int _points;
    private Input[]? _inputs;
    private List<Shape>? _faces;

    private sealed class Input(Shape shape, List<Shape> faces, BoundingBox[] boxes, List<Transform3D> moves)
    {
        internal Shape Shape { get; } = shape;
        internal List<Shape> Faces { get; } = faces;
        internal BoundingBox[] Boxes { get; } = boxes;
        internal List<Transform3D> Moves { get; } = moves;
        internal CrossingFaces.Side?[] Sides { get; } = new CrossingFaces.Side?[faces.Count];
        internal List<EdgeCrossings.Fault>? AtEdges { get; set; }

        internal CrossingFaces.Side Side(int face) => Sides[face] ??= new CrossingFaces.Side((Face)Faces[face], Tolerances.Linear);
    }

    // A point of an input's face near a place, and how the face lies there
    private readonly record struct Foot(int Face, Point2D At, Vector3D Normal);

    /// <summary>Whose the crossing of two faces of the result is, at a place on both and by the parameters of it on each.</summary>
    internal CrossingFrom Of(Shape a, Shape b, in Point3D at, Point2D p, Point2D q, double size)
    {
        if (inputs.Count == 0)
        {
            return CrossingFrom.Operation;
        }
        try
        {
            CrossingFrom found = CrossingFrom.Operation;
            foreach (Input input in Read())
            {
                if (Counterparts(input, a, b) is var (i, j)
                    && CrossingFaces.Shared(input.Side(i), input.Side(j), new CrossingFaces.Seed(p, q), size, out Point2D x, out Point2D y, out _, out double sine)
                    && sine >= CrossingFaces.LeastCrossing && input.Side(i).Holds(x) && input.Side(j).Holds(y))
                {
                    found = input.Side(i).Near(p, x, SamePlace * size) && input.Side(j).Near(q, y, SamePlace * size) ? CrossingFrom.Input : CrossingFrom.NearInput;
                    if (found == CrossingFrom.Input)
                    {
                        return found;
                    }
                }
            }
            if (Normal(a, p) is not { } one || Normal(b, q) is not { } two)
            {
                return found;
            }
            return found == CrossingFrom.Operation ? Around(at, one, two, size) : found;
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            // Nothing shows that an input had it
            return CrossingFrom.Operation;
        }
    }

    /// <summary>The same of faces that cross along an edge dividing neither.</summary>
    internal CrossingFrom Of(in EdgeCrossings.Fault fault, double size)
    {
        if (inputs.Count == 0)
        {
            return CrossingFrom.Operation;
        }
        try
        {
            double same = SamePlace * size + Tool.Tolerance(fault.Edge);
            foreach (Input input in Read())
            {
                (int, int)? counterparts = Counterparts(input, fault.Face, fault.Through);
                foreach (EdgeCrossings.Fault its in input.AtEdges ??= EdgeCrossings.Of(input.Shape))
                {
                    if (ReferenceEquals(its.Edge.TShape(), fault.Edge.TShape())
                        || counterparts is var (i, j) && Counterpart(its, input, i, j))
                    {
                        return CrossingFrom.Input;
                    }
                    var curve = new EdgeCurveAdaptor((Edge)its.Edge.Oriented(Orientation.Forward));
                    foreach (Transform3D move in input.Moves)
                    {
                        if (Distance(move * fault.At, curve) <= same)
                        {
                            return CrossingFrom.Input;
                        }
                    }
                }
            }
            return Around(fault.At, fault.FaceNormal, fault.ThroughNormal, size);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            return CrossingFrom.Operation;
        }

        static bool Counterpart(in EdgeCrossings.Fault its, Input input, int i, int j) =>
            its.Face.IsSame(input.Faces[i]) && its.Through.IsSame(input.Faces[j]) || its.Face.IsSame(input.Faces[j]) && its.Through.IsSame(input.Faces[i]);

        static double Distance(Point3D point, EdgeCurveAdaptor curve)
        {
            (double from, double to) = (curve.FirstParameter(), curve.LastParameter());
            double least = Math.Min(point.DistanceTo(curve.Value(from)), point.DistanceTo(curve.Value(to)));
            var foot = new ProjectPointOnCurve(point, Tool.Curve((Edge)curve.Edge(), out _, out _)!, from, to);
            return foot.NbPoints() > 0 ? Math.Min(least, foot.LowerDistance()) : least;
        }
    }

    // Each input's faces, their boxes, and the moves from the result back to it
    private Input[] Read()
    {
        return _inputs ??= [.. inputs.Select(Made)];

        Input Made(Shape input)
        {
            List<Shape> faces = FacesOf(input);
            var at = new Dictionary<TShape, Shape>(ReferenceEqualityComparer.Instance);
            foreach (Shape face in faces)
            {
                at.TryAdd(face.TShape()!, face);
            }
            var moves = new List<Transform3D> { new() };
            var seen = new HashSet<Placement> { Placement.Identity };
            foreach (Shape face in Faces())
            {
                if (moves.Count == MostMoves)
                {
                    break;
                }
                if (at.TryGetValue(face.TShape()!, out Shape was))
                {
                    Placement back = was.Placement * face.Placement.Inverted();
                    if (seen.Add(back) && !moves.Any(m => Alike(m, back.Transform)))
                    {
                        moves.Add(back.Transform);
                    }
                }
            }
            return new Input(input, faces, [.. faces.Select(static f => f.BoundsOrThrow(optimal: false))], moves);
        }

        static bool Alike(Transform3D a, Transform3D b) =>
            new[] { new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(0, 1, 0), new Point3D(0, 0, 1) }.All(p => (a * p).DistanceTo(b * p) <= Tolerances.Linear);
    }

    private List<Shape> Faces() => _faces ??= FacesOf(result);

    private static List<Shape> FacesOf(Shape shape)
    {
        var faces = new List<Shape>();
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        for (var all = new Explorer(shape, ShapeKind.Face); all.More(); all.Next())
        {
            if (seen.Add(all.Current()))
            {
                faces.Add(all.Current());
            }
        }
        return faces;
    }

    // The input's two faces in the places of the result's two, where it has as many
    private (int A, int B)? Counterparts(Input input, Shape a, Shape b)
    {
        List<Shape> own = Faces();
        if (own.Count != input.Faces.Count)
        {
            return null;
        }
        int i = own.FindIndex(f => f.IsSame(a)), j = own.FindIndex(f => f.IsSame(b));
        return i < 0 || j < 0 ? null : (i, j);
    }

    private static Vector3D? Normal(Shape face, Point2D at) => Normal(new FaceSurfaceAdaptor((Face)face), at);

    private static Vector3D? Normal(FaceSurfaceAdaptor surface, Point2D at)
    {
        surface.D1(at.X, at.Y, out _, out Vector3D du, out Vector3D dv);
        Vector3D across = du.Cross(dv);
        return across.Magnitude > 0 ? 1 / across.Magnitude * across : null;
    }

    // Whether two faces of an input cross at a place, taken back through each move, or near it
    private CrossingFrom Around(in Point3D at, in Vector3D one, in Vector3D two, double size)
    {
        foreach (double reach in new[] { SamePlace * size, NearPlace * size })
        {
            foreach (Input input in Read())
            {
                foreach (Transform3D move in input.Moves)
                {
                    if (Crosses(input, move * at, move * one, move * two, reach, size))
                    {
                        return reach < NearPlace * size ? CrossingFrom.Input : CrossingFrom.NearInput;
                    }
                    if (_points > MostPoints)
                    {
                        return CrossingFrom.NearInput;
                    }
                }
            }
        }
        return CrossingFrom.Operation;
    }

    private bool Crosses(Input input, Point3D at, Vector3D one, Vector3D two, double reach, double size)
    {
        var ones = new List<Foot>();
        var twos = new List<Foot>();
        for (int i = 0; i < input.Faces.Count; i++)
        {
            if (input.Boxes[i].IsEmpty || !Holds(input.Boxes[i], at, reach))
            {
                continue;
            }
            if (++_points > MostPoints)
            {
                return false;
            }
            CrossingFaces.Side side = input.Side(i);
            foreach (Point2D foot in side.Feet((Face)input.Faces[i], at, reach))
            {
                if (Normal(side.Surface, foot) is { } normal)
                {
                    if (Math.Abs(normal.Dot(one)) >= Alike)
                    {
                        ones.Add(new Foot(i, foot, normal));
                    }
                    if (Math.Abs(normal.Dot(two)) >= Alike)
                    {
                        twos.Add(new Foot(i, foot, normal));
                    }
                }
            }
        }
        foreach (Foot a in ones)
        {
            foreach (Foot b in twos)
            {
                if (a.Normal.Cross(b.Normal).Magnitude >= CrossingFaces.LeastCrossing
                    && CrossingFaces.Shared(input.Side(a.Face), input.Side(b.Face), new CrossingFaces.Seed(a.At, b.At), size, out Point2D p, out Point2D q, out Point3D shared, out double sine)
                    && sine >= CrossingFaces.LeastCrossing && shared.DistanceTo(at) <= reach && input.Side(a.Face).Holds(p) && input.Side(b.Face).Holds(q))
                {
                    return true;
                }
            }
        }
        return false;
    }

    private static bool Holds(in BoundingBox box, in Point3D at, double reach) =>
        at.X >= box.Minimum.X - reach && at.X <= box.Maximum.X + reach && at.Y >= box.Minimum.Y - reach && at.Y <= box.Maximum.Y + reach
        && at.Z >= box.Minimum.Z - reach && at.Z <= box.Maximum.Z + reach;
}
