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

    /// <summary>What it was made from has one near there, of faces that lie the same way, and an operation may have moved it (a wall's inner side); or the
    /// two are faces of sheets it was given, as they were; or there were too many to compare.</summary>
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
/// can be plain in the small piece cut from it. The place is known, so the input's faces are asked there: whether two of one body of it, or one
/// with itself, have a point in common within reach of it, inside both and at an angle, where they lie as the result's two do.</para>
/// <para>An operation may have moved an input too. The place is taken back through each move that carries a face of an input to one with the
/// same data in the crossing body, and, where that body has as many faces and corners as one of an input, through the affine map that takes
/// its corners to that one's, if one does (a scaled, mirrored or stretched
    /// copy, whose data is new). Where none does, for want of corners, the faces in the same places in the two bodies' lists are asked at the same parameters.</para>
/// </remarks>
internal sealed class InheritedCrossings
{
    // As shares of the result's size: what is the same place, and how far an operation may have moved a crossing
    private const double SamePlace = 1e-5, NearPlace = 0.1;

    // The least cosine of the angle between two faces that lie the same way
    private const double Alike = 0.95;

    // The work of putting points on faces, in all: past it, a crossing is only said. A plane's or a round face's foot is a formula, others are searched for
    private const int MostWork = 200_000, WorkOfOne = 1, WorkOfSearch = 200;

    private readonly Input[] _inputs;
    private List<List<Shape>>? _ownBodies;
    private readonly Dictionary<(int Body, int Input), List<Map>> _maps = [];
    private int _work;
    private readonly Shape _result;
    private Input? _now;

    // Which bodies of the inputs have a face on each surface: a face an operation cuts keeps its surface
    private Dictionary<Surface, HashSet<int>>? _ownSurfaces;

    private readonly CancellationToken _cancellationToken;

    internal InheritedCrossings(Shape result, IReadOnlyList<Shape> inputs, CancellationToken cancellationToken = default)
    {
        (_result, _cancellationToken) = (result, cancellationToken);
        _inputs = [.. inputs.Select(static i => new Input(i))];
        // Each face of an input, and which body of which input it is of
        int body = 0;
        foreach (Input input in _inputs)
        {
            input.First = body;
            foreach (List<Shape> faces in input.Bodies)
            {
                int[] itsOwn = [body];
                foreach (Shape face in faces)
                {
                    if (!Given.TryAdd(face, (itsOwn, !input.Solid)))
                    {
                        (int[] had, bool loose) = Given[face];
                        Given[face] = ([.. had, body], !input.Solid && loose);
                    }
                }
                body++;
            }
        }
    }

    // Only a crossing asks for these
    private List<List<Shape>> ResultBodies => _ownBodies ??= Bodies(_result, out _);

    private Dictionary<Surface, HashSet<int>> Surfaces
    {
        get
        {
            if (_ownSurfaces is null)
            {
                _ownSurfaces = new(ReferenceEqualityComparer.Instance);
                foreach (Input input in _inputs)
                {
                    for (int i = 0; i < input.Bodies.Count; i++)
                    {
                        foreach (Shape face in input.Bodies[i])
                        {
                            if (Tool.Surface((Face)face, out _) is { } surface)
                            {
                                if (!_ownSurfaces.TryGetValue(surface, out HashSet<int>? holders))
                                {
                                    _ownSurfaces[surface] = holders = [];
                                }
                                holders.Add(input.First + i);
                            }
                        }
                    }
                }
            }
            return _ownSurfaces;
        }
    }

    /// <summary>The faces of the inputs: the bodies each is of, a solid, a shell that is in none, or itself if in neither; and whether only of sheets.</summary>
    internal Dictionary<Shape, (int[] Bodies, bool Loose)> Given { get; } = new(ShapeComparer.Same);

    private sealed class Input(Shape shape)
    {
        private readonly List<List<Shape>> _bodies = InheritedCrossings.Bodies(shape, out _);
        private BoundingBox[][]? _boxes;
        private double[][]? _loosest;
        private CrossingFaces.Side?[][]? _sides;
        private CrossingFaces.Listing?[]? _crossings;

        internal Shape Shape { get; } = shape;
        // The number of its first body among all the inputs'
        internal int First { get; set; }
        internal bool Solid { get; } = new Explorer(shape, ShapeKind.Solid).More();
        internal List<List<Shape>> Bodies => _bodies;
        internal BoundingBox[][] Boxes => _boxes ??= [.. _bodies.Select(static b => b.Select(static f => f.BoundsOrThrow(optimal: false)).ToArray())];
        internal List<EdgeCrossings.Fault>? AtEdges { get; set; }

        // How far inside its two faces a crossing of an input must be: any way at the very place, but near it as far as in the result, or two faces of a
        // right input, each drawn a little past the other at a loose edge, would excuse one the operation made
        internal double Inside(int body, int a, int b, bool same) => same ? Tolerances.Linear : 10 * Math.Max(Loosest(body, a), Loosest(body, b));

        private double Loosest(int body, int face)
        {
            _loosest ??= [.. _bodies.Select(static b => new double[b.Count])];
            return _loosest[body][face] > 0 ? _loosest[body][face] : _loosest[body][face] = CrossingFaces.Loosest((Face)_bodies[body][face]);
        }

        // Every crossing of a body of it, looked for once
        internal CrossingFaces.Listing Crossings(int body, CancellationToken cancellationToken)
        {
            _crossings ??= new CrossingFaces.Listing?[_bodies.Count];
            return _crossings[body] ??= CrossingFaces.All(_bodies[body], cancellationToken);
        }

        internal CrossingFaces.Side Side(int body, int face)
        {
            _sides ??= [.. _bodies.Select(static b => new CrossingFaces.Side?[b.Count])];
            return _sides[body][face] ??= new CrossingFaces.Side((Face)_bodies[body][face]);
        }
    }

    // An affine map from the result to an input: where the origin goes, and the axes
    private readonly record struct Map(Point3D Origin, Vector3D X, Vector3D Y, Vector3D Z)
    {
        internal static Map Of(Transform3D t)
        {
            Point3D o = t * new Point3D(0, 0, 0);
            return new Map(o, new Vector3D(o, t * new Point3D(1, 0, 0)), new Vector3D(o, t * new Point3D(0, 1, 0)), new Vector3D(o, t * new Point3D(0, 0, 1)));
        }

        internal double Stretch => Math.Max(X.Magnitude, Math.Max(Y.Magnitude, Z.Magnitude));

        internal Point3D At(in Point3D p) => Origin + (p.X * X + p.Y * Y + p.Z * Z);

        internal Point3D Back(in Point3D p)
        {
            var d = new Vector3D(Origin, p);
            Vector3D yz = Y.Cross(Z), zx = Z.Cross(X), xy = X.Cross(Y);
            double size = X.Dot(yz);
            return new Point3D(d.Dot(yz) / size, d.Dot(zx) / size, d.Dot(xy) / size);
        }

        internal Vector3D SquareBack(in Vector3D n)
        {
            var to = new Vector3D(X.Dot(n), Y.Dot(n), Z.Dot(n));
            return 1 / to.Magnitude * to;
        }

        // What is square to a face goes by the cofactors, so that it stays so where the map stretches
        internal Vector3D Square(in Vector3D n)
        {
            Vector3D to = n.X * Y.Cross(Z) + n.Y * Z.Cross(X) + n.Z * X.Cross(Y);
            return 1 / to.Magnitude * to;
        }
    }

    // A point of an input's face near a place, and how the face lies there
    private readonly record struct Foot(int Face, Point2D At, Vector3D Normal);

    /// <summary>Whose the crossing of two faces of the result is, at a place on both and by the parameters of it on each.</summary>
    internal CrossingFrom Of(Shape a, Shape b, in Point3D at, Point2D p, Point2D q, double size, bool inSolid)
    {
        if (_inputs.Length == 0)
        {
            return CrossingFrom.Operation;
        }
        // Two sheets it was given that cross, and are in the result as they were; not where they bound a solid, which the operation made of them
        CrossingFrom least = !inSolid && Given.TryGetValue(a, out (int[] Bodies, bool Loose) its) && its.Loose && Given.TryGetValue(b, out (int[] Bodies, bool Loose) other) && other.Loose
            ? CrossingFrom.NearInput : CrossingFrom.Operation;
        try
        {
            foreach ((int input, int body, int i, int j) in Fellows(a, b))
            {
                (CrossingFaces.Side one, CrossingFaces.Side two) = (_inputs[input].Side(body, i), _inputs[input].Side(body, j));
                if (CrossingFaces.Shared(one, two, new CrossingFaces.Seed(p, q, 0), size, out Point2D x, out Point2D y, out _, out double sine)
                    && sine >= CrossingFaces.LeastCrossing && one.Holds(x, _inputs[input].Inside(body, i, j, false)) && two.Holds(y, _inputs[input].Inside(body, i, j, false)) && one.Near(p, x, NearPlace * size) && two.Near(q, y, NearPlace * size))
                {
                    least = CrossingFrom.NearInput;
                    if (one.Near(p, x, SamePlace * size) && two.Near(q, y, SamePlace * size))
                    {
                        return CrossingFrom.Input;
                    }
                }
            }
            return (CrossingFrom)Math.Max((int)least, (int)Around(a, b, at, Normal(new FaceSurfaceAdaptor((Face)a), p), Normal(new FaceSurfaceAdaptor((Face)b), q), size));
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            // Whose it is can't be told, so the operation isn't blamed
            return CrossingFrom.NearInput;
        }
    }

    /// <summary>The same of faces that cross along an edge dividing neither.</summary>
    internal CrossingFrom Of(in EdgeCrossings.Fault fault, double size)
    {
        try
        {
            double same = SamePlace * size + Tool.Tolerance(fault.Edge);
            TShape? edge = fault.Edge.TShape();
            HashSet<int>? from = From(fault.Face, fault.Through);
            for (int i = 0; i < _inputs.Length; i++)
            {
                Input input = _inputs[i];
                input.AtEdges ??= EdgeCrossings.Of(input.Shape);
                List<EdgeCrossings.Fault> faults = from is null ? input.AtEdges : input.AtEdges.FindAll(its => IsOf(its.Face, from) || IsOf(its.Through, from));
                if (faults.Count == 0)
                {
                    continue;
                }
                if (faults.Any(its => ReferenceEquals(its.Edge.TShape(), edge)))
                {
                    return CrossingFrom.Input;
                }
                foreach (Map map in Maps(fault.Face, fault.Through, i))
                {
                    Point3D place = map.At(fault.At);
                    foreach (EdgeCrossings.Fault its in faults)
                    {
                        if (Distance(place, its.Edge) <= same * map.Stretch)
                        {
                            return CrossingFrom.Input;
                        }
                    }
                }
            }
            foreach ((int i, int body, int face, int through) in Fellows(fault.Face, fault.Through))
            {
                (Shape one, Shape two) = (_inputs[i].Bodies[body][face], _inputs[i].Bodies[body][through]);
                (int, int) place = (Place(fault.Face, fault.Edge), Place(fault.Through, fault.Edge));
                if (_inputs[i].AtEdges!.Any(its => (its.Face.IsSame(one) && its.Through.IsSame(two) || its.Face.IsSame(two) && its.Through.IsSame(one)) && (Place(one, its.Edge), Place(two, its.Edge)) == place))
                {
                    return CrossingFrom.Input;
                }
            }
            return _inputs.Length == 0 ? CrossingFrom.Operation : Around(fault.Face, fault.Through, fault.At, fault.FaceNormal, fault.ThroughNormal, size);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            return CrossingFrom.NearInput;
        }

        // Which edge of a face it is
        static int Place(Shape face, Edge edge)
        {
            int at = 0;
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next(), at++)
            {
                if (edges.Current().IsSame(edge))
                {
                    return at;
                }
            }
            return -1;
        }

        static double Distance(in Point3D point, Edge edge)
        {
            var curve = new EdgeCurveAdaptor((Edge)edge.Oriented(Orientation.Forward));
            (double from, double to) = (curve.FirstParameter(), curve.LastParameter());
            double least = Math.Min(point.DistanceTo(curve.Value(from)), point.DistanceTo(curve.Value(to)));
            var foot = new ProjectPointOnCurve(point, Tool.Curve(edge, out _, out _)!, from, to);
            return foot.NbPoints() > 0 ? Math.Min(least, foot.LowerDistance()) : least;
        }
    }

    /// <summary>The faces that bound one thing together: each solid's, each shell's that is in no solid, and each by itself that is in no shell. A face
    /// that bounds nothing (an internal one) is left out.</summary>
    internal static List<List<Shape>> Bodies(Shape shape, out int solids)
    {
        var bodies = new List<List<Shape>>();
        solids = 0;
        foreach ((ShapeKind kind, ShapeKind avoid) in new[] { (ShapeKind.Solid, ShapeKind.Shape), (ShapeKind.Shell, ShapeKind.Solid) })
        {
            var seen = new HashSet<Shape>(ShapeComparer.Same);
            for (var all = new Explorer(shape, kind, avoid); all.More(); all.Next())
            {
                if (seen.Add(all.Current()))
                {
                    bodies.Add(FacesOf(all.Current().Oriented(Orientation.Forward), ShapeKind.Shape));
                }
            }
            solids = kind == ShapeKind.Solid ? bodies.Count : solids;
        }
        bodies.AddRange(FacesOf(shape, ShapeKind.Shell).Select(static f => new List<Shape> { f }));
        return bodies;
    }

    private static List<Shape> FacesOf(Shape shape, ShapeKind avoid)
    {
        var faces = new List<Shape>();
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        for (var all = new Explorer(shape, ShapeKind.Face, avoid); all.More(); all.Next())
        {
            if (all.Current().Orientation is Orientation.Forward or Orientation.Reversed && seen.Add(all.Current()))
            {
                faces.Add(all.Current());
            }
        }
        return faces;
    }

    // The bodies of the inputs that two faces of the result came from, or null where none has the surface of either: a part's crossing doesn't excuse
    // one that an operation made in another drawn at the same place. The bodies of both faces, not those they share: a join may give the one face
    // the surface of the part joined on
    private HashSet<int>? From(Shape a, Shape b)
    {
        HashSet<int>? from = null;
        foreach (Shape face in new[] { a, b })
        {
            if (Tool.Surface((Face)face, out _) is { } surface && Surfaces.TryGetValue(surface, out HashSet<int>? holders))
            {
                (from ??= []).UnionWith(holders);
            }
        }
        return from;
    }

    private bool IsOf(Shape face, HashSet<int> bodies) => Given.TryGetValue(face, out (int[] Bodies, bool Loose) given) && given.Bodies.Any(bodies.Contains);

    // The maps that may take a place in the result back to an input: none, each move of a face of it into a body with the two faces, and
    // the map between two bodies that are alike
    private List<Map> Maps(Shape a, Shape b, int input)
    {
        var maps = new List<Map> { Map.Of(new Transform3D()) };
        for (int i = 0; i < ResultBodies.Count; i++)
        {
            if (ResultBodies[i].Exists(f => f.IsSame(a)) || ResultBodies[i].Exists(f => f.IsSame(b)))
            {
                maps.AddRange(MapsOf(i, input));
            }
        }
        return maps;
    }

    private List<Map> MapsOf(int body, int input)
    {
        if (_maps.TryGetValue((body, input), out List<Map>? had))
        {
            return had;
        }
        var maps = new List<Map>();
        var at = new Dictionary<TShape, List<Shape>>(ReferenceEqualityComparer.Instance);
        foreach (Shape face in _inputs[input].Bodies.SelectMany(static b => b))
        {
            if (!at.TryGetValue(face.TShape()!, out List<Shape>? places))
            {
                at[face.TShape()!] = places = [];
            }
            places.Add(face);
        }
        var seen = new HashSet<Placement> { Placement.Identity };
        foreach (Shape face in ResultBodies[body])
        {
            if (at.TryGetValue(face.TShape()!, out List<Shape>? places))
            {
                foreach (Shape was in places)
                {
                    Placement back = was.Placement * face.Placement.Inverted();
                    if (seen.Add(back))
                    {
                        maps.Add(Map.Of(back.Transform));
                    }
                }
            }
        }
        foreach (List<Shape> theirs in _inputs[input].Bodies)
        {
            if (theirs.Count == ResultBodies[body].Count && Between(ResultBodies[body], theirs) is { } map)
            {
                maps.Add(map);
            }
        }
        return _maps[(body, input)] = maps;
    }

    // The two faces of a body of an input in the places of two of the result's, where the body has as many but no map takes one's corners to the other's,
    // for want of them: a ball or a ring in another, stretched. Its faces' parameters stay about what they were
    private IEnumerable<(int Input, int Body, int A, int B)> Fellows(Shape a, Shape b)
    {
        HashSet<int>? from = From(a, b);
        foreach (List<Shape> own in ResultBodies)
        {
            int i = own.FindIndex(f => f.IsSame(a)), j = own.FindIndex(f => f.IsSame(b));
            for (int input = 0; i >= 0 && j >= 0 && input < _inputs.Length; input++)
            {
                for (int body = 0; body < _inputs[input].Bodies.Count; body++)
                {
                    List<Shape> theirs = _inputs[input].Bodies[body];
                    if (from?.Contains(_inputs[input].First + body) != false && theirs.Count == own.Count && Edges(own[i]) == Edges(theirs[i]) && Edges(own[j]) == Edges(theirs[j]) && Between(own, theirs) is null)
                    {
                        yield return (input, body, i, j);
                    }
                }
            }
        }

        static int Edges(Shape face)
        {
            int count = 0;
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                count++;
            }
            return count;
        }
    }

    // The affine map that takes each corner of one body to the one in its place in the other's list, or null where none does
    private static Map? Between(List<Shape> from, List<Shape> to)
    {
        Point3D[] p = Corners(from, false), q = Corners(to, false);
        if (p.Length != q.Length)
        {
            return null;
        }
        // The middles of the edges too, where the corners lie in a plane: a ball's lie in line
        return Fit(p, q) ?? (Corners(from, true) is var r && Corners(to, true) is var s && r.Length == s.Length ? Fit(r, s) : null);

        static Point3D[] Corners(List<Shape> faces, bool middles)
        {
            var points = new List<Point3D>();
            var seen = new HashSet<Shape>(ShapeComparer.Same);
            foreach (Shape face in faces)
            {
                for (var corners = new Explorer(face, ShapeKind.Vertex); corners.More(); corners.Next())
                {
                    if (seen.Add(corners.Current()))
                    {
                        points.Add(Tool.Pnt((Vertex)corners.Current()));
                    }
                }
                for (var edges = new Explorer(face, ShapeKind.Edge); middles && edges.More(); edges.Next())
                {
                    if (!Tool.Degenerated((Edge)edges.Current()) && seen.Add(edges.Current()))
                    {
                        var curve = new EdgeCurveAdaptor((Edge)edges.Current().Oriented(Orientation.Forward));
                        points.Add(curve.Value(0.4 * curve.FirstParameter() + 0.6 * curve.LastParameter()));
                    }
                }
            }
            return [.. points];
        }

        static Map? Fit(Point3D[] p, Point3D[] q)
        {
            if (p.Length < 4)
            {
                return null;
            }
            // Four corners as far out of one line and one plane as they come
            int a = Furthest(i => p[i].DistanceTo(p[0]));
            Vector3D u = new(p[0], p[a]);
            int b = Furthest(i => u.Cross(new Vector3D(p[0], p[i])).Magnitude);
            Vector3D v = new(p[0], p[b]), square = u.Cross(v);
            int c = Furthest(i => Math.Abs(square.Dot(new Vector3D(p[0], p[i]))));
            Vector3D w = new(p[0], p[c]);
            double volume = square.Dot(w), size = u.Magnitude;
            if (!(Math.Abs(volume) > 1e-6 * size * size * size))
            {
                return null;
            }
            Vector3D du = new(q[0], q[a]), dv = new(q[0], q[b]), dw = new(q[0], q[c]);
            Vector3D cu = 1 / volume * v.Cross(w), cv = 1 / volume * w.Cross(u), cw = 1 / volume * square;
            Vector3D x = cu.X * du + cv.X * dv + cw.X * dw, y = cu.Y * du + cv.Y * dv + cw.Y * dw, z = cu.Z * du + cv.Z * dv + cw.Z * dw;
            var map = new Map(q[0] - (p[0].X * x + p[0].Y * y + p[0].Z * z), x, y, z);
            double near = 1e-6 * size * map.Stretch + Tolerances.Linear;
            return map.Square(new Vector3D(1, 0, 0)).Magnitude > 0 && Enumerable.Range(0, p.Length).All(i => map.At(p[i]).DistanceTo(q[i]) <= near) ? map : null;

            int Furthest(Func<int, double> how) => Enumerable.Range(0, p.Length).MaxBy(how);
        }
    }

    private static Vector3D? Normal(FaceSurfaceAdaptor surface, Point2D at)
    {
        surface.D1(at.X, at.Y, out _, out Vector3D du, out Vector3D dv);
        Vector3D across = du.Cross(dv);
        return across.Magnitude > 0 ? 1 / across.Magnitude * across : null;
    }

    // Whether a crossing of two faces of an input, at a place and with their normals there, counts
    private delegate bool Counts(Shape one, Shape two, Point3D at, Vector3D n, Vector3D m);

    // How an input is asked for the crossing of a place: at the very place; near it, of faces that lie as the two do; or near it, of one that the operation
    // changed, which is no longer in the result as it was
    private enum Look
    {
        Same,
        Near,
        Changed,
    }

    // Whether two faces of an input cross at a place, taken back through each map, or near it; the normals are null where they can't be told
    private CrossingFrom Around(Shape a, Shape b, in Point3D at, Vector3D? one, Vector3D? two, double size)
    {
        HashSet<int>? from = From(a, b);
        foreach (Look look in new[] { Look.Same, Look.Near, Look.Changed })
        {
            if (look == Look.Near && (one is null || two is null))
            {
                continue;
            }
            for (int i = 0; i < _inputs.Length; i++)
            {
                foreach (Map map in Maps(a, b, i))
                {
                    double stretched = size * map.Stretch;
                    // What the operation moved or made needn't lie as what it took the place of: a ball's wall, nor another wall of the same void
                    bool changed = look == Look.Changed;
                    if (Crosses(_inputs[i], from, map.At(at), changed || one is null ? null : map.Square(one.Value), changed || two is null ? null : map.Square(two.Value),
                                (look == Look.Same ? SamePlace : NearPlace) * stretched, stretched, look == Look.Same,
                                changed ? (f, g, place, n, m) => Changed(a, b, f, g, map.Back(place), map.SquareBack(n), map.SquareBack(m), size) : null))
                    {
                        return look == Look.Same ? CrossingFrom.Input : CrossingFrom.NearInput;
                    }
                    if (_work > MostWork)
                    {
                        return CrossingFrom.NearInput;
                    }
                }
            }
        }
        return Listed(a, b, at, from, size);
    }

    // Whether one of all the crossings the bodies had that the two faces came from is what became of this one. Asking near the place alone can stop at a pole
    // or a seam, or where a face ends, and miss it. One counts that isn't in the result as it was, and that comes within reach of the place, followed along the line its
    // two faces share; or, however far off, one of the very two surfaces, which may only run on as a face beside them moves, or of a face that lies as it did with one that is
    // gone, where the operation made the other. Where not all could be listed and the
    // operation made one of the two, it can't be told whose it is
    private CrossingFrom Listed(Shape a, Shape b, in Point3D at, HashSet<int>? from, double size)
    {
        bool whole = true;
        for (int i = 0; i < _inputs.Length; i++)
        {
            Input input = _inputs[i];
            for (int body = 0; body < input.Bodies.Count; body++)
            {
                if (from?.Contains(input.First + body) == false)
                {
                    continue;
                }
                CrossingFaces.Listing had = input.Crossings(body, _cancellationToken);
                whole &= had.Whole;
                if (had.Found.Count == 0 && had.Doubts.Count == 0)
                {
                    continue;
                }
                foreach (Map map in Maps(a, b, i))
                {
                    Point3D place = map.At(at);
                    double reach = NearPlace * size * map.Stretch;
                    if (had.Doubts.Exists(d => d.DistanceTo(place) <= reach))
                    {
                        return CrossingFrom.NearInput;
                    }
                    foreach (IGrouping<(Shape A, Shape B), CrossingFaces.Listing.Crossing> two in had.Found.GroupBy(static c => (c.A, c.B)))
                    {
                        if (AreStill(a, b, two.Key.A, two.Key.B, size) || AreStill(b, a, two.Key.A, two.Key.B, size))
                        {
                            return CrossingFrom.NearInput;
                        }
                        (int one, int other) = (input.Bodies[body].FindIndex(f => f.IsSame(two.Key.A)), input.Bodies[body].FindIndex(f => f.IsSame(two.Key.B)));
                        if (Became(a, b, two.Key.A, two.Key.B, map, size) || Became(a, b, two.Key.B, two.Key.A, map, size))
                        {
                            CrossingFaces.Listing.Crossing first = two.First();
                            if (input.Side(body, one).Normal(first.P) is { } n && input.Side(body, other).Normal(first.Q) is { } m && Counts(first.At, n, m))
                            {
                                return CrossingFrom.NearInput;
                            }
                        }
                        foreach (CrossingFaces.Listing.Crossing near in two.OrderBy(c => c.At.DistanceTo(place)).Take(3))
                        {
                            if (Reaches(input.Side(body, one), input.Side(body, other), near, place, reach, size * map.Stretch, input.Inside(body, one, other, false), Counts))
                            {
                                return CrossingFrom.NearInput;
                            }
                        }
                        if (_work > MostWork)
                        {
                            return CrossingFrom.NearInput;
                        }

                        bool Counts(Point3D there, Vector3D n, Vector3D m) => Changed(a, b, two.Key.A, two.Key.B, map.Back(there), map.SquareBack(n), map.SquareBack(m), size);
                    }
                }
            }
        }
        return !whole && (From(a, a) is null || From(b, b) is null) ? CrossingFrom.NearInput : CrossingFrom.Operation;
    }

    // Whether one of two faces of the result is a face of an input still, in its place, and the operation made the other, where the input's other is gone
    private bool Became(Shape a, Shape b, Shape kept, Shape gone, in Map map, double size)
    {
        if (Tool.Surface((Face)gone, out _) is not { } surface || ResultBodies.Exists(body => body.Exists(f => ReferenceEquals(Tool.Surface((Face)f, out _), surface))))
        {
            return false;
        }
        return Is(b, map) && From(a, a) is null || Is(a, map) && From(b, b) is null;

        bool Is(Shape face, in Map map)
        {
            if (!ReferenceEquals(Tool.Surface((Face)face, out Placement now), Tool.Surface((Face)kept, out Placement was)))
            {
                return false;
            }
            Map there = Map.Of(now.Transform), then = Map.Of(was.Transform);
            double near = SamePlace * size * map.Stretch;
            foreach (Point3D point in (ReadOnlySpan<Point3D>)[new(0, 0, 0), new(size, 0, 0), new(0, size, 0), new(0, 0, size)])
            {
                if (map.At(there.At(point)).DistanceTo(then.At(point)) > near)
                {
                    return false;
                }
            }
            return true;
        }
    }

    // Whether a crossing, followed along the line its two faces share towards a place, comes within reach of it where it is inside both and counts
    private bool Reaches(CrossingFaces.Side one, CrossingFaces.Side two, in CrossingFaces.Listing.Crossing from, in Point3D place, double reach, double size, double inside,
                         Func<Point3D, Vector3D, Vector3D, bool> counts)
    {
        (Point3D here, Point2D p, Point2D q) = (from.At, from.P, from.Q);
        double most = reach;
        for (int step = 0; step < 24; step++)
        {
            _work += WorkOfOne;
            if (one.Normal(p) is not { } n || two.Normal(q) is not { } m || n.Cross(m) is var line && line.Magnitude < CrossingFaces.LeastCrossing)
            {
                return false;
            }
            double left = here.DistanceTo(place);
            if (left <= reach && one.Holds(p, inside) && two.Holds(q, inside) && counts(here, n, m))
            {
                return true;
            }
            line = 1 / line.Magnitude * line;
            double along = Math.Clamp(line.Dot(new Vector3D(here, place)), -most, most);
            if (Math.Abs(along) < 1e-3 * reach)
            {
                return false;
            }
            if (CrossingFaces.Shared(one, two, new CrossingFaces.Seed(one.Stepped(p, along * line), two.Stepped(q, along * line), 0), size, out Point2D x, out Point2D y, out Point3D there, out _)
                && there.DistanceTo(place) < left)
            {
                (here, p, q) = (there, x, y);
            }
            else
            {
                most = 0.5 * Math.Abs(along);
            }
        }
        return false;
    }

    // Whether a crossing of an input, of two faces at a place, isn't in the result as it was: no two faces cross there now, or it is of the very two
    // surfaces that cross at the place asked of, whose line only runs on
    private bool Changed(Shape a, Shape b, Shape one, Shape two, in Point3D at, in Vector3D n, in Vector3D m, double size)
    {
        if (AreStill(a, b, one, two, size) || AreStill(b, a, one, two, size))
        {
            return true;
        }
        _now ??= new Input(_result);
        return !Crosses(_now, [ResultBodies.FindIndex(own => own.Exists(f => f.IsSame(a)))], at, n, m, SamePlace * size, size, true, null);
    }

    // Whether two faces lie on the surfaces of two others, and as they do to each other: a move of the one alone keeps its surface and changes how they cross
    private static bool AreStill(Shape a, Shape b, Shape one, Shape two, double size)
    {
        if (!ReferenceEquals(Tool.Surface((Face)a, out Placement pa), Tool.Surface((Face)one, out Placement p1)) || !ReferenceEquals(Tool.Surface((Face)b, out Placement pb), Tool.Surface((Face)two, out Placement p2)))
        {
            return false;
        }
        Map now = Map.Of((pa.Inverted() * pb).Transform), was = Map.Of((p1.Inverted() * p2).Transform);
        foreach (Point3D point in (ReadOnlySpan<Point3D>)[new(0, 0, 0), new(size, 0, 0), new(0, size, 0), new(0, 0, size)])
        {
            if (now.At(point).DistanceTo(was.At(point)) > SamePlace * size)
            {
                return false;
            }
        }
        return true;
    }

    // Whether two faces of an input that lie so (null for any way) cross within reach of a place
    private bool Crosses(Input input, HashSet<int>? from, Point3D at, Vector3D? one, Vector3D? two, double reach, double size, bool same, Counts? counts)
    {
        for (int body = 0; body < input.Bodies.Count; body++)
        {
            if (from?.Contains(input.First + body) == false)
            {
                continue;
            }
            var ones = new List<Foot>();
            var twos = new List<Foot>();
            BoundingBox[] boxes = input.Boxes[body];
            for (int i = 0; i < boxes.Length; i++)
            {
                if (boxes[i].IsEmpty || !Holds(boxes[i], at, reach))
                {
                    continue;
                }
                CrossingFaces.Side side = input.Side(body, i);
                _work += side.Surface.GetType() <= SurfaceKind.Torus ? WorkOfOne : WorkOfSearch;
                if (_work > MostWork)
                {
                    return false;
                }
                foreach (Point2D foot in side.Feet((Face)input.Bodies[body][i], at, reach, counts is not null))
                {
                    if (Normal(side.Surface, foot) is { } normal)
                    {
                        if (one is null || Math.Abs(normal.Dot(one.Value)) >= Alike)
                        {
                            ones.Add(new Foot(i, foot, normal));
                        }
                        if (two is null || Math.Abs(normal.Dot(two.Value)) >= Alike)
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
                    if (a.Face == b.Face || a.Normal.Cross(b.Normal).Magnitude < CrossingFaces.LeastCrossing || !Meet(boxes[a.Face], boxes[b.Face]))
                    {
                        continue;
                    }
                    _work += WorkOfOne;
                    if (_work > MostWork)
                    {
                        return false;
                    }
                    if (Cross(input.Side(body, a.Face), input.Side(body, b.Face), a, b, at, reach, size, input.Inside(body, a.Face, b.Face, same),
                              counts is null ? null : (place, n, m) => counts(input.Bodies[body][a.Face], input.Bodies[body][b.Face], place, n, m)))
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // Whether two faces cross within reach of a place, by how each lies near it. The line they share may end short of the point nearest the place, so
    // where only some places on it count the line is followed both ways
    private static bool Cross(CrossingFaces.Side one, CrossingFaces.Side two, in Foot a, in Foot b, in Point3D at, double reach, double size, double inside, Func<Point3D, Vector3D, Vector3D, bool>? counts)
    {
        // Held at one face's end the search comes to the place by halves, so it may need a second go
        if (!On(new CrossingFaces.Seed(a.At, b.At, 0), at, out Point2D p, out Point2D q, out bool both)
            && !(counts is not null && On(new CrossingFaces.Seed(p, q, 0), at, out p, out q, out both)))
        {
            return false;
        }
        if (both || counts is null)
        {
            return both;
        }
        if (Normal(one.Surface, p) is not { } n || Normal(two.Surface, q) is not { } m)
        {
            return false;
        }
        Vector3D along = n.Cross(m);
        along = reach / along.Magnitude * along;
        foreach (double share in (ReadOnlySpan<double>)[0.02, -0.02, 0.1, -0.1, 0.3, -0.3, 0.6, -0.6])
        {
            if (On(new CrossingFaces.Seed(one.Stepped(p, share * along), two.Stepped(q, share * along), 0), at, out _, out _, out both) && both)
            {
                return true;
            }
        }
        return false;

        bool On(CrossingFaces.Seed seed, in Point3D near, out Point2D p, out Point2D q, out bool both)
        {
            both = false;
            if (!CrossingFaces.Shared(one, two, seed, size, out p, out q, out Point3D shared, out double sine) || sine < CrossingFaces.LeastCrossing)
            {
                return false;
            }
            both = shared.DistanceTo(near) <= reach && one.Holds(p, inside) && two.Holds(q, inside) && (counts is null || Normal(one.Surface, p) is { } across && Normal(two.Surface, q) is { } other && counts(shared, across, other));
            return true;
        }
    }

    private static bool Meet(in BoundingBox a, in BoundingBox b) =>
        a.Minimum.X <= b.Maximum.X && b.Minimum.X <= a.Maximum.X && a.Minimum.Y <= b.Maximum.Y && b.Minimum.Y <= a.Maximum.Y
        && a.Minimum.Z <= b.Maximum.Z && b.Minimum.Z <= a.Maximum.Z;

    private static bool Holds(in BoundingBox box, in Point3D at, double reach) =>
        at.X >= box.Minimum.X - reach && at.X <= box.Maximum.X + reach && at.Y >= box.Minimum.Y - reach && at.Y <= box.Maximum.Y + reach
        && at.Z >= box.Minimum.Z - reach && at.Z <= box.Maximum.Z + reach;
}
