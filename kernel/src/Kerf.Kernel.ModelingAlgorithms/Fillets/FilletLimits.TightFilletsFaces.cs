// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The rounds of <see cref="CollapseTightFillets"/> as faces, put in the solid without a Boolean (decision 95202; docs/fillet-corners.md):
/// cylinders along the walls, tori over the corners that aren't tight, and over a tight one the arc shrunk to its point, exact as a rational
/// B-spline. The face, the walls and the faces at a chain's ends are made again with the new edges in place of the old. What is given has
/// been shown to have nothing else of the shape in what the rounds take or fill, and none of it at a round but what borders it.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>What changes in the faces the shape had: edges in others' places or gone, edges cut short, and at a chain's ends the round's
    /// section put in at the vertex that's gone.</summary>
    private sealed class RoundSurgery(Neighbours neighbours)
    {
        private readonly Dictionary<Shape, List<(Vertex Old, Vertex New)>> _cut = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, Dictionary<Shape, Edge?>> _inPlace = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, List<(Vertex Old, RoundJoint End)>> _ends = new(ShapeHasher.Instance);
        private readonly HashSet<Shape> _faces = new(ShapeHasher.Instance);

        public BrepBuilder Builder { get; } = new();

        public History History { get; } = new();

        public IReadOnlyCollection<Shape> Faces => _faces;

        public Dictionary<Shape, Edge> Shortened { get; } = new(ShapeHasher.Instance);

        public void Replace(Face face, Edge old, Edge? by)
        {
            (_inPlace.TryGetValue(face, out Dictionary<Shape, Edge?>? own) ? own : _inPlace[face] = new(ShapeHasher.Instance))[old] = by;
            _faces.Add(face);
        }

        public void Cut(Edge edge, Vertex old, Vertex to)
        {
            (_cut.TryGetValue(edge, out List<(Vertex, Vertex)>? own) ? own : _cut[edge] = []).Add((old, to));
            foreach (Face face in neighbours.Faces(edge))
            {
                _faces.Add(face);
            }
        }

        public void End(RoundJoint joint) =>
            (_ends.TryGetValue(joint.EndFace!.Value, out List<(Vertex, RoundJoint)>? own) ? own : _ends[joint.EndFace.Value] = []).Add((joint.Top, joint));

        /// <summary>The edges cut short, or made longer at a step, once both ends of each are known; false where one is used up.</summary>
        public bool Shorten(double near)
        {
            foreach ((Shape key, List<(Vertex Old, Vertex New)> ends) in _cut)
            {
                Edge edge = ShapeCasts.Edge(key).Oriented(Orientation.Forward);
                Exploration.Vertices(edge, out Vertex first, out Vertex last);
                double from = Tool.Parameter(first, edge), to = Tool.Parameter(last, edge), start = from, end = to;
                Point3D origin = Tool.Pnt(first);
                double length = origin.DistanceTo(Tool.Pnt(last)), scale = (to - from) / length;
                Vector3D way = new Vector3D(origin, Tool.Pnt(last)) / length;
                (Vertex newFirst, Vertex newLast) = (first, last);
                foreach ((Vertex old, Vertex by) in ends)
                {
                    double at = from + scale * new Vector3D(origin, Tool.Pnt(by)).Dot(way);
                    if (old.IsSame(first))
                    {
                        (newFirst, start) = (by, at);
                    }
                    else
                    {
                        (newLast, end) = (by, at);
                    }
                }
                if (!((end - start) / scale > near))
                {
                    return false;
                }
                Edge made = (Edge)edge.EmptyCopied();
                Builder.Add(made, newFirst.Oriented(Orientation.Forward));
                Builder.Add(made, newLast.Oriented(Orientation.Reversed));
                Builder.Range(made, start, end);
                foreach ((Vertex by, double at) in new[] { (newFirst, start), (newLast, end) })
                {
                    // A vertex the edge keeps is the shape's own, and has its parameter from the edge's range
                    if (ends.Any(e => e.New.IsSame(by)))
                    {
                        Builder.UpdateVertex(by, at, made, Tool.Tolerance(by));
                    }
                }
                Shortened[key] = made;
                History.AddModified(edge, made);
                foreach ((_, Vertex by) in ends)
                {
                    History.AddGenerated(edge, by);
                }
            }
            return true;
        }

        /// <summary>A face again, its edges changed.</summary>
        public Face Again(Face face)
        {
            Face made = (Face)face.EmptyCopied();
            _inPlace.TryGetValue(face, out Dictionary<Shape, Edge?>? inPlace);
            _ends.TryGetValue(face, out List<(Vertex Old, RoundJoint End)>? ends);
            var changed = new List<Edge>();
            foreach (Shape child in face.Children)
            {
                var wire = new Wire();
                Builder.MakeWire(ref wire);
                foreach (Shape edge in child.Children)
                {
                    if (inPlace is not null && inPlace.TryGetValue(edge, out Edge? by))
                    {
                        if (by is { } other)
                        {
                            Builder.Add(wire, other.Oriented(edge.Orientation));
                            changed.Add(other);
                        }
                        continue;
                    }
                    if (!Shortened.TryGetValue(edge, out Edge cut))
                    {
                        Builder.Add(wire, edge);
                        continue;
                    }
                    Builder.Add(wire, cut.Oriented(edge.Orientation));
                    changed.Add(cut);
                    // The round's section, from the end of one of the two edges cut short to the start of the other
                    foreach ((Vertex old, RoundJoint end) in ends ?? [])
                    {
                        if (Exploration.LastVertex(ShapeCasts.Edge(edge), true).IsSame(old))
                        {
                            Builder.Add(wire, end.Section.Oriented(edge.IsSame(end.Down!.Value) ? Orientation.Forward : Orientation.Reversed));
                            changed.Add(end.Section);
                        }
                    }
                }
                wire.Closed(child.ClosedFlag);
                Builder.Add(made, wire);
            }
            if (new FaceSurfaceAdaptor(face).GetType() == SurfaceKind.Plane)
            {
                foreach (Edge edge in changed)
                {
                    BrepLibrary.BuildPCurveForEdgeOnPlane(edge, made);
                }
            }
            return made;
        }
    }

    /// <summary>One piece's round as made: its face, and its edge on the face it's on; none over a tight corner, where that's a point.</summary>
    private sealed record MadeRound(Face Face, Surface Surface, Piece Piece, RoundChain Chain, Edge? Contact)
    {
        public HashSet<Shape> Vertices { get; } = new(((Shape)Face).AllVertices().Select(static v => (Shape)v), ShapeHasher.Instance);
    }

    // The solid with the rounds' faces in, checked; null, saying why, where it can't be shown right
    private static EngineOutcome? Rounded(Shape shape, Solid solid, Neighbours neighbours, List<RoundChain> chains, out string? why)
    {
        why = "its faces couldn't be joined";
        var surgery = new RoundSurgery(neighbours);
        BrepBuilder builder = surgery.Builder;
        History history = surgery.History;
        var rounds = new List<MadeRound>();
        double near = Tolerance;
        foreach (RoundChain chain in chains)
        {
            Cancellation.ThrowIfRequested();
            near = Math.Max(near, chain.Pieces.Max(static p => Tool.Tolerance(p.Edge)));
            MakeSections(surgery, chain);
            for (int i = 0; i < chain.Pieces.Length; i++)
            {
                rounds.Add(MakeRound(surgery, neighbours, chain, i));
            }

            // Tangent across their borders, but at a sharp corner's mitre
            for (int i = 0; i < chain.Joints.Length; i++)
            {
                if (chain.Joints[i].EndFace is null)
                {
                    int n = chain.Pieces.Length, from = rounds.Count - n;
                    if (!IsSharp(chain.Pieces[(i + n - 1) % n], chain.Pieces[i % n]))
                    {
                        builder.Continuity(chain.Joints[i].Section, rounds[from + (i + n - 1) % n].Face, rounds[from + i % n].Face, n == 1 ? Continuity.CN : Continuity.G1);
                    }
                }
            }
        }
        if (!surgery.Shorten(near))
        {
            why = "an edge between two of the rounds has no room for both";
            return null;
        }

        // Nothing of the shape in what they take or fill
        if (shape.AllFaces().Any(static f => f.AllVertices().Length == 0) || shape.AllEdges().Any(static e => e.AllVertices().Length == 0))
        {
            why = "a face or an edge of the shape has no vertex to say where it is";
            return null;
        }
        var gone = new HashSet<Shape>(chains.SelectMany(static c => c.Joints).Select(static j => (Shape)j.Top), ShapeHasher.Instance);
        foreach (Vertex vertex in shape.AllVertices().Where(v => !gone.Contains(v)))
        {
            Point3D at = Tool.Pnt(vertex);
            if (chains.Any(c => InRounds(c, at, near)))
            {
                why = $"the shape has something in the way of the rounds, at {At(at)}";
                return null;
            }
        }

        if (TwoRoundsMeeting(chains, rounds, near) is { } reached)
        {
            why = $"two of the rounds have no room beside each other, at {At(reached)}";
            return null;
        }

        // The shells, each face as it was or made again, and the rounds with the face they're on
        var rebuilt = new Solid();
        builder.MakeSolid(ref rebuilt);
        var changed = new FacesChanged([], [], [.. rounds.Select(static r => r.Face)]);
        foreach (Shape child in solid.Children)
        {
            if (child.Type != ShapeKind.Shell)
            {
                return null;
            }
            var shell = new Shell();
            builder.MakeShell(ref shell);
            var here = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (Shape member in child.Children)
            {
                here.Add(member);
                if (!surgery.Faces.Contains(member))
                {
                    builder.Add(shell, member);
                    changed.Kept.Add((Face)member);
                    continue;
                }
                Face again = surgery.Again((Face)member);
                builder.Add(shell, again);
                history.AddModified(member, again);
                changed.Gone.Add((Face)member);
                changed.Added.Add(again);
            }
            foreach (MadeRound round in rounds.Where(r => here.Contains(r.Chain.Face)))
            {
                builder.Add(shell, round.Face);
            }
            shell.Closed(true);
            builder.Add(rebuilt, shell);
        }
        Shape result = rebuilt;
        result.TShape()?.FreezeGraph();
        history.AddModified(solid, result);
        if (Meeting(result, chains, rounds, near) is { } met)
        {
            why = $"another part of the shape reaches a round, at {At(met)}";
            return null;
        }
        why = "the solid made isn't what its geometry gives";
        (Shape, Func<Face, bool>)[] made2 = [.. rounds.Select(static r => ((Shape)r.Piece.Edge, (Func<Face, bool>)(f => ReferenceEquals(Tool.Surface(f, out _), r.Surface))))];
        return Checked(shape, result, history, chains.Sum(RoundVolume), chains.Sum(RoundArea), made2, ownSize: true, changed);
    }

    /// <summary>Where two rounds on one plane, not beside each other, reach one another, or pass each other without meeting, as a boss's foot
    /// filled over a plate's edge that is cut away. Seen from above, a round lies between its edge and its contact on the face, so two are
    /// apart where neither's contact comes to the other's contact or edge, and none of their ends is within the other.</summary>
    private static Point3D? TwoRoundsMeeting(List<RoundChain> chains, List<MadeRound> rounds, double near)
    {
        for (int i = 0; i < rounds.Count; i++)
        {
            for (int j = 0; j < i; j++)
            {
                (MadeRound one, MadeRound other) = (rounds[i], rounds[j]);
                if (one.Vertices.Overlaps(other.Vertices) || !OnePlane(one.Chain, other.Chain, near))
                {
                    continue;
                }
                if ((Close(one.Contact, other.Contact) ?? Close(one.Contact, other.Piece.Edge) ?? Close(other.Contact, one.Piece.Edge)) is { } at)
                {
                    return at;
                }
            }
        }
        foreach (RoundChain chain in chains)
        {
            foreach (RoundJoint joint in chain.Joints)
            {
                Point3D top = Tool.Pnt(joint.Top), contact = chain.At(joint.Contact, 0);
                foreach (MadeRound round in rounds)
                {
                    if (OnePlane(chain, round.Chain, near) && !round.Vertices.Contains(joint.Inner) && !round.Vertices.Contains(joint.Low)
                        && (InRound(round.Chain, round.Piece, top, near) || InRound(round.Chain, round.Piece, contact, near)))
                    {
                        return top;
                    }
                }
            }
        }
        return null;

        Point3D? Close(Edge? a, Edge? b)
        {
            if (a is not { } one || b is not { } other)
            {
                return null; // a point, asked for with the ends
            }
            (Box here, Box there) = (new Box(), new Box());
            Bounds.Add(one, ref here, false);
            Bounds.Add(other, ref there, false);
            return !here.IsOut(there) && (!Kerf.Measurement.MeasureOperations.Distance(one, other).TryGetValue(out var distance) || !(distance.Value > near))
                ? distance is { Solutions: [var closest, ..] } ? closest.PointOnA : Tool.Pnt(Exploration.FirstVertex(one)) : null;
        }
    }

    // Two chains' faces in one plane, whichever side of it their rounds are
    private static bool OnePlane(RoundChain one, RoundChain other, double near) => one == other
        || (new Vector3D(one.Frame.Up).Cross(new Vector3D(other.Frame.Up)).Magnitude <= SquareRound
            && Math.Abs(one.Frame.Depth(other.Frame.Origin)) <= near);

    /// <summary>A point of the result at a round that has no business there: of a face that shares no vertex with the round, or of an edge
    /// that shares none, nearer than the tolerance. Two rounds on one plane have been shown apart (<see cref="TwoRoundsMeeting"/>).</summary>
    /// <remarks>Asked with the solid turned to the face and a wall: boxes along the axes keep far more apart there, and what isn't kept
    /// apart is measured, which is what costs.</remarks>
    private static Point3D? Meeting(Shape result, List<RoundChain> chains, List<MadeRound> rounds, double near)
    {
        // The rounds, and what a chain's end adds to the face it ends on, where something could pass through without reaching a round
        List<(Shape Face, HashSet<Shape> Vertices, RoundChain Chain, bool IsEnd)> asked = [.. rounds.Select(static r => ((Shape)r.Face, r.Vertices, r.Chain, false))];
        foreach (RoundChain chain in chains)
        {
            foreach (RoundJoint joint in chain.Joints.Where(static j => j is { EndFace: not null, EndLoses: false }))
            {
                // Between the corner and chords of the section, which are on the round's side of it
                Point3D middle = chain.At(joint.Contact, chain.Radius);
                (Vector3D low, Vector3D high) = (new Vector3D(middle, Tool.Pnt(joint.Low)), new Vector3D(middle, Tool.Pnt(joint.Inner)));
                Point3D[] corner = [Tool.Pnt(joint.Low), Tool.Pnt(joint.Top), Tool.Pnt(joint.Inner),
                    .. Enumerable.Range(1, 11).Select(k => middle.Translated(low * Math.Sin(k * Math.PI / 24) + high * Math.Cos(k * Math.PI / 24)))];
                if (!Wire.Polygon(corner, closed: true).TryGetValue(out Wire around) || !Face.FromWire(around, planarOnly: true).TryGetValue(out Face end))
                {
                    return corner[1];
                }
                asked.Add((end, new HashSet<Shape>(ShapeHasher.Instance) { joint.Low, joint.Inner }, chain, true));
            }
        }
        var madeFor = new Dictionary<Shape, RoundChain>(ShapeHasher.Instance);
        foreach (MadeRound round in rounds)
        {
            madeFor[round.Face] = round.Chain;
            foreach (Edge edge in ((Shape)round.Face).AllEdges())
            {
                madeFor[edge] = round.Chain;
            }
        }
        List<(Shape Shape, Box Box, HashSet<Shape> Vertices, RoundChain? Of)> parts = [];
        Direction3D? up = null;
        Placement turned = new();
        foreach ((Shape face, HashSet<Shape> own, RoundChain chain, bool isEnd) in asked)
        {
            if (up is not { } last || new Vector3D(last).Cross(new Vector3D(chain.Frame.Up)).Magnitude > SquareRound)
            {
                up = chain.Frame.Up;
                Direction3D x = chain.Pieces.FirstOrDefault(static p => !p.IsArc) is { } wall
                    ? new Direction3D(new Vector3D(chain.Frame.X) * wall.Direction.X + new Vector3D(chain.Frame.Y) * wall.Direction.Y) : chain.Frame.X;
                turned = Placement.FromFrame(new Frame3D(chain.Frame.Origin, chain.Frame.Up, x)).Inverted();
                parts = [.. result.AllFaces().Select(static f => (Shape)f).Concat(result.AllEdges().Where(static e => !Tool.Degenerated(e)).Select(static e => (Shape)e)).Select(part =>
                {
                    Shape there = part.Moved(turned);
                    var around = new Box();
                    Bounds.Add(there, ref around, false);
                    return (there, around, new HashSet<Shape>(part.AllVertices().Select(static v => (Shape)v), ShapeHasher.Instance), madeFor.GetValueOrDefault(part));
                })];
            }
            Shape made = face.Moved(turned);
            var box = new Box();
            Bounds.Add(made, ref box, false);
            foreach ((Shape part, Box around, HashSet<Shape> vertices, RoundChain? of) in parts)
            {
                if (box.IsOut(around) || own.Overlaps(vertices) || (!isEnd && of is not null && OnePlane(chain, of, near)))
                {
                    continue;
                }
                Cancellation.ThrowIfRequested();
                if (ShownApart(made, part, near, out _))
                {
                    continue;
                }
                if (!Kerf.Measurement.MeasureOperations.Distance(made, part).TryGetValue(out var distance) || !(distance.Value > near))
                {
                    return (distance is { Solutions: [var closest, ..] } ? closest.PointOnB : Tool.Pnt(ShapeCasts.Vertex(part.AllVertices()[0]))).Transformed(turned.Inverted().Transform);
                }
            }
        }
        return null;
    }

    /// <summary>Whether two parts are shown to be further apart than the tolerance: each one's surface (its whole range, untrimmed) or curve
    /// is halved until the balls round the pieces are apart. False says nothing, but that they must be measured.</summary>
    /// <remarks>Measuring a cylinder against a plane it is well clear of takes up to 2 s, as their nearest points are looked for on the
    /// whole surfaces; this takes microseconds. Every pair asked about is a step, and no more than <see cref="MostSteps"/> are taken.</remarks>
    internal static bool ShownApart(Shape one, Shape other, double near, out int steps)
    {
        steps = 0;
        if (Tile.Of(one) is not { } a || Tile.Of(other) is not { } b)
        {
            return false;
        }
        var pairs = new Stack<(Tile, Tile)>();
        pairs.Push((a, b));
        while (pairs.TryPop(out (Tile One, Tile Other) pair))
        {
            if (steps == MostSteps)
            {
                return false;
            }
            steps++;
            (Tile x, Tile y) = pair;
            if (x.Middle.DistanceTo(y.Middle) > x.Reach + y.Reach + near)
            {
                continue;
            }
            if (Math.Max(x.Reach, y.Reach) <= near)
            {
                return false;
            }
            bool first = x.Reach >= y.Reach;
            (Tile low, Tile high) = (first ? x : y).Halves();
            pairs.Push(first ? (low, y) : (x, low));
            pairs.Push(first ? (high, y) : (x, high));
        }
        return true;
    }

    internal const int MostSteps = 20000;

    // A piece of a surface or curve that moves no faster than SpeedU and SpeedV along its parameters, so is within Reach of its middle
    private readonly record struct Tile(Func<double, double, Point3D> At, double SpeedU, double SpeedV, double U0, double U1, double V0, double V1)
    {
        public Point3D Middle { get; } = At((U0 + U1) / 2, (V0 + V1) / 2);

        // A little more than the sum, for the rounding of the parameters and the points
        public double Reach { get; } = (SpeedU * (U1 - U0) + SpeedV * (V1 - V0)) / 2 * (1 + 1e-9) + 1e-9;

        public (Tile Low, Tile High) Halves()
        {
            (double u, double v) = ((U0 + U1) / 2, (V0 + V1) / 2);
            return SpeedU * (U1 - U0) >= SpeedV * (V1 - V0)
                ? (new Tile(At, SpeedU, SpeedV, U0, u, V0, V1), new Tile(At, SpeedU, SpeedV, u, U1, V0, V1))
                : (new Tile(At, SpeedU, SpeedV, U0, U1, V0, v), new Tile(At, SpeedU, SpeedV, U0, U1, v, V1));
        }

        /// <summary>A whole face or edge; null where its speed isn't known.</summary>
        public static Tile? Of(Shape part)
        {
            if (part.Type == ShapeKind.Edge)
            {
                var curve = new EdgeCurveAdaptor((Edge)part);
                double along = curve.GetType() switch { CurveKind.Line => 1, CurveKind.Circle => curve.Circle().Radius, _ => 0 };
                return along > 0 ? new Tile((u, _) => curve.Value(u), along, 0, curve.FirstParameter(), curve.LastParameter(), 0, 0) : null;
            }
            var face = (Face)part;
            var surface = new FaceSurfaceAdaptor(face);
            Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            (double U, double V)? speed = surface.GetType() switch
            {
                SurfaceKind.Plane => (1, 1),
                SurfaceKind.Cylinder => (surface.Cylinder().Radius, 1),
                SurfaceKind.Sphere => (surface.Sphere().Radius, surface.Sphere().Radius),
                SurfaceKind.Torus => (surface.Torus().MajorRadius + surface.Torus().MinorRadius, surface.Torus().MinorRadius),
                _ => null,
            };
            return speed is { } fast && double.IsFinite(u0 + u1 + v0 + v1) ? new Tile(surface.Value, fast.U, fast.V, u0, u1, v0, v1) : null;
        }
    }

    // The vertices of the contacts, and the sections of the rounds between them: a quarter of the ball's circle where a round is square to
    // its edge, and where two are carried on to a point the quarter of an ellipse they share
    private static void MakeSections(RoundSurgery surgery, RoundChain chain)
    {
        BrepBuilder builder = surgery.Builder;
        var shared = new Dictionary<(double, double), Vertex>();
        foreach (RoundJoint joint in chain.Joints)
        {
            double tolerance = Math.Max(Tolerance, Tool.Tolerance(joint.Top));
            Vertex low = default;
            builder.MakeVertex(ref low, Tool.Pnt(joint.Top).Translated(chain.Along * chain.Radius), tolerance);
            joint.Low = low;

            // The joints either side of a tight corner have one point
            if (!shared.TryGetValue((joint.Contact.X, joint.Contact.Y), out Vertex inner))
            {
                builder.MakeVertex(ref inner, chain.At(joint.Contact, 0), tolerance);
                shared[(joint.Contact.X, joint.Contact.Y)] = inner;
            }
            joint.Inner = inner;

            Flat out_ = joint.Wall - joint.Contact;
            double wide = out_.Length;
            Vector3D x = new Vector3D(chain.Frame.X) * out_.X + new Vector3D(chain.Frame.Y) * out_.Y, y = chain.Along * -1;
            var frame = new Frame3D(chain.At(joint.Contact, chain.Radius), new Direction3D(x.Cross(y)), new Direction3D(x));
            Curve3D curve = wide - chain.Radius <= 1e-12 * chain.Radius ? new CircleCurve3D(frame, chain.Radius) : new EllipseCurve3D(frame, wide, chain.Radius);
            joint.Section = NewEdge(builder, curve, low, 0, inner, Math.PI / 2);

            surgery.History.Remove(joint.Top);
            if (joint.Down is { } down)
            {
                surgery.Cut(down, joint.Top, low);
            }
            if (joint.Across is { } across)
            {
                surgery.Cut(across, joint.Top, inner);
                surgery.End(joint);
            }
        }
    }

    // One piece's round: its edges on the wall and the face, and the surface between them, whose second parameter (the first on a cylinder)
    // is the angle up the section from the wall to the face
    private static MadeRound MakeRound(RoundSurgery surgery, Neighbours neighbours, RoundChain chain, int i)
    {
        BrepBuilder builder = surgery.Builder;
        Piece piece = chain.Pieces[i];
        RoundJoint start = chain.Start(i), end = chain.End(i);
        double r = chain.Radius, tolerance = Math.Max(Tolerance, Tool.Tolerance(piece.Edge));
        Orientation way = neighbours.Oriented(chain.Face, piece.Edge).Orientation;
        bool forward = way == Orientation.Forward;
        (RoundJoint naturalFirst, RoundJoint naturalLast) = forward ? (start, end) : (end, start);

        // The wall's contact: the edge moved down the wall, its curve on the wall with it
        var curve = (Curve3D)Tool.Curve(piece.Edge, out Placement placement, out double first, out double last)!.Transformed(placement.Transform);
        Edge lower = NewEdge(builder, (Curve3D)curve.Translated(chain.Along * r), naturalFirst.Low, first, naturalLast.Low, last);
        builder.Range(lower, first, last); // on a whole circle its one vertex has both ends
        builder.UpdateEdge(lower, tolerance);
        OnSide(builder, piece, lower, chain.Frame, chain.Concave ? -r : r);
        surgery.Replace(piece.Side, piece.Edge, lower);
        surgery.History.AddGenerated(piece.Side, lower);
        surgery.History.Remove(piece.Edge);

        Vector3D up = chain.Along * -1; // from the wall's contact to the face
        Surface surface;
        Edge? inner = null, pole = null;
        Point2D low0, low1, high1; // the corners in the surface's parameters: the wall's contact at the piece's start and end, the face's at its end
        Placement none = new();
        const double quarter = Math.PI / 2;
        if (!piece.IsArc)
        {
            // A cylinder, its angle from the wall and its axis along the edge
            Point3D origin = chain.At(piece.TopStart, r);
            Flat out_ = piece.Direction.Left * -1;
            var x = new Direction3D(new Vector3D(chain.Frame.X) * out_.X + new Vector3D(chain.Frame.Y) * out_.Y);
            Vector3D axis = new Vector3D(x).Cross(up);
            var cylinder = new CylindricalSurface(new CoordinateSystem(origin, new Direction3D(axis), x), r);
            surface = cylinder;
            double V(Flat p) => new Vector3D(origin, chain.At(p, r)).Dot(axis);
            (double sLow, double eLow, double sTop, double eTop) = (V(piece.Start), V(piece.End), 0, V(piece.TopEnd));
            (low0, low1, high1) = (new(0, sLow), new(0, eLow), new(quarter, eTop));
            builder.UpdateEdge(lower, Along(forward ? sLow : eLow, forward ? eLow : sLow, first, last, 0, inU: false), surface, none, tolerance);
            Point3D from = Tool.Pnt(naturalFirst.Inner), to = Tool.Pnt(naturalLast.Inner);
            double length = from.DistanceTo(to);
            Edge top = NewEdge(builder, new LineCurve3D(from, new Direction3D(new Vector3D(from, to))), naturalFirst.Inner, 0, naturalLast.Inner, length);
            builder.UpdateEdge(top, Along(forward ? sTop : eTop, forward ? eTop : sTop, 0, length, quarter, inU: false), surface, none, tolerance);
            inner = top;
            foreach ((RoundJoint joint, double low, double high) in new[] { (start, sLow, sTop), (end, eLow, eTop) })
            {
                double reach = low - high;
                Curve2D on = Math.Abs(reach) <= 1e-12 * r ? new LineCurve2D(new Point2D(0, high), new Direction2D(1, 0))
                    : OneSpan(t => new Point2D(t, high + reach * Math.Cos(t)), 0, quarter, 12);
                builder.UpdateEdge(joint.Section, on, surface, none, Tolerance);
            }
        }
        else if (!piece.Tight)
        {
            // A torus about the arc's axis, turning from whichever end it runs up from
            Circle3D circle = new EdgeCurveAdaptor(piece.Edge).Circle();
            double major = piece.Radius - piece.Turn * r, sweep = Math.Abs(piece.Sweep);
            Flat Way(double angle) => Flat.At(angle);
            Vector3D Space(Flat f) => new Vector3D(chain.Frame.X) * f.X + new Vector3D(chain.Frame.Y) * f.Y;
            bool rising = piece.Turn > 0 == !chain.Concave ? true : false; // about the axis toward the face, up over a convex chain
            Flat zero = Way(rising ? piece.From : piece.From + piece.Sweep);
            surface = new ToroidalSurface(new CoordinateSystem(chain.At(piece.Centre, r), new Direction3D(up), new Direction3D(Space(zero))), major, r);
            (double us, double ue) = rising ? (0.0, sweep) : (sweep, 0.0);
            double onWall = piece.Turn > 0 ? 0 : Math.PI, climb = piece.Turn > 0 ? 1 : -1;
            (low0, low1, high1) = (new(us, onWall), new(ue, onWall), new(ue, quarter));
            builder.UpdateEdge(lower, Along(forward ? us : ue, forward ? ue : us, first, last, onWall, inU: true), surface, none, tolerance);
            Edge top = NewEdge(builder, new CircleCurve3D(new Circle3D(circle.Frame, major)), naturalFirst.Inner, first, naturalLast.Inner, last);
            builder.Range(top, first, last);
            builder.UpdateEdge(top, Along(forward ? us : ue, forward ? ue : us, first, last, quarter, inU: true), surface, none, tolerance);
            inner = top;
            Curve2D Up(double at) => new LineCurve2D(new Point2D(at, onWall), new Direction2D(0, climb));
            if (start == end)
            {
                // A whole circle's seam: run up at one end of the turn and down at the other, the first of its curves for the way up
                bool upAtEnd = (ue - us) * (quarter - onWall) > 0;
                builder.UpdateEdge(start.Section, Up(upAtEnd ? ue : us), Up(upAtEnd ? us : ue), surface, none, Tolerance);
            }
            else
            {
                builder.UpdateEdge(start.Section, Up(us), surface, none, Tolerance);
                builder.UpdateEdge(end.Section, Up(ue), surface, none, Tolerance);
            }
        }
        else
        {
            surface = Fanned(chain, piece);
            (low0, low1, high1) = (new(0, 0), new(1, 0), new(1, 1));
            double sweep = piece.Sweep, across = sweep > 2 * Math.PI / 3 ? 22 : sweep > quarter + 1e-9 ? 18 : 14;
            builder.UpdateEdge(lower, OneSpan(t => new Point2D(OnArc(forward ? t - first : last - t, sweep), 0), first, last, (int)across), surface, none, tolerance);
            foreach ((RoundJoint joint, double at) in new[] { (start, 0.0), (end, 1.0) })
            {
                builder.UpdateEdge(joint.Section, OneSpan(t => new Point2D(at, OnArc(t, quarter)), 0, quarter, 14), surface, none, Tolerance);
            }
            var apex = new Edge();
            builder.MakeEdge(ref apex);
            builder.Add(apex, start.Inner.Oriented(Orientation.Forward));
            builder.Add(apex, start.Inner.Oriented(Orientation.Reversed));
            builder.UpdateEdge(apex, new LineCurve2D(new Point2D(0, 1), new Direction2D(1, 0)), surface, none, Tolerance);
            builder.Range(apex, 0, 1);
            builder.Degenerated(apex, true);
            pole = apex;
        }
        surgery.Replace(chain.Face, piece.Edge, inner);

        // Round it: the wall's contact, up at the end, the face's contact back, and down at the start; anticlockwise in the parameters
        var face = new Face();
        builder.MakeFace(ref face, surface, none, Tolerance);
        var wire = new Wire();
        builder.MakeWire(ref wire);
        bool left = (low1.X - low0.X) * (high1.Y - low1.Y) - (low1.Y - low0.Y) * (high1.X - low1.X) > 0;
        Edge[] ring =
        [
            lower.Oriented(way),
            end.Section.Oriented(Orientation.Forward),
            pole is { } point ? point.Oriented(Orientation.Reversed) : inner!.Value.Oriented(forward ? Orientation.Reversed : Orientation.Forward),
            start.Section.Oriented(Orientation.Reversed),
        ];
        foreach (Edge edge in left ? ring : ring.Reverse())
        {
            builder.Add(wire, left ? edge : (Edge)edge.Reversed());
        }
        wire.Closed(true);
        builder.Add(face, wire);
        builder.Continuity(lower, face, piece.Side, Continuity.G1);
        if (inner is { } contact)
        {
            builder.Continuity(contact, face, chain.Face, Continuity.G1);
        }
        bool isArc = piece.IsArc;
        double u = isArc ? (low0.X + low1.X) / 2 : quarter / 2, v = isArc ? (low1.Y + high1.Y) / 2 : (low0.Y + low1.Y) / 2;
        return new MadeRound(FacingOut(face, surface, u, v, chain.Frame), surface, piece, chain, inner);
    }

    /// <summary>The surface over a tight corner: the arc at the wall's contact shrunk about its point by the cosine of the angle up the
    /// section, exactly. U runs along the arc and V up the section, a rational quadratic each way: the arc's poles at the wall's contact, the
    /// same at the face's height, and the point.</summary>
    private static BSplineSurface Fanned(RoundChain chain, Piece piece)
    {
        double w = Math.Cos(piece.Sweep / 2);
        double[] along = [1, w, 1], up = [1, Math.Sqrt(0.5), 1];
        var poles = new Point3D[9];
        var weights = new double[9];
        for (int i = 0; i < 3; i++)
        {
            Flat at = piece.Centre + Flat.At(piece.From + i * piece.Sweep / 2) * (piece.Radius / along[i]);
            poles[i * 3] = chain.At(at, chain.Radius);
            poles[i * 3 + 1] = chain.At(at, 0);
            poles[i * 3 + 2] = chain.At(piece.Apex, 0);
            for (int j = 0; j < 3; j++)
            {
                weights[i * 3 + j] = along[i] * up[j];
            }
        }
        return new BSplineSurface(new Grid<Point3D>(poles, 3, 3), [0.0, 1.0], [0.0, 1.0], [3, 3], [3, 3], 2, 2, weights: new Grid<double>(weights, 3, 3));
    }

    // The parameter of a rational quadratic arc (end weights 1) at an angle turned along it
    private static double OnArc(double angle, double sweep)
    {
        double from = Math.Sin(angle / 2), to = Math.Sin((sweep - angle) / 2);
        return from / (from + to);
    }

    // A straight curve in the parameters along U or V, the other constant, over a range of the edge's own parameter as long as it is
    private static Curve2D Along(double from, double to, double first, double last, double other, bool inU)
    {
        int sign = Math.Sign(to - from);
        double origin = from - sign * first;
        return new LineCurve2D(inU ? new Point2D(origin, other) : new Point2D(other, origin), inU ? new Direction2D(sign, 0) : new Direction2D(0, sign));
    }

    /// <summary>A smooth function as one polynomial span through its values at the Chebyshev points, its ends included: what's asked here, a
    /// cosine over a quarter turn and an arc's angle against its rational parameter, to 1e-10 of its size or better.</summary>
    private static BSplineCurve2D OneSpan(Func<double, Point2D> of, double from, double to, int degree)
    {
        int n = degree + 1;
        var rows = new double[n, n + 2];
        for (int i = 0; i < n; i++)
        {
            double x = (1 - Math.Cos(Math.PI * i / degree)) / 2;
            Point2D value = of(from + (to - from) * x);
            double choose = 1;
            for (int j = 0; j < n; j++)
            {
                rows[i, j] = choose * Math.Pow(x, j) * Math.Pow(1 - x, degree - j);
                choose = choose * (degree - j) / (j + 1);
            }
            (rows[i, n], rows[i, n + 1]) = (value.X, value.Y);
        }
        for (int c = 0; c < n; c++)
        {
            int pivot = c;
            for (int i = c + 1; i < n; i++)
            {
                pivot = Math.Abs(rows[i, c]) > Math.Abs(rows[pivot, c]) ? i : pivot;
            }
            for (int j = 0; j < n + 2; j++)
            {
                (rows[c, j], rows[pivot, j]) = (rows[pivot, j], rows[c, j]);
            }
            for (int i = 0; i < n; i++)
            {
                if (i == c)
                {
                    continue;
                }
                double by = rows[i, c] / rows[c, c];
                for (int j = c; j < n + 2 && by != 0; j++)
                {
                    rows[i, j] -= by * rows[c, j];
                }
            }
        }
        var poles = new Point2D[n];
        for (int i = 0; i < n; i++)
        {
            poles[i] = new Point2D(rows[i, n] / rows[i, i], rows[i, n + 1] / rows[i, i]);
        }
        return new BSplineCurve2D(poles, [from, to], [n, n], degree);
    }
}
