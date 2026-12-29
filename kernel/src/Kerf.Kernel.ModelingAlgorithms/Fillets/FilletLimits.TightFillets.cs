// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// Fillets past tight corners (decision 95201; docs/fillet-corners.md): a chain of lines and arcs round a planar face, its walls square to
/// it, rounded by more than the radius of one of its corners. The corner is used up: the rounds of the walls beside it are carried on until
/// they meet, and over the arc the wall's contact shrinks to the point where they do. Only reached with
/// <see cref="TightCorners.Collapse"/>, and only where a corner is tight: ChFi3d does the rest, as before. This file reads the shape; the
/// other (FilletLimits.TightFilletsFaces.cs) builds the faces.
/// </summary>
internal static partial class FilletLimits
{
    // The cosine of the angle within which a wall is square to the face, and an end square to its edge
    private const double SquareRound = 1e-9;

    /// <summary>A corner of a chain of rounds, or an end of it: the vertex on the face, and what meets there.</summary>
    private sealed class RoundJoint(Vertex top)
    {
        public Vertex Top { get; } = top;

        /// <summary>The upright edge from the vertex between two walls, or at an end between the wall and the end's face; none where one
        /// wall goes on across the vertex.</summary>
        public Edge? Down { get; set; }

        /// <summary>At an end of the chain, the flat face it ends on, and the edge that face has with the rounded one.</summary>
        public Face? EndFace { get; set; }

        public Edge? Across { get; set; }

        /// <summary>At an end, whether its face has the corner the round takes the place of (it loses it), or gets what the round adds.</summary>
        public bool EndLoses { get; set; }

        /// <summary>The contact on the wall, seen from above, and on the face.</summary>
        public Flat Wall { get; set; }

        public Flat Contact { get; set; }

        // Made: the vertices of the two contacts, and the section of the round between them
        public Vertex Low { get; set; }

        public Vertex Inner { get; set; }

        public Edge Section { get; set; }
    }

    /// <summary>A chain of rounds of one radius about a face: its edges in order with the face on the left, and its joints, one before
    /// each piece and at an end one after the last.</summary>
    private sealed record RoundChain(Face Face, FacePlane Frame, bool Concave, double Radius, bool Closed, Piece[] Pieces, RoundJoint[] Joints)
    {
        /// <summary>From the rounded face to the side its walls are on: into the material under a convex edge, out of it over a concave one.</summary>
        public Vector3D Along => new Vector3D(Frame.Up) * (Concave ? 1 : -1);

        public Point3D At(Flat p, double height) => Frame.Lift(p, Concave ? -height : height);

        public double Height(in Point3D p) => Concave ? -Frame.Depth(p) : Frame.Depth(p);

        public RoundJoint Start(int i) => Joints[i];

        public RoundJoint End(int i) => Joints[(i + 1) % Joints.Length];
    }

    /// <summary>A fillet the default refuses at a convex arc (<paramref name="bent"/>), with its tight corners collapsed, or refused saying
    /// what isn't built.</summary>
    internal static EngineOutcome CollapseTightFillets(Shape shape, EdgeFillet[] specs, MakeFillet fillet, Diagnostic bent)
    {
        if (Collapsed(shape, specs, fillet, out string why) is { } built)
        {
            return built;
        }
        Diagnostic refused = bent with { Message = $"{bent.Message} TightCorners.Collapse doesn't build it here: {why}." };
        return new EngineOutcome(false, static () => default, Failure: refused, MoreFailures: [refused]);
    }

    /// <summary>A refusal at a convex arc (<paramref name="bent"/>), saying that <see cref="TightCorners.Collapse"/> may build it, where the
    /// walls, the corners and the room for the rounds are what it needs. Nothing is built to say so: a search for the largest radius asks
    /// often.</summary>
    internal static Diagnostic SayingCollapse(Diagnostic bent, Shape shape, EdgeFillet[] specs, MakeFillet fillet)
    {
        try
        {
            return Chains(shape, specs, fillet, out _, out _, out _) is null ? bent
                : bent with { Message = $"{bent.Message} With TightCorners set to Collapse in the fillet's options it may be built: the corner is used up, and the rounds beside it are carried on until they meet." };
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return bent;
        }
    }

    /// <summary>Whether concave edges rounded after the convex ones (decision 88712) would take a round on along an edge nobody asked for: the first
    /// step's rounds have edges of their own, and one can go on smoothly from an edge asked for, as the end of a round on a riser does from its foot (decision 95203).</summary>
    /// <param name="later">The shape with the convex edges rounded.</param>
    /// <param name="specs">The concave edges on it.</param>
    /// <param name="asked">The contours of all the edges, on the shape as it was.</param>
    /// <param name="options">How.</param>
    internal static bool RunsOn(Shape later, EdgeFillet[] specs, MakeFillet asked, FilletOptions options)
    {
        var next = new MakeFillet(later, options.SurfaceForm);
        FilletTolerances t = options.Tolerances;
        next.SetParams(t.Angular.Radians, t.EdgeChain, t.Parametric, t.Approximation3D, t.Approximation2D, t.Deflection);
        next.SetContinuity(options.InternalContinuity, options.AngularTolerance.Radians);
        foreach (EdgeFillet spec in specs)
        {
            next.Add(spec.Radius, spec.Edge);
        }
        Edge[] before = Of(asked);
        return Of(next).Any(e => !before.Any(b => b.IsSame(e) || LiesAlong(e, b)));

        static Edge[] Of(MakeFillet fillet) => [.. Enumerable.Range(1, fillet.ContourCount).SelectMany(c => Enumerable.Range(1, fillet.NbEdges(c)).Select(j => fillet.Edge(c, j)))];
    }

    // The chains to round, where the shape is what the collapse is for; null, saying why
    private static List<RoundChain>? Chains(Shape shape, EdgeFillet[] specs, MakeFillet fillet, out Solid solid, out Neighbours neighbours, out string? why)
    {
        (solid, neighbours) = (default, null!);
        if (specs.Any(static s => s.Varies))
        {
            why = "a radius varies";
            return null;
        }
        // The rounds' faces go in the place of the one solid's own
        if (shape.AllSolids() is not [Solid one] || shape.AllFaces().Length != one.AllFaces().Length)
        {
            why = "the shape isn't one solid";
            return null;
        }
        (solid, neighbours) = (one, new Neighbours(shape));
        return ReadRounds(neighbours, specs, fillet, out why);
    }

    private static EngineOutcome? Collapsed(Shape shape, EdgeFillet[] specs, MakeFillet fillet, out string why)
    {
        try
        {
            if (Chains(shape, specs, fillet, out Solid solid, out Neighbours neighbours, out string? unread) is not { } chains)
            {
                why = unread!;
                return null;
            }
            if (Rounded(shape, solid, neighbours, chains, out string? unmade) is { } built)
            {
                why = "";
                return built;
            }
            why = unmade!;
            return null;
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            why = "its faces couldn't be made";
            return null;
        }
    }

    // Every chain of the contours, each on the planar face its arcs bend in
    private static List<RoundChain>? ReadRounds(Neighbours neighbours, EdgeFillet[] specs, MakeFillet fillet, out string? why)
    {
        why = null;
        var picked = new HashSet<Shape>(ShapeHasher.Instance);
        var contours = new List<(Edge[] Edges, double Radius, List<Face> On)>();
        for (int ic = 1; ic <= fillet.ContourCount; ic++)
        {
            double[] radii = [.. specs.Where(s => fillet.Contour(s.Edge) == ic).Select(static s => s.Radius).Distinct()];
            if (radii.Length != 1)
            {
                why = "the radii differ along one chain of tangent edges";
                return null;
            }
            Edge[] edges = [.. Enumerable.Range(1, fillet.NbEdges(ic)).Select(j => fillet.Edge(ic, j))];
            picked.UnionWith(edges.Select(static e => (Shape)e));
            List<Face> on = [.. neighbours.Faces(edges[0]).Where(f => neighbours.Normal(f) is not null && edges.All(e => neighbours.Faces(e).Any(g => g.IsSame(f))))];
            if (on.Count == 0)
            {
                why = "a chain of its edges isn't round one planar face";
                return null;
            }
            contours.Add((edges, radii[0], on));
        }

        // An arc's planar face is the only one it has. A line between two planes goes with the one where most of the lines asked for that meet
        // it can go too, as round a sharp boss's top; else with a face that has a chain already
        var faces = new HashSet<Shape>(contours.Where(static c => c.On.Count == 1).Select(static c => (Shape)c.On[0]), ShapeHasher.Instance);
        var chains = new List<RoundChain>();
        var byFace = new Dictionary<Shape, List<(Edge[] Edges, double Radius)>>(ShapeHasher.Instance);
        foreach ((Edge[] edges, double radius, List<Face> on) in contours)
        {
            Face face = on.Count == 1 ? on[0]
                : on.OrderByDescending(f => contours.Count(c => !ReferenceEquals(c.Edges, edges) && c.On.Any(g => g.IsSame(f)) && Touch(c.Edges, edges))).ThenByDescending(f => faces.Contains(f)).First();
            faces.Add(face);
            (byFace.TryGetValue(face, out var own) ? own : byFace[face] = []).Add((edges, radius));
        }
        foreach ((Shape key, List<(Edge[] Edges, double Radius)> own) in byFace)
        {
            var face = ShapeCasts.Face(key);
            var radii = new Dictionary<Shape, double>(ShapeHasher.Instance);
            foreach ((Edge[] edges, double radius) in own)
            {
                foreach (Edge edge in edges)
                {
                    radii[edge] = radius;
                }
            }
            if (!ReadFace(neighbours, face, radii, picked, chains, out why))
            {
                return null;
            }
        }
        return chains;

        static bool Touch(Edge[] one, Edge[] other) => one.Any(e => e.AllVertices().Any(v => other.Any(o => o.AllVertices().Any(w => w.IsSame(v)))));
    }

    // The chains on one face: each run of its wires' edges that are asked for
    private static bool ReadFace(Neighbours neighbours, Face face, Dictionary<Shape, double> radii, HashSet<Shape> picked, List<RoundChain> chains, out string? why)
    {
        why = null;
        Direction3D up = neighbours.Normal(face)!.Value;
        Plane3D plane = new FaceSurfaceAdaptor(face).Plane();
        Direction3D x = plane.CoordinateSystem.XDirection;
        var frame = new FacePlane(plane.Origin, x, up.Cross(x), up);
        int read = 0;
        foreach (Wire wire in face.AllWires())
        {
            Edge[] own = [.. wire.AllEdges().Select(e => neighbours.Oriented(face, e))];
            if (!own.Any(e => radii.ContainsKey(e)))
            {
                continue;
            }
            // In order, each edge starting at the vertex where the last ended
            var from = new Dictionary<Shape, Edge>(ShapeHasher.Instance);
            foreach (Edge edge in own)
            {
                if (!from.TryAdd(Exploration.FirstVertex(edge, true), edge))
                {
                    why = "the outline touches itself at a vertex";
                    return false;
                }
            }
            var ring = new List<Edge> { own[0] };
            while (ring.Count < own.Length && from.TryGetValue(Exploration.LastVertex(ring[^1], true), out Edge next) && !next.IsSame(own[0]))
            {
                ring.Add(next);
            }
            if (ring.Count != own.Length || !Exploration.LastVertex(ring[^1], true).IsSame(Exploration.FirstVertex(ring[0], true)))
            {
                why = "the outline's edges don't run end to end";
                return false;
            }
            int n = ring.Count;
            int first = ring.FindIndex(e => !radii.ContainsKey(e));
            if (first < 0)
            {
                if (ReadChain(neighbours, face, frame, ring, true, default, default, radii, picked, out why) is not { } round)
                {
                    return false;
                }
                chains.Add(round);
                read += n;
                continue;
            }
            for (int k = 1; k <= n; k++)
            {
                if (!radii.ContainsKey(ring[(first + k) % n]))
                {
                    continue;
                }
                var run = new List<Edge>();
                Edge before = ring[(first + k - 1) % n];
                for (; k <= n && radii.ContainsKey(ring[(first + k) % n]); k++)
                {
                    run.Add(ring[(first + k) % n]);
                }
                if (ReadChain(neighbours, face, frame, run, false, before, ring[(first + k) % n], radii, picked, out why) is not { } chain)
                {
                    return false;
                }
                chains.Add(chain);
                read += run.Count;
            }
        }
        if (read != radii.Count)
        {
            why = "an edge isn't once round its face";
            return false;
        }
        return true;
    }

    private static RoundChain? ReadChain(Neighbours neighbours, Face face, FacePlane frame, List<Edge> edges, bool closed, Edge before, Edge after,
                                         Dictionary<Shape, double> radii, HashSet<Shape> picked, out string? why)
    {
        int n = edges.Count;
        double radius = radii[edges[0]];
        if (edges.Any(e => radii[e] != radius))
        {
            why = "the radii differ between edges that meet";
            return null;
        }
        var pieces = new Piece[n];
        bool? sense = null;
        for (int i = 0; i < n; i++)
        {
            if (ReadUpright(neighbours, face, frame, edges[i], out bool concave, out why) is not { } piece)
            {
                return null;
            }
            if (sense is { } other && other != concave)
            {
                why = "convex and concave edges meet";
                return null;
            }
            sense = concave;
            pieces[i] = piece;
        }
        var chain = new RoundChain(face, frame, sense!.Value, radius, closed, pieces, new RoundJoint[closed ? n : n + 1]);
        double near = edges.Max(static e => Tool.Tolerance(e)) + Tolerance;

        // A corner whose arc can't be stepped in: by the shape's tolerance, as the band the default takes for the limit
        foreach (Piece piece in pieces)
        {
            piece.Tight = piece.IsConvex && piece.Radius <= radius + TightTolerance(piece.Edge, face);
        }
        for (int i = 0; i < chain.Joints.Length; i++)
        {
            bool isEnd = !closed && (i == 0 || i == n);
            RoundJoint? joint = isEnd
                ? ReadEnd(neighbours, chain, i == 0 ? pieces[0] : pieces[n - 1], i == 0 ? before : after, i == 0, picked, near, out why)
                : ReadCorner(neighbours, chain, pieces[(i + n - 1) % n], pieces[i % n], picked, near, out why);
            if (joint is null)
            {
                return null;
            }
            chain.Joints[i] = joint;
        }
        return Contacts(chain, near, out why) ? chain : null;
    }

    // An edge between the face and a wall square to it: a plane along a line, or a cylinder along an arc
    private static Piece? ReadUpright(Neighbours neighbours, Face face, in FacePlane frame, Edge edge, out bool concave, out string? why)
    {
        why = null;
        concave = false;
        Face[] others = [.. neighbours.Faces(edge).Where(f => !f.IsSame(face))];
        if (others.Length != 1)
        {
            why = "an edge isn't between two faces";
            return null;
        }
        Face wall = others[0];
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        bool reversed = neighbours.Oriented(face, edge).Orientation == Orientation.Reversed;
        Point3D start = curve.Value(reversed ? last : first), end = curve.Value(reversed ? first : last);
        var surface = new FaceSurfaceAdaptor(wall);
        Piece piece;
        Flat inward;
        Vector3D outward;
        switch (curve.GetType())
        {
            case CurveKind.Line:
            {
                if (surface.GetType() != SurfaceKind.Plane || neighbours.Normal(wall) is not { } normal)
                {
                    why = "a wall along a straight edge isn't held as a plane";
                    return null;
                }
                if (Math.Abs(normal.Dot(frame.Up)) > SquareRound)
                {
                    why = "a wall isn't square to the face";
                    return null;
                }
                piece = new Piece(edge, wall, frame.Flatten(start), frame.Flatten(end), false, default, 0, 0, 0);
                inward = piece.Direction.Left;
                outward = new Vector3D(normal);
                break;
            }
            case CurveKind.Circle:
            {
                Circle3D circle = curve.Circle();
                if (surface.GetType() != SurfaceKind.Cylinder)
                {
                    why = "a wall along an arc isn't held as a cylinder square to the face";
                    return null;
                }
                Cylinder3D cylinder = surface.Cylinder();
                Flat centre = frame.Flatten(circle.Origin);
                if (new Vector3D(cylinder.Axis.Direction).Cross(new Vector3D(frame.Up)).Magnitude > SquareRound
                    || new Vector3D(circle.Axis.Direction).Cross(new Vector3D(frame.Up)).Magnitude > SquareRound
                    || Math.Abs(cylinder.Radius - circle.Radius) > TightTolerance(edge, face) || (frame.Flatten(cylinder.Axis.Origin) - centre).Length > TightTolerance(edge, face))
                {
                    why = "a wall along an arc isn't held as a cylinder square to the face";
                    return null;
                }
                double middle = (first + last) / 2;
                curve.D1(middle, out Point3D at, out Vector3D tangent);
                if (reversed)
                {
                    tangent *= -1;
                }
                Flat along = new(tangent.Dot(new Vector3D(frame.X)), tangent.Dot(new Vector3D(frame.Y)));
                int turn = (frame.Flatten(at) - centre).Cross(along) > 0 ? 1 : -1;
                Flat from = frame.Flatten(start) - centre;
                piece = new Piece(edge, wall, frame.Flatten(start), frame.Flatten(end), true, centre, circle.Radius, Math.Atan2(from.Y, from.X), turn * (last - first));
                inward = (frame.Flatten(at) - centre) * (-turn / circle.Radius);
                outward = OutwardAt(wall, edge, middle);
                break;
            }
            default:
                why = "an edge isn't a line or a circular arc";
                return null;
        }
        double facing = outward.Dot(new Vector3D(frame.X) * inward.X + new Vector3D(frame.Y) * inward.Y);
        if (!(Math.Abs(facing) > 0.5 * outward.Magnitude))
        {
            why = "a wall isn't square to the face";
            return null;
        }
        concave = facing > 0;
        return piece;
    }

    // An edge leaving a vertex straight along a direction, and how far; null where it isn't
    private static double? Straight(Edge edge, Vertex from, in Vector3D direction)
    {
        var line = new EdgeCurveAdaptor(edge);
        if (Tool.Degenerated(edge) || line.GetType() != CurveKind.Line)
        {
            return null;
        }
        Exploration.Vertices(edge, out Vertex one, out Vertex two);
        if (one.IsSame(two))
        {
            return null;
        }
        bool forward = one.IsSame(from);
        Vector3D along = new Vector3D(line.Line().Direction) * (forward ? 1 : -1);
        return along.Cross(direction).Magnitude <= SquareRound && along.Dot(direction) > 0 ? line.LastParameter() - line.FirstParameter() : null;
    }

    private static bool IsSharp(Piece before, Piece after) =>
        Math.Abs(before.EndTangent.Cross(after.StartTangent)) > TangentJoint || before.EndTangent.Dot(after.StartTangent) < 0;

    // Where two edges of a chain meet
    private static RoundJoint? ReadCorner(Neighbours neighbours, RoundChain chain, Piece before, Piece after, HashSet<Shape> picked, double near, out string? why)
    {
        why = null;
        Vertex top = Exploration.FirstVertex(neighbours.Oriented(chain.Face, after.Edge), true);
        var joint = new RoundJoint(top) { Wall = after.Start };
        double turned = before.EndTangent.Cross(after.StartTangent);
        bool sharp = IsSharp(before, after);
        if (sharp && (before.IsArc || after.IsArc))
        {
            why = "an arc isn't tangent to the edge beside it";
            return null;
        }
        if (sharp && turned < 0)
        {
            why = "two of the edges meet at a sharp re-entrant corner";
            return null;
        }
        Edge[] others = [.. neighbours.Edges(top).Where(e => !e.IsSame(before.Edge) && !e.IsSame(after.Edge))];
        if (others.Length == 0 && before.Side.IsSame(after.Side) && !sharp)
        {
            return joint;
        }
        if (others.Length != 1 || picked.Contains(others[0]))
        {
            why = others.Any(e => picked.Contains(e)) ? "another of the edges asked for meets the chain at a corner" : "more than one edge meets the chain at a corner";
            return null;
        }
        joint.Down = others[0];
        IReadOnlyList<Face> beside = neighbours.Faces(others[0]);
        if (Straight(others[0], top, chain.Along) is not { } depth || beside.Count != (before.Side.IsSame(after.Side) ? 1 : 2) || !beside.Any(f => f.IsSame(before.Side)) || !beside.Any(f => f.IsSame(after.Side)))
        {
            why = "the edge between two walls isn't straight and square to the face";
            return null;
        }
        if (depth <= chain.Radius + near)
        {
            why = $"the walls are {depth:G6} high, no more than the radius";
            return null;
        }
        return joint;
    }

    // Where a chain stops: square on a flat face, which has an edge on the rounded face and one down the wall
    private static RoundJoint? ReadEnd(Neighbours neighbours, RoundChain chain, Piece piece, Edge next, bool atStart, HashSet<Shape> picked, double near, out string? why)
    {
        why = null;
        Edge oriented = neighbours.Oriented(chain.Face, piece.Edge);
        Vertex top = atStart ? Exploration.FirstVertex(oriented, true) : Exploration.LastVertex(oriented, true);
        Flat inward = atStart ? piece.InwardAtStart : piece.InwardAtEnd, tangent = atStart ? piece.StartTangent * -1 : piece.EndTangent;
        var joint = new RoundJoint(top) { Wall = atStart ? piece.Start : piece.End, Across = next };
        joint.Contact = joint.Wall + inward * chain.Radius;
        if (piece.Tight)
        {
            why = "the chain ends at the tight corner, with no wall after it to carry on from";
            return null;
        }
        Edge[] others = [.. neighbours.Edges(top).Where(e => !e.IsSame(piece.Edge) && !e.IsSame(next))];
        Face[] faces = [.. neighbours.Faces(next).Where(f => !f.IsSame(chain.Face))];
        if (others.Length != 1 || faces.Length != 1 || neighbours.Faces(top).Count != 3 || neighbours.Normal(faces[0]) is not { } normal
            || !neighbours.Faces(others[0]).Any(f => f.IsSame(faces[0])) || !neighbours.Faces(others[0]).Any(f => f.IsSame(piece.Side)))
        {
            why = "the chain doesn't end on one flat face";
            return null;
        }
        if (picked.Contains(others[0]) || picked.Contains(next))
        {
            why = "another of the edges asked for meets the chain at its end";
            return null;
        }
        joint.Down = others[0];
        joint.EndFace = faces[0];
        Vector3D Space(Flat f) => new Vector3D(chain.Frame.X) * f.X + new Vector3D(chain.Frame.Y) * f.Y;
        double facing = normal.Dot(new Direction3D(Space(tangent)));
        if (1 - Math.Abs(facing) > SquareRound || new Vector3D(normal).Cross(Space(tangent)).Magnitude > SquareRound
            || Straight(next, top, Space(inward)) is not { } width)
        {
            why = "the chain doesn't end square on a flat face";
            return null;
        }
        joint.EndLoses = facing > 0 != chain.Concave;
        // At a step flush with the wall the end's face is on the other side of the rounded one, and grows past it by the round's end
        if ((Straight(others[0], top, chain.Along) ?? (joint.EndLoses || Straight(others[0], top, chain.Along * -1) is null ? (double?)null : double.PositiveInfinity)) is not { } depth)
        {
            why = "the chain doesn't end square on a flat face";
            return null;
        }
        if (width <= chain.Radius + near || depth <= chain.Radius + near)
        {
            why = "the face the chain ends on has no room for the round's end";
            return null;
        }
        return joint;
    }

    // The contact on the face: each line's inset from corner to corner, an arc's stepped in, or its corner's point
    private static bool Contacts(RoundChain chain, double near, out string? why)
    {
        why = null;
        Piece[] pieces = chain.Pieces;
        int n = pieces.Length;
        double radius = chain.Radius;
        for (int i = 0; i < n; i++)
        {
            if (!pieces[i].Tight || (chain.Closed || i > 0) && pieces[(i + n - 1) % n].Tight)
            {
                continue;
            }
            int last = i;
            while (pieces[(last + 1) % n].Tight && (chain.Closed || last + 1 < n))
            {
                last = (last + 1) % n;
                if ((pieces[last].Centre - pieces[i].Centre).Length > near || Math.Abs(pieces[last].Radius - pieces[i].Radius) > near)
                {
                    why = "two tight arcs of different circles are one after the other";
                    return false;
                }
            }
            Piece before = pieces[(i + n - 1) % n], after = pieces[(last + 1) % n];
            if (before.IsArc || after.IsArc)
            {
                why = "a tight corner is beside another arc, not between two straight walls";
                return false;
            }
            double turn = Math.Atan2(before.Direction.Cross(after.Direction), before.Direction.Dot(after.Direction));
            if (turn is <= 0 or > MostTurned || Meet(before, radius, after) is not { } apex)
            {
                why = "the walls beside a tight corner turn by more than 170 degrees, so their rounds don't meet, or only far off";
                return false;
            }
            for (int k = i; ; k = (k + 1) % n)
            {
                pieces[k].Apex = pieces[k].TopStart = pieces[k].TopEnd = apex;
                if (k == last)
                {
                    break;
                }
            }
        }
        if (!pieces.Any(static p => !p.Tight))
        {
            why = "a loop is a circle of no more than the radius, with no straight wall";
            return false;
        }
        for (int i = 0; i < n; i++)
        {
            Piece piece = pieces[i];
            if (piece.Tight)
            {
                continue;
            }
            if (piece.IsArc)
            {
                piece.TopStart = piece.Start + piece.InwardAtStart * radius;
                piece.TopEnd = piece.End + piece.InwardAtEnd * radius;
                continue;
            }
            Piece? before = chain.Closed || i > 0 ? pieces[(i + n - 1) % n] : null, after = chain.Closed || i < n - 1 ? pieces[(i + 1) % n] : null;
            piece.TopStart = before is { Tight: true } ? before.Apex : before is { IsArc: false } && IsSharp(before, piece) ? Meet(before, radius, piece)!.Value : Inset(piece, radius);
            piece.TopEnd = after is { Tight: true } ? after.Apex : after is { IsArc: false } && IsSharp(piece, after) ? Meet(piece, radius, after)!.Value : piece.End + piece.Direction.Left * radius;
            if ((piece.TopEnd - piece.TopStart).Dot(piece.Direction) <= near)
            {
                why = $"a straight edge {piece.Length:G6} long has no room for rounds of this radius between what is at its ends";
                return false;
            }
        }
        for (int i = 0; i < n; i++)
        {
            chain.Start(i).Contact = pieces[i].TopStart;
            chain.End(i).Contact = pieces[i].TopEnd;
        }
        return true;
    }

    // The most a corner may turn, in radians: walls 10° apart, whose rounds meet 11 radii off
    private const double MostTurned = 170 * Math.PI / 180;

    /// <summary>What the rounds change the volume by, taken from under a convex chain or added over a concave one: each section parallel to
    /// the face is a line's strip, an arc's sector, or for a tight corner the arc's fan about its point, shrunk by the cosine.</summary>
    private static double RoundVolume(RoundChain chain)
    {
        double r = chain.Radius, sum = 0;
        foreach (Piece piece in chain.Pieces)
        {
            double top = (piece.TopEnd - piece.TopStart).Length;
            sum += piece.Tight ? r / 3 * Fan(piece)
                : piece.IsArc ? Math.Abs(piece.Sweep) * ((piece.Radius - piece.Turn * r) * r * r * (1 - Math.PI / 4) + piece.Turn * r * r * r / 6)
                : top * r * r * (1 - Math.PI / 4) + (piece.Length - top) * r * r / 6;
        }
        return chain.Concave ? sum : -sum;
    }

    // The area between a tight arc and its point
    private static double Fan(Piece piece) =>
        ((piece.Centre - piece.Apex).Cross(Flat.At(piece.From + piece.Sweep) - Flat.At(piece.From)) * piece.Radius + piece.Radius * piece.Radius * piece.Sweep) / 2;

    /// <summary>What they change the area by: the face loses its band to the contact and the walls theirs to theirs, the faces at the ends
    /// lose the corner or get it, and the rounds are added.</summary>
    private static double RoundArea(RoundChain chain)
    {
        double r = chain.Radius, sum = 0;
        foreach (Piece piece in chain.Pieces)
        {
            double top = (piece.TopEnd - piece.TopStart).Length;
            sum -= r * piece.Length;
            if (piece.Tight)
            {
                Flat off = piece.Centre - piece.Apex;
                sum -= Fan(piece);
                sum += piece.Radius * Integrate(t =>
                {
                    double wide = off.Dot(Flat.At(t)) + piece.Radius;
                    return Integrate(s => Math.Sqrt(r * r + (wide * wide - r * r) * s * s), 0, 1);
                }, piece.From, piece.From + piece.Sweep);
            }
            else if (piece.IsArc)
            {
                double inner = piece.Radius - piece.Turn * r, sweep = Math.Abs(piece.Sweep);
                sum -= sweep * Math.Abs(piece.Radius * piece.Radius - inner * inner) / 2;
                sum += sweep * r * (inner * Math.PI / 2 + piece.Turn * r);
            }
            else
            {
                sum -= r * (piece.Length + top) / 2;
                sum += r * (top * Math.PI / 2 + piece.Length - top);
            }
        }
        foreach (RoundJoint joint in chain.Joints.Where(static j => j.EndFace is not null))
        {
            sum += (joint.EndLoses ? -1 : 1) * r * r * (1 - Math.PI / 4);
        }
        return sum;
    }

    /// <summary>Whether a point lies in what the rounds take or fill, its boundary counted in: between the walls, the face and the
    /// rounds.</summary>
    private static bool InRounds(RoundChain chain, Point3D p, double near) => chain.Pieces.Any(piece => InRound(chain, piece, p, near));

    private static bool InRound(RoundChain chain, Piece piece, in Point3D p, double near)
    {
        double height = chain.Height(p), r = chain.Radius;
        if (height < -near || height > r + near)
        {
            return false;
        }
        // The section's scale at that height, 0 at the face and 1 at the wall's contact
        double rise = Math.Clamp((r - height) / r, 0, 1), least = Math.Sqrt(Math.Max(0, 1 - rise * rise));
        Flat q = chain.Frame.Flatten(p);
        if (piece.Tight)
        {
            // Out from the point: how far the arc is that way
            Flat to = q - piece.Apex;
            double length = to.Length;
            if (length <= near)
            {
                if (least * r <= near)
                {
                    return true;
                }
                return false;
            }
            Flat way = to * (1 / length), off = piece.Apex - piece.Centre;
            double half = way.Dot(off), root = half * half - (off.Dot(off) - piece.Radius * piece.Radius);
            if (root < 0)
            {
                return false;
            }
            double reach = -half + Math.Sqrt(root);
            Flat on = off + way * reach;
            if (Within(piece, on, near) && length <= reach + near && length >= least * reach - near)
            {
                return true;
            }
            return false;
        }
        double scale; // How far from the contact on the face to the wall
        if (piece.IsArc)
        {
            Flat off = q - piece.Centre;
            scale = piece.Turn * (off.Length - (piece.Radius - piece.Turn * r)) / r;
            if (!Within(piece, off, near))
            {
                return false;
            }
        }
        else
        {
            scale = 1 - (q - piece.Start).Dot(piece.Direction.Left) / r;
            Flat from = Flat.Mix(piece.TopStart, piece.Start, scale), to = Flat.Mix(piece.TopEnd, piece.End, scale);
            if ((q - from).Dot(piece.Direction) < -near || (q - to).Dot(piece.Direction) > near)
            {
                return false;
            }
        }
        if (scale >= least - near / r && scale <= 1 + near / r)
        {
            return true;
        }
        return false;

        // Whether an arc's stretch has the direction of a point from its centre
        static bool Within(Piece arc, Flat off, double near)
        {
            double middle = arc.From + arc.Sweep / 2;
            return Math.Abs(Math.IEEERemainder(Math.Atan2(off.Y, off.X) - middle, 2 * Math.PI)) <= Math.Abs(arc.Sweep) / 2 + near / Math.Max(off.Length, near);
        }
    }
}
