// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Extrema;
using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Geometry;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

internal static partial class FilletLimits
{
    /// <summary>
    /// The warnings on a chamfer that runs on past an end of its edge, past every wall the edge ends at there (decision 87802): a
    /// corner of the chamfer's face, or of the patch filled in at that end, is behind them all, or for a concave edge in front of them all. Not where it goes on to the next side of what
    /// stands there, or to the face's own end beyond them, and ends at it (decision 87808). Looks only at ends at walls, which the builder noted, so other chamfers pay nothing.
    /// </summary>
    public static IEnumerable<Diagnostic> PastEdgeEnds(Shape shape, MakeChamfer chamfer)
    {
        Neighbours? neighbours = null;
        foreach (FilletBuilderBase.WalledEnd end in chamfer.InternalBuilder()._walledEnds)
        {
            Point3D at = Tool.Pnt(end.End);
            Point3D[] ends = [.. end.Edge.AllVertices().Select(static v => Tool.Pnt(v))];
            bool Here(Point3D p) => ends.All(e => p.DistanceTo(at) <= p.DistanceTo(e));
            (Point3D At, double By)[] past = [.. chamfer.Generated(end.Edge).Concat(chamfer.Generated(end.End)).SelectMany(static f => f.AllVertices()).Select(static v => Tool.Pnt(v))
                .Where(Here).Select(p => (p, end.Walls.Min(w => Behind(w, p) * (end.Convex ? 1 : -1)))).Where(static p => p.Item2 > PastWallBy)];
            double most = past.Select(static p => p.By).DefaultIfEmpty(0).Max();
            if (most > PastWallBy && !EndsAtNextSide(chamfer, neighbours ??= new Neighbours(shape), end, [.. past.Select(static p => p.At)], Here))
            {
                yield return Diagnostic.Warning(FilletDiagnostics.PastEdgeEnd,
                    $"The chamfer runs on past the end of its edge at {At(at)}, {most:G4} past the wall the edge ends at there: it should stop at "
                    + "that wall, which can't be done here yet.")
                    .WithShapes([end.Edge, .. end.Walls]);
            }
        }
    }

    /// <summary>
    /// The warnings on an end of a blended edge that was closed with a fitted patch which cuts into the part, or for an outside edge stands out of it
    /// (decision 87807). What fills an inside edge lies in front of both faces beside it, and what is cut from an outside one behind them, up to the last
    /// corner of its patch: so a corner on the wrong side of either, by more than its own tolerance and <see cref="PastWallBy"/>, is no end
    /// of that blend. A patch that lies on a face the edge ends at does no harm however far it reaches: it has no room between it and that face, so nothing is
    /// added or taken by it. Asks only at ends where one edge ends and a patch was made, so others pay a lookup. An edge already said to run on past its end
    /// (<paramref name="said"/>) isn't said again.
    /// </summary>
    public static IEnumerable<Diagnostic> CutIn(Shape shape, Edge[] chain, Func<Shape, IEnumerable<Shape>> generated, string what, ImmutableArray<Diagnostic> said)
    {
        Neighbours? neighbours = null;
        foreach (Edge edge in chain.Where(e => !Tool.Degenerated(e) && (said.IsDefault || !said.Any(d => d.Code == FilletDiagnostics.PastEdgeEnd && d.Shapes.Any(s => s.IsSame(e))))))
        {
            foreach (Kerf.Topology.Vertex end in edge.AllVertices())
            {
                Face[] patches = [.. generated(end).Where(static g => g.Type == ShapeKind.Face).Select(static g => ShapeCasts.Face(g))];
                if (patches.Length == 0 || chain.Any(e => !e.IsSame(edge) && e.AllVertices().Any(v => v.IsSame(end))))
                {
                    continue;
                }
                neighbours ??= new Neighbours(shape);
                int turn = Turn(neighbours, edge);
                if (turn == 0)
                {
                    continue;
                }
                double most = 0;
                Face into = default;
                foreach (Face side in neighbours.Faces(edge))
                {
                    FaceSurfaceAdaptor surface = SurfaceOf(side);
                    int behind = turn * (side.Orientation == Orientation.Reversed ? 1 : -1);
                    foreach (Face patch in patches)
                    {
                        double by = patch.AllVertices().Max(corner => behind * SideOf(surface, Tool.Pnt(corner)) - Tool.Tolerance(corner));
                        if (by > PastWallBy && by > most && !LiesOnAnEnd(patch, neighbours, end, edge))
                        {
                            (most, into) = (by, side);
                        }
                    }
                }
                if (most > 0)
                {
                    yield return Diagnostic.Warning(FilletDiagnostics.PastEdgeEnd,
                        $"The {what}'s end at {At(Tool.Pnt(end))} {(turn > 0 ? "cuts into the part" : "stands out of the part")} past the edge's end: the face that closes it there goes "
                        + $"{most:G4} {(turn > 0 ? "behind" : "out past")} a face beside the edge, so the shape is wrong at that end.")
                        .WithShapes([edge, into, .. patches]);
                }
            }
        }
    }

    // Whether a patch lies on one of the other faces at the edge's end, all over
    private static bool LiesOnAnEnd(Face patch, Neighbours neighbours, Kerf.Topology.Vertex end, Edge edge)
    {
        const int steps = 8;
        var surface = new FaceSurfaceAdaptor(patch, true);
        double u = surface.FirstUParameter(), v = surface.FirstVParameter(), du = (surface.LastUParameter() - u) / steps, dv = (surface.LastVParameter() - v) / steps;
        return neighbours.Faces(end).Where(f => !neighbours.Faces(edge).Any(s => s.IsSame(f))).Any(face =>
        {
            FaceSurfaceAdaptor ground = SurfaceOf(face);
            return Enumerable.Range(0, (steps + 1) * (steps + 1)).All(i => surface.Value(u + i / (steps + 1) * du, v + i % (steps + 1) * dv) is var at
                && Foot(ground, at, out _, out Point3D on, out _) && at.DistanceTo(on) <= 10 * Tolerance);
        });
    }

    /// <summary>
    /// What is said of a blend that went on past an end of its edge into the rest of that edge, which wasn't asked for (decision 95008): a notch breaks an
    /// edge in two, and one it is shallower than goes on behind it. An edge between the same two surfaces as one asked for that lost a point past that one's
    /// end is the rest of it, if it turns the same way: where two blocks meet at a corner,
    /// one's edge may go on as an inside edge of the other. The points another edge asked for reaches are that one's to take. A failure where a face of the
    /// rest is gone whole, else a warning.
    /// </summary>
    private static Diagnostic? TakesTheRest(Shape shape, Shape result, Made made, Neighbours neighbours, Asked blend)
    {
        const int samples = 16;
        var kept = new HashSet<Shape>(result.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        kept.UnionWith(blend.Reaches.Select(static r => (Shape)r.Edge));
        foreach (Edge edge in shape.AllEdges().Where(e => !kept.Contains(e) && !Tool.Degenerated(e)))
        {
            Cancellation.ThrowIfRequested();
            if (neighbours.Faces(edge) is not [var one, var other])
            {
                continue;
            }
            if (Turn(neighbours, edge) is var turn && turn == 0)
            {
                continue;
            }
            (Edge Edge, double Reach)[] same = [.. blend.Reaches.Where(r => !Tool.Degenerated(r.Edge) && Turn(neighbours, r.Edge) == turn && neighbours.Faces(r.Edge) is [var a, var b]
                && ((OneGround(neighbours, a, one) && OneGround(neighbours, b, other)) || (OneGround(neighbours, a, other) && OneGround(neighbours, b, one))))];
            if (same.Length == 0)
            {
                continue;
            }
            Tool.Range(edge, out double first, out double last);
            var curve = new EdgeCurveAdaptor(edge);
            double near = 10 * Tolerance + Tool.Tolerance(edge);
            for (int i = 1; i < samples; i++)
            {
                Point3D at = curve.Value(first + (last - first) * i / samples);
                if (!same.Any(r => PastItsEnd(r.Edge, at)) || blend.Reaches.Any(r => !same.Any(s => s.Edge.IsSame(r.Edge)) && Distance(at, r.Edge) <= r.Reach)
                    || made.State(new Spot(one, at, near)) is not (Containment.Out or Containment.In) || made.State(new Spot(other, at, near)) == Containment.On)
                {
                    continue;
                }
                string start = $"The {blend.What} with a {SizeName(blend)} of {blend.Largest:G6} on {Edges(blend.Edges)} goes on past the end of {(blend.Edges.Length == 1 ? "the edge" : "one")}";
                Face[] gone = [.. new[] { one, other }.Where(f => !same.Any(s => neighbours.Faces(s.Edge).Any(g => g.IsSame(f))) && !made.Left(f).Any())];
                return gone.Length > 0
                    ? Diagnostic.Error(FilletDiagnostics.ReachesFeature, $"{start}, and would take the whole of a face there, at {At(at)}. A smaller {SizeName(blend)} may keep clear of it.")
                        .WithShapes([.. blend.Edges.Select(static e => (Shape)e), gone[0]])
                    : Diagnostic.Warning(FilletDiagnostics.PastEdgeEnd, $"{start}, and {(turn < 0 ? "takes from" : "fills in")} the rest of that edge too, at {At(at)}, which wasn't asked for: "
                        + $"more is changed than along the edge's own length. A smaller {SizeName(blend)} may stop at its end.")
                        .WithShapes([.. blend.Edges.Select(static e => (Shape)e), edge]);
            }
        }
        return null;

        bool PastItsEnd(Edge asked, in Point3D at) => Nearest(asked, new EdgeCurveAdaptor(asked), at) is var nearest
            && asked.AllVertices() is { Length: 2 } ends && ends.Any(v => Tool.Pnt(v).DistanceTo(nearest) <= 10 * Tolerance + Tool.Tolerance(v));
    }

    // One face, or two on one surface, as a notch leaves of a face it goes right across
    private static bool OneGround(Neighbours neighbours, Face a, Face b) => a.IsSame(b)
        || (Tool.Surface(a, out _) is { } && Placed(a) is var x && Placed(b) is var y && ReferenceEquals(x.Surface, y.Surface) && x.At.Equals(y.At))
        || (neighbours.Normal(a) is { } n && neighbours.Normal(b) is { } m && n.AngleRadiansTo(m) <= 1e-9
            && Math.Abs(new Vector3D(Tool.Pnt(a.AllVertices()[0]), Tool.Pnt(b.AllVertices()[0])).Dot(new Vector3D(n))) <= 10 * Tolerance);

    /// <summary>
    /// Whether a point is of a notch in a circle at the end of an arc asked for (decision 95009), as of a keyway in a shaft's rim: the walls the arcs on its
    /// two sides end at look out at each other over it, and the point's face is one of those walls, one smooth from them, or the floor they stand on. Nothing
    /// there is past an end where both arcs were asked for, nor as far as the middle where one was: whether the other arc lost any of itself is asked by
    /// <see cref="TakesTheRest"/>. An arc's end that was closed by a patch is one the blend's own face doesn't come to, and its result may be wrong there: it's still said.
    /// </summary>
    private static bool InANotch(NotchEnds ends, Neighbours neighbours, Shape on, in Point3D at)
    {
        foreach (RimEnd end in ends.Asked)
        {
            // The next arc's end round from this one, which may be the same arc's other
            if (ends.Next(end) is not { } next)
            {
                continue;
            }
            // How far over the notch, from 0 at this end to 1 at the other. Its walls may lean back under the rim, so half as much again is let by at both
            var over = new Vector3D(end.At, next.At);
            double along = new Vector3D(end.At, at).Dot(over) / over.Dot(over);
            if (along < -0.5 || along > (ends.Blended.Contains(next.Edge) ? 1.5 : 0.5) || ends.Walls(end) is not { } one || ends.Walls(next) is not { } two)
            {
                continue;
            }
            // Walls that run into each other are the floor too, and what meets them stands on it
            if (one.Contains(on) || two.Contains(on) || (!one.Overlaps(two) && Meets(one) && Meets(two)))
            {
                return true;
            }
        }
        return false;

        // Whether walls stand on the point's face, or on another piece of it, as something in the notch may break its floor in two
        bool Meets(HashSet<Shape> walls)
        {
            Face floor = ShapeCasts.Face(on);
            return ends.Beside(walls).Any(f => OneGround(neighbours, f, floor));
        }
    }

    // The ends of the arcs, asked for and not, that InANotch looks at for each of many points: the same for them all, so found once
    private sealed class NotchEnds
    {
        private readonly ShapeHistory _history;
        private readonly Neighbours _neighbours;
        private readonly RimEnd[] _others;
        private readonly Dictionary<RimEnd, RimEnd?> _next = new(ReferenceEqualityComparer.Instance);
        private readonly Dictionary<RimEnd, HashSet<Shape>?> _walls = new(ReferenceEqualityComparer.Instance);
        private readonly Dictionary<HashSet<Shape>, Face[]> _beside = new(ReferenceEqualityComparer.Instance);

        public NotchEnds(Shape shape, ShapeHistory history, Neighbours neighbours, Wedge[] wedges)
        {
            _history = history;
            _neighbours = neighbours;
            Asked = [.. wedges.Where(static w => w.Turn < 0).SelectMany(static w => RimEnds(w.Edge))];
            Blended = new HashSet<Shape>(wedges.Select(static w => (Shape)w.Edge), ShapeHasher.Instance);
            _others = Asked.Length == 0 ? [] : [.. Asked, .. shape.AllEdges().Where(e => !Blended.Contains(e)).SelectMany(RimEnds)];
        }

        public RimEnd[] Asked { get; }

        public HashSet<Shape> Blended { get; }

        /// <summary>The next arc's end round from one; null where there is none apart from it, or either was closed by a patch.</summary>
        public RimEnd? Next(RimEnd end)
        {
            if (!_next.TryGetValue(end, out RimEnd? next))
            {
                next = _others.Where(o => end.Faces(o) && (o.Edge.IsSame(end.Edge) || SameGrounds(o.Edge, end.Edge))).MinBy(o => end.To(o.At));
                _next[end] = next = next is null || end.At.DistanceTo(next.At) <= 100 * Tolerance || Patched(end) || Patched(next) ? null : next;
            }
            return next;
        }

        /// <summary>The walls an arc ends at and what is smooth from them, if they all look out of its end; one that looks back at the arc is of something in its way.</summary>
        public HashSet<Shape>? Walls(RimEnd end)
        {
            if (!_walls.TryGetValue(end, out HashSet<Shape>? found))
            {
                Face[] walls = [.. _neighbours.Faces(end.Vertex).Where(f => !_neighbours.Faces(end.Edge).Any(s => s.IsSame(f)))];
                _walls[end] = found = walls.Length > 0 && walls.All(f => Foot(SurfaceOf(f), end.At, out _, out _, out Vector3D up) && Outward(f, up).Dot(end.Out) > Stop.Leaves)
                    ? new HashSet<Shape>(walls.SelectMany(f => SmoothFrom(_neighbours, f)), ShapeHasher.Instance) : null;
            }
            return found;
        }

        /// <summary>The faces that share an edge with some walls.</summary>
        public Face[] Beside(HashSet<Shape> walls)
        {
            if (!_beside.TryGetValue(walls, out Face[]? beside))
            {
                _beside[walls] = beside = [.. walls.SelectMany(w => _neighbours.Edges(ShapeCasts.Face(w))).SelectMany(e => _neighbours.Faces(e)).Where(f => !walls.Contains(f))];
            }
            return beside;
        }

        private bool Patched(RimEnd end) => _history.Generated(end.Vertex).Any(static g => g.Type == ShapeKind.Face);

        private bool SameGrounds(Edge a, Edge b) => _neighbours.Faces(a) is [var a0, var a1] && _neighbours.Faces(b) is [var b0, var b1]
            && ((OneGround(_neighbours, a0, b0) && OneGround(_neighbours, a1, b1)) || (OneGround(_neighbours, a0, b1) && OneGround(_neighbours, a1, b0)));

        private static IEnumerable<RimEnd> RimEnds(Edge edge)
        {
            if (Tool.Degenerated(edge) || edge.AllVertices().ToArray() is not [var a, var b] || a.IsSame(b) || new EdgeCurveAdaptor(edge) is var curve && curve.GetType() != CurveKind.Circle)
            {
                yield break;
            }
            Tool.Range(edge, out double first, out double last);
            foreach ((double t, int way) in new[] { (first, -1), (last, 1) })
            {
                curve.D1(t, out Point3D end, out Vector3D along);
                yield return new RimEnd(edge, (Tool.Pnt(a) - end).Magnitude <= (Tool.Pnt(b) - end).Magnitude ? a : b, curve.Circle(), end, way, way / along.Magnitude * along);
            }
        }
    }

    // An end of an arc: which way round its circle leads out of it, and the direction it does there
    private sealed record RimEnd(Edge Edge, Kerf.Topology.Vertex Vertex, Circle3D Circle, Point3D At, int Way, Vector3D Out)
    {
        private Vector3D Axis => new(Circle.Axis.Direction);

        // Whether another is of the same circle, and leads out the other way round
        public bool Faces(RimEnd other) => other.Way * Math.Sign(other.Axis.Dot(Axis)) == -Way && Math.Abs(other.Circle.Radius - Circle.Radius) <= Near
            && (other.Circle.Origin - Circle.Origin).Magnitude <= Near && other.Axis.Cross(Axis).Magnitude * Circle.Radius <= Near;

        // How far round from here, out of the arc, to a point
        public double To(in Point3D point)
        {
            double round = Way * (ElCLib.Parameter(Circle, point) - ElCLib.Parameter(Circle, At));
            round -= 2 * Math.PI * Math.Floor(round / (2 * Math.PI));
            return round * Circle.Radius <= Near || (2 * Math.PI - round) * Circle.Radius <= Near ? 0 : round;
        }

        private double Near => 10 * Tolerance + Tool.Tolerance(Edge);
    }

    // The feet, on a face beside an edge, of what stands at the edge's end: that of the wall there, and on round it from side to side while they turn the
    // other way from the edge
    private static List<(Edge Foot, Face Wall)> RoundFrom(Neighbours neighbours, Edge edge, Vertex end, Face floor)
    {
        var round = new List<(Edge Foot, Face Wall)>();
        int turned = -neighbours.Turn(edge);
        (Edge last, Vertex at) = (edge, end);
        while (turned != 0)
        {
            Edge[] next = [.. neighbours.Edges(floor).Where(e => !e.IsSame(last) && !Tool.Degenerated(e) && e.AllVertices().Any(v => v.IsSame(at)))];
            if (next.Length != 1 || neighbours.Turn(next[0]) != turned || round.Any(r => r.Foot.IsSame(next[0]))
                || neighbours.Faces(next[0]).Where(f => !f.IsSame(floor)).ToArray() is not [var wall])
            {
                break;
            }
            round.Add((next[0], wall));
            Vertex[] far = [.. next[0].AllVertices().Where(v => !v.IsSame(at))];
            if (far.Length != 1)
            {
                break;
            }
            (last, at) = (next[0], far[0]);
        }
        return round;
    }

    // The face's own end, beyond the feet of what stands at the edge's end, where they lead to it: as at a post that stands over the end of a slab. Steady where
    // the feet and then the face's end go further and further in from the edge, so that each line of a chamfer meets just one of them. Where the feet come back
    // towards the edge, what is behind them could be the chamfer's or not. Not where one runs beside the edge. For a straight edge of a plane
    private static (List<(Edge Foot, Face Wall)> Sides, bool Steady) FaceEndFrom(Neighbours neighbours, Edge edge, Vertex end, Face floor, List<(Edge Foot, Face Wall)> round)
    {
        const int places = 32;
        const double least = 1e-6;
        bool steady = true;
        var further = new List<(Edge Foot, Face Wall)>();
        var line = new EdgeCurveAdaptor(edge);
        if (round.Count == 0 || neighbours.Normal(floor) is null || line.GetType() != CurveKind.Line)
        {
            return (further, false);
        }
        Point3D from = Tool.Pnt(end);
        Vector3D along = new(line.Line().Direction);
        Vertex at = end;
        foreach ((Edge foot, _) in round)
        {
            if (Beyond(foot, true) is not { } far)
            {
                return (further, false);
            }
            at = far;
        }
        Edge last = round[^1].Foot;
        int turned = neighbours.Turn(edge);
        while (neighbours.Edges(floor).Where(e => !e.IsSame(last) && !Tool.Degenerated(e) && e.AllVertices().Any(v => v.IsSame(at))).ToArray() is [var next]
            && neighbours.Turn(next) == turned && !further.Any(r => r.Foot.IsSame(next)) && neighbours.Faces(next).Where(f => !f.IsSame(floor)).ToArray() is [var wall]
            && Beyond(next, false) is { } far)
        {
            further.Add((next, wall));
            (last, at) = (next, far);
        }
        return (further, steady);

        // The other end of an edge of the face, if it goes further in from the chamfered edge all the way there, or where that may be, comes back
        Vertex? Beyond(Edge foot, bool back)
        {
            Vertex[] others = [.. foot.AllVertices().Where(v => !v.IsSame(at))];
            var curve = new EdgeCurveAdaptor(foot);
            double first = curve.FirstParameter(), length = curve.LastParameter() - first;
            bool forward = curve.Value(first).DistanceTo(Tool.Pnt(at)) <= curve.Value(first + length).DistanceTo(Tool.Pnt(at));
            double before = double.NegativeInfinity;
            Point3D last = default;
            for (int i = 0; i <= places; i++)
            {
                Point3D here = curve.Value(first + (length * (forward ? i : places - i) / places));
                double depth = new Vector3D(from, here).Cross(along).Magnitude;
                if (i > 0 && depth - before <= least * here.DistanceTo(last))
                {
                    if (!back || depth - before >= -least * here.DistanceTo(last))
                    {
                        return null;
                    }
                    steady = false;
                }
                (before, last) = (depth, here);
            }
            return others.Length == 1 ? others[0] : default(Vertex?);
        }
    }

    // The faces at the ends of a straight edge between two planes that a blend reaching so far from it on each ends at one after another: on both planes the border goes
    // further and further in from the edge until it is out of the blend's reach, so that each line of the blend along the edge meets one of them only (87808). First is the one the edge itself ends at,
    // and Turn which way its foot bends (1 where it stands on the plane), 0 on a plane whose border goes off the other way
    private static IEnumerable<(Vertex End, Face Wall, bool First, int Turn)> EndingInTurn(Neighbours neighbours, Edge edge, Func<Face, double> reaching)
    {
        const int places = 32;
        const double least = 1e-6;
        var line = new EdgeCurveAdaptor(edge);
        Face[] beside = [.. neighbours.Faces(edge)];
        if (beside.Length != 2 || line.GetType() != CurveKind.Line || beside.Any(f => neighbours.Normal(f) is null))
        {
            return [];
        }
        Vector3D along = new(line.Line().Direction);
        var found = new List<(Vertex End, Face Wall, bool First, int Turn)>();
        foreach (Vertex end in edge.AllVertices())
        {
            // On one of the two the border may go off the other way, as up the side of a post that stands on the other and is flush with this one: there what stands on the
            // other ends every line. Not on both
            (List<(Face Wall, int Turn)> Walls, bool Into)[] ways = [.. beside.Select(f => From(f, end)).OfType<(List<(Face, int)>, bool)>()];
            if (ways.Length == 2 && ways.Any(static w => w.Into))
            {
                found.AddRange(ways.SelectMany(way => way.Walls.Select((w, i) => (end, w.Wall, i == 0, way.Into ? w.Turn : 0))));
            }
        }
        return found;

        // Those along one plane's border from an end of the edge, and whether it goes into the face, on the edge's side of it; null if it isn't out of reach before it comes
        // back or runs beside the edge
        (List<(Face Wall, int Turn)> Walls, bool Into)? From(Face floor, Vertex end)
        {
            double reach = reaching(floor);
            Vector3D inward = new Vector3D(neighbours.Normal(floor)!.Value).Cross(neighbours.Oriented(floor, edge).Orientation == Orientation.Reversed ? along.Reversed() : along);
            var walls = new List<(Face Wall, int Turn)>();
            var passed = new HashSet<Shape>(ShapeHasher.Instance) { edge };
            Point3D from = Tool.Pnt(end);
            (Edge last, Vertex at, double before) = (edge, end, 0);
            while (neighbours.Edges(floor).Where(e => !e.IsSame(last) && !Tool.Degenerated(e) && e.AllVertices().Any(v => v.IsSame(at))).ToArray() is [var next]
                && passed.Add(next) && neighbours.Faces(next).Where(f => !f.IsSame(floor)).ToArray() is [var wall])
            {
                walls.Add((wall, neighbours.Turn(next)));
                var curve = new EdgeCurveAdaptor(next);
                double first = curve.FirstParameter(), length = curve.LastParameter() - first;
                bool forward = curve.Value(first).DistanceTo(Tool.Pnt(at)) <= curve.Value(first + length).DistanceTo(Tool.Pnt(at));
                Point3D previous = curve.Value(forward ? first : first + length);
                for (int i = 1; i <= places; i++)
                {
                    Point3D here = curve.Value(first + (length * (forward ? i : places - i) / places));
                    double into = new Vector3D(from, here).Dot(inward), depth = Math.Abs(into);
                    if (depth - before <= least * here.DistanceTo(previous))
                    {
                        return null;
                    }
                    if (depth >= reach - Tolerance)
                    {
                        return (walls, into > 0);
                    }
                    (before, previous) = (depth, here);
                }
                Vertex[] others = [.. next.AllVertices().Where(v => !v.IsSame(at))];
                if (others.Length != 1)
                {
                    return null;
                }
                (last, at) = (next, others[0]);
            }
            return null;
        }
    }

    // Whether a chamfer with corners past the wall its edge ends at ends there at the next sides of what the wall belongs to, a wall narrower than the
    // chamfer is wide, or at the face's own end beyond them: its contact runs over the face the wall stands on all the way, not under what stands there, and
    // every corner is on one of those. For a straight edge: at an arc's end the chamfer can run on through what stands there with its corners on those planes too
    private static bool EndsAtNextSide(MakeChamfer chamfer, Neighbours neighbours, FilletBuilderBase.WalledEnd end, Point3D[] past, Func<Point3D, bool> here)
    {
        const int even = 32, closing = 12;
        if (new EdgeCurveAdaptor(end.Edge).GetType() != CurveKind.Line)
        {
            return false;
        }
        foreach (Face floor in neighbours.Faces(end.Edge))
        {
            List<(Edge Foot, Face Wall)> round = RoundFrom(neighbours, end.Edge, end.End, floor);
            if (round.Count == 0 || !end.Walls.Any(w => w.IsSame(round[0].Wall)))
            {
                continue;
            }
            (Edge Foot, Face Wall)[] later = [.. round.Skip(1), .. FaceEndFrom(neighbours, end.Edge, end.End, floor, round) is (var own, true) ? own : []];
            if (!past.All(p => later.Any(r => Math.Abs(Behind(r.Wall, p)) <= PastWallBy && ComesTo(floor, r.Foot, p))))
            {
                continue;
            }
            var left = new HashSet<Shape>(chamfer.Modified(floor).Append(floor).SelectMany(static f => f.AllEdges()).Select(static e => (Shape)e), ShapeHasher.Instance);
            Edge[] contacts = [.. chamfer.Generated(end.Edge).SelectMany(static f => f.AllEdges()).Where(e => left.Contains(e) && !Tool.Degenerated(e))];
            if (contacts.Length > 0 && contacts.SelectMany(static e => Places(e)).Where(here).All(p => Inside(floor, p, Tolerance)))
            {
                return true;
            }
        }
        return false;

        // Whether a corner on the floor is as far in from the edge as the foot of a later side begins. Nearer than that the sides before it end the chamfer, and a corner in its
        // plane carried on is past them
        bool ComesTo(Face floor, Edge foot, in Point3D corner)
        {
            if (neighbours.Normal(floor) is not { } up || Math.Abs(new Vector3D(Tool.Pnt(end.End), corner).Dot(new Vector3D(up))) > PastWallBy)
            {
                return true;
            }
            Vector3D along = new(new EdgeCurveAdaptor(end.Edge).Line().Direction);
            Point3D from = Tool.Pnt(end.End);
            double depth = new Vector3D(from, corner).Cross(along).Magnitude;
            return foot.AllVertices().Any(v => new Vector3D(from, Tool.Pnt(v)).Cross(along).Magnitude <= depth + PastWallBy);
        }

        // Evenly along an edge, and closer and closer to its ends: a contact that comes out from under a side is off the face just before it
        static IEnumerable<Point3D> Places(Edge edge)
        {
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), length = curve.LastParameter() - first;
            return Enumerable.Range(1, even - 1).Select(static k => (double)k / even)
                .Concat(Enumerable.Range(1, closing).Select(static k => Math.Pow(2, -k))).Concat(Enumerable.Range(1, closing).Select(static k => 1 - Math.Pow(2, -k)))
                .Select(t => curve.Value(first + (length * t)));
        }
    }

    // Whether a chamfer's contact, given by how far beyond it a point is, ends at the wall its edge ends at (0), at a later side of what stands there (its
    // number), or at the face's own end beyond them (numbered on), or passes them all (null), by how much (Short). Where nothing there has a foot on the face, -1.
    // A wall square to the edge ends it where it might or might not go on behind what stands there
    private static (int? Side, double Short) SideReached(Neighbours neighbours, Edge edge, Vertex end, Face floor, Func<Point3D, double> beyond, double tolerance, bool square)
    {
        double furthest = double.NegativeInfinity;
        const int places = 32;
        List<(Edge Foot, Face Wall)> round = RoundFrom(neighbours, edge, end, floor);
        for (int k = 0; k < round.Count; k++)
        {
            furthest = Math.Max(furthest, Furthest(round[k].Foot));
            if (furthest >= -tolerance)
            {
                return (k, 0);
            }
        }
        if (round.Count == 0)
        {
            return (-1, 0);
        }
        (List<(Edge Foot, Face Wall)> sides, bool steady) = FaceEndFrom(neighbours, edge, end, floor, round);
        int own = steady || !square ? sides.FindIndex(r => Furthest(r.Foot) >= -tolerance) : -1;
        return own >= 0 ? (round.Count + own, 0) : (null, -furthest);

        double Furthest(Edge foot)
        {
            var curve = new EdgeCurveAdaptor(foot);
            double first = curve.FirstParameter(), length = curve.LastParameter() - first;
            return Enumerable.Range(0, places + 1).Max(i => beyond(curve.Value(first + (length * i / places))));
        }
    }

    // A corner on the wall is as near it as the chamfer's own tolerance; past it by less isn't said
    private const double PastWallBy = 1e-4;

    // How far behind a face's surface, whole, a point is; negative in front of it, and where the surface has no nearest point to it
    private static double Behind(Face face, in Point3D point)
    {
        var surface = new FaceSurfaceAdaptor();
        surface.Initialize(ShapeCasts.Face(face.Oriented(Orientation.Forward)), false);
        var nearest = new ExtPS(point, surface, 1e-9, 1e-9, ExtFlag.ExtFlag_MIN);
        int index = nearest.NearestIndex();
        if (index == 0)
        {
            return double.NegativeInfinity;
        }
        nearest.Point(index).Parameter(out double u, out double v);
        surface.D1(u, v, out Point3D foot, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return new Vector3D(point, foot).Dot(normal) / normal.Magnitude * (face.Orientation == Orientation.Reversed ? -1 : 1);
    }
}
