// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Takes the lid off an opening the engine left shut (decision 3740). A thick solid's rim is the opening's face rebuilt
/// from two boundaries: the opening's own and the one the offset's faces trace on its surface. Where one lies inside the
/// other they make one face with a hole, the rim. Beside a concave edge of the opening the offset runs past the opening's
/// edge and the two cross, and OCCT's loops (which never cut the opening's own edges) give two whole faces instead, back to
/// back, or one face of two crossing loops: the solid passes every check of its form, and the opening is shut by a lid of no
/// thickness.
/// </summary>
/// <remarks>
/// The rim is what only one of the two covers, whichever way each part faces, and what both cover is the lid. So the two,
/// with the faces that meet them, are split by each other (a general fuse) and the parts they share are left out. A result
/// that isn't of closed shells isn't taken, and the offset is refused; so is one whose opening came out covered whole though
/// the wall can't reach across it (<see cref="StillOpen"/>).
/// </remarks>
internal static class OffsetLids
{
    /// <summary>
    /// <paramref name="made"/> as it is where no opening has a lid; with its lids taken off; or a failure where they can't be.
    /// </summary>
    internal static EngineOutcome Open(EngineOutcome made, Shape input, IReadOnlyList<Face> openings, double distance, JoinKind join, string what)
    {
        if (!made.IsDone || made.History is not { } history || openings.Count == 0)
        {
            return made;
        }
        Shape solid = made.Shape();
        var faces = new List<Face>();
        for (var exp = new Explorer(solid, ShapeKind.Face); exp.More(); exp.Next())
        {
            faces.Add((Face)exp.Current());
        }
        // The opening's face again, whole, and the faces of the loops the offset traced on its surface: a lid is one of each
        var kept = new HashSet<Shape>(ShapeComparer.Same);
        var traced = new HashSet<Shape>(ShapeComparer.Same);
        var straightening = new History();
        var done = new HashSet<Shape>(ShapeComparer.Same);
        var covered = new List<(Face Opening, Shape[] By)>();
        var suspect = new List<Face>();
        foreach (Face opening in openings)
        {
            // Openings on one surface are taken together, or each would take the other's face for a trace of the offset
            Face[] together = [opening, .. openings.Where(o => !o.IsSame(opening) && LiesOn(o, opening))];
            if (!done.Add(opening))
            {
                continue;
            }
            done.UnionWith(together.Select(static o => (Shape)o));
            // Moved inwards the opening's own face is the solid's outside and the trace the void's, looking back at it; moved
            // outwards it is the other way about
            Orientation back = opening.Orientation == Orientation.Reversed ? Orientation.Forward : Orientation.Reversed;
            Edge[] edges = [.. together.SelectMany(static o => o.AllEdges())];
            bool Own(Edge edge) => edges.Any(e => Same(e, edge));
            var again = new List<(Face From, Face Face)>();
            var traces = new List<(Face From, Face Face)>();
            // A kept face on the same surface is itself again in the solid, no trace of the offset
            Face[] beside = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)) && LiesOn(f, opening))];
            foreach (Face face in faces.Where(f => LiesOn(f, opening)))
            {
                if (Array.Exists(beside, b => Again(face, b)))
                {
                    continue;
                }
                if (OffItsSurface(face, distance, edges))
                {
                    // A face too tight for the wall is the better reason, where there is one
                    return OffsetLimits.Remains(input, distance, solid, OffsetOperations.Images(ShapeHistory.FromEngine(history)), what) is { } tight
                        ? new EngineOutcome(false, static () => default, Failure: tight)
                        : Unreached(what, opening);
                }
                List<List<Edge>> loops = Loops(face);
                List<Edge>[] own = [.. loops.Where(l => l.All(Own))], others = [.. loops.Where(l => !l.Any(Own))];
                if (own.Length + others.Length != loops.Count)
                {
                    continue;
                }
                bool turned = LooksBack((Face)((Shape)face).Oriented(opening.Orientation), opening);
                (Orientation ownSide, Orientation traceSide) = turned != distance > 0 ? (back, opening.Orientation) : (opening.Orientation, back);
                Face[] ownFaces = [.. Apart(face, own, ownSide)], traceFaces = [.. Apart(face, others, traceSide)];
                // One face of both is the rim, as it should be, whichever lies round the other, but where they cross
                if (own.Length > 0 && others.Length > 0 && !own.Any(o => others.Any(t => Cross(face, o, t) || Cross(face, t, o))))
                {
                    continue;
                }
                again.AddRange(ownFaces.Select(f => (face, f)));
                traces.AddRange(traceFaces.Select(f => (face, f)));
            }
            traces.RemoveAll(t => !again.Any(a => Overlap(a.Face, t.Face)));
            foreach (Face one in together)
            {
                (Face From, Face Face)[] covers = [.. again.Where(a => Again(a.Face, one))];
                if (covers.Length == 0)
                {
                    continue;
                }
                if (traces.Exists(t => Array.Exists(covers, c => Overlap(c.Face, t.Face))))
                {
                    covered.Add((one, [.. covers.Select(static c => (Shape)c.Face)]));
                }
                else if (StillOpen(input, openings, one, distance, join))
                {
                    return CoveredWhole(what, one);
                }
            }
            again.RemoveAll(a => !traces.Any(t => Overlap(a.Face, t.Face)));
            if (again.Count > 0)
            {
                suspect.AddRange(together);
            }
            foreach (IGrouping<Shape, (Face From, Face Face)> of in again.Concat(traces).GroupBy(static x => (Shape)x.From, ShapeComparer.Same))
            {
                faces.RemoveAll(f => f.IsSame(of.Key));
                foreach ((_, Face right) in of)
                {
                    straightening.AddModified(of.Key, right);
                    faces.Add(right);
                }
            }
            kept.UnionWith(again.Select(static a => (Shape)a.Face));
            traced.UnionWith(traces.Select(static t => (Shape)t.Face));
        }
        if (traced.Count == 0)
        {
            return made;
        }
        // An opening all within the walls' reach is rightly covered, however it was made, so nothing is wrong with the solid as it is.
        // One with a rim and no lid says nothing against it, though it is out of their reach, as an open one is
        EngineOutcome Unopened() => suspect.Exists(o => StillOpen(input, openings, o, distance, join)) ? Shut(what, openings) : made;

        // Only a lid is a reason to touch the other faces, so the solid made is given back as it is where there turns out to be none
        for (int i = 0; i < faces.Count; i++)
        {
            if (!kept.Contains(faces[i]) && !traced.Contains(faces[i]) && Straightened(faces[i]) is { } right)
            {
                straightening.AddModified(faces[i], right);
                faces[i] = right;
            }
        }

        // A face turned inside out is wrong with or without the lids, and moved by twice its radius it all but lies on itself, where
        // splitting it took minutes (decision 75007)
        if (OffsetLimits.TurnedOver(input, openings, distance, solid, what) is { } turnedOver)
        {
            return new EngineOutcome(false, static () => default, Failure: turnedOver);
        }

        Shape[] first = Around(faces, kept, traced, null), second = Around(faces, traced, kept, first);
        Result<ShapeWithHistory<Shape>> splitting = BooleanOperations.Partition([Compound.Create(first), Compound.Create(second)], new BooleanOptions { CheckResult = false });
        if (!splitting.TryGetValue(out ShapeWithHistory<Shape>? split))
        {
            return Unopened();
        }
        Shape[] Parts(Shape face) => split.History.Modified(face) is { Count: > 0 } parts ? [.. parts] : [face];
        var ofKept = new HashSet<Shape>(kept.SelectMany(Parts), ShapeComparer.Same);
        var lid = new HashSet<Shape>(traced.SelectMany(Parts).Where(ofKept.Contains), ShapeComparer.Same);
        // A trace can look as if it covers an opening's face and only touch it: the opening is then as shut as with no trace at all
        foreach ((Face opening, Shape[] by) in covered)
        {
            if (!by.SelectMany(Parts).Any(lid.Contains) && StillOpen(input, openings, opening, distance, join))
            {
                return CoveredWhole(what, opening);
            }
        }
        if (lid.Count == 0)
        {
            return made;
        }

        var argument = new HashSet<Shape>([.. first, .. second], ShapeComparer.Same);
        var glue = new Quilt();
        foreach (Face face in faces)
        {
            if (!argument.Contains(face))
            {
                glue.Add(face);
                continue;
            }
            foreach (Shape part in Parts(face))
            {
                if (!lid.Contains(part))
                {
                    glue.Add(LooksBack((Face)part, face) ? part.Reversed() : part);
                }
            }
        }
        Solid opened = new();
        var builder = new BrepBuilder();
        builder.MakeSolid(ref opened);
        int shells = 0;
        for (var exp = new Explorer(glue.InternalShells(), ShapeKind.Shell); exp.More(); exp.Next())
        {
            Shape shell = exp.Current();
            if (!Tool.IsClosed(shell))
            {
                return Unopened();
            }
            shell.Closed(true);
            builder.Add(opened, shell);
            shells++;
        }
        if (shells == 0)
        {
            return Unopened();
        }
        opened.Closed(true);
        // The shells come out as their first faces run: the solid is the way round that holds something
        if (!((Shape)opened).IntegrateVolume(Measured).TryGetValue(out double volume))
        {
            return Unopened();
        }
        if (volume < 0)
        {
            opened.Reverse();
        }
        var dropped = new History();
        foreach (Shape part in lid)
        {
            dropped.Remove(part);
        }
        ShapeHistory whole = ShapeHistory.Compose(ShapeHistory.FromEngine(history), ShapeHistory.FromEngine(straightening), split.History,
                                                  ShapeHistory.FromEngine(dropped));
        Shape result = opened;
        // Decision 75004: the engine's own solid wasn't closed here, so a wall that runs on over the opening would first be valid now
        if (OffsetOpenings.Covered(result, input, openings, distance, join, what) is { } runsOn)
        {
            return new EngineOutcome(false, static () => default, Failure: runsOn);
        }
        return made with { Shape = () => result, History = whole.ToEngine() };
    }

    /// <summary>The error if a wall made some other way than by <see cref="Open"/>, by a repair of a solid that wasn't valid, has an
    /// opening shut that must be open, or null: every point of it out of the walls' reach lies on a face.</summary>
    internal static Diagnostic? Check(Shape made, Shape input, IReadOnlyCollection<Face> openings, double distance, JoinKind join, string what)
    {
        Face[] open = [.. openings], faces = [.. made.AllFaces()];
        foreach (Face opening in open)
        {
            Face[] on = [.. faces.Where(f => LiesOn(f, opening))];
            double tolerance = 2 * (Tolerances.Linear + Tool.Tolerance(opening));
            bool any = false, shut = true;
            foreach (Point3D p in on.Length == 0 ? [] : OutOfReach(input, open, opening, distance, join))
            {
                any = true;
                if (!Array.Exists(on, f => f.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? near) && near.Value <= tolerance))
                {
                    shut = false;
                    break;
                }
            }
            if (any && shut)
            {
                return CoveredWhole(what, opening).Failure;
            }
        }
        return null;
    }

    /// <summary>Whether every point of the openings out of the walls' reach, on a coarse grid, is open: stricter than <see cref="Check"/>,
    /// which asks only that not all of them are covered, for a wall whose shape is known.</summary>
    internal static bool Clear(Shape made, Shape input, IReadOnlyList<Face> openings, double distance, JoinKind join)
    {
        foreach (Face opening in openings)
        {
            Face[] on = [.. made.AllFaces().Where(f => LiesOn(f, opening))];
            double tolerance = 2 * (Tolerances.Linear + Tool.Tolerance(opening));
            if (on.Length > 0 && OutOfReach(input, openings, opening, distance, join, 9).Any(p => Array.Exists(on, f => f.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? near) && near.Value <= tolerance)))
            {
                return false;
            }
        }
        return true;
    }

    private static EngineOutcome CoveredWhole(string what, Face opening) =>
        Failed($"{what} couldn't be built: an opening came out covered whole, though part of it is out of reach of the wall of every face kept, so the shell would be shut.", opening);

    private static EngineOutcome Unreached(string what, Face opening) =>
        Failed($"{what} couldn't be built: the offset never reaches an opening, as where the opening's edge is rounded and runs on smoothly into the face beside it, so the opening came out shut.", opening);

    // Where the faces beside an opening run on smoothly from it (a box's top, its edges rounded), their offsets run beneath it
    // at the wall's depth and never meet its surface. The engine then closes the offset by a face given the opening's surface and
    // bounded by edges that lie the wall's thickness away from it, their tolerances grown to hide it: a void shut in, behind an
    // opening shut too. The solid's integrated volume is that of the open shell, as the face is integrated on its surface; its
    // mesh's isn't.
    // A part read from a file can have the opening's edges off its surface honestly, by as much as their tolerance, and the
    // offset's edges beside them too. So the opening's own edges, on the same curve and not only within the tolerances, which are
    // grown there, are passed over, and what the others may be off grows with the opening's looseness, but never to more than half
    // the wall, as the edges that shut a void in are off by all of it
    private static bool OffItsSurface(Face face, double distance, Edge[] given)
    {
        double wall = Math.Abs(distance), most = Math.Max(wall / 10, Math.Min(wall / 2, 2 * given.Max(static e => Tool.Tolerance(e))));
        FaceSurfaceAdaptor surface = new(face, false);
        foreach (Edge edge in face.AllEdges())
        {
            if (Middle(edge, face) is { } at && Tool.Curve(edge, out double first, out double last) is { } curve
                && curve.Value((first + last) / 2).DistanceTo(surface.Value(at.X, at.Y)) > most && !Array.Exists(given, g => Same(g, edge, Tolerances.Linear)))
            {
                return true;
            }
        }
        return false;
    }

    // Whether a face of the solid is a face of the part again, its holes open or filled. The part's outer loop must be there: a face
    // bounded by a hole's loop alone closes the hole's mouth, where the walls fill the hole
    private static bool Again(Face face, Face of)
    {
        Edge[] all = [.. of.AllEdges()], own = [.. face.AllEdges()];
        return own.All(e => Array.Exists(all, a => Same(a, e))) && BrepTools.OuterWire(of).AllEdges().All(e => Array.Exists(own, o => Same(o, e)));
    }

    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // Whether an opening that came out covered whole, with no trace of the offset on it, has a point the wall of no kept face
    // reaches, so must be open. An opening too narrow to stay open is rightly covered. A kept face's wall reaches its thickness
    // from the face itself; a face that meets the opening is run on to it, so its whole surface counts (at an obtuse angle the
    // rim is wider than the wall is thick); and a mitred wall runs on past its face as far as the mitre of the sharpest edge
    // that meets the face, there too by the surface. A round that runs on smoothly from the opening isn't run on past it, and its
    // surface, a whole cylinder, would seem to reach right across an opening
    private static bool StillOpen(Shape input, IReadOnlyList<Face> openings, Face opening, double distance, JoinKind join) =>
        OutOfReach(input, openings, opening, distance, join).Any();

    private static IEnumerable<Point3D> OutOfReach(Shape input, IReadOnlyList<Face> openings, Face opening, double distance, JoinKind join, int steps = 24)
    {
        double wall = Math.Abs(distance) * 1.001 + Tool.Tolerance(opening);
        Face[] kept = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))];
        double[] mitres = join == JoinKind.Arc ? [.. kept.Select(static _ => 1.0)] : Mitres(kept);
        var corners = new HashSet<Shape>(opening.AllVertices().Select(static v => (Shape)v), ShapeComparer.Same);
        HashSet<Shape> rounds = OffsetPlugs.Rounds(input, opening, distance);
        var walls = kept.Select((f, i) => (Face: f, Surface: Tool.Surface(f)!, Reach: wall * mitres[i], Meets: f.AllVertices().Any(v => corners.Contains(v)) && !LiesOn(f, opening) && !rounds.Contains(f))).ToArray();
        bool Reaches((Face Face, Surface Surface, double Reach, bool Meets) of, Point3D p) =>
            !(of.Surface.TryProjectNearest(p, out var on) && on.Point.DistanceTo(p) > wall)
            && (of.Meets || !(of.Face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? away) && away.Value > of.Reach));

        FaceSurfaceAdaptor own = new(opening, false);
        var within = new FClass2d(opening, Tolerances.Linear);
        BrepTools.UVBounds(opening, out double u0, out double u1, out double v0, out double v1);
        for (int i = 0; i < steps; i++)
        {
            for (int j = 0; j < steps; j++)
            {
                var at = new Point2D(u0 + (i + 0.5) * (u1 - u0) / steps, v0 + (j + 0.5) * (v1 - v0) / steps);
                if (within.Perform(at) == Containment.In && own.Value(at.X, at.Y) is var p && !Array.Exists(walls, w => Reaches(w, p)))
                {
                    yield return p;
                }
            }
        }
    }

    // How many times its thickness each face's mitred wall can reach from it: 1/cos of half the angle between two faces' normals at
    // the sharpest edge between them that meets the face, squared, as a corner of three faces reaches further than their edges
    internal static double[] Mitres(Face[] kept)
    {
        var sharpest = new Dictionary<Shape, double>(ShapeComparer.Same);
        var beside = new Dictionary<Shape, Vector3D>(ShapeComparer.Same);
        foreach (Face face in kept)
        {
            FaceSurfaceAdaptor surface = new(face, false);
            foreach (Edge edge in face.AllEdges())
            {
                if (Middle(edge, face) is not { } at)
                {
                    continue;
                }
                surface.D1(at.X, at.Y, out _, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                if (!(normal.Magnitude > 1e-12))
                {
                    continue;
                }
                normal = normal / (face.Orientation == Orientation.Reversed ? -normal.Magnitude : normal.Magnitude);
                if (!beside.TryGetValue(edge, out Vector3D other))
                {
                    beside.Add(edge, normal);
                    continue;
                }
                foreach (Vertex end in edge.AllVertices())
                {
                    sharpest[end] = Math.Min(sharpest.GetValueOrDefault(end, 1), (1 + normal.Dot(other)) / 2);
                }
            }
        }
        return Array.ConvertAll(kept, f => f.AllVertices().Select(v => sharpest.GetValueOrDefault(v, 1)).DefaultIfEmpty(1).Min() is > 0 and var least ? 1 / least : double.PositiveInfinity);
    }

    // The faces given and those that meet them at an edge or a corner, but for the others' and those taken already
    private static Shape[] Around(List<Face> faces, HashSet<Shape> core, HashSet<Shape> others, Shape[]? taken)
    {
        var corners = new HashSet<Shape>(core.SelectMany(static f => f.AllVertices()).Select(static v => (Shape)v), ShapeComparer.Same);
        var skip = new HashSet<Shape>(taken ?? [], ShapeComparer.Same);
        return [.. faces.Select(static f => (Shape)f).Where(f => core.Contains(f)
            || !others.Contains(f) && !skip.Contains(f) && f.AllVertices().Any(v => corners.Contains(v)))];
    }

    // The face with every edge running on from the one before it round its loops; null where they do, or can't be told to. OCCT
    // runs the offset's trace on an opening as if the opening's edge beside it were convex (BRepOffset_MakeOffset::Intersection3D:
    // "it is necessary to calculate Inside taking account of the concavity or convexity of edges between the cap and the
    // part", which it then doesn't), so beside a concave edge the trace runs against the rest of its loop, in the opening's
    // face and in the offset's alike. The largest loop goes round the face with the face on its left, the others the other way
    private static Face? Straightened(Face face)
    {
        List<List<Edge>> loops = Loops(face);
        if (!loops.Any(static l => Against(l) is not null))
        {
            return null;
        }
        return Rebuilt(face, loops, face.Orientation, true);
    }

    // The faces of a surface's loops: one for each that lies in no larger one, with those in it as its holes
    private static List<Face> Apart(Face face, IEnumerable<List<Edge>> loops, Orientation side)
    {
        var groups = new List<List<List<Edge>>>();
        foreach (List<Edge> loop in loops.OrderByDescending(l => Math.Abs(Area(face, l, Against(l) ?? new bool[l.Count]))))
        {
            if (groups.Find(g => !Sides(face, g[0], loop).Out) is { } within)
            {
                within.Add(loop);
            }
            else
            {
                groups.Add([loop]);
            }
        }
        return groups.ConvertAll(g => Rebuilt(face, g, side, false));
    }

    private static bool Cross(Face face, List<Edge> round, List<Edge> loop) => Sides(face, round, loop) is (true, true);

    // Whether a loop has points inside what another goes round, and points outside it
    private static (bool In, bool Out) Sides(Face face, List<Edge> round, List<Edge> loop)
    {
        const int steps = 16;
        var within = new FClass2d(Rebuilt(face, [round], Orientation.Forward, false), Tolerances.Linear);
        bool inside = false, outside = false;
        foreach (Edge edge in loop)
        {
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is { } curve)
            {
                for (int k = 0; k <= steps; k++)
                {
                    Containment at = within.Perform(curve.Value(first + (last - first) * k / steps));
                    inside |= at == Containment.In;
                    outside |= at == Containment.Out;
                }
            }
        }
        return (inside, outside);
    }

    private static List<List<Edge>> Loops(Face face)
    {
        var loops = new List<List<Edge>>();
        for (var wires = new Iterator(((Shape)face).Oriented(Orientation.Forward)); wires.More(); wires.Next())
        {
            var edges = new List<Edge>();
            for (var it = new Iterator(wires.Value()); it.More(); it.Next())
            {
                if (it.Value().Type == ShapeKind.Edge)
                {
                    edges.Add((Edge)it.Value());
                }
            }
            loops.Add(edges);
        }
        return loops;
    }

    private static Face Rebuilt(Face face, List<List<Edge>> loops, Orientation side, bool onlyAgainst)
    {
        var turned = new bool[loops.Count][];
        var areas = new double[loops.Count];
        int largest = 0;
        for (int i = 0; i < loops.Count; i++)
        {
            turned[i] = Against(loops[i]) ?? new bool[loops[i].Count];
            areas[i] = Area(face, loops[i], turned[i]);
            largest = Math.Abs(areas[i]) > Math.Abs(areas[largest]) ? i : largest;
        }
        Shape made = ((Shape)face).Oriented(Orientation.Forward).EmptyCopied();
        var builder = new BrepBuilder();
        for (int i = 0; i < loops.Count; i++)
        {
            bool over = (Against(loops[i]) is not null || !onlyAgainst) && (i == largest ? areas[i] < 0 : areas[i] > 0);
            Wire loop = new();
            builder.MakeWire(ref loop);
            for (int j = 0; j < loops[i].Count; j++)
            {
                builder.Add(loop, turned[i][j] != over ? ((Shape)loops[i][j]).Reversed() : loops[i][j]);
            }
            loop.Closed(true);
            builder.Add(made, loop);
        }
        return (Face)made.Oriented(side);
    }

    // The area a loop goes round in the face's parameters, positive where it lies to the loop's left
    private static double Area(Face face, List<Edge> loop, bool[] turned)
    {
        const int steps = 16;
        double twice = 0;
        for (int i = 0; i < loop.Count; i++)
        {
            if (Tool.CurveOnSurface(loop[i], face, out double first, out double last) is not { } curve)
            {
                continue;
            }
            bool backwards = loop[i].Orientation == Orientation.Reversed != turned[i];
            Point2D from = curve.Value(first);
            for (int k = 1; k <= steps; k++)
            {
                Point2D to = curve.Value(first + (last - first) * k / steps);
                twice += (backwards ? -1 : 1) * (from.X * to.Y - to.X * from.Y);
                from = to;
            }
        }
        return twice / 2;
    }

    // Which edges of a loop run against the most of it; null where none does, or the edges don't make one plain loop
    private static bool[]? Against(List<Edge> edges)
    {
        var ends = new (Shape From, Shape To)[edges.Count];
        for (int i = 0; i < edges.Count; i++)
        {
            Exploration.Vertices(edges[i], out Vertex from, out Vertex to, true);
            if (from.IsDefault || to.IsDefault || from.IsSame(to))
            {
                return null;
            }
            ends[i] = (from, to);
        }
        var against = new bool[edges.Count];
        var seen = new bool[edges.Count];
        int at = 0, turned = 0;
        Shape head = ends.Length == 0 ? default : ends[0].To;
        for (int n = 1; n < edges.Count; n++)
        {
            seen[at] = true;
            int next = -1;
            for (int j = 0; j < edges.Count; j++)
            {
                if (!seen[j] && (ends[j].From.IsSame(head) || ends[j].To.IsSame(head)))
                {
                    if (next >= 0)
                    {
                        return null;
                    }
                    next = j;
                }
            }
            if (next < 0)
            {
                return null;
            }
            against[next] = !ends[next].From.IsSame(head);
            turned += against[next] ? 1 : 0;
            head = against[next] ? ends[next].From : ends[next].To;
            at = next;
        }
        if (turned == 0 || !ends[0].From.IsSame(head))
        {
            return null;
        }
        if (2 * turned > edges.Count)
        {
            for (int i = 0; i < against.Length; i++)
            {
                against[i] = !against[i];
            }
        }
        return against;
    }

    // Whether a face lies on the opening's surface: the middles of its edges do, and the middle of its parameters, on a surface
    // of the same kind. The engine can give the offset's trace a loop turned the wrong way about for its face, so nothing here
    // asks what is inside the face (no point is, to a classifier or a hatcher)
    internal static bool LiesOn(Face face, Face opening)
    {
        FaceSurfaceAdaptor own = new(face, false), other = new(opening, false);
        if (own.GetType() != other.GetType())
        {
            return false;
        }
        Surface surface = Tool.Surface(opening)!;
        double tolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(opening) + Tool.Tolerance(face));
        bool On(double u, double v, double more) =>
            own.Value(u, v) is var p && surface.TryProjectNearest(p, out var on) && on.Point.DistanceTo(p) <= tolerance + more;
        foreach (Edge edge in face.AllEdges())
        {
            if (!(Middle(edge, face) is { } at && On(at.X, at.Y, Tool.Tolerance(edge))))
            {
                return false;
            }
        }
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        return On((u0 + u1) / 2, (v0 + v1) / 2, 0);
    }

    private static Point2D? Middle(Edge edge, Face face) =>
        Tool.CurveOnSurface(edge, face, out double first, out double last) is { } curve ? curve.Value((first + last) / 2) : null;

    // Whether a face on the opening's surface looks the other way from the opening, at the middle of one of its edges
    private static bool LooksBack(Face face, Face opening)
    {
        FaceSurfaceAdaptor own = new(face, false), other = new(opening, false);
        Surface surface = Tool.Surface(opening)!;
        double most = 0;
        foreach (Edge edge in face.AllEdges())
        {
            if (Middle(edge, face) is not { } at)
            {
                continue;
            }
            own.D1(at.X, at.Y, out Point3D p, out Vector3D du, out Vector3D dv);
            if (!surface.TryProjectNearest(p, out var on))
            {
                continue;
            }
            other.D1(on.U, on.V, out _, out Vector3D eu, out Vector3D ev);
            Vector3D n = du.Cross(dv), m = eu.Cross(ev);
            double cosine = n.Magnitude > 1e-12 && m.Magnitude > 1e-12 ? n.Dot(m) / (n.Magnitude * m.Magnitude) : 0;
            most = Math.Abs(cosine) > Math.Abs(most) ? cosine : most;
        }
        return most < 0 != (face.Orientation != opening.Orientation);
    }

    // Whether two edges are one: the same, or with the same ends and middle, as the solid's can be a copy of the opening's
    private static bool Same(Edge a, Edge b) => Same(a, b, Math.Max(Tolerances.Linear, Tool.Tolerance(a) + Tool.Tolerance(b)));

    private static bool Same(Edge a, Edge b, double tolerance)
    {
        if (a.IsSame(b))
        {
            return true;
        }
        if (Tool.Curve(a, out double a0, out double a1) is not { } x || Tool.Curve(b, out double b0, out double b1) is not { } y)
        {
            return false;
        }
        Point3D from = y.Value(b0), to = y.Value(b1);
        bool Near(double t, Point3D p) => x.Value(t).DistanceTo(p) <= tolerance;
        return Near((a0 + a1) / 2, y.Value((b0 + b1) / 2)) && (Near(a0, from) && Near(a1, to) || Near(a0, to) && Near(a1, from));
    }

    private static bool Overlap(Face a, Face b)
    {
        double tolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(a) + Tool.Tolerance(b));
        BoundingBox x = a.BoundsOrThrow(optimal: false).Enlarged(tolerance), y = b.BoundsOrThrow(optimal: false);
        return x.Minimum.X <= y.Maximum.X && y.Minimum.X <= x.Maximum.X && x.Minimum.Y <= y.Maximum.Y && y.Minimum.Y <= x.Maximum.Y
               && x.Minimum.Z <= y.Maximum.Z && y.Minimum.Z <= x.Maximum.Z;
    }

    private static EngineOutcome Shut(string what, IReadOnlyList<Face> openings) =>
        Failed($"{what} couldn't be built: the offset runs past an edge of an opening, where the opening came out shut by a face of no thickness, and it couldn't be opened.",
               [.. openings]);

    private static EngineOutcome Failed(string message, params Face[] openings) =>
        new(false, static () => default, Failure: Diagnostic.Error(OffsetDiagnostics.Failed, message).WithShapes([.. openings.Select(static f => (Shape)f)]));
}
