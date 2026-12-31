// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Engine.Geometry;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// What a blend may take (decisions 81116 and 88401): asked of what the result lost, and not of how a thing stood on the part, so no kind of
// thing can be missed. Between an edge's two faces and the face the blend made is a wedge, which ends where that face does, and at the edge's own ends. A blend takes the
// material in it at a convex edge, and fills it at a concave one; nothing else.
internal static partial class FilletLimits
{
    // An edge blended, its two faces and which way it turns
    private sealed record Wedge(Edge Edge, int Turn, (Face Face, FaceSurfaceAdaptor Surface)[] Sides)
    {
        private readonly EdgeCurveAdaptor _curve = new(Edge);

        public double Off(in Point3D at) => FilletLimits.Off(Edge, _curve, at);
    }

    // A face's surface to find feet on, without the face's bounds, whose working out projects all its edges
    private static FaceSurfaceAdaptor SurfaceOf(Face face) => new(face, false);

    // A face's surface and where it lies: a swept part's two ends have one surface in two places
    private static (Surface? Surface, Placement At) Placed(Face face) => (Tool.Surface(face, out Placement at), at);

    private sealed class SamePlaced : IEqualityComparer<(Surface? Surface, Placement At)>
    {
        public static readonly SamePlaced Instance = new();

        public bool Equals((Surface? Surface, Placement At) a, (Surface? Surface, Placement At) b) => ReferenceEquals(a.Surface, b.Surface) && a.At.Equals(b.At);

        public int GetHashCode((Surface? Surface, Placement At) placed) => System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(placed.Surface);
    }

    // A face the blend made: the wedges it closes, and the faces of the part or of the blend it ends on
    private sealed class Closer(Face face, Wedge[] wedges, double tolerance)
    {
        public Face Face => face;

        public Wedge[] Wedges { get; set; } = wedges;

        public double Tolerance => tolerance;

        public FaceSurfaceAdaptor Surface { get; } = SurfaceOf(face);

        // An edge on the inner wires is a hole's through the face, where the face would be if the hole weren't
        public List<(Edge Edge, bool Hole, bool Contact, Face? Old, FaceSurfaceAdaptor? OldSurface, Closer? Next)> Ends { get; } = [];

        // The ends' curves, asked at every point
        public EdgeCurveAdaptor[] Curves => _curves ??= [.. Ends.Select(static e => new EdgeCurveAdaptor(e.Edge))];

        private EdgeCurveAdaptor[]? _curves;

        // How far from a wedge's edge any of what the face closes can be, with half as much again to spare: between two faces and this one, nothing is further off than the face's own border
        public double Reach(Wedge wedge)
        {
            if (!_reaches.TryGetValue(wedge, out double reach))
            {
                foreach (EdgeCurveAdaptor curve in Curves)
                {
                    double first = curve.FirstParameter(), last = curve.LastParameter();
                    reach = Math.Max(reach, Math.Max(wedge.Off(curve.Value(first)), Math.Max(wedge.Off(curve.Value((first + last) / 2)), wedge.Off(curve.Value(last)))));
                }
                _reaches[wedge] = reach = 1.5 * reach;
            }
            return reach;
        }

        private readonly Dictionary<Wedge, double> _reaches = new(ReferenceEqualityComparer.Instance);

        public Lazy<FClass2d> Inside { get; } = new(() => new FClass2d(ShapeCasts.Face(face.Oriented(Orientation.Forward)), 1e-9), LazyThreadSafetyMode.None);
    }

    // Whether a point was the blend's to take: in none of its wedges, only past an end of one, or in one
    private enum Taken
    {
        No,
        Over,
        Yes,
    }

    // The samples along a border the blend cut in a face
    private const int BorderSamples = 5;

    // As many along a border, and then ever nearer both its ends: what goes on past an edge's end is the last of the border, and less of it the smaller the size.
    // On a boss's foot of radius 12 it's under a tenth of the arc below 0.6, where no even sample fell (decision 87804)
    private static readonly double[] AlongAndByEnds =
    [
        .. Enumerable.Range(0, BorderSamples).Select(static i => (i + 0.5) / BorderSamples),
        .. Enumerable.Range(4, 8).SelectMany(static k => new[] { Math.Pow(2, -k), 1 - Math.Pow(2, -k) }),
    ];

    /// <summary>
    /// A failure where the result lost something that isn't a blend's to take, whole or in part (decision 81116): a point of a face of the part that
    /// isn't on the result any more, or a point inside such a face where the result's own piece of it now ends, that is in none of the wedges between
    /// two faces beside an edge blended and the face the blend made of that edge. Null where only the faces beside the edges and those at their ends
    /// changed, at the cost of a lookup a face. By two radii it isn't refused but said in <paramref name="over"/>, as is what any blend takes past
    /// an edge's end of what is level there with a face beside it.
    /// </summary>
    private static Diagnostic? NotTheBlends(Shape shape, ShapeWithHistory<Shape> result, Made made, Neighbours neighbours, Asked blend, HashSet<Shape> proved, out Diagnostic? over)
    {
        over = null;
        Face[] all = [.. shape.AllFaces().Where(f => !made.Has(f))], changed = [.. all.Where(f => !proved.Contains(f))];
        // A feature shown right by its volume may have lost a little of itself, more than a small one is: those at an edge's end are asked what they lost past it (88406)
        Face[] shown = blend.By == Judged.Constant ? [.. all.Where(f => proved.Contains(f) && ByAnEnd(f, blend))] : [];
        if (shown.Length == 0 && (changed.Length == 0 || (blend.By == Judged.Constant && Adjoins(neighbours, result.History, made, changed, blend.Largest))))
        {
            return null;
        }
        // A blend built another way makes every face again, and one that is as it was but for that hasn't changed
        changed = [.. changed.Where(f => !made.Again(f))];
        if (changed.Length == 0 && shown.Length == 0)
        {
            return null;
        }
        Wedge[] wedges = [.. blend.Reaches.Select(r => WedgeOf(neighbours, r.Edge))];
        var beside = new HashSet<Shape>(wedges.SelectMany(static w => w.Sides).Select(static s => (Shape)s.Face), ShapeHasher.Instance);
        var corners = new HashSet<Shape>(wedges.SelectMany(static w => w.Edge.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
        if (blend.By == Judged.Law && Elsewhere() is { } elsewhere)
        {
            return elsewhere;
        }
        HashSet<Shape>? gone = null;
        NotchEnds? notches = null;
        var inTurn = new Dictionary<Shape, (Kerf.Topology.Vertex End, Face Wall, bool First, int Turn)[]>(ShapeHasher.Instance);
        // Two radii build what they did before the laws, and say where something that stood on the part is gone whole
        if (blend.By == Judged.TwoRadii)
        {
            if (Gone().Count > 0 && changed.FirstOrDefault(f => Gone().Contains(f) && !GoesIn(neighbours, beside, Gone(), [f])) is { IsDefault: false } lost)
            {
                over = Said(lost, SpotsOn(lost, new HashSet<Shape>(ShapeHasher.Instance)) is { Count: > 0 } spots ? spots[0].At : Tool.Pnt(lost.AllVertices()[0]), false);
                return null;
            }
        }
        (Wedge Wedge, Kerf.Topology.Vertex End, FaceSurfaceAdaptor[] Faces, Face? Flat)[] ends = [.. OpenEnds()];
        // A face at an edge's end is cut back there and not gone, as a hole's wall is where the hole is filled in
        bool adjoining = changed.All(f => beside.Contains(f) || (f.AllVertices().Any(v => corners.Contains(v)) && made.Left(f).Any()));
        var stops = new Dictionary<Wedge, Stop[]>(ReferenceEqualityComparer.Instance);
        var runsOn = new Dictionary<(Shape Side, Shape Face), bool>();
        Solid[]? solids = null;
        bool? sliver = null;
        var rests = new Dictionary<(Closer, Shape), (Face Face, FaceSurfaceAdaptor Surface)[]>();
        var asked = new Dictionary<(Shape Face, Point3D At, double Tolerance, int Way), (Taken Best, bool Within)>();
        bool stands = blend.By == Judged.Constant && StandsPast(neighbours, new HashSet<Shape>(wedges.Select(static w => (Shape)w.Edge), ShapeHasher.Instance), all, blend.Largest);
        if (adjoining && ends.Length == 0 && !stands && shown.Length == 0)
        {
            return null;
        }

        List<Closer> closers = Closers(shape, neighbours, result, blend, wedges, new HashSet<Shape>(all.SelectMany(made.Left).Select(static f => (Shape)f), ShapeHasher.Instance));
        over = FillsPast();
        if (adjoining && !stands && shown.Length == 0)
        {
            return null;
        }
        // Which way it goes, if only one
        int only = wedges.All(w => w.Turn == wedges[0].Turn) ? wedges[0].Turn : 0;
        var edges = new HashSet<Shape>(shape.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        // Whether another point past an end has nothing to add
        bool said = false;
        foreach (Face face in adjoining ? [] : changed.Where(f => !beside.Contains(f)))
        {
            Cancellation.ThrowIfRequested();
            if (SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) is not { } spots)
            {
                return Unchecked(blend);
            }
            // What stands past an end and is gone whole is lost, and not only cut along with the edge
            bool whole = blend.By == Judged.Constant && !made.Left(face).Any();
            said = over is not null && !whole;
            foreach ((Spot spot, int way) in Lacking(face, spots))
            {
                Taken taken = Best(spot, way, out _);
                if (taken == Taken.No || (taken == Taken.Over && whole && !GoesIn(neighbours, beside, Gone(), [face])))
                {
                    if (blend.By == Judged.Constant && !whole && only != 0 && way == -only && Sliver())
                    {
                        over = Said(face, spot.At, way == 1);
                        break;
                    }
                    if (blend.By != Judged.TwoRadii)
                    {
                        return Lost(face, spot.At, way == 1);
                    }
                    over = Said(face, spot.At, way == 1);
                    return null;
                }
                if (taken == Taken.Over && !Notched(face, spot, way) && !(only != 0 && way != -only && EndsInTurn(face, PastTheEndOf(spot, way))))
                {
                    over ??= RunsOver(face, spot.At, by: PastTheEndOf(spot, way));
                    said = !whole;
                }
            }
        }
        // A face beside one edge or at its end may be of what stands past another's, and a feature shown right may too. What their own edge or the feature's proof answers for isn't
        // asked again, only what is past an end (88406)
        said = true;
        foreach (Face face in shown.Concat(stands && (adjoining || wedges.Length > 1) ? changed.Where(f => adjoining || beside.Contains(f)) : []))
        {
            Cancellation.ThrowIfRequested();
            if (over is not null)
            {
                break;
            }
            if (closers.Any(c => Anothers(c, face)) && SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) is { } spots
                && Lacking(face, spots, PastAnother).FirstOrDefault(s => PastOne(s.Spot, s.Way) && !Notched(face, s.Spot, s.Way)) is { Spot.Face.IsDefault: false } lost)
            {
                over = RunsOver(face, lost.Spot.At, by: PastTheEndOf(lost.Spot, lost.Way));
            }
        }
        return null;

        // What a blend that only takes away has filled in, or one that only fills has taken away, is a wrong of the algorithm's. Where all of it is within what two volumes
        // that should be the same may differ by (a hundredth of a per cent of what the blend changes), it's said, and the blend isn't refused for it
        bool Sliver()
        {
            if (sliver is not { } known)
            {
                Shape after = result.Shape;
                Result<ShapeWithHistory<Shape>> wrong = BooleanOperations.Cut([only < 0 ? after : shape], [only < 0 ? shape : after], AsItIs);
                sliver = known = wrong.IsSuccess && shape.AllSolids().Any() && Math.Abs(BooleanVolumes.VolumeOf(wrong.Value.Shape)) <= 1e-4 * Math.Abs(BooleanVolumes.VolumeOf(shape) - BooleanVolumes.VolumeOf(after));
            }
            return known;
        }

        // Taken from the notch that an arc asked for ends at, which isn't past its end (95009)
        bool Notched(Face face, in Spot spot, int way) => way <= 0 && (blend.Hollowed?.Contains(face) == true || InANotch(notches ??= new NotchEnds(shape, result.History, neighbours, wedges), neighbours, face, spot.At));

        // Whether an edge's blend ends at a face as it should, though that is past the first it comes to at the edge's end: every line of the blend along the edge meets
        // just one of the faces there, and this is one of the later ones (87811)
        bool EndsInTurn(Face face, Wedge[] past) => past.Length > 0 && past.All(w => InTurn(w).Any(t => !t.First && t.Wall.IsSame(face)));

        // The ends of an edge where every line of its blend along the edge meets just one of the faces there, with those faces: what goes on past the first of them ends at the next, as
        // it should (87808)
        (Kerf.Topology.Vertex End, Face Wall, bool First, int Turn)[] InTurn(Wedge wedge)
        {
            if (!inTurn.TryGetValue(wedge.Edge, out (Kerf.Topology.Vertex End, Face Wall, bool First, int Turn)[]? own))
            {
                inTurn[wedge.Edge] = own = [.. EndingInTurn(neighbours, wedge.Edge, f => FurthestOn(f, wedge))];
            }
            return own;
        }

        // Whether a point past the faces an edge ends at is where the blend goes on to a later one, and not past that too (87808). Where there is no later one, as at a wall that
        // bends out of the blend's way and back, nothing else ends it
        bool GoesOnTo(Wedge wedge, Kerf.Topology.Vertex end, in Point3D at, double slack)
        {
            foreach ((Kerf.Topology.Vertex its, Face wall, bool first, int turn) in InTurn(wedge))
            {
                if (!first && turn != 0 && its.IsSame(end) && turn * Behind(wall, at) <= slack)
                {
                    return true;
                }
            }
            return false;
        }

        // How far from a straight edge between planes its blend comes to on one of them; no end to it where none of the blend's border is on it
        double FurthestOn(Face floor, Wedge wedge)
        {
            var line = new EdgeCurveAdaptor(wedge.Edge);
            Point3D from = line.Value(line.FirstParameter());
            line.D1(line.FirstParameter(), out _, out Vector3D along);
            Vector3D up = new(neighbours.Normal(floor)!.Value);
            double furthest = double.NegativeInfinity;
            foreach (Closer closer in closers.Where(c => c.Wedges.Any(w => w.Edge.IsSame(wedge.Edge))))
            {
                foreach (EdgeCurveAdaptor curve in closer.Curves)
                {
                    double first = curve.FirstParameter(), length = curve.LastParameter() - first;
                    foreach (Point3D at in Enumerable.Range(0, 5).Select(i => curve.Value(first + (length * i / 4))))
                    {
                        var off = new Vector3D(from, at);
                        if (Math.Abs(off.Dot(up)) <= Tolerance + closer.Tolerance)
                        {
                            furthest = Math.Max(furthest, off.Cross(along).Magnitude / along.Magnitude);
                        }
                    }
                }
            }
            return furthest > 0 ? furthest : double.PositiveInfinity;
        }

        HashSet<Shape> Gone() => gone ??= new HashSet<Shape>(changed.Where(f => !beside.Contains(f) && !made.Left(f).Any()).Select(static f => (Shape)f), ShapeHasher.Instance);

        bool PastOne(Spot spot, int way) => ByAnother(ShapeCasts.Face(spot.Face), spot, way) && Best(spot, way, out _) == Taken.Over;

        bool PastAnother(Spot spot) => only != 0 ? PastOne(spot, only) : PastOne(spot, 1) || PastOne(spot, -1);

        // The points of a face that are buried (1), gone (−1) or on a border the blend cut in it (0). wanted: those that matter, asked first, as the search of the result is the dear part
        IEnumerable<(Spot Spot, int Way)> Lacking(Face face, List<Spot> spots, Func<Spot, bool>? wanted = null)
        {
            foreach (Spot spot in spots)
            {
                if (wanted is not null && !wanted(spot))
                {
                    continue;
                }
                // Over the face the blend made of an edge, it's known to be off the result, and the search of the solid is the dear part
                if (only != 0 && Best(spot, only, out bool over) is var best && over && (best == Taken.Yes || (best == Taken.Over && said)))
                {
                    continue;
                }
                if (made.State(spot) is var state and (Containment.In or Containment.Out))
                {
                    yield return (spot, state == Containment.In && Buried(spot) ? 1 : -1);
                }
            }
            foreach (Spot spot in Borders(face, made, edges))
            {
                yield return (spot, 0);
            }
            // One that is gone altogether, and part of it only a little out of what the blend takes: more points, looked up where the blend doesn't take them
            if (only != 0 && !made.Left(face).Any())
            {
                foreach (Spot spot in Closely(face).Where(s => wanted is not null ? wanted(s) : Best(s, only, out _) != Taken.Yes))
                {
                    if (made.State(spot) is var state and (Containment.In or Containment.Out))
                    {
                        yield return (spot, state == Containment.In && Buried(spot) ? 1 : -1);
                    }
                }
            }
        }

        // Whether a point found inside the result is. A blend that only takes away seldom buries one, and the search of a solid can be wrong at a corner,
        // where a line it looks along runs down a seam: so three points beside it are asked too
        bool Buried(Spot spot)
        {
            if (only < 0)
            {
                double by = 100 * spot.Tolerance;
                if (new Vector3D[] { new(0.36 * by, 0.48 * by, 0.8 * by), new(-0.8 * by, 0.36 * by, -0.48 * by), new(0.48 * by, -0.8 * by, -0.36 * by) }.Count(v => made.State(spot with { At = spot.At + v }) == Containment.Out) > 1)
                {
                    return false;
                }
            }
            return !Overlapped(spot);
        }

        // Whether a point was inside another solid of the part all along, as solids of a compound may overlap: it's in the result then whatever the blend did.
        // On another's face it's no better known, and a blend that only takes away can't have buried it
        bool Overlapped(Spot spot)
        {
            solids ??= [.. shape.AllSolids()];
            return solids.Length > 1 && solids.Where(s => !s.AllFaces().Any(f => f.IsSame(spot.Face))).Any(s =>
            {
                var classifier = new Kerf.Engine.Classification.SolidClassifier(s);
                classifier.Perform(spot.At, spot.Tolerance);
                return classifier.State() is Containment.In || (only < 0 && classifier.State() is Containment.On);
            });
        }

        // A law may change the faces beside its edges and those next to them or at the edges' ends, which it can't take whole; and a feature's, shown right (81116)
        Diagnostic? Elsewhere()
        {
            foreach (Face face in changed.Where(f => !beside.Contains(f)))
            {
                if (!(face.AllEdges().Any(e => neighbours.Faces(e).Any(f => beside.Contains(f))) || face.AllVertices().Any(v => corners.Contains(v))) || !made.Left(face).Any())
                {
                    Spot[] spots = [.. SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) ?? []];
                    Containment[] states = [.. spots.Select(s => made.State(s))];
                    int at = Array.FindIndex(states, static s => s is Containment.In or Containment.Out);
                    return Lost(face, at >= 0 ? spots[at].At : Tool.Pnt(face.AllVertices()[0]), at >= 0 && states[at] == Containment.In);
                }
            }
            return null;
        }

        // The ends of the edges, inside and outside ones, where no other blended edge goes on, with the faces the edge ends at
        IEnumerable<(Wedge, Kerf.Topology.Vertex, FaceSurfaceAdaptor[], Face?)> OpenEnds()
        {
            foreach (Wedge wedge in wedges.Where(static w => w.Turn != 0))
            {
                foreach (Kerf.Topology.Vertex end in wedge.Edge.AllVertices())
                {
                    if (!wedges.Any(w => !w.Edge.IsSame(wedge.Edge) && w.Edge.AllVertices().Any(v => v.IsSame(end))))
                    {
                        Face[] at = [.. shape.AllFaces().Where(f => !wedge.Sides.Any(s => s.Face.IsSame(f)) && f.AllVertices().Any(v => v.IsSame(end)) && !wedge.Sides.Any(s => Level(s.Face, f)))];
                        if (at.Length > 0)
                        {
                            yield return (wedge, end, [.. at.Select(SurfaceOf)], FlatEnd(wedge, end));
                        }
                    }
                }
            }
        }

        // The flat a round boss ends at, where its foot does and the floor goes on past it, as over a step level with it: the plane, upright on the floor, that alone bounds the boss's wall
        // there, by an outside edge. Or for the rim of a hollow of that shape, by an inside one (87812)
        Face? FlatEnd(Wedge wedge, Kerf.Topology.Vertex end)
        {
            if (new EdgeCurveAdaptor(wedge.Edge).GetType() != CurveKind.Circle || wedge.Sides.Length != 2 || wedge.Sides.Where(s => neighbours.Normal(s.Face) is null).ToArray() is not [var wall])
            {
                return null;
            }
            Face floor = wedge.Sides.First(s => !s.Face.IsSame(wall.Face)).Face;
            if (neighbours.Normal(floor) is not { } up || Next(wall.Face) is not [var side] || neighbours.Turn(side) != -wedge.Turn
                || neighbours.Faces(side).Where(f => !f.IsSame(wall.Face)).ToArray() is not [var flat] || neighbours.Normal(flat) is not { } n || Math.Abs(new Vector3D(n).Dot(new Vector3D(up))) > 1e-9)
            {
                return null;
            }
            return Next(floor).Any(e => wedge.Turn * Behind(flat, Middle(e)) < -10 * Tolerance) ? flat : null;

            Edge[] Next(Face face) => [.. neighbours.Edges(face).Where(e => !e.IsSame(wedge.Edge) && !Tool.Degenerated(e) && e.AllVertices().Any(v => v.IsSame(end)))];

            static Point3D Middle(Edge edge)
            {
                var curve = new EdgeCurveAdaptor(edge);
                return curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
            }
        }

        // Whether a point is out in front of the flat a boss ends at, and on none of the faces its foot does: one in the plane of a step's top that slopes away is where that is cut, and right
        bool PastFlat(Wedge wedge, FaceSurfaceAdaptor[] faces, Face? flat, in Point3D at, double slack)
        {
            Point3D point = at;
            return flat is { } boss && wedge.Turn * Behind(boss, point) < -slack && faces.All(f => Math.Abs(SideOf(f, point)) > slack);
        }

        // Whether a face at an end lies in the plane of one beside the edge, whichever way it looks, as the underside of a boss that stands on the floor and hangs over its end:
        // what goes on along that plane never passes it, and it isn't what the edge ends at
        bool Level(Face side, Face face) => neighbours.Normal(side) is { } n && neighbours.Normal(face) is { } m && new Vector3D(n).Cross(new Vector3D(m)).Magnitude <= 1e-9
            && Math.Abs(new Vector3D(Tool.Pnt(side.AllVertices()[0]), Tool.Pnt(face.AllVertices()[0])).Dot(new Vector3D(n))) <= 10 * Tolerance;

        // A fill in a concave edge changes only the faces beside it, where what it goes on over past the edge's end is of one of them, as a lug
        // flush with the floor, and a cut along a convex one takes from them there: so its own borders are asked whether they pass every face the edge ends at (81124).
        // At a round boss's foot, whether they come out in front of the flat the boss ends at: there is no wall there to fill against, whatever else the foot ends at, as a step whose side
        // turns away (87812)
        Diagnostic? FillsPast()
        {
            foreach ((Wedge wedge, Kerf.Topology.Vertex end, FaceSurfaceAdaptor[] faces, Face? flat) in ends)
            {
                foreach (Closer closer in closers.Where(c => c.Wedges.Contains(wedge)))
                {
                    foreach (Edge border in closer.Ends.Select(static e => e.Edge))
                    {
                        Tool.Range(border, out double first, out double last);
                        var curve = new EdgeCurveAdaptor(border);
                        double slack = Tolerance + 2 * (closer.Tolerance + Tool.Tolerance(border));
                        foreach (double part in AlongAndByEnds)
                        {
                            Point3D at = curve.Value(first + (last - first) * part);
                            if ((faces.All(f => SideOf(f, at) is var side && Math.Abs(side) > slack && side * EdgeSide(wedge, f, at, slack) < 0) || PastFlat(wedge, faces, flat, at, slack))
                                && (at - Tool.Pnt(end)).Magnitude <= Distance(at, wedge.Edge) + slack && (wedge.Turn > 0 || flat is not null || StandsPastIt(wedge, end)) && !GoesOnTo(wedge, end, at, slack))
                            {
                                return RunsOver(wedge.Sides.MinBy(s => Math.Abs(SideOf(s.Surface, at))).Face, at, wedge.Turn > 0, GoesOnAt(wedge, end));
                            }
                        }
                    }
                }
            }
            return null;
        }

        // Whether the part itself goes on just past the end of an outside edge, inside the edge's own corner. Where it doesn't, as at a flat or a keyway cut
        // into a rim, a blend that goes on takes nothing there, and may go on round to where the rim does
        bool StandsPastIt(Wedge wedge, Kerf.Topology.Vertex end)
        {
            Point3D at = Tool.Pnt(end);
            double by = Math.Max(PastBy * blend.Largest, 100 * (Tolerance + Tool.Tolerance(end)));
            Vector3D into = default;
            foreach ((Face face, FaceSurfaceAdaptor surface) in wedge.Sides)
            {
                if (Foot(surface, at, out _, out _, out Vector3D up))
                {
                    into += (face.Orientation == Orientation.Reversed ? 1 : -1) * up;
                }
            }
            Point3D past = at + by * WayOut(wedge.Edge, end) + 0.1 * by * into;
            solids ??= [.. shape.AllSolids()];
            return solids.Any(s =>
            {
                var classifier = new Kerf.Engine.Classification.SolidClassifier(s);
                classifier.Perform(past, Tolerance);
                return classifier.State() is Containment.In;
            });
        }

        // The best any wedge says, and whether that was over the blend's own face
        Taken Best(Spot spot, int way, out bool within)
        {
            var key = (spot.Face, spot.At, spot.Tolerance, way);
            if (asked.TryGetValue(key, out (Taken Best, bool Within) known))
            {
                within = known.Within;
                return known.Best;
            }
            Taken best = Taken.No;
            within = false;
            foreach (Closer closer in closers)
            {
                if (Takes(closer, spot, way, out bool over) is var here && here > best)
                {
                    (best, within) = (here, over);
                }
                if (best == Taken.Yes)
                {
                    break;
                }
            }
            asked[key] = (best, within);
            return best;
        }

        // An edge's own faces go on past its end where that leans, and what it takes from them there is its own
        bool ByAnother(Face face, Spot spot, int way) => closers.Any(c => Anothers(c, face) && Takes(c, spot, way, out _, on: true) == Taken.Over);

        static bool Anothers(Closer closer, Face face) => !closer.Wedges.Any(w => w.Sides.Any(s => s.Face.IsSame(face)));

        Wedge[] PastTheEndOf(Spot spot, int way) => [.. closers.Where(c => Takes(c, spot, way, out _) == Taken.Over).SelectMany(static c => c.Wedges)];

        // Past an end of the wedge's edge
        bool Past(Wedge wedge, in Point3D at, double near)
        {
            if (!stops.TryGetValue(wedge, out Stop[]? own))
            {
                stops[wedge] = own = Stops(neighbours, wedge, wedges, changed, blend.Reaches.Where(r => r.Edge.IsSame(wedge.Edge)).Select(static r => r.Reach).DefaultIfEmpty(blend.Largest).Max());
            }
            foreach (Stop stop in own)
            {
                if (stop.Passed(neighbours, at, near))
                {
                    return true;
                }
            }
            return false;
        }

        Diagnostic RunsOver(Face face, in Point3D at, bool fills = false, bool? fromTheEnd = null, Wedge[]? by = null) =>
            Diagnostic.Warning(FilletDiagnostics.PastEdgeEnd,
                $"The {blend.What} with a {SizeName(blend)} of {blend.Largest:G6} on {Edges(blend.Edges)} goes on past the end of {(blend.Edges.Length == 1 ? "the edge" : "one")}, "
                + $"over what is level there with a face beside it, at {At(at)}, and {(fills ? "fills over" : "takes from")} that too.{(fromTheEnd is { } known ? known ? "" : Advice() : Smaller(face, by))}")
                .WithShapes([.. blend.Edges.Select(static e => (Shape)e), face]);

        // No size keeps clear of what comes to an edge's own end: the face does, and it isn't only the end itself with something standing on it further off
        string Smaller(Face face, Wedge[]? by = null)
        {
            Edge[] feet = [.. neighbours.Edges(face).Where(e => Turn(neighbours, e) == 1)];
            return (by ?? wedges).Where(w => !w.Sides.Any(s => s.Face.IsSame(face))).SelectMany(static w => w.Edge.AllVertices()).Select(static v => Tool.Pnt(v))
                .Any(v => Distance(v, face) <= 10 * Tolerance && (feet.Length == 0 || feet.Any(e => Distance(v, e) <= 10 * Tolerance))) ? "" : Advice();
        }

        string Advice() => $" A smaller {SizeName(blend)} may keep clear of it.";

        // Whether a face beside the edge goes on past its end from the end itself: the face's next edge there leads out
        bool GoesOnAt(Wedge wedge, Kerf.Topology.Vertex end)
        {
            Vector3D along = WayOut(wedge.Edge, end);
            return wedge.Sides.Any(s => neighbours.Edges(s.Face).Any(e => !e.IsSame(wedge.Edge) && !Tool.Degenerated(e) && e.AllVertices().Any(v => v.IsSame(end)) && WayOut(e, end).Dot(along) < -Stop.Leaves));
        }

        // An edge's way at its end, out of the edge
        static Vector3D WayOut(Edge edge, Kerf.Topology.Vertex end)
        {
            Tool.Range(edge, out double first, out double last);
            var curve = new EdgeCurveAdaptor(edge);
            Point3D at = Tool.Pnt(end);
            bool early = (curve.Value(first) - at).Magnitude < (curve.Value(last) - at).Magnitude;
            curve.D1(early ? first : last, out _, out Vector3D way);
            return (early ? -1 : 1) / Math.Max(way.Magnitude, 1e-300) * way;
        }

        Diagnostic Said(Face face, in Point3D at, bool buried) =>
            Diagnostic.Warning(FilletDiagnostics.ReachesFeature,
                $"{Start(blend)}: {(buried ? "the hollow" : "the one")} at {At(at)} may have part or all of it gone.{Smaller(face)}")
                .WithShapes([.. blend.Edges.Select(static e => (Shape)e), face]);

        Diagnostic Lost(Face face, in Point3D at, bool buried) =>
            Diagnostic.Error(FilletDiagnostics.ReachesFeature,
                $"{Start(blend)}: {(buried ? "the hollow" : "the one")} at {At(at)} would be left with part or all of it gone.{Smaller(face)}")
                .WithShapes([.. blend.Edges.Select(static e => (Shape)e), face]);

        // Whether a point is in a wedge the face closes. way: 1 where it was buried, −1 where it was taken off, 0 on a border the blend cut
        // on: a border has to be on the closer's own face, and not on another's under it
        Taken Takes(Closer closer, in Spot spot, int way, out bool within, bool on = false)
        {
            within = false;
            Point3D at = spot.At;
            double near = 2 * spot.Tolerance + closer.Tolerance;
            Taken best = Taken.No;
            Point3D? under = null;
            bool looked = false;
            bool? beyond = null; // of the face and the point, and so the same for each of its wedges
            foreach (Wedge wedge in closer.Wedges)
            {
                if (wedge.Off(at) > closer.Reach(wedge) + near || !Between(closer, wedge, spot.Face, at, near, way))
                {
                    continue;
                }
                if (!looked)
                {
                    looked = true;
                    if (Foot(closer.Surface, at, out Point2D uv, out Point3D foot, out Vector3D normal))
                    {
                        // What was taken off is over the blend's face, and what was buried under it
                        int off = way != 0 ? way : on && closer.Wedges.All(w => w.Turn == wedge.Turn) ? wedge.Turn : 0;
                        if (off * (at - foot).Dot(Outward(closer.Face, normal)) > near)
                        {
                            return Taken.No;
                        }
                        (under, within) = (foot, closer.Inside.Value.Perform(uv) != Containment.Out);
                    }
                }
                Taken here = !within && !(beyond ??= Beyond(closer, spot.Face, at, under ?? at, near, way)) ? Taken.No : Past(wedge, at, near) ? Taken.Over : Taken.Yes;
                best = here > best ? here : best;
                if (best == Taken.Yes)
                {
                    break;
                }
            }
            return best;
        }

        // Past the blend's face's border: over a hole through it, or where the wedge goes on to a face it ends on that leans out over it, or in a gap
        // between it and another blend's face, that neither has the point over
        bool Beyond(Closer closer, Shape on, in Point3D at, in Point3D from, double near, int way)
        {
            Point3D there = from, here = at;
            (double Off, int I)[] off = [.. closer.Ends.Select((e, i) => (Off(e.Edge, closer.Curves[i], there), i))];
            double least = off.Length == 0 ? 0 : off.Min(static o => o.Off);
            foreach ((double distance, int i) in off.Where(o => o.Off <= least + near))
            {
                var end = closer.Ends[i];
                if (end.Hole || (end.Next is { } next ? distance <= near || (next.Wedges.Any(w => Between(next, w, on, here, near, way)) && Gap(closer, next, here)) : !end.Contact || distance <= near))
                {
                    return true;
                }
            }
            return false;
        }

        // Whether no blend's face has the point over it or ends at the part by it, going from each to the one across its nearest border and coming round again. One that has
        // is asked about the point itself, by its own edge's ends: taken as in this wedge here, a lug past the end of one edge went by way of another that meets it at a corner (88404)
        bool Gap(Closer from, Closer to, Point3D at)
        {
            var seen = new HashSet<Closer> { from };
            for (Closer? here = to; here is not null && seen.Add(here);)
            {
                if (here.Ends.Count == 0 || !Foot(here.Surface, at, out Point2D uv, out Point3D foot, out _) || here.Inside.Value.Perform(uv) != Containment.Out)
                {
                    return false;
                }
                int nearest = Enumerable.Range(0, here.Ends.Count).MinBy(i => Off(here.Ends[i].Edge, here.Curves[i], foot));
                here = here.Ends[nearest].Hole ? null : here.Ends[nearest].Next;
                if (here is null)
                {
                    return false;
                }
            }
            return true;
        }

        // Behind both faces of a convex edge, or before both of a concave one. A face that one of them runs on into smoothly is as that one, but
        // for part of something standing: there the blend has to have come to rest on the face itself
        bool Between(Closer closer, Wedge wedge, Shape on, in Point3D at, double near, int way)
        {
            if (wedge.Turn != 0 && wedge.Turn == -way)
            {
                return false;
            }
            int turn = wedge.Turn != 0 ? wedge.Turn : way;
            foreach ((Face side, FaceSurfaceAdaptor surface) in wedge.Sides)
            {
                if (turn != 0 && Foot(surface, at, out _, out Point3D foot, out Vector3D normal)
                    && turn * (at - foot).Dot(Outward(side, normal)) < -near - Tool.Tolerance(side) && !RunsOn(side, on) && !Rests(closer, side, at, near, turn))
                {
                    return false;
                }
            }
            return true;
        }

        // Where the ball has rolled off a side, on to a face that the side runs on into smoothly, it's that face the point has to be behind, or before
        bool Rests(Closer closer, Face side, Point3D at, double near, int turn)
        {
            if (!rests.TryGetValue((closer, side), out (Face Face, FaceSurfaceAdaptor Surface)[]? on))
            {
                var ends = new HashSet<(Surface?, Placement)>(closer.Ends.Where(static e => e.Old is not null).Select(static e => Placed(e.Old!.Value)), SamePlaced.Instance);
                rests[(closer, side)] = on = [.. RunsOnFrom(neighbours, side).Select(static f => ShapeCasts.Face(f)).Where(f => !f.IsSame(side) && ends.Contains(Placed(f)) && Stands(neighbours, beside, f, edge => RollsOver(neighbours, edge)) is null).Select(static f => (f, SurfaceOf(f)))];
            }
            return on.Any(o => Foot(o.Surface, at, out _, out Point3D foot, out Vector3D normal) && turn * (at - foot).Dot(Outward(o.Face, normal)) >= -near - Tool.Tolerance(o.Face));
        }

        bool RunsOn(Face side, Shape on)
        {
            if (!runsOn.TryGetValue((side, on), out bool runs))
            {
                runsOn[(side, on)] = runs = SmoothFrom(neighbours, side).Contains(on) && Stands(neighbours, beside, ShapeCasts.Face(on)) is null;
            }
            return runs;
        }
    }

    /// <summary>
    /// An end of an edge blended (decision 88401): the faces at its vertex but its own two, and on from those the changed faces across convex and smooth
    /// edges, which keep to the end; a concave one goes on to something that stands on it.
    /// </summary>
    private sealed class Stop(Wedge wedge, Point3D end, Point3D other, Point3D inner, Vector3D along, (Face Face, bool Here, bool Blended)[] faces)
    {
        // Points along the way back to the edge
        private const int Steps = 8;

        // The cosine between the edge's way out and a face's normal over which the face looks out of the end
        public const double Leaves = 0.1;

        private readonly EdgeCurveAdaptor _edge = new(wedge.Edge);
        private readonly FaceSurfaceAdaptor?[] _surfaces = new FaceSurfaceAdaptor?[faces.Length];
        private readonly (Edge Edge, EdgeCurveAdaptor Curve)[]?[] _edges = new (Edge, EdgeCurveAdaptor)[]?[faces.Length];
        private readonly FClass2d?[] _insides = new FClass2d?[faces.Length];
        private readonly Dictionary<(int Face, Shape Edge), bool> _goesOn = [];

        // Whether a point is past the end: on the other side of one of its faces from the edge, the way back to the edge crossing that face's
        // surface where the part goes on through it, over a concave edge of the face or in a face the edge ends at
        public bool Passed(Neighbours neighbours, in Point3D at, double near)
        {
            // One nearer the edge's other end is past that or neither: a face reached from this end may stand anywhere back along the edge
            if ((at - end).Magnitude <= 100 * Tolerance || (Nearest(wedge.Edge, _edge, at) is var by && (by - end).Magnitude > (by - other).Magnitude))
            {
                return false;
            }
            for (int i = 0; i < faces.Length; i++)
            {
                (Face face, bool here, bool blended) = faces[i];
                double slack = near + Tool.Tolerance(face);
                FaceSurfaceAdaptor surface = _surfaces[i] ??= SurfaceOf(face);
                double side = Side(at);
                // The edge would go out by a face that looks out of its end, so what is past one that isn't at the end itself is before it. Nor is one its end that the edge itself has gone past,
                // as a pocket's wall further back, or the part's end where a lug flush with both the edge's faces goes on
                if (Math.Abs(side) <= slack || side * Side(inner) >= 0 || (blended && side * wedge.Turn > 0) || (!here && (side < 0 || Side(end) > slack)))
                {
                    continue;
                }
                // One that isn't at the edge's end itself has to look out of it: a hollow's walls lie along the way in.
                if (Crossing(at, side) is { } crossing && (here || (Foot(surface, crossing, out _, out _, out Vector3D up) && Outward(face, up).Dot(along) > Leaves))
                    && GoesOn(neighbours, i, surface, crossing, slack) && (here || Ours(i)))
                {
                    return true;
                }

                double Side(in Point3D p) => Foot(surface, p, out _, out Point3D foot, out Vector3D normal) ? (p - foot).Dot(Outward(face, normal)) : 0;

                // Back along the edge until level with a point on it inside its end, then to that. Not by the end itself: where the end leans in, the way
                // would cross it at its own corner, and over convex edges
                Point3D? Crossing(in Point3D from, double was)
                {
                    double past = (from - end).Dot(along);
                    Point3D[] way = past > 0 ? [from, from - (past + (end - inner).Dot(along)) * along, inner] : [from, Nearest(wedge.Edge, _edge, from), inner];
                    double before = was;
                    for (int leg = 1; leg < way.Length; leg++)
                    {
                        Vector3D step = way[leg] - way[leg - 1];
                        for (int k = 1; k <= Steps; k++)
                        {
                            double high = (double)k / Steps, low = high - 1.0 / Steps, reached = Side(way[leg - 1] + high * step);
                            if (reached * was > 0 && Math.Abs(reached) > slack)
                            {
                                before = reached;
                                continue;
                            }
                            // By the straight line between the two, at once on a flat face; the end that stays put counts half, so that it closes in from both
                            int kept = 0;
                            for (int i = 0; i < 40 && before != reached && Math.Abs(reached) > slack / 16; i++)
                            {
                                double middle = low + (high - low) * before / (before - reached), there = Side(way[leg - 1] + middle * step);
                                if (there * was > 0 && Math.Abs(there) > slack / 16)
                                {
                                    (low, before, reached, kept) = (middle, there, kept == 1 ? reached / 2 : reached, 1);
                                }
                                else
                                {
                                    (high, reached, before, kept) = (middle, there, kept == -1 ? before / 2 : before, -1);
                                }
                            }
                            return way[leg - 1] + high * step;
                        }
                    }
                    return null;
                }
            }
            return false;
        }

        // Whether a face reached from this end is nearer it than the edge's other end: from the end of an edge that runs out along a lug, the way round leads back to the foot
        private bool Ours(int i) => _ours[i] ??= Distance(end, faces[i].Face) <= Distance(other, faces[i].Face) + 10 * Tolerance;

        private readonly bool?[] _ours = new bool?[faces.Length];

        private bool GoesOn(Neighbours neighbours, int i, FaceSurfaceAdaptor surface, in Point3D at, double slack)
        {
            (Face face, bool here, _) = faces[i];
            Point3D from = at;
            (double Off, Edge Edge)[] off = [.. (_edges[i] ??= [.. neighbours.Edges(face).Where(static e => !Tool.Degenerated(e)).Select(static e => (e, new EdgeCurveAdaptor(e)))])
                .Select(e => (Off(e.Edge, e.Curve, from), e.Edge))];
            double least = off.Length == 0 ? double.PositiveInfinity : off.Min(static o => o.Off);
            if (least > slack && Foot(surface, at, out Point2D uv, out _, out _)
                && (_insides[i] ??= new FClass2d(ShapeCasts.Face(face.Oriented(Orientation.Forward)), 1e-9)).Perform(uv) == Containment.In)
            {
                return here;
            }
            foreach (Edge edge in off.Where(o => o.Off <= least + slack).Select(static o => o.Edge))
            {
                if (!_goesOn.TryGetValue((i, edge), out bool on))
                {
                    int turn = Turn(neighbours, edge);
                    _goesOn[(i, edge)] = on = turn == 1 || (turn == 0 && neighbours.Faces(edge).Any(f => !f.IsSame(face) && Rises(face, edge, f)));
                }
                // Off a corner, one of a face's edges can lead up and the next down: a face that isn't at the end itself then has nothing standing on it there
                if (on == here)
                {
                    return on;
                }
            }
            return !here && off.Length > 0;
        }
    }

    private static Stop[] Stops(Neighbours neighbours, Wedge wedge, Wedge[] wedges, Face[] changed, double reach)
    {
        Kerf.Topology.Vertex[] vertices = [.. wedge.Edge.AllVertices()];
        if (vertices.Length < 2 || vertices[0].IsSame(vertices[1]))
        {
            return [];
        }
        Tool.Range(wedge.Edge, out double first, out double last);
        var curve = new EdgeCurveAdaptor(wedge.Edge);
        var among = new HashSet<Shape>(changed.Select(static f => (Shape)f), ShapeHasher.Instance);
        var stops = new List<Stop>();
        foreach ((double t, int way) in new[] { (first, -1), (last, 1) })
        {
            curve.D1(t, out Point3D end, out Vector3D along);
            if (along.Magnitude <= 1e-12)
            {
                continue;
            }
            Vector3D outward = way / along.Magnitude * along;
            Kerf.Topology.Vertex vertex = vertices.MinBy(v => (Tool.Pnt(v) - end).Magnitude);
            var next = new HashSet<Shape>(wedges.Where(w => !ReferenceEquals(w, wedge) && w.Edge.AllVertices().Any(v => v.IsSame(vertex)))
                .SelectMany(static w => w.Sides).Select(static s => (Shape)s.Face), ShapeHasher.Instance);
            var found = new HashSet<Shape>(wedge.Sides.Select(static s => (Shape)s.Face), ShapeHasher.Instance);
            var faces = new List<(Face, bool, bool)>();
            var ask = new Queue<Face>();
            foreach (Face face in neighbours.Faces(vertex).Where(f => found.Add(f)))
            {
                faces.Add((face, true, next.Contains(face)));
                ask.Enqueue(face);
            }
            while (ask.TryDequeue(out Face face))
            {
                foreach (Edge edge in neighbours.Edges(face))
                {
                    foreach (Face other in neighbours.Faces(edge).Where(f => !found.Contains(f)))
                    {
                        bool on = Turn(neighbours, edge) != 1 && among.Contains(other);
                        // A gusset that starts at the edge's own end hides the end it stands on, which is the face behind it that the edge would end at without it. It
                        // comes by the end as near as the blend reaches along it, further where it leans: one further off, as a pocket's sloping floor, is only level with the end by chance
                        // (decision 95108)
                        if (on || Looks(other, out Point3D foot) && (foot - end).Magnitude <= 10 * Tolerance + Tool.Tolerance(vertex) + Tool.Tolerance(other)
                            && Distance(end, other) <= (reach / Way(other, out _)) + 10 * Tolerance + Tool.Tolerance(other))
                        {
                            found.Add(other);
                            faces.Add((other, false, false));
                        }
                        if (on)
                        {
                            ask.Enqueue(other);
                        }
                    }
                }
            }
            // What stands in the edge's way, as a pin or a post at the corner, hides the end behind it, which the blend needn't have changed: a face that one of the edge's own faces
            // comes to over a convex edge, or that what stands there, a face that looks back at the edge or one next to it, stands on
            IEnumerable<Face> standing = neighbours.Faces(vertex).Where(f => !wedge.Sides.Any(s => s.Face.IsSame(f)) && Way(f, out _) < -Stop.Leaves).ToArray();
            standing = standing.Concat(standing.SelectMany(f => Across(f, -1))).Where(f => !wedge.Sides.Any(s => s.Face.IsSame(f)));
            foreach (Face other in wedge.Sides.SelectMany(s => Across(s.Face, -1)).Concat(standing.SelectMany(f => Across(f, 1))).Where(f => !found.Contains(f) && Looks(f, out _)).ToArray())
            {
                if (found.Add(other))
                {
                    faces.Add((other, false, false));
                }
            }
            stops.Add(new Stop(wedge, end, curve.Value(first + last - t), curve.Value(t - way * (last - first) / 16), outward, [.. faces]));

            // How far a face looks out of the end, by its normal nearest it
            double Way(Face face, out Point3D foot) => Foot(SurfaceOf(face), end, out _, out foot, out Vector3D up) ? Outward(face, up).Dot(outward) : 0;

            bool Looks(Face face, out Point3D foot) => Way(face, out foot) > Stop.Leaves;

            IEnumerable<Face> Across(Face face, int turn) => neighbours.Edges(face).Where(e => Turn(neighbours, e) == turn).SelectMany(e => neighbours.Faces(e)).Where(f => !f.IsSame(face));
        }
        return [.. stops];
    }

    // How far a point is off an edge: by search on a curve, as here only the nearest of a few is wanted, and the engine's distance costs far more
    private static double Off(Edge edge, EdgeCurveAdaptor curve, in Point3D at) =>
        curve.GetType() is CurveKind.Line or CurveKind.Circle ? Distance(at, edge) : (Nearest(edge, curve, at) - at).Magnitude;

    // The point of an edge nearest another
    private static Point3D Nearest(Edge edge, EdgeCurveAdaptor curve, in Point3D at)
    {
        Tool.Range(edge, out double first, out double last);
        if (curve.GetType() == CurveKind.Line)
        {
            return curve.Value(Math.Clamp(ElCLib.Parameter(curve.Line(), at), first, last));
        }
        double each = (last - first) / 16, t = first, least = double.PositiveInfinity;
        Point3D nearest = default;
        for (int i = 0; i <= 16; i++)
        {
            Try(first + each * i, at);
        }
        for (double step = each / 2; step > 1e-9 * (last - first); step /= 2)
        {
            double here = t;
            Try(Math.Max(first, here - step), at);
            Try(Math.Min(last, here + step), at);
        }
        return nearest;

        void Try(double there, in Point3D from)
        {
            Point3D point = curve.Value(there);
            if (point.DistanceTo(from) is var off && off < least)
            {
                (t, least, nearest) = (there, off, point);
            }
        }
    }

    // The faces that can be reached from one across smooth edges alone
    private static HashSet<Shape> SmoothFrom(Neighbours neighbours, Face from) => ReachedFrom(neighbours, from, edge => Turn(neighbours, edge) == 0);

    // And across those that turn so little that the algorithm rolls on over them (decision 95004)
    private static HashSet<Shape> RunsOnFrom(Neighbours neighbours, Face from) =>
        ReachedFrom(neighbours, from, edge => Turn(neighbours, edge) == 0 || RollsOver(neighbours, edge));

    private static bool RollsOver(Neighbours neighbours, Edge edge) => neighbours.Faces(edge) is [var one, var other] && global::Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(edge, one, other);

    private static HashSet<Shape> ReachedFrom(Neighbours neighbours, Face from, Func<Edge, bool> across)
    {
        var found = new HashSet<Shape>(ShapeHasher.Instance) { from };
        var next = new Queue<Face>([from]);
        while (next.TryDequeue(out Face face))
        {
            foreach (Edge edge in face.AllEdges())
            {
                foreach (Face other in neighbours.Faces(edge).Where(f => !found.Contains(f) && across(edge)))
                {
                    found.Add(other);
                    next.Enqueue(other);
                }
            }
        }
        return found;
    }

    // How far a point is off a face's surface, by its normal's side
    private static double SideOf(FaceSurfaceAdaptor surface, in Point3D at) =>
        Foot(surface, at, out _, out Point3D on, out Vector3D up) ? (at - on).Dot(up) : 0;

    // The side of a surface an edge blended is on: its point nearest, or where that is on the surface, as at the end the surface is at, the first off it going on along
    // the edge from there, ever further. Not its middle: that of an arc of more than half a circle may be past the wall it ends at (decision 87805)
    private static double EdgeSide(Wedge wedge, FaceSurfaceAdaptor surface, in Point3D at, double near)
    {
        Tool.Range(wedge.Edge, out double first, out double last);
        var curve = new EdgeCurveAdaptor(wedge.Edge);
        Point3D from = at;
        double t = Enumerable.Range(0, 17).Select(i => first + (last - first) * i / 16).MinBy(t => (curve.Value(t) - from).Magnitude), side = SideOf(surface, curve.Value(t));
        for (double step = (last - first) / 1024; Math.Abs(side) <= near && step <= (last - first) / 2; step *= 2)
        {
            foreach (double there in new[] { t - step, t + step }.Where(p => p >= first && p <= last))
            {
                if (SideOf(surface, curve.Value(there)) is var its && Math.Abs(its) > Math.Abs(side))
                {
                    side = its;
                }
            }
        }
        return side;
    }

    // Whether only the faces beside the edges blended and those at their ends changed, those still there, and no face beside an edge goes on past its
    // end, so that there is nothing to ask. By what the history says was blended, as finding the chains again takes as long as a small fillet does
    private static bool Adjoins(Neighbours neighbours, ShapeHistory history, Made made, Face[] changed, double size)
    {
        var blended = new HashSet<Shape>(changed.SelectMany(static f => f.AllEdges()).Select(static e => (Shape)e).Where(e => history.Generated(e).Any(static g => g.Type == ShapeKind.Face)), ShapeHasher.Instance);
        var ends = new HashSet<Shape>(blended.SelectMany(static e => e.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
        var beside = new List<Face>();
        foreach (Face face in changed)
        {
            if (face.AllEdges().Any(e => blended.Contains(e)))
            {
                beside.Add(face);
            }
            else if (!face.AllVertices().Any(v => ends.Contains(v)) || !made.Left(face).Any())
            {
                return false;
            }
        }
        if (StandsPast(neighbours, blended, changed, size))
        {
            return false;
        }
        Edge[] turning = [.. blended.Select(static e => ShapeCasts.Edge(e)).Where(e => Turn(neighbours, e) != 0)];
        foreach (Edge edge in turning)
        {
            Tool.Range(edge, out double first, out double last);
            Point3D middle = new EdgeCurveAdaptor(edge).Value((first + last) / 2);
            IReadOnlyList<Face> own = neighbours.Faces(edge);
            foreach (Face end in edge.AllVertices().SelectMany(v => neighbours.Faces(v)).Where(f => !own.Any(b => b.IsSame(f))))
            {
                // A flat end with all of the edge's faces on its own side; anything else is asked
                if (neighbours.Normal(end) is not { } up || Tool.Pnt(end.AllVertices()[0]) is var on && !own.All(f => neighbours.Normal(f) is not null
                    && f.AllEdges().All(e => Within(e, on, up, Math.Sign((middle - on).Dot(new Vector3D(up)))))))
                {
                    return false;
                }
            }
        }
        return true;

        static bool Within(Edge edge, Point3D on, Direction3D up, int side)
        {
            var curve = new EdgeCurveAdaptor(edge);
            Tool.Range(edge, out double first, out double last);
            return side != 0 && (curve.GetType() == CurveKind.Line ? new[] { first, last } : [.. Enumerable.Range(0, 17).Select(i => first + (last - first) * i / 16)])
                .All(t => side * (curve.Value(t) - on).Dot(new Vector3D(up)) > -10 * Tolerance);
        }
    }

    // Whether something that changed may stand past a blended edge's end: two changed faces meet by it at an inside edge, or a smooth one as at a rounded foot, neither of them the edge's own.
    // What is cut off a lug is cut across its foot, whatever its shape and whatever else is blended; a wall that the edge ends at, or the next wall of an inside corner, meets the edge's own face (decision 88406)
    private static bool StandsPast(Neighbours neighbours, HashSet<Shape> blended, Face[] changed, double size)
    {
        var among = new HashSet<Shape>(changed.Select(static f => (Shape)f), ShapeHasher.Instance);
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        Edge[]? outer = null;
        foreach (Edge foot in changed.SelectMany(f => neighbours.Edges(f)))
        {
            if (!seen.Add(foot) || blended.Contains(foot) || Tool.Degenerated(foot) || neighbours.Faces(foot) is not { Count: 2 } two || !two.All(f => among.Contains(f)) || Turn(neighbours, foot) is not (0 or 1))
            {
                continue;
            }
            outer ??= [.. blended.Select(static e => ShapeCasts.Edge(e)).Where(e => Turn(neighbours, e) != 1)];
            if (outer.Any(e => !neighbours.Faces(e).Any(s => two.Any(f => f.IsSame(s))) && e.AllVertices().Any(v => Distance(Tool.Pnt(v), foot) <= ByEnd * size))
                && (Turn(neighbours, foot) == 1 || Rises(two[0], foot, two[1]) || Rises(two[1], foot, two[0])))
            {
                return true;
            }
        }
        return false;
    }

    // How many sizes from an edge's end something is by it: a blend of an edge as sharp as 20° takes to under six
    private const double ByEnd = 6;

    // How far past an outside edge's end the part is looked for, in sizes
    private const double PastBy = 0.01;

    private static bool ByAnEnd(Face face, Asked blend) =>
        blend.Reaches.Any(r => r.Edge.AllVertices().Any(v => Distance(Tool.Pnt(v), face) <= ByEnd * blend.Largest));

    private static Wedge WedgeOf(Neighbours neighbours, Edge edge) => new(edge, Turn(neighbours, edge), [.. neighbours.Faces(edge).Select(static f => (f, SurfaceOf(f)))]);

    // The faces the blend made, each with the wedges it closes
    private static List<Closer> Closers(Shape shape, Neighbours neighbours, ShapeWithHistory<Shape> result, Asked blend, Wedge[] wedges, HashSet<Shape> left)
    {
        var before = new HashSet<Surface?>(shape.AllFaces().Select(static f => Tool.Surface(f, out _)), ReferenceEqualityComparer.Instance);
        var of = new Dictionary<Shape, List<Wedge>>(ShapeHasher.Instance);
        foreach (Wedge wedge in wedges)
        {
            foreach (Shape from in wedge.Edge.AllVertices().Select(static v => (Shape)v).Prepend(wedge.Edge))
            {
                foreach (Shape face in result.History.Generated(from).Where(static g => g.Type == ShapeKind.Face))
                {
                    if (!of.TryGetValue(face, out List<Wedge>? own))
                    {
                        of[face] = own = [];
                    }
                    own.Add(wedge);
                }
            }
        }

        // What it fits is off by the tolerance asked, and more on a large ball
        double fit = Math.Max(blend.ReachesOf is RoundKind kind ? kind.Options.Tolerances.Approximation3D : 0, FitOff * blend.Largest);
        var closers = new Dictionary<Shape, Closer>(ShapeHasher.Instance);
        Face[] made = [.. result.Shape.AllFaces().Where(f => !before.Contains(Tool.Surface(f, out _)) && (of.ContainsKey(f) || !left.Contains(f)))];
        var after = new Neighbours(result.Shape);
        // A face that no edge is said to have made, as the flat one a blend stops at inside a feature, is of the edges whose faces it borders
        for (bool more = of.Count > 0; more;)
        {
            var found = made.Where(f => !of.ContainsKey(f))
                .Select(f => (Face: f, Of: after.Edges(f).SelectMany(e => after.Faces(e)).Where(o => of.ContainsKey(o)).SelectMany(o => of[o]).Distinct(ReferenceEqualityComparer.Instance).Cast<Wedge>().ToList()))
                .Where(static f => f.Of.Count > 0).ToArray();
            foreach ((Face face, List<Wedge> own) in found)
            {
                of[face] = own;
            }
            more = found.Length > 0;
        }
        foreach (Face face in made)
        {
            bool exact = SurfaceOf(face).GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus;
            closers[face] = new Closer(face, of.TryGetValue(face, out List<Wedge>? own) ? [.. own] : wedges, exact ? Tool.Tolerance(face) : Math.Max(fit, Tool.Tolerance(face)));
        }
        foreach (Closer closer in closers.Values)
        {
            Wire outer = Kerf.Engine.Topology.Tools.BrepTools.OuterWire(closer.Face);
            var outside = new HashSet<Shape>(outer.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
            var sides = new HashSet<(Surface?, Placement)>(closer.Wedges.SelectMany(static w => w.Sides).Select(static s => Placed(s.Face)), SamePlaced.Instance);
            foreach (Edge edge in after.Edges(closer.Face).Where(static e => !Tool.Degenerated(e)))
            {
                foreach (Face other in after.Faces(edge).Where(f => !f.IsSame(closer.Face)))
                {
                    Closer? next = closers.GetValueOrDefault(other);
                    closer.Ends.Add((edge, !outside.Contains(edge), next is null && (sides.Contains(Placed(other)) || Tangent(closer.Face, other, edge)),
                                     next is null ? other : null, next is null ? SurfaceOf(other) : null, next));
                }
            }
        }
        // The ball goes on along an edge that isn't of the chain, where a nick cuts that off: known by the two faces it is tangent to
        foreach (Closer closer in closers.Values)
        {
            var sides = new HashSet<(Surface?, Placement)>(closer.Wedges.SelectMany(static w => w.Sides).Select(static s => Placed(s.Face)), SamePlaced.Instance);
            var on = new HashSet<(Surface?, Placement)>(closer.Ends.Where(static e => e.Contact && e.Old is not null).Select(static e => Placed(e.Old!.Value)), SamePlaced.Instance);
            if (on.Count == 2 && !on.IsSubsetOf(sides))
            {
                closer.Wedges = [.. closer.Wedges, .. shape.AllEdges().Where(e => neighbours.Faces(e) is { Count: 2 } two && !SamePlaced.Instance.Equals(Placed(two[0]), Placed(two[1]))
                    && two.All(f => on.Contains(Placed(f)))).Select(e => WedgeOf(neighbours, e))];
            }
        }
        return [.. closers.Values];

        // Where a ball rests on the face, and doesn't end on it
        static bool Tangent(Face one, Face other, Edge edge)
        {
            Tool.Range(edge, out double first, out double last);
            Point3D middle = new EdgeCurveAdaptor(edge).Value((first + last) / 2);
            return Foot(SurfaceOf(one), middle, out _, out _, out Vector3D a) && Foot(SurfaceOf(other), middle, out _, out _, out Vector3D b)
                && a.Cross(b).Magnitude < 1e-3;
        }
    }

    // Points each way across a face that is gone, and along each of its edges
    private const int Close = 8;

    private static IEnumerable<Spot> Closely(Face face)
    {
        var surface = SurfaceOf(face);
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        foreach (Point2D uv in Across(face, Close))
        {
            yield return new Spot(face, surface.Value(uv.X, uv.Y), tolerance);
        }
        foreach (Edge edge in face.AllEdges().Where(static e => !Tool.Degenerated(e)))
        {
            Tool.Range(edge, out double first, out double last);
            var curve = new EdgeCurveAdaptor(edge);
            for (int i = 0; i < Close; i++)
            {
                yield return new Spot(face, curve.Value(first + (last - first) * (i + 0.5) / Close), Math.Max(tolerance, Tool.Tolerance(edge)));
            }
        }
    }

    // Points on the borders of what the result has of a face, inside the face as it was. A border with another piece of the face across it is no cut: a
    // part put together again may have a face in two. Nor is one with the same piece on both its sides: a seam, or a line a tool left where it only touched the face
    private static IEnumerable<Spot> Borders(Face face, Made made, HashSet<Shape> edges)
    {
        FClass2d? was = null;
        FaceSurfaceAdaptor? remade = null;
        Face[] pieces = [.. made.Left(face)];
        foreach (Face left in pieces)
        {
            var sides = new Dictionary<Shape, int>(ShapeHasher.Instance);
            foreach (Edge use in left.SubShapes<Edge>(ShapeKind.Edge))
            {
                sides[use] = sides.GetValueOrDefault(use) + (use.Orientation is Orientation.Forward or Orientation.Reversed ? 1 : 2);
            }
            foreach (Edge edge in left.AllEdges().Where(e => !edges.Contains(e) && !Tool.Degenerated(e) && sides[e] == 1
                && !pieces.Any(p => !p.IsSame(left) && p.AllEdges().Any(o => o.IsSame(e)))))
            {
                if (Tool.CurveOnSurface(edge, left, out double first, out double last) is not { } along)
                {
                    continue;
                }
                was ??= new FClass2d(ShapeCasts.Face(face.Oriented(Orientation.Forward)), Math.Max(1e-7, Tool.Tolerance(edge)));
                var curve = new EdgeCurveAdaptor(edge);
                for (int i = 0; i < BorderSamples; i++)
                {
                    double t = first + (last - first) * (i + 0.5) / BorderSamples;
                    // One made again has parameters of its own
                    Point2D uv = along.Value(t);
                    if (!ReferenceEquals(Tool.Surface(left, out _), Tool.Surface(face, out _)) && !Foot(remade ??= SurfaceOf(face), curve.Value(t), out uv, out _, out _))
                    {
                        continue;
                    }
                    // One along the face's own old edge, where the blend comes just to it, is no cut either. The classifier can say In there, at the edge's vertex
                    Point3D at = curve.Value(t);
                    if (was.Perform(uv) == Containment.In && !face.AllEdges().Any(e => !Tool.Degenerated(e) && Distance(at, e) <= Math.Max(Tolerance, Math.Max(Tool.Tolerance(e), Tool.Tolerance(edge)))))
                    {
                        yield return new Spot(face, at, Math.Max(Tolerance, Tool.Tolerance(edge)));
                    }
                }
            }
        }
    }
}
