// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// What a blend may take (lane VRF; decision 81116): asked of what the result lost, and not of how a thing stood on the part, so no kind of
// thing can be missed. Between an edge's two faces and the face the blend made is a wedge, which ends where that face does. A blend takes the
// material in it at a convex edge, and fills it at a concave one; nothing else.
internal static partial class FilletLimits
{
    // An edge blended, its two faces and which way it turns
    private sealed record Wedge(Edge Edge, int Turn, (Face Face, FaceSurfaceAdaptor Surface)[] Sides);

    // A face the blend made: the wedges it closes, and the faces of the part or of the blend it ends on
    private sealed class Closer(Face face, Wedge[] wedges, double tolerance)
    {
        public Face Face => face;

        public Wedge[] Wedges => wedges;

        public double Tolerance => tolerance;

        public FaceSurfaceAdaptor Surface { get; } = new(face);

        // An edge on the inner wires is a hole's through the face, where the face would be if the hole weren't
        public List<(Edge Edge, bool Hole, bool Contact, Face? Old, FaceSurfaceAdaptor? OldSurface, Closer? Next)> Ends { get; } = [];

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

    /// <summary>
    /// A failure where the result lost something that isn't a blend's to take, whole or in part (decision 81116): a point of a face of the part that
    /// isn't on the result any more, or a point inside such a face where the result's own piece of it now ends, that is in none of the wedges between
    /// two faces beside an edge blended and the face the blend made of that edge. Null where only the faces beside the edges and those at their ends
    /// changed, at the cost of a lookup a face. For radii that vary only: by a law it's refused, by a radius to an end radius said in
    /// <paramref name="over"/>.
    /// </summary>
    private static Diagnostic? NotTheBlends(Shape shape, ShapeWithHistory<Shape> result, Asked blend, HashSet<Shape> proved, out Diagnostic? over)
    {
        over = null;
        var made = new Made(result.Shape);
        Face[] changed = [.. shape.AllFaces().Where(f => !made.Has(f) && !proved.Contains(f))];
        if (changed.Length == 0)
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        Wedge[] wedges = [.. blend.Reaches.Select(r => new Wedge(r.Edge, Turn(neighbours, r.Edge), [.. neighbours.Faces(r.Edge).Select(static f => (f, new FaceSurfaceAdaptor(f)))]))];
        var beside = new HashSet<Shape>(wedges.SelectMany(static w => w.Sides).Select(static s => (Shape)s.Face), ShapeHasher.Instance);
        var corners = new HashSet<Shape>(wedges.SelectMany(static w => w.Edge.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
        if (blend.By == Judged.Law && Elsewhere() is { } elsewhere)
        {
            return elsewhere;
        }
        HashSet<Shape>? gone = null;
        // Two radii build what they did before the laws, and say where something that stood on the part is gone whole
        if (blend.By == Judged.TwoRadii)
        {
            if (Gone().Count > 0 && changed.FirstOrDefault(f => Gone().Contains(f) && !GoesIn(neighbours, beside, Gone(), [f])) is { IsDefault: false } lost)
            {
                over = Said(lost, SpotsOn(lost, new HashSet<Shape>(ShapeHasher.Instance)) is { Count: > 0 } spots ? spots[0].At : Tool.Pnt(lost.AllVertices()[0]), false);
                return null;
            }
        }
        (Wedge Wedge, Kerf.Topology.Vertex End, FaceSurfaceAdaptor[] Faces)[] ends = [.. OpenEnds()];
        bool adjoining = changed.All(f => beside.Contains(f) || f.AllVertices().Any(v => corners.Contains(v)));
        var stops = new Dictionary<Wedge, Stop[]>(ReferenceEqualityComparer.Instance);
        var runsOn = new Dictionary<(Shape Side, Shape Face), bool>();
        if (adjoining && ends.Length == 0)
        {
            return null;
        }

        List<Closer> closers = Closers(shape, result, blend, wedges, beside);
        over = FillsPast();
        if (adjoining)
        {
            return null;
        }
        var edges = new HashSet<Shape>(shape.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        foreach (Face face in changed.Where(f => !beside.Contains(f)))
        {
            Cancellation.ThrowIfRequested();
            if (SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) is not { } spots)
            {
                return Unchecked(blend);
            }
            // What stands past an end and is gone whole is lost, and not only cut along with the edge
            bool whole = blend.By == Judged.Constant && !made.Left(face).Any();
            foreach ((Spot spot, int way) in Lacking(face, spots))
            {
                Taken taken = Best(spot, way);
                if (taken == Taken.No || (taken == Taken.Over && whole && !GoesIn(neighbours, beside, Gone(), [face])))
                {
                    if (blend.By != Judged.TwoRadii)
                    {
                        return Lost(face, spot.At, way == 1);
                    }
                    over = Said(face, spot.At, way == 1);
                    return null;
                }
                if (taken == Taken.Over)
                {
                    over ??= RunsOver(face, spot.At);
                }
            }
        }
        return null;

        HashSet<Shape> Gone() => gone ??= new HashSet<Shape>(changed.Where(f => !beside.Contains(f) && !made.Left(f).Any()).Select(static f => (Shape)f), ShapeHasher.Instance);

        // The points of a face that are buried (1), gone (−1) or on a border the blend cut in it (0)
        IEnumerable<(Spot Spot, int Way)> Lacking(Face face, List<Spot> spots)
        {
            foreach (Spot spot in spots)
            {
                if (made.State(spot) is var state and (Containment.In or Containment.Out))
                {
                    yield return (spot, state == Containment.In ? 1 : -1);
                }
            }
            foreach (Spot spot in Borders(face, made, edges))
            {
                yield return (spot, 0);
            }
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

        // The ends of the concave edges where no other blended edge goes on, with the faces the edge ends at
        IEnumerable<(Wedge, Kerf.Topology.Vertex, FaceSurfaceAdaptor[])> OpenEnds()
        {
            foreach (Wedge wedge in wedges.Where(static w => w.Turn > 0))
            {
                foreach (Kerf.Topology.Vertex end in wedge.Edge.AllVertices())
                {
                    if (!wedges.Any(w => !w.Edge.IsSame(wedge.Edge) && w.Edge.AllVertices().Any(v => v.IsSame(end))))
                    {
                        Face[] at = [.. shape.AllFaces().Where(f => !beside.Contains(f) && f.AllVertices().Any(v => v.IsSame(end)))];
                        if (at.Length > 0)
                        {
                            yield return (wedge, end, [.. at.Select(static f => new FaceSurfaceAdaptor(f))]);
                        }
                    }
                }
            }
        }

        // A fill in a concave edge changes only the faces beside it, where what it goes on over past the edge's end is of one of them, as a lug
        // flush with the floor: so its own borders are asked whether they pass every face the edge ends at (81124)
        Diagnostic? FillsPast()
        {
            foreach ((Wedge wedge, Kerf.Topology.Vertex end, FaceSurfaceAdaptor[] faces) in ends)
            {
                foreach (Closer closer in closers.Where(c => c.Wedges.Contains(wedge)))
                {
                    foreach (Edge border in closer.Ends.Select(static e => e.Edge))
                    {
                        Tool.Range(border, out double first, out double last);
                        var curve = new EdgeCurveAdaptor(border);
                        double slack = Tolerance + 2 * (closer.Tolerance + Tool.Tolerance(border));
                        for (int i = 0; i < BorderSamples; i++)
                        {
                            Point3D at = curve.Value(first + (last - first) * (i + 0.5) / BorderSamples);
                            if (faces.All(f => SideOf(f, at) is var side && Math.Abs(side) > slack && side * EdgeSide(wedge, f, at, slack) < 0)
                                && (at - Tool.Pnt(end)).Magnitude <= Distance(at, wedge.Edge) + slack)
                            {
                                return RunsOver(wedge.Sides.MinBy(s => Math.Abs(SideOf(s.Surface, at))).Face, at, true);
                            }
                        }
                    }
                }
            }
            return null;
        }

        // The best any wedge says
        Taken Best(Spot spot, int way)
        {
            Taken best = Taken.No;
            foreach (Closer closer in closers)
            {
                if (Takes(closer, spot, way) is var here && here > best)
                {
                    best = here;
                }
                if (best == Taken.Yes)
                {
                    break;
                }
            }
            return best;
        }

        // Past an end of the wedge's edge
        bool Past(Wedge wedge, in Point3D at, double near)
        {
            if (!stops.TryGetValue(wedge, out Stop[]? own))
            {
                stops[wedge] = own = Stops(neighbours, wedge, wedges, changed);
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

        Diagnostic RunsOver(Face face, in Point3D at, bool fills = false) =>
            Diagnostic.Warning(FilletDiagnostics.PastEdgeEnd,
                $"The {blend.What} with a {SizeName(blend)} of {blend.Largest:G6} on {Edges(blend.Edges)} goes on past the end of {(blend.Edges.Length == 1 ? "the edge" : "one")}, "
                + $"over what is level there with a face beside it, at {At(at)}, and {(fills ? "fills over" : "takes from")} that too. A smaller {SizeName(blend)} may keep clear of it.")
                .WithShapes([.. blend.Edges.Select(static e => (Shape)e), face]);

        Diagnostic Said(Face face, in Point3D at, bool buried) =>
            Diagnostic.Warning(FilletDiagnostics.ReachesFeature,
                $"{Start(blend)}: {(buried ? "the hollow" : "the one")} at {At(at)} may have part or all of it gone. A smaller {SizeName(blend)} may keep clear of it.")
                .WithShapes([.. blend.Edges.Select(static e => (Shape)e), face]);

        Diagnostic Lost(Face face, in Point3D at, bool buried) =>
            Diagnostic.Error(FilletDiagnostics.ReachesFeature,
                $"{Start(blend)}: {(buried ? "the hollow" : "the one")} at {At(at)} would be left with part or all of it gone. A smaller {SizeName(blend)} may keep clear of it.")
                .WithShapes([.. blend.Edges.Select(static e => (Shape)e), face]);

        // Whether a point is in a wedge the face closes. way: 1 where it was buried, −1 where it was taken off, 0 on a border the blend cut
        Taken Takes(Closer closer, in Spot spot, int way)
        {
            bool within = false;
            Point3D at = spot.At;
            double near = 2 * spot.Tolerance + closer.Tolerance;
            Taken best = Taken.No;
            Point3D? under = null;
            bool looked = false;
            foreach (Wedge wedge in closer.Wedges)
            {
                if (!Between(wedge, spot.Face, at, near, way))
                {
                    continue;
                }
                if (!looked)
                {
                    looked = true;
                    if (Foot(closer.Surface, at, out Point2D uv, out Point3D foot, out Vector3D normal))
                    {
                        if (way != 0 && way * (at - foot).Dot(Outward(closer.Face, normal)) > near)
                        {
                            return Taken.No;
                        }
                        (under, within) = (foot, closer.Inside.Value.Perform(uv) != Containment.Out);
                    }
                }
                Taken here = !within && !Beyond(closer, spot.Face, at, under ?? at, near, way) ? Taken.No : Past(wedge, at, near) ? Taken.Over : Taken.Yes;
                best = here > best ? here : best;
                if (best == Taken.Yes)
                {
                    break;
                }
            }
            return best;
        }

        // Past the blend's face's border: over a hole through it, or where the wedge goes on to a face it ends on that leans out over it, or to where
        // another blend's begins
        bool Beyond(Closer closer, Shape on, in Point3D at, in Point3D from, double near, int way)
        {
            Point3D there = from, here = at;
            (double Off, int I)[] off = [.. closer.Ends.Select((e, i) => (Distance(there, e.Edge), i))];
            double least = off.Length == 0 ? 0 : off.Min(static o => o.Off);
            foreach ((double distance, int i) in off.Where(o => o.Off <= least + near))
            {
                var end = closer.Ends[i];
                if (end.Hole || (end.Next is { } next ? distance <= near || next.Wedges.Any(w => Between(w, on, here, near, way)) : !end.Contact || distance <= near))
                {
                    return true;
                }
            }
            return false;
        }

        // Behind both faces of a convex edge, or before both of a concave one. A face that one of them runs on into smoothly is as that one, but
        // for part of something standing: there the blend has to have come to rest on the face itself
        bool Between(Wedge wedge, Shape on, in Point3D at, double near, int way)
        {
            if (wedge.Turn != 0 && wedge.Turn == -way)
            {
                return false;
            }
            int turn = wedge.Turn != 0 ? wedge.Turn : way;
            foreach ((Face side, FaceSurfaceAdaptor surface) in wedge.Sides)
            {
                if (turn != 0 && Foot(surface, at, out _, out Point3D foot, out Vector3D normal)
                    && turn * (at - foot).Dot(Outward(side, normal)) < -near - Tool.Tolerance(side) && !RunsOn(side, on))
                {
                    return false;
                }
            }
            return true;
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
    private sealed class Stop(Wedge wedge, Point3D end, Point3D inner, Vector3D along, (Face Face, bool Here, bool Blended)[] faces)
    {
        // Points along the way back to the edge
        private const int Steps = 8;

        private readonly FaceSurfaceAdaptor?[] _surfaces = new FaceSurfaceAdaptor?[faces.Length];

        // Whether a point is past the end: on the other side of one of its faces from the edge, the way back to the edge crossing that face's
        // surface where the part goes on through it, over a concave edge of the face or in a face the edge ends at
        public bool Passed(Neighbours neighbours, in Point3D at, double near)
        {
            for (int i = 0; i < faces.Length; i++)
            {
                (Face face, bool here, bool blended) = faces[i];
                double slack = near + Tool.Tolerance(face);
                FaceSurfaceAdaptor surface = _surfaces[i] ??= new FaceSurfaceAdaptor(face);
                double side = Side(at);
                if (Math.Abs(side) <= slack || side * Side(inner) >= 0 || (blended && side * wedge.Turn > 0))
                {
                    continue;
                }
                if (Crossing(at, side) is { } crossing && GoesOn(neighbours, face, surface, here, crossing, slack))
                {
                    return true;
                }

                double Side(in Point3D p) => Foot(surface, p, out _, out Point3D foot, out Vector3D normal) ? (p - foot).Dot(Outward(face, normal)) : 0;

                // Back along the edge to where it ends, to the edge, and on along that
                Point3D? Crossing(in Point3D from, double was)
                {
                    double past = (from - end).Dot(along);
                    Point3D[] way = past > 0 ? [from, from - past * along, end, inner] : [from, Nearest(wedge.Edge, from), inner];
                    for (int leg = 1; leg < way.Length; leg++)
                    {
                        Vector3D step = way[leg] - way[leg - 1];
                        for (int k = 1; k <= Steps; k++)
                        {
                            double high = (double)k / Steps, low = high - 1.0 / Steps, reached = Side(way[leg - 1] + high * step);
                            if (reached * was > 0 && Math.Abs(reached) > slack)
                            {
                                continue;
                            }
                            for (int halve = 0; halve < 40; halve++)
                            {
                                double middle = (low + high) / 2, there = Side(way[leg - 1] + middle * step);
                                (low, high) = there * was > 0 ? (middle, high) : (low, middle);
                            }
                            return way[leg - 1] + high * step;
                        }
                    }
                    return null;
                }
            }
            return false;
        }

        private static bool GoesOn(Neighbours neighbours, Face face, FaceSurfaceAdaptor surface, bool here, in Point3D at, double slack)
        {
            Point3D from = at;
            (double Off, Edge Edge)[] off = [.. neighbours.Edges(face).Where(static e => !Tool.Degenerated(e)).Select(e => (Distance(from, e), e))];
            double least = off.Length == 0 ? double.PositiveInfinity : off.Min(static o => o.Off);
            if (least > slack && Foot(surface, at, out Point2D uv, out _, out _)
                && new FClass2d(ShapeCasts.Face(face.Oriented(Orientation.Forward)), 1e-9).Perform(uv) == Containment.In)
            {
                return here;
            }
            foreach (Edge edge in off.Where(o => o.Off <= least + slack).Select(static o => o.Edge))
            {
                int turn = Turn(neighbours, edge);
                if (turn == 1 || (turn == 0 && neighbours.Faces(edge).Any(f => !f.IsSame(face) && SpotsOn(f, new HashSet<Shape>(ShapeHasher.Instance)) is { } spots && spots.Any(s => Above(face, edge, s.At)))))
                {
                    return true;
                }
            }
            return false;
        }
    }

    private static Stop[] Stops(Neighbours neighbours, Wedge wedge, Wedge[] wedges, Face[] changed)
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
                    foreach (Face other in neighbours.Faces(edge).Where(f => among.Contains(f) && !found.Contains(f)))
                    {
                        if (Turn(neighbours, edge) != 1)
                        {
                            found.Add(other);
                            faces.Add((other, false, false));
                            ask.Enqueue(other);
                        }
                    }
                }
            }
            stops.Add(new Stop(wedge, end, curve.Value(t - way * (last - first) / 16), way / along.Magnitude * along, [.. faces]));
        }
        return [.. stops];
    }

    // The point of an edge nearest another
    private static Point3D Nearest(Edge edge, in Point3D at)
    {
        Tool.Range(edge, out double first, out double last);
        var curve = new EdgeCurveAdaptor(edge);
        Point3D from = at;
        double each = (last - first) / 16, t = Enumerable.Range(0, 17).Select(i => first + each * i).MinBy(t => (curve.Value(t) - from).Magnitude);
        for (double step = each / 2; step > 1e-9 * (last - first); step /= 2)
        {
            double here = t;
            t = new[] { here, Math.Max(first, here - step), Math.Min(last, here + step) }.MinBy(t => (curve.Value(t) - from).Magnitude);
        }
        return curve.Value(t);
    }

    // The faces that can be reached from one across smooth edges alone
    private static HashSet<Shape> SmoothFrom(Neighbours neighbours, Face from)
    {
        var found = new HashSet<Shape>(ShapeHasher.Instance) { from };
        var next = new Queue<Face>([from]);
        while (next.TryDequeue(out Face face))
        {
            foreach (Edge edge in face.AllEdges())
            {
                foreach (Face other in neighbours.Faces(edge).Where(f => !found.Contains(f) && Turn(neighbours, edge) == 0))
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

    // The side of a surface an edge blended is on: its point nearest, or its middle where that is on the surface
    private static double EdgeSide(Wedge wedge, FaceSurfaceAdaptor surface, in Point3D at, double near)
    {
        Tool.Range(wedge.Edge, out double first, out double last);
        var curve = new EdgeCurveAdaptor(wedge.Edge);
        Point3D from = at;
        double t = Enumerable.Range(0, 17).Select(i => first + (last - first) * i / 16).MinBy(t => (curve.Value(t) - from).Magnitude);
        return SideOf(surface, curve.Value(t)) is var side && Math.Abs(side) > near ? side : SideOf(surface, curve.Value((first + last) / 2));
    }

    // The faces the blend made, each with the wedges it closes
    private static List<Closer> Closers(Shape shape, ShapeWithHistory<Shape> result, Asked blend, Wedge[] wedges, HashSet<Shape> beside)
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
        foreach (Face face in result.Shape.AllFaces().Where(f => !before.Contains(Tool.Surface(f, out _))))
        {
            bool exact = new FaceSurfaceAdaptor(face).GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus;
            closers[face] = new Closer(face, of.TryGetValue(face, out List<Wedge>? own) ? [.. own] : wedges, exact ? Tool.Tolerance(face) : Math.Max(fit, Tool.Tolerance(face)));
        }
        var after = new Neighbours(result.Shape);
        foreach (Closer closer in closers.Values)
        {
            Wire outer = Kerf.Engine.Topology.Tools.BrepTools.OuterWire(closer.Face);
            var outside = new HashSet<Shape>(outer.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
            var sides = new HashSet<Surface?>(closer.Wedges.SelectMany(static w => w.Sides).Select(static s => Tool.Surface(s.Face, out _)), ReferenceEqualityComparer.Instance);
            foreach (Edge edge in after.Edges(closer.Face).Where(static e => !Tool.Degenerated(e)))
            {
                foreach (Face other in after.Faces(edge).Where(f => !f.IsSame(closer.Face)))
                {
                    Closer? next = closers.GetValueOrDefault(other);
                    closer.Ends.Add((edge, !outside.Contains(edge), next is null && (sides.Contains(Tool.Surface(other, out _)) || Tangent(closer.Face, other, edge)),
                                     next is null ? other : null, next is null ? new FaceSurfaceAdaptor(other) : null, next));
                }
            }
        }
        return [.. closers.Values];

        // Where a ball rests on the face, and doesn't end on it
        static bool Tangent(Face one, Face other, Edge edge)
        {
            Tool.Range(edge, out double first, out double last);
            Point3D middle = new EdgeCurveAdaptor(edge).Value((first + last) / 2);
            return Foot(new FaceSurfaceAdaptor(one), middle, out _, out _, out Vector3D a) && Foot(new FaceSurfaceAdaptor(other), middle, out _, out _, out Vector3D b)
                && a.Cross(b).Magnitude < 1e-3;
        }
    }

    // Points on the borders of what the result has of a face, inside the face as it was
    private static IEnumerable<Spot> Borders(Face face, Made made, HashSet<Shape> edges)
    {
        FClass2d? was = null;
        foreach (Face left in made.Left(face))
        {
            foreach (Edge edge in left.AllEdges().Where(e => !edges.Contains(e) && !Tool.Degenerated(e)))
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
                    if (was.Perform(along.Value(t)) == Containment.In)
                    {
                        yield return new Spot(face, curve.Value(t), Math.Max(Tolerance, Tool.Tolerance(edge)));
                    }
                }
            }
        }
    }
}
