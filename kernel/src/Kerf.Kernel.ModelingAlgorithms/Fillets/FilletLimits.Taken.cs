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

    // Whether a point was the blend's to take; over a thing past the edge's end it is, and is said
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
        // Two radii build what they did before the laws, and say where something that stood on the part is gone whole
        if (blend.By == Judged.TwoRadii)
        {
            var gone = new HashSet<Shape>(changed.Where(f => !beside.Contains(f) && !made.Left(f).Any()).Select(static f => (Shape)f), ShapeHasher.Instance);
            if (gone.Count > 0 && changed.FirstOrDefault(f => gone.Contains(f) && !GoesIn(neighbours, beside, gone, [f])) is { IsDefault: false } lost)
            {
                over = Said(lost, SpotsOn(lost, new HashSet<Shape>(ShapeHasher.Instance)) is { Count: > 0 } spots ? spots[0].At : Tool.Pnt(lost.AllVertices()[0]), false);
                return null;
            }
        }
        (Wedge Wedge, Kerf.Topology.Vertex End, FaceSurfaceAdaptor[] Faces)[] ends = [.. OpenEnds()];
        bool adjoining = changed.All(f => beside.Contains(f) || f.AllVertices().Any(v => corners.Contains(v)));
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
        var runsOn = new Dictionary<(Shape Side, Shape Face), bool>();
        var edges = new HashSet<Shape>(shape.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        foreach (Face face in changed.Where(f => !beside.Contains(f)))
        {
            Cancellation.ThrowIfRequested();
            if (SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) is not { } spots)
            {
                return Unchecked(blend);
            }
            foreach (Spot spot in spots)
            {
                Containment state = made.State(spot);
                if (state is not (Containment.In or Containment.Out))
                {
                    continue;
                }
                switch (Best(spot, state == Containment.In ? 1 : -1))
                {
                    case Taken.No when blend.By == Judged.Law:
                        return Lost(face, spot.At, state == Containment.In);
                    case Taken.No:
                        over = Said(face, spot.At, state == Containment.In);
                        return null;
                    case Taken.Over:
                        over ??= RunsOver(face, spot.At);
                        break;
                }
            }
            foreach (Spot spot in Borders(face, made, edges))
            {
                switch (Best(spot, 0))
                {
                    case Taken.No when blend.By == Judged.Law:
                        return Lost(face, spot.At, false);
                    case Taken.No:
                        over = Said(face, spot.At, false);
                        return null;
                    case Taken.Over:
                        over ??= RunsOver(face, spot.At);
                        break;
                }
            }
        }
        return null;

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

        // Over a face of the blend's that face says, and only elsewhere those near
        Taken Best(Spot spot, int way)
        {
            Taken best = Taken.No;
            foreach (Closer closer in closers)
            {
                Taken here = Takes(closer, spot, way, out bool over);
                if (over && here == Taken.Over)
                {
                    return here;
                }
                if (here > best)
                {
                    best = here;
                }
            }
            return best;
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
        Taken Takes(Closer closer, in Spot spot, int way, out bool within)
        {
            within = false;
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
                Taken here = within ? Under(closer, wedge, at, under!.Value, near) : Beyond(closer, wedge, spot.Face, at, under ?? at, near, way);
                best = here > best ? here : best;
                if (best == Taken.Yes)
                {
                    break;
                }
            }
            return best;
        }

        // Over the blend's face: past a face it ends on where both that point of the blend's and the edge are on the other side, and where the edge
        // alone is, the blend went on past the edge's end
        static Taken Under(Closer closer, Wedge wedge, in Point3D at, in Point3D under, double near)
        {
            Taken here = Taken.Yes;
            foreach (var end in closer.Ends.Where(static e => e.Old is not null && !e.Hole && !e.Contact))
            {
                double slack = near + Tool.Tolerance(end.Old!.Value), side = SideOf(end.OldSurface!, at);
                if (Math.Abs(side) <= slack || side * EdgeSide(wedge, end.OldSurface!, at, slack) >= 0)
                {
                    continue;
                }
                double own = SideOf(end.OldSurface!, under);
                if (Math.Abs(own) <= slack || own * side < 0)
                {
                    return Taken.No;
                }
                here = Taken.Over;
            }
            return here;
        }

        // Past the blend's face's border: over a hole through it, or where the wedge goes on to a face it ends on that leans out over it, or to where
        // another blend's begins
        Taken Beyond(Closer closer, Wedge wedge, Shape on, in Point3D at, in Point3D from, double near, int way)
        {
            Point3D there = from, here = at;
            (double Off, int I)[] off = [.. closer.Ends.Select((e, i) => (Distance(there, e.Edge), i))];
            if (off.Length == 0)
            {
                return Taken.No;
            }
            double least = off.Min(static o => o.Off);
            foreach ((double distance, int i) in off.Where(o => o.Off <= least + near))
            {
                var end = closer.Ends[i];
                bool open = end.Hole || (end.Next is { } next ? distance <= near || next.Wedges.Any(w => Between(w, on, here, near, way)) : !end.Contact || distance <= near);
                if (open && (end.Hole || end.Contact || end.Old is not { } old
                    || SideOf(end.OldSurface!, at) is var side && (Math.Abs(side) <= near + Tool.Tolerance(old) || side * EdgeSide(wedge, end.OldSurface!, at, near + Tool.Tolerance(old)) >= 0)))
                {
                    return Taken.Yes;
                }
            }
            return Taken.No;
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
