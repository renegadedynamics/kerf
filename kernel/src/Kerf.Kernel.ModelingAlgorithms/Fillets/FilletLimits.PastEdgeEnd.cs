// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Extrema;
using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Api;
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
    /// corner of the chamfer's face, or of the patch filled in at that end, is behind them all, or for a concave edge in front of them all. Looks only at ends at walls, which the
    /// builder noted, so other chamfers pay nothing.
    /// </summary>
    public static IEnumerable<Diagnostic> PastEdgeEnds(MakeChamfer chamfer)
    {
        foreach (FilletBuilderBase.WalledEnd end in chamfer.InternalBuilder()._walledEnds)
        {
            Point3D at = Tool.Pnt(end.End);
            Point3D[] ends = [.. end.Edge.AllVertices().Select(static v => Tool.Pnt(v))];
            double most = chamfer.Generated(end.Edge).Concat(chamfer.Generated(end.End)).SelectMany(static f => f.AllVertices()).Select(static v => Tool.Pnt(v))
                .Where(p => ends.All(e => p.DistanceTo(at) <= p.DistanceTo(e)))
                .Select(p => end.Walls.Min(w => Behind(w, p) * (end.Convex ? 1 : -1))).DefaultIfEmpty(0).Max();
            if (most > PastWallBy)
            {
                yield return Diagnostic.Warning(FilletDiagnostics.PastEdgeEnd,
                    $"The chamfer runs on past the end of its edge at {At(at)}, {most:G4} past the wall the edge ends at there: it should stop at "
                    + "that wall, which can't be done here yet.")
                    .WithShapes([end.Edge, .. end.Walls]);
            }
        }
    }

    /// <summary>
    /// What is said of a blend that went on past an end of its edge into the rest of that edge, which wasn't asked for (decision 95008): a notch breaks an
    /// edge in two, and one it is shallower than goes on behind it. An edge between the same two surfaces as one asked for that lost a point past that one's
    /// end is the rest of it. The points another edge asked for reaches are that one's to take. A failure where a face of the rest is gone whole, else a warning.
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
            (Edge Edge, double Reach)[] same = [.. blend.Reaches.Where(r => !Tool.Degenerated(r.Edge) && neighbours.Faces(r.Edge) is [var a, var b]
                && ((OneGround(a, one) && OneGround(b, other)) || (OneGround(a, other) && OneGround(b, one))))];
            if (same.Length == 0 || Turn(neighbours, edge) == 0)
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
                    : Diagnostic.Warning(FilletDiagnostics.PastEdgeEnd, $"{start}, and {(Turn(neighbours, edge) < 0 ? "takes from" : "fills in")} the rest of that edge too, at {At(at)}, which wasn't asked for: "
                        + $"more is changed than along the edge's own length. A smaller {SizeName(blend)} may stop at its end.")
                        .WithShapes([.. blend.Edges.Select(static e => (Shape)e), edge]);
            }
        }
        return null;

        // One face, or two on one surface, as a notch leaves of a face it goes right across
        bool OneGround(Face a, Face b) => a.IsSame(b) || (Tool.Surface(a, out _) is { } && Placed(a) is var x && Placed(b) is var y && ReferenceEquals(x.Surface, y.Surface) && x.At.Equals(y.At))
            || (neighbours.Normal(a) is { } n && neighbours.Normal(b) is { } m && n.AngleRadiansTo(m) <= 1e-9
                && Math.Abs(new Vector3D(Tool.Pnt(a.AllVertices()[0]), Tool.Pnt(b.AllVertices()[0])).Dot(new Vector3D(n))) <= 10 * Tolerance);

        bool PastItsEnd(Edge asked, in Point3D at) => Nearest(asked, new EdgeCurveAdaptor(asked), at) is var nearest
            && asked.AllVertices() is { Length: 2 } ends && ends.Any(v => Tool.Pnt(v).DistanceTo(nearest) <= 10 * Tolerance + Tool.Tolerance(v));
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
