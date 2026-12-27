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
