// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Features.Api;
using Kerf.Engine.Fillets;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Features;

// A draft checked where a drafted face runs smoothly into one that isn't drafted with it (decision 86405): an edge not marked
// smooth, as a loft's or a file's may not be, isn't followed by the draft, and the face beside keeps its surface. The turned
// face then meets that surface in two curves that start together at the neutral plane (a plane and the cylinder of a rounded
// corner: the two halves of an ellipse), one either side of where the old edge was. On the right one the face beside gives way;
// on the other it runs back across the old edge, over ground that was never its own, and stands past the turned face: a valid
// solid, within what the draft can change, and wrong. The engine takes either.
internal static class DraftSides
{
    private const int Samples = 9;

    /// <summary>The value the failure carries, how far the face was carried back, by which the modeling layer knows to pass its words on.</summary>
    internal const string CarriedBackKey = "carried-back";

    // The sine under which the faces are tangent: the two curves start together, and none on the wrong side is right. Above it,
    // up to ChFi3d's limit for a smooth run (0.1 radians), a face drafted outwards may carry the face beside back a little, until
    // that face turns away
    private const double Tangent = 1e-4;

    /// <summary>Whether a drafted face runs on smoothly into one left as it was, but for two in one plane: turned alone, it leaves a kink or a
    /// wrong solid (decision 88302).</summary>
    internal static bool LeavesTangent(Shape shape, IEnumerable<Face> drafted)
    {
        var neighbours = new FilletLimits.Neighbours(shape);
        Face[] turned = [.. drafted];
        return turned.Any(face => neighbours.Edges(face).Where(static e => !Tool.Degenerated(e)).Any(edge => neighbours.Faces(edge).Any(beside =>
            !turned.Any(t => t.IsSame(beside)) && !(Basis(Tool.Surface(face)) is PlaneSurface && Basis(Tool.Surface(beside)) is PlaneSurface) && ChFi3d.IsTangentFaces(edge, face, beside))));
    }

    /// <summary>
    /// A failure if a face of <paramref name="shape"/> that <paramref name="draft"/> left on its surface, tangent to a drafted
    /// one along an edge, was carried back across that edge; null if not, or where it can't be told.
    /// </summary>
    internal static Diagnostic? Problem(Shape shape, DraftAngle draft, IReadOnlyList<(Face Face, Surface Surface)> drafted)
    {
        if (drafted.Count == 0)
        {
            return null;
        }
        var moved = new HashSet<Shape>(drafted.Select(static d => (Shape)d.Face), ShapeHasher.Instance);
        var facesOf = new Dictionary<Shape, List<Face>>(ShapeHasher.Instance);
        foreach (Face face in shape.AllFaces())
        {
            foreach (Edge edge in face.AllEdges())
            {
                if (!facesOf.TryGetValue(edge, out List<Face>? of))
                {
                    facesOf.Add(edge, of = []);
                }
                if (!of.Any(f => f.IsSame(face)))
                {
                    of.Add(face);
                }
            }
        }
        foreach ((Face face, _) in drafted)
        {
            Cancellation.ThrowIfRequested();
            foreach (Edge edge in face.AllEdges())
            {
                if (Tool.Degenerated(edge) || !facesOf.TryGetValue(edge, out List<Face>? both) || both.Count != 2)
                {
                    continue;
                }
                Face beside = both[0].IsSame(face) ? both[1] : both[0];
                if (moved.Contains(beside) || Basis(Tool.Surface(beside)) is null or PlaneSurface || !ChFi3d.IsTangentFaces(edge, face, beside))
                {
                    continue;
                }
                if (CarriedBack(edge, face, beside, [.. draft.InternalModified(edge)]) is { } at)
                {
                    return Diagnostic.Error(FeatureDiagnostics.DraftFaceFailed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                            $"The draft's result is wrong: a drafted face runs smoothly into a face that wasn't drafted with it, as their edge isn't marked smooth, "
                            + $"and that face was carried back past the edge by up to {at.Distance:G3} mm, near {LocalFrame.Said(at.Point, "G6")}. Draft the faces it runs into along with it."))
                        .WithShapes([face, beside]).WithValue(CarriedBackKey, at.Distance);
                }
            }
        }
        return null;
    }

    // Where a new edge of the pair lies furthest on the wrong side of the old one, by the way from the old edge into the face beside,
    // and how far; null for nowhere
    private static (Point3D Point, double Distance)? CarriedBack(Edge edge, Face face, Face beside, IEnumerable<Shape> images)
    {
        if (Tool.Curve(edge, out double first, out double last) is not { } curve)
        {
            return null;
        }
        // The edge as it runs round the face beside: its left is the face's inside
        Edge there = default;
        foreach (Edge own in beside.Oriented(Orientation.Forward).AllEdges())
        {
            if (own.IsSame(edge))
            {
                there = own;
            }
        }
        Surface? old = Tool.Surface(face);
        if (there.IsDefault || old is null || Tool.CurveOnSurface(there, beside, out double f2, out double l2) is not { } pcurve || Tool.Surface(beside) is not { } surface)
        {
            return null;
        }
        double tolerance = Math.Max(Precision.Confusion(), Math.Max(Tool.Tolerance(edge), Math.Max(Tool.Tolerance(face), Tool.Tolerance(beside))));
        // The new edges' places, and how far each is off the drafted face's old surface: how far the draft moved the face there
        var places = new List<(Point3D Point, double Moved)>();
        foreach (Shape image in images)
        {
            if (image.Type != ShapeKind.Edge || Tool.Curve(ShapeCasts.Edge(image), out double from, out double to) is not { } made)
            {
                continue;
            }
            for (int i = 0; i < Samples; i++)
            {
                Point3D p = made.Value(from + (to - from) * i / (Samples - 1));
                ProjectPointOnSurface onOld = new(p, old, Precision.Confusion());
                places.Add((p, onOld.IsDone && onOld.NbPoints() > 0 ? onOld.LowerDistance() : 0));
            }
        }
        // By the neutral plane the draft hardly moves the face, and the curves of both sides are as near the old edge as rounding: across
        // a tangency a distance d apart shows as the root of 2 r d along the face beside (2e-6 for 2e-13 at a radius of 8). So only
        // places moved by more than the shape's tolerance are judged; by more than a quarter of the most, where that is less
        double least = Math.Min(tolerance, places.Count == 0 ? 0 : places.Max(static q => q.Moved) / 4);
        (Point3D Point, double Distance)? worst = null;
        foreach ((Point3D p, double by) in places)
        {
            if (by <= least)
            {
                continue;
            }
            // The nearest place on the old edge, or on its curve carried on, as a drafted edge can be longer than it was
            ProjectPointOnCurve near = new(p, curve);
            if (near.NbPoints() == 0)
            {
                continue;
            }
            double t = Math.Clamp(near.LowerDistanceParameter(), Math.Min(first, last), Math.Max(first, last));
            double t2 = f2 + (t - first) / (last - first) * (l2 - f2);
            Point2D uv = pcurve.Value(t2);
            surface.D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv), along = curve.DN(t, 1);
            if (there.Orientation == Orientation.Reversed)
            {
                along = along.Reversed();
            }
            Vector3D into = normal.Cross(along);
            if (!(into.Magnitude > Precision.Confusion() * Precision.Confusion()))
            {
                continue;
            }
            into = into.Normalized();
            double back = -new Vector3D(near.NearestPoint(), p).Dot(into);
            if (back <= (worst?.Distance ?? tolerance))
            {
                continue;
            }
            // Back past the old edge: right only while the face beside goes on parting from the drafted face's old surface as it
            // did at the edge
            if (NormalNear(old, near.NearestPoint()) is not { } oldAtEdge || NormalNear(old, p) is not { } oldHere || NormalNear(surface, p) is not { } besideHere)
            {
                continue;
            }
            double atEdge = into.Dot(oldAtEdge), here = (into - into.Dot(besideHere) * besideHere).Dot(oldHere);
            if (Math.Abs(atEdge) < Tangent || atEdge * here < 0)
            {
                worst = (p, back);
            }
        }
        return worst;
    }

    private static Vector3D? NormalNear(Surface surface, Point3D point)
    {
        ProjectPointOnSurface near = new(point, surface, Precision.Confusion());
        if (!near.IsDone || near.NbPoints() == 0)
        {
            return null;
        }
        near.LowerDistanceParameters(out double u, out double v);
        surface.D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return normal.Magnitude > Precision.Confusion() * Precision.Confusion() ? normal.Normalized() : null;
    }

    private static Surface? Basis(Surface? surface)
    {
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return surface;
    }
}
