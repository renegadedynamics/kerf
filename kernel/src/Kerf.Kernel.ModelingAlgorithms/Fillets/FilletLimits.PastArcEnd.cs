// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

internal static partial class FilletLimits
{
    // How far off the arc's own blend a face past the arc's end may be and still be a fit of it, in shares of the blend's size
    private const double OffArc = 1e-3;

    /// <summary>
    /// The warning on a blend of a convex arc that goes on past the arc's end in a straight line, along its tangent, where it should go on round the arc's
    /// axis to the cut or the wall the arc ends at (decision 95501). It shows as a new face, made by the arc or its end or beside the arc's own and made by no
    /// other edge, that is off the arc's own turned about the axis. Not asked of an end where another edge is blended: such a face can be the corner's.
    /// </summary>
    private static Diagnostic? PastArcEnd(Shape shape, ShapeWithHistory<Shape> made, Asked blend)
    {
        // A round whose radius varies isn't a surface turned about the axis, and is measured against its own ball elsewhere
        if (blend.ReachesOf is RoundKind round && round.Edges.Any(static e => e.Varies))
        {
            return null;
        }
        Neighbours? read = null, after = null;
        HashSet<Shape>? accounted = null;
        foreach (Edge arc in shape.AllEdges())
        {
            Cancellation.ThrowIfRequested();
            if (!AreArcs([arc]) || FacesOf(arc) is not { Length: > 0 } own || ReadRim(read ??= new Neighbours(shape), arc, arc: true) is not { IsConvex: true })
            {
                continue;
            }
            Neighbours before = read;
            var curve = new EdgeCurveAdaptor(arc);
            Circle3D circle = curve.Circle();
            Point3D middle = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
            Vector3D towards = new(circle.Origin, middle), axis = new(circle.Axis.Direction);
            Face first = own.Length == 1 ? own[0] : own.MinBy(f => Distance(middle, f));
            var surface = new FaceSurfaceAdaptor(first);
            Neighbours around = after ??= new Neighbours(made.Shape);
            HashSet<Shape> known = accounted ??= Accounted();
            foreach (Face face in own.Concat(arc.AllVertices().SelectMany(v => FacesOf(v))).Concat(around.Edges(first).SelectMany(around.Faces).Where(f => !known.Contains(f))))
            {
                Point3D[] points = [.. face.AllEdges().Where(static e => !Tool.Degenerated(e)).SelectMany(static e => Nine(new EdgeCurveAdaptor(e)))];
                Vertex end = arc.AllVertices().MinBy(v => points.Min(p => p.DistanceTo(Tool.Pnt(v))));
                if (!face.IsSame(first) && points.Any(IsOff)
                    && before.Edges(end).All(e => e.IsSame(arc) || IsSeam(before, e) || FacesOf(e).Length == 0))
                {
                    bool wall = before.Edges(end).Any(e => Turn(before, e) > 0);
                    return Diagnostic.Warning(FilletDiagnostics.PastArcEnd,
                        $"The {blend.What} with a {SizeName(blend)} of {blend.Largest:G6} on {Edges(blend.Edges)} runs on straight past the end of an arc, at {At(Tool.Pnt(end))}, "
                        + $"and not on round it, so it takes less there than the {blend.What} made before the {(wall ? "wall was added" : "cut was made")} that the arc ends at. "
                        + $"Make it before that, or use a {(wall ? $"smaller {SizeName(blend)}" : $"{SizeName(blend)} below the cut's depth")}.")
                        .WithShapes([arc]);
                }
            }

            // Measured where the point comes to when it is turned about the axis to the arc's middle
            bool IsOff(Point3D p)
            {
                Vector3D out3D = new(circle.Origin, p);
                double height = out3D.Dot(axis), radius = (out3D - axis * height).Magnitude;
                return Math.Abs(SideOf(surface, circle.Origin.Translated(axis * height + towards * (radius / circle.Radius)))) > OffArc * blend.Largest;
            }
        }
        return null;

        Face[] FacesOf(Shape maker) => [.. made.History.Generated(maker).Where(static s => s.Type == ShapeKind.Face).Select(static s => ShapeCasts.Face(s))];

        static IEnumerable<Point3D> Nine(EdgeCurveAdaptor c) => Enumerable.Range(0, 9).Select(i => c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / 8));

        // The faces of the result that are the shape's own, or were made by an edge
        HashSet<Shape> Accounted() => new([.. shape.AllFaces().SelectMany(f => made.History.Modified(f).Append((Shape)f)), .. shape.AllEdges().SelectMany(e => made.History.Generated(e))],
                                          ShapeHasher.Instance);
    }
}
