// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

internal static partial class FilletLimits
{
    // Faces that turn by less than this across an edge, in radians, leave next to nothing to blend, and ChFi3d nothing at all (decision 2973)
    private const double LittleToBlend = 0.11;

    // Where along an edge it's looked for, as parts of its range: at no even places, where a seam or a crossing is likely
    private static readonly double[] Places = [0.07, 0.29, 0.53, 0.71, 0.93];

    /// <summary>
    /// The first of the edges asked for that the result still has, as sharp as it was and all along, or null (decision 95851). A Boolean can miss what a
    /// tool should take off or add: the result is a valid solid, and what a second Boolean says was taken misses the same, so the two agree. That the edge
    /// is still there doesn't depend on either. At each of the places asked an edge of the result has to pass within tolerance, between faces that face the
    /// way the first two did, to a tenth of the angle between them: the lines a blend ends on are smooth, or turn by less. One that is left in part isn't
    /// this: a round can end along an edge, or run on past it, and each says so itself.
    /// </summary>
    internal static Edge? LeftSharp(Shape before, Shape made, IEnumerable<Edge> blended)
    {
        Edge[] asked = [.. blended.Where(static e => !Tool.Degenerated(e))];
        if (asked.Length == 0)
        {
            return null;
        }
        // The shape's other edges are where they were, which isn't here
        var had = new HashSet<Shape>(before.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        had.ExceptWith(asked.Select(static e => (Shape)e));
        List<(Edge Edge, Box Box)> now = [];
        foreach (Edge edge in made.AllEdges())
        {
            if (!had.Contains(edge) && !Tool.Degenerated(edge))
            {
                var box = new Box();
                Bounds.Add(edge, ref box, false);
                now.Add((edge, box));
            }
        }
        Neighbours? was = null, sits = null;
        foreach (Edge edge in asked)
        {
            Cancellation.ThrowIfRequested();
            Tool.Range(edge, out double first, out double last);
            if (last > first && Places.All(place => Remains(edge, first + (last - first) * place)))
            {
                return edge;
            }
        }
        return null;

        bool Remains(Edge edge, double t)
        {
            Point3D at = new EdgeCurveAdaptor(edge).Value(t);
            foreach ((Edge other, Box box) in now)
            {
                double near = Math.Max(Tolerance, Tool.Tolerance(edge) + Tool.Tolerance(other));
                if (box.IsVoid || box.Distance(new Box(at, at)) > near || ParameterAt(other, at, near) is not { } u)
                {
                    continue;
                }
                was ??= new Neighbours(before);
                if (Sides(was, edge, t) is not { } then || Math.Atan2(then.One.Cross(then.Two).Magnitude, then.One.Dot(then.Two)) is var turn && turn < LittleToBlend)
                {
                    return false;
                }
                sits ??= new Neighbours(made);
                if (Sides(sits, other, u) is { } here
                    && ((Same(then.One, here.One, turn / 10) && Same(then.Two, here.Two, turn / 10)) || (Same(then.One, here.Two, turn / 10) && Same(then.Two, here.One, turn / 10))))
                {
                    return true;
                }
            }
            return false;
        }

        static bool Same(Vector3D one, Vector3D two, double angle) => Math.Atan2(one.Cross(two).Magnitude, one.Dot(two)) <= angle;

        // The outward normals of the two faces at an edge; null where it isn't between two
        static (Vector3D One, Vector3D Two)? Sides(Neighbours neighbours, Edge edge, double t)
        {
            IReadOnlyList<Face> faces = neighbours.Faces(edge);
            if (faces.Count != 2 || faces[0].IsSame(faces[1]))
            {
                return null;
            }
            Vector3D one = OutwardAt(faces[0], edge, t), two = OutwardAt(faces[1], edge, t);
            return one.Magnitude > 1e-12 && two.Magnitude > 1e-12 ? (one, two) : null;
        }

        // Where on an edge a point is; null where it's further off than this
        static double? ParameterAt(Edge edge, in Point3D at, double near)
        {
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter(), t;
            switch (curve.GetType())
            {
                case CurveKind.Line:
                    t = Math.Clamp(ElCLib.Parameter(curve.Line(), at), first, last);
                    break;
                case CurveKind.Circle:
                    t = ElCLib.InPeriod(ElCLib.Parameter(curve.Circle(), at), first, first + 2 * Math.PI);
                    t = t <= last ? t : t - last < first + 2 * Math.PI - t ? last : first;
                    break;
                default:
                    if (Tool.Curve(edge, out double from, out double to) is not { } own)
                    {
                        return null;
                    }
                    var projection = new ProjectPointOnCurve(at, own, from, to);
                    if (projection.NbPoints() == 0)
                    {
                        return null;
                    }
                    t = projection.LowerDistanceParameter();
                    break;
            }
            return curve.Value(t).DistanceTo(at) <= near ? t : null;
        }
    }

    /// <summary>The same of a whole result, whatever made it: the failure to give, or null.</summary>
    internal static Diagnostic? LeftSharpProblem(Shape before, Shape made, IEnumerable<Edge> blended, string what, string done)
    {
        // What a side's curve is fitted within is this check's own, not the result's to warn of
        using InexactFits.Scope fits = InexactFits.WatchIsolated();
        if (LeftSharp(before, made, blended) is not { } left)
        {
            return null;
        }
        return Diagnostic.Error(DiagnosticCode.InvalidResult, $"{what} is wrong: {Edges([left])} is left as it was, not {done}.").WithShapes([left]);
    }
}
