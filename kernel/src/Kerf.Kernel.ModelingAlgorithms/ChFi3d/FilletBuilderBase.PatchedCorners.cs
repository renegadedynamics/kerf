// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

#nullable disable warnings

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Fillets.Builder_0;

namespace Kerf.Engine.Fillets;

// Kerf (decision 86505): the corners of two rounds that were filled with a patch, checked against the ball. Not a port.
internal partial class FilletBuilderBase
{
    /// <summary>
    /// The furthest a patch at a corner of two rounds may be from where the rounds' own ball would leave it, as a share of the
    /// radius: right patches measured up to 0.033 of it, wrong ones from 0.075.
    /// </summary>
    private const double PatchOffBall = 0.05;

    // A patch where two rounds of constant radius meet at a corner of three edges, all convex or all concave, stands for the skin
    // the rolling ball leaves there, so a ball of one of the radii that touches it rests on two of the faces round the corner.
    // Where a patch isn't so, the corner is one that couldn't be built, and is refused as such. Where the edges differ the patch
    // joins a convex round to a concave one, or goes round an edge, and isn't checked
    private void RefusePatchesOffTheBall()
    {
        for (int j = 1; j <= _vDataMap.Extent(); j++)
        {
            Vertex corner = _vDataMap.FindKey(j);
            if (!_eviMap.ContainsKey(corner) || ChFi3d_NumberOfSharpEdges(corner, _veMap, _efMap) != 3)
            {
                continue;
            }
            List<double> radii = [];
            int rounds = 0;
            for (NCollection_List<Stripe>.Iterator it = new(_vDataMap[j]); it.More(); it.Next(), rounds++)
            {
                if (it.Value().Spine() is FilSpine spine && spine.IsConstant()
                    && spine.Status(spine.FirstVertex().IsSame(corner)) == State.AllSame)
                {
                    radii.Add(spine.Radius());
                }
            }
            if (rounds != 2 || radii.Count != 2)
            {
                continue;
            }
            List<Face> around = [];
            for (NCollection_List<Shape>.Iterator it = new(_vfMap[corner]); it.More(); it.Next())
            {
                Face face = ShapeCasts.Face(it.Value());
                if (!around.Exists(f => f.IsSame(face)))
                {
                    around.Add(face);
                }
            }
            List<Face> patches = [];
            foreach (int surface in _eviMap[corner])
            {
                foreach (Shape made in _coup.NewFaces(surface))
                {
                    patches.Add(ShapeCasts.Face(made));
                }
            }
            double worst = 0.0;
            foreach (Face patch in patches)
            {
                worst = Math.Max(worst, OffTheBall(patch, around, radii));
            }
            if (worst > PatchOffBall)
            {
                _badvertices.Append(corner);
                _hasresult = false;
                _done = false;
            }
        }
    }

    // How far the balls that touch the patch at its middle, and half way from there to its edges, are from resting on two of the
    // faces: the most, as a share of the radius
    private static double OffTheBall(Face patch, List<Face> around, List<double> radii)
    {
        List<Point2D> edge = [];
        for (Explorer edges = new(patch, ShapeKind.Edge); edges.More(); edges.Next())
        {
            var curve = Tool.CurveOnSurface(ShapeCasts.Edge(edges.Current()), patch, out double first, out double last);
            if (curve is not null)
            {
                edge.Add(curve.Value(first + (last - first) / 4));
                edge.Add(curve.Value(last - (last - first) / 4));
            }
        }
        if (edge.Count == 0)
        {
            return 0.0;
        }
        Point2D middle = new(edge.Average(p => p.X), edge.Average(p => p.Y));
        var surface = Tool.Surface(patch);
        double worst = Off(middle);
        foreach (Point2D p in edge)
        {
            worst = Math.Max(worst, Off(new((p.X + middle.X) / 2, (p.Y + middle.Y) / 2)));
        }
        return worst;

        double Off(Point2D uv)
        {
            surface.D1(uv.X, uv.Y, out Point3D p, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            if (normal.Magnitude < 1e-12)
            {
                return 0.0;
            }
            normal /= normal.Magnitude;
            double least = double.PositiveInfinity;
            foreach (double radius in radii)
            {
                foreach (double side in new[] { -radius, radius })
                {
                    Vertex centre = new MakeVertex(p + side * normal).InternalVertex();
                    double nearest = double.PositiveInfinity, second = double.PositiveInfinity;
                    foreach (Face face in around)
                    {
                        var distance = new DistanceShapeShape(centre, face);
                        double off = distance.IsDone && distance.SolutionCount > 0 ? Math.Abs(distance.Value() - radius) / radius : 0.0;
                        (nearest, second) = off < nearest ? (off, nearest) : (nearest, Math.Min(second, off));
                    }
                    least = Math.Min(least, second);
                }
            }
            return least;
        }
    }
}
