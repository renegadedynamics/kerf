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
                // The feet found by stepping from the corner, which costs next to nothing; the kernel's own distance has the last word
                if (OffTheBall(patch, corner, around, radii, false) > PatchOffBall)
                {
                    worst = Math.Max(worst, OffTheBall(patch, corner, around, radii, true));
                }
            }
            if (worst > PatchOffBall)
            {
                _badvertices.Append(corner);
                _hasresult = false;
                _done = false;
            }
        }
    }

    // How far the balls that touch the patch at its middle, and half way from there to the middle of each edge, are from resting on
    // two of the faces: the most, as a share of the radius
    private static double OffTheBall(Face patch, Vertex corner, List<Face> around, List<double> radii, bool exact)
    {
        List<Point2D> edge = [];
        for (Explorer edges = new(patch, ShapeKind.Edge); edges.More(); edges.Next())
        {
            var curve = Tool.CurveOnSurface(ShapeCasts.Edge(edges.Current()), patch, out double first, out double last);
            if (curve is not null)
            {
                edge.Add(curve.Value((first + last) / 2));
            }
        }
        if (edge.Count == 0)
        {
            return 0.0;
        }
        Point2D middle = new(edge.Average(p => p.X), edge.Average(p => p.Y));
        var surface = Tool.Surface(patch);
        int side = 0; // the balls' side of the patch, found at its middle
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
            int[] ways = side == 0 ? [-1, 1] : [side];
            foreach (double radius in radii.Distinct())
            {
                foreach (int way in ways)
                {
                    double off = OffRest(p + way * radius * normal, radius);
                    if (off < least)
                    {
                        (least, side) = (off, way);
                    }
                }
            }
            return least;
        }

        // How far a ball is from resting on the second nearest of the faces, as a share of its radius
        double OffRest(Point3D centre, double radius)
        {
            double nearest = double.PositiveInfinity, second = double.PositiveInfinity;
            foreach (Face face in around)
            {
                double off = Math.Abs((exact ? Distance(centre, face) : DistanceNear(centre, face, corner)) - radius) / radius;
                (nearest, second) = off < nearest ? (off, nearest) : (nearest, Math.Min(second, off));
            }
            return second;
        }
    }

    private static double Distance(Point3D p, Face face)
    {
        var distance = new DistanceShapeShape(new MakeVertex(p).InternalVertex(), face);
        return distance.IsDone && distance.SolutionCount > 0 ? distance.Value() : double.PositiveInfinity;
    }

    // The distance to the face's surface, carried on past the face, at the foot reached from the corner; infinite where none is
    private static double DistanceNear(Point3D p, Face face, Vertex corner)
    {
        var surface = Tool.Surface(face);
        Point2D uv = Tool.Parameters(corner, face);
        double u = uv.X, v = uv.Y;
        for (int i = 0; i < 20; i++)
        {
            surface.D1(u, v, out Point3D foot, out Vector3D du, out Vector3D dv);
            Vector3D to = new(foot, p);
            double a = du.Dot(du), b = du.Dot(dv), c = dv.Dot(dv), det = a * c - b * b;
            if (!(det > 1e-12 * a * c))
            {
                break;
            }
            double alongU = to.Dot(du), alongV = to.Dot(dv);
            double stepU = (alongU * c - alongV * b) / det, stepV = (alongV * a - alongU * b) / det;
            if ((stepU * du + stepV * dv).Magnitude < 1e-4 * to.Magnitude)
            {
                return to.Magnitude;
            }
            u += stepU;
            v += stepV;
        }
        return double.PositiveInfinity;
    }
}
