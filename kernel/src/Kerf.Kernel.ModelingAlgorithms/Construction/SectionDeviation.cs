// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf: how far a sweep through several sections passes from them (decision 11801). A sweep through sections is meant to
/// pass through each, but nothing in OCCT's algorithm checks that it does, and for years it didn't along a spline (the
/// sections were placed at their arc length, where the sweep shows a blend of them). So after building, each section is
/// sampled and every sample measured to the swept shape.
/// </summary>
/// <remarks>
/// Each edge of a section is cut into <see cref="StepsPerEdge"/> equal steps of its parameter and sampled at their ends,
/// or, on a B-spline, each knot span into equal steps, at least <see cref="StepsPerSpan"/> and enough for
/// <see cref="StepsPerEdge"/> in all; a
/// vertex section is its point. A sample's distance to a face is the least of: its distance to the nearest of a grid of
/// <see cref="GridSize"/> by <see cref="GridSize"/> points over the face's parameter box that lies on the face, the
/// foot of a Gauss-Newton search for the nearest point of the surface started from there, where it falls on the face,
/// and its distance to the face's edges and vertices. Each is the distance to a point of the face, so the
/// least can only overstate the sample's true distance, never understate it, and it is exact wherever the local search
/// finds the nearest point, which from the nearest grid point it does on a smooth face. Only the largest of the samples'
/// distances is wanted, so a sample's search ends as soon as some face is no further than the largest so far, which can't
/// then change, and the face the last sample was nearest is tried first, as the next sample is most often on it.
/// Evidence, not proof, between the samples: a section that strays only between them isn't seen.
/// </remarks>
internal static class SectionDeviation
{
    /// <summary>
    /// The fewest steps each edge of a section is cut into: it is sampled at the ends of the steps, so at one more point
    /// than this.
    /// </summary>
    internal const int StepsPerEdge = 24;

    /// <summary>The fewest steps each knot span of a B-spline edge is cut into.</summary>
    internal const int StepsPerSpan = 3;

    /// <summary>
    /// The largest distance from a sample of any of <paramref name="sections"/> to <paramref name="swept"/>, and the index of
    /// the section it is on: (0, -1) for no samples.
    /// </summary>
    internal static (double Largest, int Section) Measure(in Shape swept, IReadOnlyList<Shape> sections)
    {
        var context = new IntersectionContext();
        var faces = new List<Patch>();
        for (var explorer = new Explorer(swept, ShapeType.Face); explorer.More(); explorer.Next())
        {
            faces.Add(new Patch((Face)explorer.Current(), context));
        }

        double largest = 0;
        int worst = -1, hint = 0;
        for (int i = 0; i < sections.Count; i++)
        {
            foreach (Point3D sample in Samples(sections[i]))
            {
                double distance = DistanceTo(sample, faces, context, worst < 0 ? -1 : largest, ref hint);
                if (worst < 0 || distance > largest)
                {
                    largest = distance;
                    worst = i;
                }
            }
        }
        return (largest, worst);
    }

    private static IEnumerable<Point3D> Samples(Shape section)
    {
        if (section.Type == ShapeType.Vertex)
        {
            yield return Tool.Pnt((Vertex)section);
            yield break;
        }
        for (var explorer = new Explorer(section, ShapeType.Edge); explorer.More(); explorer.Next())
        {
            Edge edge = (Edge)explorer.Current();
            Curve3D? curve = Tool.Curve(edge, out double first, out double last);
            if (Tool.Degenerated(edge) || curve is null)
            {
                for (var vertices = new Explorer(edge, ShapeType.Vertex); vertices.More(); vertices.Next())
                {
                    yield return Tool.Pnt((Vertex)vertices.Current());
                }
                continue;
            }
            foreach (double t in Steps(curve, first, last))
            {
                yield return curve.Value(t);
            }
        }
    }

    // The parameters an edge is sampled at: StepsPerEdge equal steps, or, on a B-spline, each knot span within the edge
    // cut into equal steps, at least StepsPerSpan and enough for StepsPerEdge in all, so a section of many spans isn't
    // sampled only at a few of them (a wave of 24 periods on a 480-span B-spline, 1e-2 off, measured 1.2e-15 at 25 points)
    private static IEnumerable<double> Steps(Curve3D curve, double first, double last)
    {
        var breaks = new List<double> { first };
        Curve3D basis = curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : curve;
        if (basis is BSplineCurve3D spline)
        {
            for (int i = 1; i <= spline.KnotCount; i++)
            {
                double knot = spline.Knot(i);
                if (knot > breaks[^1] && knot < last)
                {
                    breaks.Add(knot);
                }
            }
        }
        breaks.Add(last);
        int spans = breaks.Count - 1;
        int perSpan = Math.Max(StepsPerSpan, (StepsPerEdge + spans - 1) / spans);
        yield return first;
        for (int i = 0; i < spans; i++)
        {
            for (int k = 1; k <= perSpan; k++)
            {
                yield return k == perSpan ? breaks[i + 1] : breaks[i] + (breaks[i + 1] - breaks[i]) * k / perSpan;
            }
        }
    }

    // The sample's distance to the nearest face, or, once a face is found no further than enough, that face's distance
    private static double DistanceTo(in Point3D p, List<Patch> faces, IntersectionContext context, double enough, ref int hint)
    {
        double nearest = double.PositiveInfinity;
        int start = hint;
        for (int k = 0; k < faces.Count; k++)
        {
            int index = (start + k) % faces.Count;
            Patch face = faces[index];
            double distance = face.DistanceTo(p, context, Math.Min(enough, nearest));
            if (distance < nearest)
            {
                nearest = distance;
                hint = index;
            }
            if (nearest <= enough)
            {
                break;
            }
        }
        return nearest;
    }

    /// <summary>The number of grid points along each side of a face's parameter box.</summary>
    internal const int GridSize = 32;

    // A face, the grid of points over its parameter box and the local search on its surface
    private sealed class Patch
    {
        private readonly Face _face;
        private readonly Point3D[] _points;
        private readonly double[] _u, _v;
        private readonly FaceSurfaceAdaptor _surface;
        private readonly double _u0, _u1, _v0, _v1;

        public Patch(Face face, IntersectionContext context)
        {
            _face = face;
            FaceSurfaceAdaptor surface = context.SurfaceAdaptor(face);
            _surface = surface;
            context.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            (_u0, _u1, _v0, _v1) = (u0, u1, v0, v1);
            _points = new Point3D[GridSize * GridSize];
            _u = new double[GridSize];
            _v = new double[GridSize];
            for (int i = 0; i < GridSize; i++)
            {
                _u[i] = u0 + (u1 - u0) * i / (GridSize - 1);
                _v[i] = v0 + (v1 - v0) * i / (GridSize - 1);
            }
            for (int i = 0; i < GridSize; i++)
            {
                for (int j = 0; j < GridSize; j++)
                {
                    _points[i * GridSize + j] = surface.Value(_u[i], _v[j]);
                }
            }
        }

        // The distance from the sample to the surface's point at the end of a Gauss-Newton search for the nearest from (u, v),
        // kept within the parameter box: a point of the surface whether or not the search finds the nearest, and computed
        // with nothing allocated, as it runs for every sample (OCCT's Extrema_GenLocateExtPS allocates its solver each time)
        private double Foot(in Point3D p, ref double u, ref double v)
        {
            double du = _u1 - _u0, dv = _v1 - _v0;
            for (int iteration = 0; iteration < 20; iteration++)
            {
                var d = _surface.EvalD2(u, v);
                var r = new Vector3D(d.Point.X - p.X, d.Point.Y - p.Y, d.Point.Z - p.Z);
                double gu = r.Dot(d.D1U), gv = r.Dot(d.D1V);
                double huu = d.D1U.Dot(d.D1U), hvv = d.D1V.Dot(d.D1V), huv = d.D1U.Dot(d.D1V);
                double det = huu * hvv - huv * huv;
                if (!(det > 1e-300))
                {
                    break;
                }
                double stepU = -(hvv * gu - huv * gv) / det, stepV = -(huu * gv - huv * gu) / det;
                double nu = Math.Clamp(u + stepU, _u0, _u1), nv = Math.Clamp(v + stepV, _v0, _v1);
                bool settled = Math.Abs(nu - u) <= 1e-13 * Math.Max(du, 1) && Math.Abs(nv - v) <= 1e-13 * Math.Max(dv, 1);
                (u, v) = (nu, nv);
                if (settled)
                {
                    break;
                }
            }
            return p.DistanceTo(_surface.Value(u, v));
        }

        // The sample's distance to the face; its boundary is measured only where the surface's points are further than below
        public double DistanceTo(in Point3D p, IntersectionContext context, double below)
        {
            int best = 0;
            double bestSquare = double.PositiveInfinity;
            for (int k = 0; k < _points.Length; k++)
            {
                double square = p.SquareDistanceTo(_points[k]);
                if (square < bestSquare)
                {
                    bestSquare = square;
                    best = k;
                }
            }
            double u = _u[best / GridSize], v = _v[best % GridSize];
            double nearest = double.PositiveInfinity;
            if (context.IsPointInOnFace(_face, new Point2D(u, v)))
            {
                nearest = Math.Sqrt(bestSquare);
            }
            double foot = Foot(p, ref u, ref v);
            if (foot < nearest && context.IsPointInOnFace(_face, new Point2D(u, v)))
            {
                nearest = foot;
            }
            if (nearest <= below)
            {
                return nearest;
            }
            // The face's nearest point may be on its boundary, which a search on its surface doesn't find
            for (var edges = new Explorer(_face, ShapeType.Edge); edges.More(); edges.Next())
            {
                Edge edge = (Edge)edges.Current();
                if (Tool.Degenerated(edge) || Tool.Curve(edge, out _, out _) is null)
                {
                    continue;
                }
                var onCurve = context.ProjPC(edge);
                onCurve.Perform(p);
                if (onCurve.NbPoints() > 0)
                {
                    nearest = Math.Min(nearest, onCurve.LowerDistance());
                }
            }
            for (var vertices = new Explorer(_face, ShapeType.Vertex); vertices.More(); vertices.Next())
            {
                nearest = Math.Min(nearest, p.DistanceTo(Tool.Pnt((Vertex)vertices.Current())));
            }
            return nearest;
        }
    }
}
