// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Library;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 97001: an edge BRepLib.SameParameter flags SameParameter has a tolerance at least the distance between its
/// 3D curve and each of its curves on faces at the same parameter, measured here independently (every knot of both
/// curves with 4,000 points a span between them, and 200,000 even points).
/// </summary>
public class BRepLibSameParameterHonestTests
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    private static double Dense(in Edge edge, in Face face)
    {
        Curve3D curve = Tool.Curve(edge, out double first, out double last)!;
        Curve2D onFace = Tool.CurveOnSurface(edge, face, out double pf, out double pl)!;
        Surface surface = Tool.Surface(face)!;
        var ts = new List<double> { first, last };
        foreach (object c in new object[] { curve, onFace })
        {
            IEnumerable<double> knots = c switch { BSplineCurve3D b => b.Knots, BSplineCurve2D b => b.Knots, _ => [] };
            ts.AddRange(knots.Where(k => k > first && k < last));
        }
        ts.Sort();
        var all = new List<double>();
        for (int s = 0; s + 1 < ts.Count; s++)
        {
            for (int i = 0; i <= 4000; i++)
            {
                all.Add(ts[s] + (ts[s + 1] - ts[s]) * i / 4000);
            }
        }
        for (int i = 0; i <= 200_000; i++)
        {
            all.Add(first + (last - first) * i / 200_000);
        }
        double worst = 0;
        foreach (double t in all)
        {
            Point2D uv = onFace.Value(Math.Clamp(t, Math.Min(pf, pl), Math.Max(pf, pl)));
            worst = Math.Max(worst, curve.Value(t).DistanceTo(surface.Value(uv.X, uv.Y)));
        }
        return worst;
    }

    // An edge on the plane z = 0 whose 3D curve and curve on the face are both straight along x over [0, 2], the curve
    // on the face at one speed and the 3D curve at one speed to the kink and three times as fast after it
    private static (Edge Edge, Face Face) KinkedEdge(double kink)
    {
        double after = 3.0 * (2.0 - kink), length = kink + after;
        var curve = new BSplineCurve3D(A(new Point3D(0, 0, 0), new Point3D(kink / 2, 0, 0), new Point3D(kink, 0, 0),
                                         new Point3D(kink + after / 2, 0, 0), new Point3D(length, 0, 0)),
                                       A(0.0, kink, 2.0), A(3, 2, 3), 2);
        var onFace = new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(length, 0)), A(0.0, 2.0), A(2, 2), 1);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, curve, 1e-7);
        Vertex start = new(), end = new();
        builder.MakeVertex(ref start, new Point3D(0, 0, 0), 1e-7);
        builder.MakeVertex(ref end, new Point3D(length, 0, 0), 1e-7);
        builder.Add(edge, start.Oriented(Orientation.Forward));
        builder.Add(edge, end.Oriented(Orientation.Reversed));
        builder.UpdateEdge(edge, onFace, face, 1e-7);
        builder.Range(edge, 0, 2);
        builder.SameParameter(edge, false);
        return (edge, face);
    }

    [Theory]
    [InlineData(0.97)]
    [InlineData(1.33)]
    [InlineData(0.013)]
    [InlineData(1.9871)]
    public void A_kinked_edge_states_its_distance_or_is_left_unflagged(double kink)
    {
        (Edge edge, Face face) = KinkedEdge(kink);
        BrepLibrary.SameParameter(edge, 1e-7);
        double dense = Dense(edge, face);
        Assert.True(!Tool.SameParameter(edge) || Tool.Tolerance(edge) >= dense,
                    $"kink at {kink}: tolerance {Tool.Tolerance(edge):G6}, its curve on the face {dense:G6} from it");
        Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
        Assert.True(!Tool.SameParameter(edge) || Tool.Tolerance(v1) >= Tool.Tolerance(edge) && Tool.Tolerance(v2) >= Tool.Tolerance(edge));
    }
}
