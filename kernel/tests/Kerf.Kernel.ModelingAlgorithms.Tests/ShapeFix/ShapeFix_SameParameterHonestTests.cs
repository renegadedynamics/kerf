// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 98101: ShapeFix_Edge.FixSameParameter states the curves it keeps by their distance as measured on every knot
/// span, never at ShapeAnalysis's 23 even points alone. Each figure is checked against an independent dense measure:
/// 200,000 even points, 2,000 a span of both curves' knots, and the five highest samples zoomed at 1,000 points each.
/// </summary>
public class ShapeFix_SameParameterHonestTests(ITestOutputHelper output)
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    private static double Dense(Curve3D curve, Curve2D onSurface, Surface surface, double first, double last)
    {
        double pf = onSurface.FirstParameter, pl = onSurface.LastParameter;
        double D(double t)
        {
            Point2D uv = onSurface.Value(Math.Clamp(t, Math.Min(pf, pl), Math.Max(pf, pl)));
            return curve.Value(t).DistanceTo(surface.Value(uv.X, uv.Y));
        }
        var br = new List<double> { first, last };
        foreach (object c in new object[] { curve, onSurface })
        {
            IEnumerable<double> knots = c switch { BSplineCurve3D b => b.Knots, BSplineCurve2D b => b.Knots, _ => [] };
            br.AddRange(knots.Where(k => k > first && k < last));
        }
        br.Sort();
        var ts = new List<double>();
        for (int i = 0; i <= 200_000; i++)
        {
            ts.Add(first + (last - first) * i / 200_000);
        }
        for (int s = 0; s + 1 < br.Count; s++)
        {
            for (int i = 0; i <= 2000; i++)
            {
                ts.Add(br[s] + (br[s + 1] - br[s]) * i / 2000);
            }
        }
        ts.Sort();
        double[] d = ts.Select(D).ToArray();
        double best = d.Max();
        foreach (int i in Enumerable.Range(0, d.Length).OrderByDescending(i => d[i]).Take(5))
        {
            double a = ts[Math.Max(0, i - 1)], b = ts[Math.Min(ts.Count - 1, i + 1)];
            for (int j = 0; j <= 1000; j++)
            {
                best = Math.Max(best, D(a + (b - a) * j / 1000));
            }
        }
        return best;
    }

    // A straight edge (0,0,0)-(length,0,0) on the plane z = 0 whose curve on the plane has a tooth of the height given, a
    // span 2 w wide at c (a narrow feature between the 23 even points), not SameParameter
    private static (Edge Edge, Face Face, PlaneSurface Plane) Toothed(double c, double height, double tol, double length = 2.0,
                                                                      double w = 5e-4, double weight = 1.0)
    {
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        var line = new BSplineCurve3D(A(new Point3D(0, 0, 0), new Point3D(length, 0, 0)), A(0.0, length), A(2, 2), 1);
        Curve2D onPlane = height == 0
            ? new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(length, 0)), A(0.0, length), A(2, 2), 1)
            : weight == 1.0
                ? new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(c - w, 0), new Point2D(c, height), new Point2D(c + w, 0), new Point2D(length, 0)),
                                     A(0.0, c - w, c, c + w, length), A(2, 1, 1, 1, 2), 1)
                : new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(c - w, 0), new Point2D(c, height), new Point2D(c + w, 0), new Point2D(length, 0)),
                                     A(1.0, 1.0, weight, 1.0, 1.0), A(0.0, c - w, c, c + w, length), A(2, 1, 1, 1, 2), 1);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, plane, 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, line, tol);
        Vertex v1 = new(), v2 = new();
        builder.MakeVertex(ref v1, new Point3D(0, 0, 0), tol);
        builder.MakeVertex(ref v2, new Point3D(length, 0, 0), tol);
        builder.Add(edge, v1.Oriented(Orientation.Forward));
        builder.Add(edge, v2.Oriented(Orientation.Reversed));
        builder.UpdateEdge(edge, onPlane, face, tol);
        builder.Range(edge, 0, length);
        builder.SameParameter(edge, false);
        return (edge, face, plane);
    }

    private double DenseOf(Edge edge, Face face, Surface plane)
    {
        Curve3D c3 = Tool.Curve(edge, out double f, out double l)!;
        Curve2D p = Tool.CurveOnSurface(edge, face, out _, out _)!;
        return Dense(c3, p, plane, f, l);
    }

    // SPM's review: a 0.01 tooth between ShapeAnalysis's 23 points was stated SameParameter at 1e-7 (the original curves
    // kept at their 23-point figure). Now SameParameter only at a tolerance covering the dense measure, near and far
    // from the ends, at 1e-7, 1e-5 and 1e-3, rational weights 1e-3 and 1e3 on the tooth's top
    [Theory]
    [InlineData(1.0337, 1e-7, 1.0)]
    [InlineData(0.4321, 1e-5, 1.0)]
    [InlineData(0.0011, 1e-7, 1.0)]
    [InlineData(1.9987, 1e-3, 1.0)]
    [InlineData(1.0337, 1e-7, 1e-3)]
    [InlineData(1.0337, 1e-7, 1e3)]
    public void A_tooth_between_the_samples_is_stated(double c, double tol, double weight)
    {
        (Edge edge, Face face, PlaneSurface plane) = Toothed(c, 0.01, tol, weight: weight);
        new EdgeFixer().FixSameParameter(edge, tol);
        double dense = DenseOf(edge, face, plane);
        output.WriteLine($"tooth at {c}, weight {weight}: sp {Tool.SameParameter(edge)} tol {Tool.Tolerance(edge):G6} dense {dense:G6}");
        Assert.True(!Tool.SameParameter(edge) || Tool.Tolerance(edge) >= dense,
                    $"SameParameter at {Tool.Tolerance(edge):G6} where the curves lie {dense:G6} apart");
        // Its vertices are within its tolerance's reach
        Assert.True(Tool.Tolerance(Exploration.FirstVertex(edge)) >= Tool.Tolerance(edge) || !Tool.SameParameter(edge));
    }

    // A curve on the face straying further from the edge than ten times the edge's size (2 here) isn't stated SameParameter
    // at that distance (the corpus's trj7_b1-ec-214: curves 6.6e6 off a part of 200, which a tolerance of 6.9e6 would make
    // ON everywhere): left not SameParameter at its own tolerance where BRepLib finds nothing closer; just within the bound
    // it is stated at its measure
    [Theory]
    [InlineData(50.0, false)]
    [InlineData(5.0, true)]
    public void A_curve_straying_past_ten_times_the_edge_is_left_not_same_parameter(double height, bool stated)
    {
        (Edge edge, Face face, PlaneSurface plane) = Toothed(1.0337, height, 1e-7, weight: 1e3);
        new EdgeFixer().FixSameParameter(edge, 1e-7);
        double dense = DenseOf(edge, face, plane);
        output.WriteLine($"stray {height}: sp {Tool.SameParameter(edge)} tol {Tool.Tolerance(edge):G6} dense {dense:G6}");
        if (Tool.SameParameter(edge))
        {
            Assert.True(Tool.Tolerance(edge) >= dense);
            Assert.True(stated || dense <= 20.0, "stated SameParameter past the bound");
        }
        else
        {
            Assert.False(stated, "left not SameParameter within the bound");
            Assert.Equal(1e-7, Tool.Tolerance(edge));
        }
    }

    // Given the face, an edge already flagged SameParameter is checked on that face's curve only, measured the same way
    [Fact]
    public void A_flagged_edge_given_its_face_is_stated()
    {
        (Edge edge, Face face, PlaneSurface plane) = Toothed(1.0337, 0.01, 1e-7);
        new BrepBuilder().SameParameter(edge, true);
        new EdgeFixer().FixSameParameter(edge, face, 1e-7);
        double dense = DenseOf(edge, face, plane);
        Assert.True(Tool.SameParameter(edge));
        Assert.True(Tool.Tolerance(edge) >= dense, $"{Tool.Tolerance(edge):G6} stated, {dense:G6} measured");
        Assert.True(Tool.Tolerance(edge) <= 1.06 * dense);
    }

    // Near misses it must accept: curves within the tolerance (none, a tooth of 5e-8 under 1e-7, of 5e-6 under 1e-5) are
    // never raised; where BRepLib's curve is measured closer than the originals it is taken, at its own lower figure
    [Theory]
    [InlineData(0.0, 1e-7)]
    [InlineData(5e-8, 1e-7)]
    [InlineData(5e-6, 1e-5)]
    public void Curves_within_the_tolerance_keep_it(double height, double tol)
    {
        (Edge edge, Face face, PlaneSurface plane) = Toothed(1.0337, height, tol);
        new EdgeFixer().FixSameParameter(edge, tol);
        double dense = DenseOf(edge, face, plane);
        output.WriteLine($"height {height}: tol {Tool.Tolerance(edge):G6} dense {dense:G6}");
        Assert.True(Tool.SameParameter(edge));
        Assert.True(Tool.Tolerance(edge) <= tol);
        Assert.True(dense <= Tool.Tolerance(edge));
    }

    // The measure itself, against the dense one: a tooth at every scale from 1e-3 to 1e3, far from the origin
    [Theory]
    [InlineData(1e-3, 0.0)]
    [InlineData(1.0, 0.0)]
    [InlineData(1e3, 0.0)]
    [InlineData(1.0, 1e5)]
    public void The_measure_finds_the_tooth_at_every_scale(double scale, double shift)
    {
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(shift, shift, 0), new Direction3D(0, 0, 1)));
        double length = 2.0 * scale, c = 1.0337 * scale, w = 5e-4 * scale, h = 0.01 * scale;
        var line = new BSplineCurve3D(A(new Point3D(shift, shift, 0), new Point3D(shift + length, shift, 0)), A(0.0, length), A(2, 2), 1);
        var onPlane = new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(c - w, 0), new Point2D(c, h), new Point2D(c + w, 0), new Point2D(length, 0)),
                                         A(0.0, c - w, c, c + w, length), A(2, 1, 1, 1, 2), 1);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, plane, 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, line, 1e-7);
        builder.UpdateEdge(edge, onPlane, face, 1e-7);
        builder.Range(edge, 0, length);
        double measured = EdgeAnalysis.MeasuredSameParameterDeviation(edge, face);
        double dense = Dense(line, onPlane, plane, 0, length);
        double sampled = 0;
        new EdgeAnalysis().CheckSameParameter(edge, face, ref sampled);
        output.WriteLine($"scale {scale} shift {shift}: measured {measured:G9} dense {dense:G9} 23 points {sampled:G6}");
        Assert.InRange(measured, dense * (1 - 1e-6), dense * (1 + 1e-6));
        Assert.True(sampled < dense / 10, "the 23 points step over the tooth (the case's premise)");
    }
}
