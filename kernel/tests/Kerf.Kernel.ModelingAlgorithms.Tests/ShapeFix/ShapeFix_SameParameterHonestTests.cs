// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Library;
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
        var fixer = new EdgeFixer();
        fixer.FixSameParameter(edge, 1e-7);
        double dense = DenseOf(edge, face, plane);
        output.WriteLine($"stray {height}: sp {Tool.SameParameter(edge)} tol {Tool.Tolerance(edge):G6} dense {dense:G6}");
        // The outcome is a status of its own (FAIL3), so a caller can't read the tolerance left as the fix's figure
        Assert.Equal(!Tool.SameParameter(edge), fixer.IsLeftNotSameParameter);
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

    // Review of SFX (finding 1): WireFixer.TryNewPCurve builds a temporary edge from MakeEdge (tolerance 1e-7) with the
    // curve given and reads its tolerance after FixSameParameter. A curve straying past the bound left that edge not
    // SameParameter at 1e-7, and TryNewPCurve answered true with 1e-7 for a curve 50 off, which RemoveLoop and
    // TryBendingPCurve then put on the edge at that tolerance. It now answers false there; within the bound (a 5-high tooth
    // on the 2-long edge) it answers true with the honest figure, 5% over the measure
    [Theory]
    [InlineData(50.0, false)]
    [InlineData(5.0, true)]
    public void TryNewPCurve_refuses_a_curve_straying_past_the_bound(double height, bool taken)
    {
        (Edge edge, Face face, PlaneSurface plane) = Toothed(1.0337, height, 1e-7, weight: 1e3);
        Curve2D? given = Tool.CurveOnSurface(edge, face, out _, out _);
        Curve2D? c2d = given;
        double first = 0.0, last = 2.0, tol = 0.0;
        bool ok = WireFixer.TryNewPCurve(edge, face, ref c2d, ref first, ref last, ref tol);
        double dense = Dense(Tool.Curve(edge, out _, out _)!, given!, plane, 0.0, 2.0);
        output.WriteLine($"height {height}: TryNewPCurve {ok}, tol {tol:G6}, the curve lies {dense:G6} off");
        Assert.Equal(taken, ok);
        if (ok)
        {
            Curve2D returned = c2d!;
            double off = Dense(Tool.Curve(edge, out _, out _)!, returned, plane, first, last);
            Assert.True(tol >= off, $"stated {tol:G6} for a curve {off:G6} off");
            Assert.InRange(tol, 1.05 * dense * (1 - 1e-6), 1.05 * dense * (1 + 1e-6));
        }
        else
        {
            Assert.Same(given, c2d);
            Assert.Equal(0.0, tol);
        }
    }

    // Review of SFX (finding 5): the edge's own tolerance is the figure only where it covers the measure by a part in a
    // thousand (the measure's peaks can fall a few parts in 1e5 short of a denser check); a tooth of h under a tolerance
    // of 1.0005 h is raised to that margin over it (not 5%: the tolerance did cover the measure), under 1.002 h it keeps
    // its tolerance; over the tolerance (0.9 h) it is 5% over the measure as before
    [Theory]
    [InlineData(1.0005, true)]
    [InlineData(1.002, false)]
    [InlineData(0.9, true)]
    public void The_edge_tolerance_is_kept_only_with_a_margin(double over, bool raised)
    {
        const double h = 0.01;
        (Edge edge, Face face, PlaneSurface plane) = Toothed(1.0337, h, over * h);
        new EdgeFixer().FixSameParameter(edge, over * h);
        double dense = DenseOf(edge, face, plane);
        output.WriteLine($"tolerance {over} h: sp {Tool.SameParameter(edge)} tol {Tool.Tolerance(edge):G9} dense {dense:G9}");
        Assert.True(Tool.SameParameter(edge));
        Assert.True(Tool.Tolerance(edge) >= dense);
        if (raised)
        {
            double factor = over >= 1 ? 1.001 : 1.05;
            Assert.InRange(Tool.Tolerance(edge), factor * dense * (1 - 1e-6), factor * dense * (1 + 1e-6));
        }
        else
        {
            Assert.Equal(over * h, Tool.Tolerance(edge));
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
    // never raised, and keep the tolerance they had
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

    // Review 4 of lane HMV (decision 99803, finding 3): an edge on a tilted flat patch of cubic splines (10 lines each
    // way, the plane itself) far from the origin, the height given off it, flagged or not. The measure stated such an
    // edge by a bound that stands over its distance by the rounding of the points, 5e-14 of the coordinates: at 1e7 an
    // edge lying on its face went from 1e-7 to 5.2e-7 through BRepLib.SameParameter and FixSameParameter, and from 1e5
    // an edge within 1e-7 of its face was raised past it. Each keeps its 1e-7
    [Theory]
    [InlineData(1e7, 0.0, false)]
    [InlineData(1e7, 0.0, true)]
    [InlineData(1e5, 9.7e-8, true)]
    [InlineData(1e6, 8e-8, true)]
    [InlineData(1e6, 9e-8, true)]
    public void Far_from_the_origin_an_edge_within_its_tolerance_keeps_it(double far, double height, bool flagged)
    {
        const int lines = 10;
        double[] knots = [.. Enumerable.Range(0, lines + 1).Select(i => (double)i / lines)];
        int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == lines ? 4 : 1)];
        double At(int i) => Enumerable.Range(1, 3).Sum(j => Math.Clamp(i + j - 3, 0, lines)) / (3.0 * lines);
        var poles = new NCollection_Array2<Point3D>(1, lines + 3, 1, lines + 3);
        for (int i = 0; i < lines + 3; i++)
        {
            for (int j = 0; j < lines + 3; j++)
            {
                poles[i + 1, j + 1] = new Point3D(far + 100 * At(i), far + 100 * At(j), far + 30 * At(i) + 17 * At(j));
            }
        }
        var patch = new BSplineSurface(poles, A(knots), A(knots), A(multiplicities), A(multiplicities), 3, 3, false, false);
        Point2D a = new(0.03, 0.05), b = new(0.93, 0.87);
        Point3D Up(Point3D p) => new(p.X, p.Y, p.Z + height);
        var line = new BSplineCurve3D(A(Up(patch.Value(a.X, a.Y)), Up(patch.Value(b.X, b.Y))), A(0.0, 1.0), A(2, 2), 1);
        var onPatch = new BSplineCurve2D(A(a, b), A(0.0, 1.0), A(2, 2), 1);
        Edge Make()
        {
            var builder = new BrepBuilder();
            Face face = new();
            builder.MakeFace(ref face, patch, 1e-7);
            Edge edge = new();
            builder.MakeEdge(ref edge, line, 1e-7);
            builder.UpdateEdge(edge, onPatch, face, 1e-7);
            builder.Range(edge, 0, 1);
            Vertex v1 = new(), v2 = new();
            builder.MakeVertex(ref v1, line.Value(0), 1e-7);
            builder.MakeVertex(ref v2, line.Value(1), 1e-7);
            builder.Add(edge, v1.Oriented(Orientation.Forward));
            builder.Add(edge, v2.Oriented(Orientation.Reversed));
            builder.SameRange(edge, true);
            builder.SameParameter(edge, flagged);
            return edge;
        }
        double dense = Dense(line, onPatch, patch, 0, 1);
        output.WriteLine($"at {far}, {height} off: dense {dense:R}");
        Assert.True(dense <= 1e-7);

        Edge fixedEdge = Make();
        new EdgeFixer().FixSameParameter(fixedEdge, 1e-7);
        Assert.True(Tool.SameParameter(fixedEdge));
        Assert.Equal(1e-7, Tool.Tolerance(fixedEdge));

        Edge libraryEdge = Make();
        BrepLibrary.SameParameter(libraryEdge, 1e-7);
        Assert.True(Tool.SameParameter(libraryEdge));
        Assert.Equal(1e-7, Tool.Tolerance(libraryEdge));
    }
}
