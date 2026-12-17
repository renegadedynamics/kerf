// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A sweep's laws by length on a path or guide with knot spans a few ulps wide (decision 92101, fix-up 2, review 2): the
/// rail's <see cref="CurvlinFunc"/> over a wire, and the path's <see cref="LocationLaw"/> (curvilinear bounds, parameter by
/// abscissa, abscissa, the swept abscissa through <c>PathLength</c>). The reference is closed form: a line as a degree-5
/// spline, poles (i, 0, 0), five spans 50 ulps wide at the top of [0, 1], is 13 long and its point at length s is at x = s.
/// </summary>
public class NarrowSpanSweepLawTests
{
    private static BSplineCurve3D LineSpline()
    {
        const int degree = 5;
        double ulp = 1 - Math.BitDecrement(1.0);
        var distinct = new List<double> { 0, 0.25, 0.5, 0.75 };
        for (int m = 5; m >= 1; m--)
        {
            distinct.Add(1 - (m * 50 * ulp));
        }

        distinct.Add(1);
        int n = distinct.Count - 1 + degree;
        var poles = Enumerable.Range(0, n).Select(i => new Point3D(i, 0, 0)).ToArray();
        return new BSplineCurve3D(poles, [.. distinct], distinct.Select((_, i) => i == 0 || i == distinct.Count - 1 ? degree + 1 : 1).ToArray(), degree);
    }

    // How far the nearest parameter within 64 ulps of u puts the curve's x from x: in a 50-ulp span an ulp moves the point
    // about 0.02, so no point by length can be nearer
    private static double Nearest(Func<double, double> xAt, double u, double x)
    {
        double best = Math.Abs(xAt(u) - x), v = u, w = u;
        for (int k = 0; k < 64; k++)
        {
            v = Math.BitIncrement(v);
            w = Math.BitDecrement(w);
            best = Math.Min(best, Math.Min(Math.Abs(xAt(v) - x), Math.Abs(xAt(w) - x)));
        }

        return best;
    }

    [Fact] // review 2: a rail sweep's guide is a wire, whose kind is OtherCurve, so the routing never ran; OCCT's integration
           // at the parameter measured this guide 8 long where it is 13
    public void The_curvilinear_function_of_a_wire_over_a_narrow_span_spline_is_by_its_exact_length()
    {
        Edge edge = new MakeEdge(LineSpline()).Edge();
        var guide = new WireCurveAdaptor(new MakeWire(edge).Wire());
        var function = new CurvlinFunc(guide, 1e-7);
        Assert.Equal(13, function.GetLength(), 1e-9 * 13);
        foreach (double s in new[] { 0.1, 0.5, 0.9, 0.99, 0.999 })
        {
            double u = function.GetUParameter(guide, s, 1), off = Math.Abs(guide.Value(u).X - (13 * s));
            double best = Nearest(t => guide.Value(t).X, u, 13 * s);
            Assert.True(off - best < 1e-7, $"s {s}: x {guide.Value(u).X}, for {13 * s}; the nearest parameter is {best} off");
        }
    }

    [Fact] // review 2: a path's curvilinear bounds and abscissae placed a multi-profile sweep's sections by OCCT's integration
           // at the parameter, the blend off by the length's error times the profiles' difference
    public void A_location_law_over_a_narrow_span_spline_is_by_its_exact_length()
    {
        Edge spline = new MakeEdge(LineSpline()).Edge();
        Edge line = new MakeEdge(new Point3D(13, 0, 0), new Point3D(17, 0, 0)).Edge();
        var law = new Edge3DLaw(new MakeWire(spline, line).Wire(), new CurveAndTrihedron(new CorrectedFrenet()));
        law.CurvilinearBounds(1, out double f1, out double l1);
        law.CurvilinearBounds(2, out double f2, out double l2);
        Assert.Equal(0, f1, 1e-12);
        Assert.Equal(13, l1, 1e-9 * 13);
        Assert.Equal(13, f2, 1e-9 * 13);
        Assert.Equal(17, l2, 1e-9 * 17);

        var curve = law.Law(1).GetCurve()!;
        foreach (double s in new[] { 1.3, 6.5, 11.7, 12.9 })
        {
            double u = 0;
            law.Parameter(s, out int index, ref u);
            Assert.Equal(1, index);
            double best = Nearest(t => curve.Value(t).X, u, s);
            Assert.True(Math.Abs(curve.Value(u).X - s) - best < 1e-7, $"abscissa {s}: x {curve.Value(u).X}");
            // The abscissa and the swept abscissa (PathLength, by length) of that parameter are the length to its point
            double x = curve.Value(u).X;
            Assert.Equal(x, law.Abscissa(1, u), 1e-7);
            Assert.Equal(x, law.SweptAbscissa(1, u), 1e-7);
        }

        // On the line after it, as before, 13 + its own length
        double v = 0;
        law.Parameter(15, out int on, ref v);
        Assert.Equal(2, on);
        Assert.Equal(15, law.Law(2).GetCurve()!.Value(v).X, 1e-7);
    }
}
