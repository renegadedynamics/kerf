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
}
