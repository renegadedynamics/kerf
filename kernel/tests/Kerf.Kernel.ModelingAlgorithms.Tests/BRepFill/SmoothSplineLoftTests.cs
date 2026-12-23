// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFill;

/// <summary>
/// Decision 83403 (review 1 of lane KNT): a loft between a section and the same section 5 higher whose spline edge is cut at
/// half its length is the plain prism. Of degree 5 and up, the length and the centre of the edge whole and of its two
/// halves differed, and the loft had a corner 8 from its place and a wall 0.07 off, valid and with no warning.
/// </summary>
public class SmoothSplineLoftTests
{
    private const double Height = 5;

    // A wavy spline from (0, 8) to (20, 8), x 20 times the parameter, and the area under it, exact: a basis function's
    // integral is its knots' width over the degree and one
    private static (BSplineCurve3D Curve, double Under) Wave(int degree, int spans, double noise, double z)
    {
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i / spans)];
        double[] flat = [.. Enumerable.Repeat(0.0, degree), .. knots, .. Enumerable.Repeat(1.0, degree)];
        int count = spans + degree;
        var random = new Random(1);
        var poles = new Point3D[count];
        double under = 0;
        for (int i = 0; i < count; i++)
        {
            double at = Enumerable.Range(1, degree).Sum(k => flat[i + k]) / degree;
            double y = 8 + (i == 0 || i == count - 1 ? 0 : 0.8 * Math.Sin(4 * Math.PI * at) + noise * (2 * random.NextDouble() - 1));
            poles[i] = new Point3D(20 * at, y, z);
            under += 20 * y * (flat[i + degree + 1] - flat[i]) / (degree + 1);
        }
        int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == spans ? degree + 1 : 1)];
        return (new BSplineCurve3D(poles, knots, multiplicities, degree, false), under);
    }

    // Five Gauss points on every eighth of every span
    private static double Length(BSplineCurve3D curve, int spans)
    {
        (double X, double W)[] gauss =
        [
            (-.9061798459386640, .2369268850561891), (-.5384693101056831, .4786286704993665), (0, .5688888888888889),
            (.5384693101056831, .4786286704993665), (.9061798459386640, .2369268850561891),
        ];
        double sum = 0, half = 0.5 / (8 * spans);
        for (int i = 0; i < 8 * spans; i++)
        {
            foreach ((double x, double w) in gauss)
            {
                sum += w * half * curve.DN((2 * i + 1 + x) * half, 1).Magnitude;
            }
        }
        return sum;
    }

    private static Wire Section(BSplineCurve3D curve, double z, double? cut, bool open)
    {
        var edges = new List<Edge>();
        if (cut is { } u)
        {
            edges.Add(ShapeFactory.FromCurve(curve, new Interval(0, u)).Value);
            edges.Add(ShapeFactory.FromCurve(curve, new Interval(u, 1)).Value);
        }
        else
        {
            edges.Add(ShapeFactory.FromCurve(curve).Value);
        }
        Point3D[] corners = [new(20, 8, z), new(20, 0, z), new(0, 0, z), new(0, 8, z)];
        for (int i = 0; i < (open ? 1 : 3); i++)
        {
            edges.Add(ShapeFactory.Line(corners[i], corners[i + 1]).Value);
        }
        return ShapeFactory.FromEdgesInAnyOrder(edges).Value;
    }

    private static (Shape Loft, double Under, double Length, Point3D Middle) Loft(int degree, int spans, double noise, bool open)
    {
        (BSplineCurve3D low, double under) = Wave(degree, spans, noise, 0);
        BSplineCurve3D high = Wave(degree, spans, noise, Height).Curve;
        double length = Length(low, spans), middle = low.ParameterAtLength(length / 2, 0).Value;
        var made = Sweeps.Loft([(Shape)Section(low, 0, null, open), Section(high, Height, middle, open)], new LoftOptions { MakeSolid = !open });
        Assert.True(made.IsSuccess, made.Error?.Message);
        return (made.Value.Shape, under, length, low.Evaluate(middle));
    }

    // The first section is cut where the second is, and nowhere else
    private static void CutAtTheMiddle(Shape loft, Point3D middle, double within, string name)
    {
        Point3D[] cuts = [.. loft.AllVertices().Select(v => v.Point).Where(p => Math.Abs(p.Z) < 1e-6 && p.X > 1e-6 && p.X < 20 - 1e-6)];
        Assert.True(cuts.Length == 1 && cuts[0].DistanceTo(middle) < within, $"{name}: cut at {string.Join(' ', cuts)}, the middle is {middle}");
    }

    [Theory]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(7)]
    [InlineData(9)]
    public void A_loft_to_the_same_section_cut_is_the_prism(int degree)
    {
        foreach (int spans in new[] { 50, 200 })
        {
            foreach (double noise in new[] { 0, 0.03, 0.1 })
            {
                string name = $"{spans} spans, noise {noise}";
                var (loft, under, _, middle) = Loft(degree, spans, noise, open: false);
                CutAtTheMiddle(loft, middle, 1e-3, name);
                Assert.True(Math.Abs(loft.IntegrateVolume().Value - Height * under) < 1e-3, $"{name}: {loft.IntegrateVolume().Value} for {Height * under}");
            }
        }
    }

    [Theory]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(7)]
    [InlineData(9)]
    public void An_open_loft_to_the_same_section_cut_has_three_faces_and_its_area(int degree)
    {
        foreach (int spans in new[] { 50, 200 })
        {
            foreach (double noise in new[] { 0, 0.03, 0.1 })
            {
                string name = $"{spans} spans, noise {noise}";
                var (loft, _, length, middle) = Loft(degree, spans, noise, open: true);
                Assert.True(loft.AllFaces().Count() == 3, $"{name}: {loft.AllFaces().Count()} faces");
                // (An open section is cut at the parameter in proportion, at any degree, not quite at the length)
                CutAtTheMiddle(loft, middle, 0.1, name);
                double area = loft.IntegrateArea().Value, there = Height * (length + 8);
                Assert.True(Math.Abs(area - there) < 5e-4 * there, $"{name}: {area} for {there}");
            }
        }
    }

    // What the loft reads: a wire's centre and length, whole and cut
    [Theory]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(9)]
    [InlineData(25)]
    public void A_wire_has_one_centre_whole_or_cut(int degree)
    {
        (BSplineCurve3D curve, _) = Wave(degree, 200, 0.1, 0);
        var whole = Kerf.Engine.Measurement.MassPropertiesBuilder.LinearProperties(Section(curve, 0, null, false));
        foreach (double cut in new[] { 0.25, 0.4137, 0.5 })
        {
            var halves = Kerf.Engine.Measurement.MassPropertiesBuilder.LinearProperties(Section(curve, 0, cut, false));
            Assert.Equal(whole.Mass(), halves.Mass(), 1e-6);
            Assert.True(whole.CentreOfMass().DistanceTo(halves.CentreOfMass()) < 1e-6);
        }
    }
}
