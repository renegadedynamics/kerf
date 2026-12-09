// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepGProp;

/// <summary>
/// Areas, volumes, centres and lengths over splines with a span short beside its neighbours, at each degree and multiplicity,
/// and over rational splines with extreme weights (decision 2978): right to the tolerance asked for, or
/// <c>measurement.accuracy-unconfirmed</c>, never a figure the span is left out of. Each is judged against a figure the test
/// integrates itself, by Green's and Pappus's theorems over the curve, with Gauss-Legendre points on every span graded
/// towards both its ends, from the curve's own points and derivatives.
/// </summary>
public class ShortSpanMeasureTests
{
    private const double Height = 10;

    // The prisms' and revolutions' spline: from (0, 0) to (10, 0) over an arch of poles, y >= 0
    public sealed record Spline(string Name, int Degree, double[] Knots, int[] Mults, double[]? Weights)
    {
        public override string ToString() => Name;

        public int PoleCount => Mults.Sum() - Degree - 1;

        public (double X, double Y)[] Poles => [.. Enumerable.Range(0, PoleCount).Select(i =>
        {
            double t = (double)i / (PoleCount - 1);
            return (10 * t, i == 0 || i == PoleCount - 1 ? 0 : 10 * Math.Sin(Math.PI * t) + 1.5 * (i % 2));
        })];

        public BSplineCurve3D Curve(Func<(double X, double Y), Point3D> place) =>
            new([.. Poles.Select(place)], Knots, Mults, Degree, false, Weights is null ? default : Weights);
    }

    private static Spline ShortSpan(int degree, string where, double span, int mult)
    {
        (double[] inner, int[] mults) = where switch
        {
            "end" => (new[] { 0.5, 1 - span }, new[] { 1, mult }),
            "start" => (new[] { span, 0.5 }, new[] { mult, 1 }),
            _ => (new[] { 0.5, 0.5 + span }, new[] { mult, mult }),
        };
        return new Spline($"degree {degree}, a span of {span:0e0} at the {where}, multiplicity {mult}", degree, [0, .. inner, 1],
                          [degree + 1, .. mults, degree + 1], null);
    }

    private static Spline Rational(int degree, string at, double weight)
    {
        int n = degree + 1;
        var w = Enumerable.Repeat(1.0, n).ToArray();
        w[at == "end" ? 0 : 1] = weight;
        return new Spline($"degree {degree}, weight {weight:0e0} at the {at} pole", degree, [0, 1], [degree + 1, degree + 1], w);
    }

    public static TheoryData<Spline> Splines()
    {
        var data = new TheoryData<Spline>();
        foreach (int p in new[] { 1, 2, 3, 5, 7 })
        {
            foreach (string where in new[] { "end", "start", "mid" })
            {
                data.Add(ShortSpan(p, where, 1e-3, 1));
            }

            data.Add(ShortSpan(p, "end", 1e-5, 1));
            if (p > 2)
            {
                data.Add(ShortSpan(p, "end", 1e-3, p - 1));
            }
        }

        foreach (int p in new[] { 2, 3 })
        {
            // 1e8 is judged in closed form below: no quadrature in doubles resolves it to the tolerances here
            foreach (double w in new[] { 1e-8, 1e-4, 1e4 })
            {
                data.Add(Rational(p, "end", w));
                data.Add(Rational(p, "second", w));
            }
        }

        // A quintic's end weight of 1e-8: its graded breaks and the boundary's crossings of them make over sixty intervals, past
        // which the integration's work vectors must grow with its subdivisions (decision 2978)
        data.Add(Rational(5, "end", 1e-8));

        // Review 1 of offsets3's prism: 719.06 for 735.87
        data.Add(new Spline("review's prism", 3, [0, 0.5, 0.995, 1], [4, 1, 1, 4], null));
        return data;
    }

    // ---- the reference: Gauss-Legendre on each span, graded towards its ends ----

    private static readonly (double[] X, double[] W) Gauss = Legendre(20);

    private static (double[] X, double[] W) Legendre(int n)
    {
        var x = new double[n];
        var w = new double[n];
        for (int i = 0; i < n; i++)
        {
            double z = Math.Cos(Math.PI * (i + 0.75) / (n + 0.5)), dp = 0;
            for (int it = 0; it < 100; it++)
            {
                double p1 = 1, p2 = 0;
                for (int j = 1; j <= n; j++)
                {
                    (p2, p1) = (p1, ((2 * j - 1) * z * p1 - (j - 1) * p2) / j);
                }

                dp = n * (z * p1 - p2) / (z * z - 1);
                double z1 = z;
                z -= p1 / dp;
                if (Math.Abs(z - z1) < 1e-16)
                {
                    break;
                }
            }

            x[i] = z;
            w[i] = 2 / ((1 - z * z) * dp * dp);
        }

        return (x, w);
    }

    private static double[] Integrate(Func<double, double[]> f, int dim, double[] knots)
    {
        var sum = new double[dim];
        foreach (var (a, b) in knots.Distinct().Order().Zip(knots.Distinct().Order().Skip(1)))
        {
            var cuts = new SortedSet<double> { a, b };
            for (int k = 1; k <= 15; k++)
            {
                cuts.Add(a + (b - a) * Math.Pow(10, -k));
                cuts.Add(b - (b - a) * Math.Pow(10, -k));
            }

            for (int k = 1; k < 16; k++)
            {
                cuts.Add(a + (b - a) * k / 16);
            }

            foreach (var (s0, s1) in cuts.Zip(cuts.Skip(1)))
            {
                double m = (s0 + s1) / 2, h = (s1 - s0) / 2;
                for (int i = 0; i < Gauss.X.Length; i++)
                {
                    double[] v = f(m + h * Gauss.X[i]);
                    for (int k = 0; k < dim; k++)
                    {
                        sum[k] += Gauss.W[i] * h * v[k];
                    }
                }
            }
        }

        return sum;
    }

    // Green's integrals of a closed planar boundary, counterclockwise: area, the moments of x and y, and the length; and
    // for a revolution about the second axis, the moment of x z
    private static double[] Green(Point3D p, Vector3D d) =>
        [p.X * d.Y, p.X * p.X * d.Y / 2, -p.Y * p.Y * d.X / 2, d.Magnitude, p.X * p.X * p.Y * d.Y / 2, p.X * d.Magnitude];

    private static double[] Boundary(BSplineCurve3D spline, params (double X, double Y)[] polyline)
    {
        double[] total = Integrate(t =>
        {
            CurveDerivatives d = spline.Derivatives(t, 1);
            return Green(d.Point, d.FirstDerivative);
        }, 6, [.. spline.Knots]);
        for (int i = 0; i + 1 < polyline.Length; i++)
        {
            var (a, b) = (polyline[i], polyline[i + 1]);
            double[] line = Integrate(t => Green(new Point3D(a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y), 0), new Vector3D(b.X - a.X, b.Y - a.Y, 0)), 6, [0, 1]);
            for (int k = 0; k < total.Length; k++)
            {
                total[k] += line[k];
            }
        }

        return total;
    }

    private static void Right(double measured, double exact, double scale, string what, double tolerance = 1e-6) =>
        Assert.True(Math.Abs(measured - exact) <= tolerance * scale,
                    $"{what}: {measured:R} for {exact:R} ({Math.Abs(measured - exact) / scale:0.0e0} out)");

    // A figure right to the tolerance, or unconfirmed: never one with the span left out; a public measure's failure is its
    // result's error since 0.11 (decision 42001)
    private static void RightOrLoud(Func<Result<double>> measure, double exact, double scale, string what, double tolerance = 1e-6)
    {
        Result<double> measured = measure();
        if (measured.Error?.Code == MeasurementDiagnostics.AccuracyUnconfirmed)
        {
            return;
        }

        Right(measured.Value, exact, scale, what, tolerance);
    }

    private static void RightOrLoud(Func<double> measure, double exact, double scale, string what, double tolerance = 1e-6)
    {
        double measured;
        try
        {
            measured = measure();
        }
        catch (ArithmeticException e) when (Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(e).Code == MeasurementDiagnostics.AccuracyUnconfirmed)
        {
            return;
        }

        Right(measured, exact, scale, what, tolerance);
    }

    private static Shape Prism(Spline s)
    {
        Edge spline = ShapeFactory.FromCurve(s.Curve(q => new Point3D(q.X, q.Y, 0))).Value;
        Edge[] lines = [ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(3, -5, 0)).Value, ShapeFactory.Line(new Point3D(3, -5, 0), new Point3D(0, 0, 0)).Value];
        Face face = ShapeFactory.FromWire(ShapeFactory.FromEdges([spline, .. lines]).Value, planarOnly: true).Value;
        Shape solid = face.Extrude(new Vector3D(0, 0, Height)).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume(new MassOptions { Tolerance = 0 }).Value < 0 ? solid.Reversed() : solid;
    }

    [Theory]
    [MemberData(nameof(Splines))]
    public void A_prism_of_the_spline_measures_its_volume_area_and_centre(Spline s)
    {
        double[] g = Boundary(s.Curve(q => new Point3D(q.X, q.Y, 0)), (10, 0), (3, -5), (0, 0));
        double sign = Math.Sign(g[0]), area = sign * g[0], volume = area * Height;
        double cx = sign * g[1] / area, cy = sign * g[2] / area;
        double surface = 2 * area + Height * g[3];
        Shape prism = Prism(s);

        RightOrLoud(() => prism.IntegrateVolume(), volume, volume, "volume");
        RightOrLoud(() => prism.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }), volume, volume, "volume at 1e-10", 1e-9);
        RightOrLoud(() => prism.IntegrateArea(), surface, surface, "area");
        RightOrLoud(() => prism.MassProperties(Dimension.Volume).CenterOfMass.X, cx, 10, "centre x");
        RightOrLoud(() => prism.MassProperties(Dimension.Volume).CenterOfMass.Y, cy, 10, "centre y");
    }

    [Theory]
    [MemberData(nameof(Splines))]
    public void A_revolution_of_the_spline_measures_its_volume_and_area(Spline s)
    {
        // the spline in the xz plane from the axis to (10, 0, 0) and the line back, a whole turn about z: Pappus
        double[] g = Boundary(s.Curve(q => new Point3D(q.X, q.Y, 0)), (10, 0), (0, 0));
        double sign = Math.Sign(g[0]), volume = 2 * Math.PI * sign * g[1], centre = 2 * Math.PI * sign * g[4] / volume;
        double area = 2 * Math.PI * Integrate(t =>
        {
            CurveDerivatives d = s.Curve(q => new Point3D(q.X, q.Y, 0)).Derivatives(t, 1);
            return [d.Point.X * d.FirstDerivative.Magnitude];
        }, 1, [.. s.Knots])[0] + Math.PI * 100;

        Edge spline = ShapeFactory.FromCurve(s.Curve(q => new Point3D(q.X, 0, q.Y))).Value;
        Edge back = ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(0, 0, 0)).Value;
        Face profile = ShapeFactory.FromWire(ShapeFactory.FromEdges([spline, back]).Value, planarOnly: true).Value;
        // An extreme weight can make a meridian the sweep refuses: nothing to measure
        if (!profile.Revolve(new Axis3D(Point3D.Origin, Direction3D.UnitZ)).TryGetValue(out var revolved))
        {
            Assert.NotNull(s.Weights);
            return;
        }

        Shape solid = revolved.Shape.AllSolids().Single();
        solid = solid.IntegrateVolume(new MassOptions { Tolerance = 0 }).Value < 0 ? solid.Reversed() : solid;

        RightOrLoud(() => solid.IntegrateVolume(), volume, volume, "volume");
        RightOrLoud(() => solid.IntegrateArea(), area, area, "area");
        RightOrLoud(() => solid.MassProperties(Dimension.Volume).CenterOfMass.Z, centre, 10, "centre z");
    }

    [Theory]
    [MemberData(nameof(Splines))]
    public void A_face_with_the_spline_across_v_and_its_offset_measure_their_areas(Spline s)
    {
        // S(u, v) = C(v) + u h z: the spline is the surface's V, so only the boundary's breaks see its span
        BSplineCurve3D curve = s.Curve(q => new Point3D(q.X, q.Y, 0));
        int n = s.PoleCount;
        (double X, double Y)[] p = s.Poles;
        var poles = new Point3D[2 * n];
        var weights = new double[2 * n];
        for (int j = 0; j < n; j++)
        {
            poles[j] = new Point3D(p[j].X, p[j].Y, 0);
            poles[n + j] = new Point3D(p[j].X, p[j].Y, Height);
            weights[j] = weights[n + j] = s.Weights?[j] ?? 1;
        }

        var surface = new BSplineSurface(new Grid<Point3D>(poles, 2, n), [0, 1], s.Knots, [2, 2], s.Mults, 1, s.Degree, false, false,
                                         s.Weights is null ? default : new Grid<double>(weights, 2, n));
        double length = Integrate(t => [curve.Derivatives(t, 1).FirstDerivative.Magnitude], 1, [.. s.Knots])[0];
        Face face = Face.FromSurface(surface, (new Interval(0, 1), new Interval(0, 1))).Value;
        RightOrLoud(() => face.IntegrateArea(), Height * length, Height * length, "area");

        // its offset by 0.3, on the side Kerf's normal points: h times the length of C + d n (a polyline's has no offset)
        if (s.Degree == 1)
        {
            return;
        }

        Face offset = Face.FromSurface(new OffsetSurface(surface, 0.3), (new Interval(0, 1), new Interval(0, 1))).Value;
        CurveDerivatives m = curve.Derivatives(0.37, 1);
        Point3D at = offset.ToSurface().Value.Evaluate(0.5, 0.37);
        double side = Math.Sign((at.X - m.Point.X) * m.FirstDerivative.Y - (at.Y - m.Point.Y) * m.FirstDerivative.X) * 0.3;
        bool cusp = false;
        double offsetLength = Integrate(t =>
        {
            CurveDerivatives d = curve.Derivatives(t, 2);
            double sp = d.FirstDerivative.Magnitude, spd = d.FirstDerivative.Dot(d.SecondDerivative) / sp;
            double nx = d.SecondDerivative.Y / sp - d.FirstDerivative.Y * spd / (sp * sp), ny = -d.SecondDerivative.X / sp + d.FirstDerivative.X * spd / (sp * sp);
            double ox = d.FirstDerivative.X + side * nx, oy = d.FirstDerivative.Y + side * ny;
            cusp |= ox * d.FirstDerivative.X + oy * d.FirstDerivative.Y <= 0;
            return [Math.Sqrt(ox * ox + oy * oy)];
        }, 1, [.. s.Knots])[0];
        if (!cusp)
        {
            RightOrLoud(() => offset.IntegrateArea(), Height * offsetLength, Height * offsetLength, "offset's area");
        }
    }

    [Theory]
    [MemberData(nameof(Splines))]
    public void The_spline_s_length_is_right(Spline s)
    {
        BSplineCurve3D curve = s.Curve(q => new Point3D(q.X, q.Y, 0));
        double length = Integrate(t => [curve.Derivatives(t, 1).FirstDerivative.Magnitude], 1, [.. s.Knots])[0];
        Right(ShapeFactory.FromCurve(curve).Value.IntegrateLength().Value, length, length, "length", 1e-8);

        // The lengths along the curve, and the points by length, that positions and trims by length use (decision 2986)
        EdgeCurve edge = ShapeFactory.FromCurve(curve).Value.ToCurve();
        Right(edge.Length, length, length, "the edge's curve's length", 1e-8);
        Right(curve.LengthBetween(0, 1), length, length, "the curve's length between its ends", 1e-8);
        double half = edge.ParameterAtLength(length / 2, 0).Value;
        Assert.InRange(half, 0, 1);
        double toHalf = Integrate(t => [curve.Derivatives(t, 1).FirstDerivative.Magnitude], 1, [.. s.Knots.Where(k => k < half), half])[0];
        Right(toHalf, length / 2, length, "the length to the point at half of it", 1e-8);
        double nearEnd = curve.ParameterAtLength(length * (1 - 1e-6), 0).Value;
        Assert.InRange(nearEnd, 0, 1);
    }

    private static double SpanLength(BSplineCurve3D curve, double a, double b) =>
        Integrate(t => [curve.Derivatives(t, 1).FirstDerivative.Magnitude], 1, [a, .. curve.Knots.Where(k => k > a && k < b), b])[0];

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-5)]
    public void Points_by_length_backwards_past_the_end_and_from_outside_are_right_or_refused(double span)
    {
        // The quintic arch with a short span at its end (review 2 of this branch; decisions 2986, 2988)
        BSplineCurve3D curve = ShortSpan(5, "end", span, 1).Curve(q => new Point3D(q.X, q.Y, 0));
        double length = SpanLength(curve, 0, 1);

        // Backwards from the end
        double back = curve.ParameterAtLength(-0.4 * length, 1).Value;
        Assert.InRange(back, 0, 1);
        Right(SpanLength(curve, back, 1), 0.4 * length, length, "the length back to the point 0.4 of it from the end", 1e-8);

        // Past the end: on past it (or the end, where OCCT's search is held there), or refused with its code; never a point
        // within the curve (the extension turns back here)
        foreach (double past in new[] { 1e-3, 0.5 })
        {
            Result<double> found = curve.ParameterAtLength(length + past, 0);
            if (found.TryGetValue(out double u))
            {
                Assert.True(u >= 1, $"{past} past the end came back within the curve");
            }
            else
            {
                // A failed result since 0.11, where it threw (decision 42001)
                Assert.Equal(MeasurementDiagnostics.LengthPastEnd, found.Error!.Code);
            }
        }

        // From outside the range, OCCT's walk as it was: no refusal
        _ = curve.ParameterAtLength(-0.1, 1.2);
        _ = curve.ParameterAtLength(0.1, -0.2);
    }

    [Fact]
    public void A_plain_cubic_walked_from_outside_its_range_is_as_it_was()
    {
        var curve = new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(3, 5, 0), new Point3D(7, -2, 0), new Point3D(10, 0, 0)], [0, 1], [4, 4], 3);
        double inward = curve.ParameterAtLength(-0.1, 1.2).Value, outward = curve.ParameterAtLength(0.1, -0.2).Value;
        Assert.True(double.IsFinite(inward) && double.IsFinite(outward));
        // A line runs on past its end exactly
        var line = new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(10, 0, 0)], [0, 1], [2, 2], 1);
        Assert.Equal(1.05, line.ParameterAtLength(10.5, 0).Value, 1e-9);
    }

    [Fact]
    public void A_wire_with_a_reversed_spline_edge_measures_and_walks_its_length()
    {
        BSplineCurve3D curve = ShortSpan(5, "end", 1e-3, 1).Curve(q => new Point3D(q.X, q.Y, 0));
        double length = SpanLength(curve, 0, 1);
        Edge spline = ShapeFactory.FromCurve(curve).Value;
        Edge line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, -5, 0)).Value;
        foreach (Edge[] edges in new[] { new[] { spline, ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(10, -5, 0)).Value }, new[] { spline.Reversed(), line } })
        {
            WireCurve wire = ShapeFactory.FromEdges(edges).Value.ToCurve().Value;
            Right(wire.Length, length + 5, length, "the wire's length", 1e-8);
            double half = wire.ParameterAtLength(0.5 * (length + 5), wire.Range.Minimum).Value;
            Assert.InRange(half, wire.Range.Minimum, wire.Range.Maximum);
            Right(wire.LengthBetween(wire.Range.Minimum, half), 0.5 * (length + 5), length, "the length to the wire's half-way point", 1e-8);
        }
    }

    [Fact]
    public void A_prism_of_a_conic_of_weight_1e8_is_right_or_loud()
    {
        // The rational quadratic (0, 0), (5, 11.5), (10, 0) with the middle weight w: the segment between it and its chord is the
        // control triangle's area times w (w - acosh(w) / sqrt(w^2 - 1)) / (w^2 - 1); the triangle below adds 25
        const double w = 1e8;
        Spline s = new("weight 1e8", 2, [0, 1], [3, 3], [1, w, 1]);
        double g = w * (w - Math.Acosh(w) / Math.Sqrt(w * w - 1)) / (w * w - 1), volume = (57.5 * g + 25) * Height;
        Shape prism = Prism(s);
        RightOrLoud(() => prism.IntegrateVolume(), volume, volume, "volume");
        RightOrLoud(() => prism.IntegrateVolume(new MassOptions { Tolerance = 1e-8 }), volume, volume, "volume at 1e-8", 1e-8);
    }

    [Fact]
    public void A_ruled_loft_of_the_review_s_prism_profile_is_a_frustum()
    {
        // the profile at z = 0 and scaled by 0.6 about the origin at z = 10: its volume A h (1 + s + s^2) / 3
        Spline s = new("review's prism", 3, [0, 0.5, 0.995, 1], [4, 1, 1, 4], null);
        Shape Section(double z, double k)
        {
            Edge spline = ShapeFactory.FromCurve(s.Curve(q => new Point3D(k * q.X, k * q.Y, z))).Value;
            return ShapeFactory.FromEdges([spline, ShapeFactory.Line(new Point3D(10 * k, 0, z), new Point3D(3 * k, -5 * k, z)).Value,
                                           ShapeFactory.Line(new Point3D(3 * k, -5 * k, z), new Point3D(0, 0, z)).Value]).Value;
        }

        double[] g = Boundary(s.Curve(q => new Point3D(q.X, q.Y, 0)), (10, 0), (3, -5), (0, 0));
        double volume = Math.Abs(g[0]) * Height * (1 + 0.6 + 0.36) / 3;
        Shape loft = Sweeps.Loft([Section(0, 1), Section(Height, 0.6)], LoftOptions.Default with { Ruled = true }).Value.Shape.AllSolids().Single();
        Right(Math.Abs(loft.IntegrateVolume().Value), volume, volume, "volume");
    }
}
