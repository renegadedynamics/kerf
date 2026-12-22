// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// The loft's own layer over the ported <c>ThruSections</c> (decisions 3082 to 3084): a warning where the sections' knots
/// were merged, the fit's noise weights dropped from the shape it made, and the check that it encloses something decided by
/// an exact integration where every face allows it.
/// </summary>
public class LoftChecksTests
{
    // A closed loop at height z as a clamped B-spline of the degree given, its interior knots at the parameters given (each
    // of multiplicity 1, except the middle one of mult), wobbling by its turn; weights alternating if rational
    private static Wire Loop(double z, double radius, int degree, double[] inner, int mult = 1, bool rational = false, double turn = 0)
    {
        int middle = inner.Length / 2;
        double[] knots = [0, .. inner, 1];
        int[] mults = [degree + 1, .. inner.Select((_, i) => i == middle ? mult : 1), degree + 1];
        int count = mults.Sum() - degree - 1;
        Point3D[] poles = [.. Enumerable.Range(0, count).Select(i =>
        {
            double a = 2 * Math.PI * i / (count - 1) + turn;
            double r = radius * (1 + 0.15 * Math.Cos(2 * a));
            return new Point3D(r * Math.Cos(a), r * Math.Sin(a), z);
        })];
        poles[^1] = poles[0];
        double[] weights = rational ? [.. Enumerable.Range(0, count).Select(i => i == 0 || i == count - 1 ? 1.0 : 1 + 0.3 * (i % 2))] : [];
        var curve = new BSplineCurve3D(poles, knots, mults, degree, false, weights);
        return ShapeFactory.FromEdges([ShapeFactory.FromCurve(curve).Value]).Value;
    }

    private static readonly double[] Even = [1 / 7.0, 2 / 7.0, 3 / 7.0, 4 / 7.0, 5 / 7.0, 6 / 7.0];

    private static List<Shape> Sections(int degree = 3, int mult = 1, bool rational = false) =>
        [Loop(0, 10, degree, Even, mult, rational), Loop(10, 8, degree, Even, mult, rational, 0.3),
         Loop(22, 11, degree, Even, mult, rational, 0.5), Loop(30, 9, degree, Even, mult, rational)];

    private static Wire Circle(double radius, Point3D center, Direction3D normal, Direction3D x) =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(center, normal, x), radius)).Value]).Value;

    // Three circles of radius 5 round a ring of 30 about z, square to it, closed on the first
    private static List<Shape> Ring()
    {
        Wire At(double degrees)
        {
            double t = degrees * Math.PI / 180;
            return Circle(5, new Point3D(30 * Math.Cos(t), 30 * Math.Sin(t), 0), new Direction3D(-Math.Sin(t), Math.Cos(t), 0), Direction3D.UnitZ);
        }
        Wire first = At(0);
        return [first, At(120), At(240), first];
    }

    // The ported loft as Sweeps.Loft sets it up, without Kerf's layer
    private static Shape Ported(List<Shape> sections)
    {
        LoftOptions o = LoftOptions.Default;
        var loft = new ThruSections(o.MakeSolid, o.Ruled, o.Tolerance);
        foreach (Shape s in sections)
        {
            loft.AddWire((Wire)s);
        }
        loft.CheckCompatibility(o.CheckCompatibility);
        loft.SetContinuity(o.Continuity);
        loft.SetParType(o.Parametrization);
        loft.SetMaxDegree(o.MaxDegree);
        loft.SetSmoothing(o.Smoothing);
        loft.Build();
        Assert.True(loft.IsDone);
        return loft.Shape();
    }

    private static List<BSplineSurface> Surfaces(in Shape shape)
    {
        var list = new List<BSplineSurface>();
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (Tool.Surface((Face)faces.Current(), out _) is BSplineSurface b)
            {
                list.Add(b);
            }
        }
        return list;
    }

    private static double Spread(BSplineSurface surface)
    {
        double[] weights = [.. Values(surface.InternalWeightsArray())];
        return (weights.Max() - weights.Min()) / weights.Average();
    }

    private static IEnumerable<double> Values(Engine.NCollection_Array2<double> a)
    {
        for (int i = a.LowerRow(); i <= a.UpperRow(); i++)
        {
            for (int j = a.LowerCol(); j <= a.UpperCol(); j++)
            {
                yield return a[i, j];
            }
        }
    }

    public static TheoryData<string> NoisyLofts() => ["clamped cubic", "clamped quintic, a double knot", "ring of circles"];

    private static List<Shape> Named(string name) => name switch
    {
        "clamped cubic" => Sections(),
        "clamped quintic, a double knot" => Sections(5, 2),
        _ => Ring(),
    };

    // The ported loft comes out rational, its weights the fit's noise; Kerf's has the same poles, knots and degrees without
    // them, moves by less than LoftWeights.Move, has the same faces and edges, and the same volume but for rounding
    [Theory]
    [MemberData(nameof(NoisyLofts))]
    public void A_lofts_noise_weights_are_dropped_and_nothing_else_changes(string name)
    {
        List<Shape> sections = Named(name);
        Shape ported = Ported(sections);
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft(sections);
        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Shape made = loft.Value.Shape;

        List<BSplineSurface> before = Surfaces(ported), after = Surfaces(made);
        Assert.Equal(before.Count, after.Count);
        Assert.Contains(before, b => b.IsURational || b.IsVRational);
        for (int k = 0; k < before.Count; k++)
        {
            BSplineSurface b = before[k], a = after[k];
            Assert.False(a.IsURational || a.IsVRational);
            if (b.IsURational || b.IsVRational)
            {
                Assert.True(Spread(b) <= LoftWeights.Spread, $"spread {Spread(b):E2}");
            }
            Assert.Equal((b.UDegree, b.VDegree, b.IsUPeriodic, b.IsVPeriodic), (a.UDegree, a.VDegree, a.IsUPeriodic, a.IsVPeriodic));
            Assert.Equal(b.UKnots, a.UKnots);
            Assert.Equal(b.VKnots, a.VKnots);
            Assert.Equal(b.UMultiplicities, a.UMultiplicities);
            Assert.Equal(b.VMultiplicities, a.VMultiplicities);
            var bp = b.InternalPoles();
            var ap = a.InternalPoles();
            for (int i = bp.LowerRow(); i <= bp.UpperRow(); i++)
            {
                for (int j = bp.LowerCol(); j <= bp.UpperCol(); j++)
                {
                    Assert.Equal(bp[i, j], ap[i, j]);
                }
            }
            b.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
            double far = 0;
            for (int i = 0; i <= 40; i++)
            {
                for (int j = 0; j <= 40; j++)
                {
                    double u = u0 + (u1 - u0) * i / 40, v = v0 + (v1 - v0) * j / 40;
                    Point3D p = b.Value(u, v), q = a.Value(u, v);
                    far = Math.Max(far, Math.Sqrt((p.X - q.X) * (p.X - q.X) + (p.Y - q.Y) * (p.Y - q.Y) + (p.Z - q.Z) * (p.Z - q.Z)));
                }
            }
            Assert.True(far < LoftWeights.Move, $"moved {far:E2}");
        }
        foreach (ShapeKind type in (ShapeKind[])[ShapeKind.Face, ShapeKind.Edge, ShapeKind.Vertex])
        {
            Assert.Equal(Count(ported, type), Count(made, type));
        }
        // Every edge's curve without noise weights now, and its curves on the faces on the new surfaces
        for (var edges = new Explorer(made, ShapeKind.Edge); edges.More(); edges.Next())
        {
            if (Tool.Curve((Edge)edges.Current(), out _, out _) is BSplineCurve3D c)
            {
                Assert.True(!c.IsRational || LoftWeights.Polynomial(c, out _) is null);
            }
        }
        // Each edge's tolerance as the port left it, or grown over it and its vertices' by at most the two moves allowed
        // (decision 3083), and an unchecked loft valid too
        List<Edge> portedEdges = Edges(ported), madeEdges = Edges(made);
        int grown = 0;
        for (int k = 0; k < portedEdges.Count; k++)
        {
            double was = Tool.Tolerance(portedEdges[k]), now = Tool.Tolerance(madeEdges[k]);
            double over = was;
            for (var vertices = new Explorer(portedEdges[k], ShapeKind.Vertex); vertices.More(); vertices.Next())
            {
                over = Math.Max(over, Tool.Tolerance((Vertex)vertices.Current()));
            }
            Assert.True(now == was || (now > over && now <= over + 2 * LoftWeights.Move + 1e-20), $"edge {k}: {was:E3} to {now:E3}");
            grown += now > was ? 1 : 0;
        }
        Assert.True(grown > 0);
        Assert.True(Sweeps.Loft(sections, new LoftOptions { CheckResult = false }).Value.Shape.Validate().IsValid);
        Assert.True(made.Validate().IsValid);
        double v0p = ported.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value, v0m = made.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;
        Assert.Equal(v0p, v0m, Math.Abs(v0p) * 1e-11);
    }

    private static List<Edge> Edges(in Shape shape)
    {
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        var list = new List<Edge>();
        for (var e = new Explorer(shape, ShapeKind.Edge); e.More(); e.Next())
        {
            if (seen.Add(e.Current()))
            {
                list.Add((Edge)e.Current());
            }
        }
        return list;
    }

    private static int Count(in Shape shape, ShapeKind type)
    {
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        for (var e = new Explorer(shape, type); e.More(); e.Next())
        {
            seen.Add(e.Current());
        }
        return seen.Count;
    }

    // Weights meant to differ (sections with weights of their own) are kept
    [Fact]
    public void A_loft_of_rational_sections_keeps_its_weights()
    {
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft(Sections(3, 1, rational: true));
        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.Contains(Surfaces(loft.Value.Shape), b => b.IsURational || b.IsVRational);
        Assert.Equal(Ported(Sections(3, 1, rational: true)).IntegrateVolume().Value, loft.Value.Shape.IntegrateVolume().Value);
    }

    // (c) of the owner's decision 3: where the check falls back on the confirmed measurement (faces with weights of their
    // own), that figure is kept (decision 3020), and measuring the loft again reads it back; where the exact figure decides,
    // nothing is measured, so nothing is kept
    [Fact]
    public void The_checks_confirmed_volume_is_kept_and_the_exact_one_isnt()
    {
        Shape rational = Sweeps.Loft(Sections(3, 1, rational: true)).Value.Shape;
        int read = KeptVolumes.s_read, measured = KeptVolumes.s_measured;
        double volume = rational.IntegrateVolume().Value;
        Assert.Equal((read + 1, measured), (KeptVolumes.s_read, KeptVolumes.s_measured));
        Assert.Equal(Ported(Sections(3, 1, rational: true)).IntegrateVolume(new MassOptions { Tolerance = 1e-6 }).Value, volume, Math.Abs(volume) * 1e-6);

        Shape polynomial = Sweeps.Loft(Sections()).Value.Shape;
        read = KeptVolumes.s_read;
        measured = KeptVolumes.s_measured;
        polynomial.IntegrateVolume();
        Assert.Equal((read, measured + 1), (KeptVolumes.s_read, KeptVolumes.s_measured));
    }

    // Sections of different knots: each its own six interior knots, so the surface has every section's (decision 3082)
    [Fact]
    public void A_loft_whose_sections_knots_were_merged_warns()
    {
        var sections = new List<Shape>();
        for (int s = 0; s < 14; s++)
        {
            double[] inner = [.. Enumerable.Range(1, 6).Select(k => (k + 0.07 * (s + 1)) / 7.5)];
            sections.Add(Loop(3 * s, 10 + Math.Sin(s), 3, inner, turn: 0.05 * s));
        }
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft(sections);

        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Diagnostic warning = Assert.Single(loft.Diagnostics, d => d.Code == ConstructionDiagnostics.LoftKnotsMerged);
        Assert.False(warning.IsError);
        int surfaceKnots = Surfaces(loft.Value.Shape).Max(b => Math.Max(b.UKnotCount, b.VKnotCount));
        Assert.True(surfaceKnots > 64);
        Assert.Contains($"{surfaceKnots} knots", warning.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_loft_whose_sections_share_their_knots_doesnt_warn()
    {
        var sections = new List<Shape>();
        for (int s = 0; s < 14; s++)
        {
            sections.Add(Loop(3 * s, 10 + Math.Sin(s), 3, Even, turn: 0.05 * s));
        }
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft(sections);

        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.DoesNotContain(loft.Diagnostics, d => d.Code == ConstructionDiagnostics.LoftKnotsMerged);
    }

    public static TheoryData<string> ExactLofts() => ["clamped cubic", "clamped quintic, a double knot", "ring of circles"];

    // Polynomial faces, planes of B-spline sides, a closed ring: integrated exactly, to the confirmed figure at 1e-10 within
    // its rounding bound and that tolerance, and the area bound at least the area
    [Theory]
    [MemberData(nameof(ExactLofts))]
    public void A_polynomial_loft_is_integrated_exactly(string name)
    {
        Shape made = Sweeps.Loft(Named(name)).Value.Shape;

        Assert.True(ExactVolume.TryMeasure(made, out double volume, out double areaBound, out double error));
        double confirmed = made.IntegrateVolume(new MassOptions { Tolerance = 1e-12 }).Value;
        Assert.True(error < 1e-6 * Math.Abs(confirmed), $"error {error:E2}");
        Assert.Equal(confirmed, volume, error + 1e-11 * Math.Abs(confirmed));
        Assert.True(areaBound >= made.IntegrateArea(new MassOptions { Tolerance = 1e-10 }).Value);
    }

    [Fact]
    public void A_box_is_integrated_exactly_and_reversed_it_is_less_than_nothing()
    {
        Solid box = Primitives.Box(new Point3D(-3, 2, 5), new Point3D(7, 6, 11)).Value.Shape;

        Assert.True(ExactVolume.TryMeasure(box, out double volume, out double area, out double error));
        Assert.Equal(240, volume, error + 1e-12);
        // The bound is the area, widened for rounding
        Assert.InRange(area, 248, 248 * (1 + 2e-9));
        Assert.True(ExactVolume.TryMeasure(box.Reversed(), out double reversed, out _, out _));
        Assert.Equal(-volume, reversed);
    }

    // A cylinder, weights, a face trimmed inside its box, and a shell: not integrated here, left to the confirmed measurement
    [Fact]
    public void Faces_it_cant_integrate_exactly_are_left_to_the_measurement()
    {
        Assert.False(ExactVolume.TryMeasure(Primitives.Cylinder(5, 10).Value.Shape, out _, out _, out _));
        Assert.False(ExactVolume.TryMeasure(Sweeps.Loft(Sections(3, 1, rational: true)).Value.Shape, out _, out _, out _));
        Shape made = Sweeps.Loft(Sections()).Value.Shape;
        Shape notch = Primitives.Box(new Point3D(6, -3, 8), new Point3D(20, 3, 16)).Value.Shape;
        Shape cut = BooleanOperations.Cut([made], [notch]).Value.Shape;
        Assert.True(cut.IntegrateVolume().Value < made.IntegrateVolume().Value - 1);
        Assert.False(ExactVolume.TryMeasure(cut, out _, out _, out _));
        var shell = new Explorer(made, ShapeKind.Shell).Current();
        Assert.False(ExactVolume.TryMeasure(shell, out _, out _, out _));
    }

    // Decisions 1927 and 2866 keep their meaning: sections in one plane enclose nothing, a ring turned inside out folds
    [Fact]
    public void A_flat_loft_still_encloses_nothing_and_an_inside_out_ring_still_fails()
    {
        Result<ShapeWithHistory<Shape>> flat = Sweeps.Loft([Loop(0, 10, 3, Even), Loop(0, 5, 3, Even)]);
        Assert.True(flat.IsFailure);
        Assert.Equal(ConstructionDiagnostics.NoVolume, flat.Error!.Code);

        // Five hexagons round the ring, the first again at the end: inside out (decision 2866)
        Wire Hexagon(double degrees)
        {
            double t = degrees * Math.PI / 180;
            // In the plane square to the ring: up along z, out along the radius
            Point3D[] corners = [.. Enumerable.Range(0, 6).Select(i =>
            {
                double c = 5 * Math.Cos(Math.PI * i / 3), s = 5 * Math.Sin(Math.PI * i / 3);
                return new Point3D((30 + s) * Math.Cos(t), (30 + s) * Math.Sin(t), c);
            })];
            return ShapeFactory.Polygon(corners, closed: true).Value;
        }
        Wire first = Hexagon(0);
        Result<ShapeWithHistory<Shape>> ring = Sweeps.Loft([first, Hexagon(72), Hexagon(144), Hexagon(216), Hexagon(288), first]);
        Assert.True(ring.IsFailure);
        Assert.Equal(ConstructionDiagnostics.LoftFolds, ring.Error!.Code);
    }
}
