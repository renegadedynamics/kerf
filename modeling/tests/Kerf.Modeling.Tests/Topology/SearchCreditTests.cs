// Kernel decisions 2852 to 2854: every distance search is credited with the bound it proves, not the share of decision
// 2721. A credited allowance must still cover the truth: checked here against references worked out without the kernel
// (SearchCreditCases), for the whole distance and, where a credit too generous could hide behind a value that is right
// anyway, for each search's own floor.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Engine.Measurement.Distance;
using Kerf.Measurement;
using Kerf.Modeling;
using Xunit.Abstractions;

public class SearchCreditTests(ITestOutputHelper output)
{
    private const double Tolerance = 1e-7;

    public static TheoryData<string> Names => [.. SearchCreditCases.All.Select(c => c.Name)];

    // The reference's own rounding: its points are as exact as doubles at their coordinates
    private static double Slack(CreditCase c) => 1e-12 + 1e-14 * (c.Name.EndsWith(" far", StringComparison.Ordinal) ? 2e4 : 0);

    [Theory]
    [MemberData(nameof(Names))]
    public void A_distance_s_allowance_covers_the_truth(string name)
    {
        CreditCase c = SearchCreditCases.All.Single(x => x.Name == name);
        double truth = c.Truth();
        Result<DistanceResult> measured = MeasureOperations.Distance(c.A(), c.B());
        Assert.True(measured.IsSuccess);
        DistanceResult d = measured.Value;
        output.WriteLine($"{name}: value {d.Value:R}, truth {truth:R}, allowance {d.Uncertainty:G3}, warnings {measured.Diagnostics.Length}");
        // The value is a pair of the shapes' points, so no nearer than the truth (the reference's refinement is as exact
        // as its doubles); and the allowance is what was proved, so the truth is no nearer than the value less it
        Assert.True(d.Value >= truth - 1e-9, $"{name}: the value {d.Value:R} is below the truth {truth:R}");
        Assert.True(d.Value - d.Uncertainty <= truth + Slack(c), $"{name}: {d.Value:R} less {d.Uncertainty:G3} is above the truth {truth:R}");
        foreach (Diagnostic warning in measured.Diagnostics)
        {
            output.WriteLine($"  {warning.Code}: {warning.Message}");
        }
    }

    // A pair of single faces, edges or vertices taken from a case's shapes, with their references' patches: a solid of one
    // face is its face; a cylinder's or cone's its side (the first patch of its reference)
    private static IEnumerable<(Shape A, Shape B, Reference RefA, Reference RefB, string Name)> Pairs()
    {
        foreach (CreditCase c in SearchCreditCases.All)
        {
            if (One(c.A(), c.RefA) is { } a && One(c.B(), c.RefB) is { } b)
            {
                yield return (a.Shape, b.Shape, a.Ref, b.Ref, c.Name);
            }
        }

        static (Shape Shape, Reference Ref)? One(Shape s, Reference r)
        {
            if (s.Type == ShapeKind.Solid)
            {
                var faces = s.Faces();
                var sides = faces.Count == 1 ? faces : [.. faces.Where(f => f.GeometryKind is GeometryKind.Cylinder or GeometryKind.Cone)];
                return sides.Count == 1 ? ((Shape)sides[0], new Reference([r.Patches[0]])) : null;
            }

            return s.Type is ShapeKind.Face or ShapeKind.Edge ? (s, r) : null;
        }
    }

    // Whether the reference's nearest pair is inside both patches (a curve's parameter or a patch's two), away from where a
    // boundary pair, measured apart, would hold it
    private static bool Inside(double[] at, Shape a, Shape b)
    {
        static bool In(double x) => x > 1e-4 && x < 1 - 1e-4;
        bool insideA = a.Type == ShapeKind.Edge ? In(at[0]) : In(at[0]) && In(at[1]);
        bool insideB = b.Type == ShapeKind.Edge ? In(at[2]) : In(at[2]) && In(at[3]);
        return insideA && insideB;
    }

    [Fact]
    public void A_search_s_floor_is_no_further_than_the_pair_it_bounds()
    {
        // Decision 2852: a search's floor bounds every pair inside both shapes, whatever its limit. Where the pair's
        // nearest is inside both, the floor must be no further than it: the check a credit too generous fails, which the
        // distance's own value, right anyway, wouldn't show
        int checkedPairs = 0;
        foreach (var (a, b, refA, refB, name) in Pairs())
        {
            var (truth, at) = Reference.Nearest(refA, refB);
            if (!Inside(at, a, b) || truth < 1e-6)
            {
                continue;
            }

            foreach (double limit in new[] { truth * (1 + 1e-6) + 1e-9, truth * 1.5 + 0.01, truth + 0.5 })
            {
                PairNearest.Outcome outcome = PairNearest.Search(a, b, limit, Tolerance, 0);
                double floor = outcome.Proven ? PairNearest.FloorOf(outcome, Tolerance) : outcome.Lower;
                output.WriteLine($"{name} (limit {limit:G6}): truth {truth:R}, floor {floor:R}, below by {truth - floor:G3}, proven {outcome.Proven}");
                Assert.True(floor <= truth + 1e-12, $"{name}: the search's floor {floor:R} is above the pair's distance {truth:R}");
            }

            checkedPairs++;
        }

        Assert.True(checkedPairs >= 8, $"only {checkedPairs} pairs had their nearest inside both");
    }

    [Theory]
    [InlineData(0.4, 0.1, 0.6)]
    [InlineData(0.5, 0.3, 0.2)]
    [InlineData(1.0, 0.05, 0.4)]
    public void A_point_s_search_along_a_curve_proves_no_further_than_the_curve_is(double x, double y, double z)
    {
        // Decision 2853: a vertex against an edge that is no line or circle, OCCT's sampled extrema refined, is searched
        // along the edge; its floor is no further than the curve's nearest point, and within the tolerance of it
        Point3D[] poles = [new(-1, 0, 0), new(0, 0.4, 0.3), new(1, -0.2, 0.1), new(2, 0.5, 0)];
        Edge edge = new Bezier(poles).Edge;
        var point = new Point3D(x, y, z);
        double truth = Reference.Distance(Reference.Of((_, _) => point), Reference.Of((s, _) => Casteljau(poles, s)));
        var found = PairNearest.PointFloor(point, edge, truth + 1e-3, Tolerance);
        Assert.NotNull(found);
        output.WriteLine($"({x}, {y}, {z}): truth {truth:R}, floor {found.Value.Floor:R}, found {found.Value.Distance:R}");
        Assert.True(found.Value.Floor <= truth + 1e-12, $"the floor {found.Value.Floor:R} is above the truth {truth:R}");
        Assert.True(truth - found.Value.Floor <= 2 * Tolerance, $"the floor {found.Value.Floor:R} is more than the tolerance below {truth:R}");
        Assert.Equal(truth, found.Value.Distance, 10);
    }

    [Fact]
    public void A_distance_proved_to_its_tolerance_says_so()
    {
        // Two Bézier patches facing each other, their nearest pair inside both: proved to within a few times the tolerance,
        // where the share gave a thousandth of the distance (decision 2854's tightening)
        CreditCase c = SearchCreditCases.All.Single(x => x.Name == "bezier-bezier");
        DistanceResult d = MeasureOperations.Distance(c.A(), c.B()).Value;
        Assert.InRange(d.Uncertainty, 0, 1e-6);
        Assert.True(d.Uncertainty < 1e-3 * d.Value / 10, $"the allowance {d.Uncertainty:G3} is the share's of {d.Value:G6}");
    }

    [Fact]
    public void Every_point_of_a_trimmed_faces_pcurves_is_in_the_boxes_its_outside_test_reads()
    {
        // Decision 2856: a box of a face's parameters is taken as outside it only where none of these boxes meets it, so
        // they must hold every point of every pcurve, an arc's bulge between its ends included (a box from the ends alone,
        // the review's M3, misses it). Faces with curved trims: a plate's top with a round hole (twice, the second turned), the
        // hole's own side, a cylinder's side drilled
        // across (B-spline pcurves), a cylinder's side with a window, a sphere with a bite
        Shape plate = global::Kerf.Construction.Primitives.Box(4, 4, 1).Value.Shape - global::Kerf.Construction.Primitives.Cylinder(0.5, 1, Frame3D.At(new Point3D(2, 2, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape;
        // The hole's circle started 0.3 rad off the plate's axes, so its pieces' ends miss its extremes and an arc between
        // them bulges past its ends' box
        Shape turned = global::Kerf.Construction.Primitives.Box(4, 4, 1).Value.Shape - global::Kerf.Construction.Primitives.Cylinder(0.5, 1, Frame3D.At(new Point3D(2, 2, 0), new Vector3D(Math.Cos(0.3), Math.Sin(0.3), 0), new Vector3D(0, 0, 1))).Value.Shape;
        Shape drilled = global::Kerf.Construction.Primitives.Cylinder(1, 3).Value.Shape - global::Kerf.Construction.Primitives.Cylinder(0.3, 3, Frame3D.At(new Point3D(-1.5, 0, 1.5), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))).Value.Shape;
        Shape windowed = global::Kerf.Construction.Primitives.Cylinder(1, 3).Value.Shape - global::Kerf.Construction.Primitives.Box(1.5, 1.95, 1, Frame3D.At(new Point3D(0.5, 0.05, 1), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape;
        Shape bitten = global::Kerf.Construction.Primitives.Sphere(1).Value.Shape - global::Kerf.Construction.Primitives.Box(2, 3, 3, Frame3D.At(new Point3D(0.2, -1.5, -1.5), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape;
        Face[] faces =
        [
            plate.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).OrderByDescending(f => f.Center().Z).First(),
            turned.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).OrderByDescending(f => f.Center().Z).First(),
            turned.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder),
            drilled.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).OrderByDescending(f => f.Area).First(),
            windowed.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder),
            bitten.Faces().First(f => f.GeometryKind == GeometryKind.Sphere),
        ];
        int samples = 0;
        foreach (Face face in faces)
        {
            var boxes = PairNearest.TrimBoxes(face);
            Assert.NotNull(boxes);
            foreach (Edge edge in face.Edges())
            {
                var curve = Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(edge, face, out double first, out double last);
                Assert.NotNull(curve);
                for (int k = 0; k <= 4000; k++)
                {
                    var p = curve.Evaluate(first + (last - first) * k / 4000);
                    Assert.True(boxes.Any(b => p.X >= b.U0 && p.X <= b.U1 && p.Y >= b.V0 && p.Y <= b.V1),
                                $"{face.GeometryKind}: the pcurve's point ({p.X:R}, {p.Y:R}) is in none of its boxes");
                    samples++;
                }
            }
        }

        output.WriteLine($"{samples} points of pcurves, each in a box");
    }

    [Fact]
    public void A_pcurve_box_is_called_proved_only_where_it_is_not_sampled_and_then_it_holds_the_arc()
    {
        // Decision 2857: the outside test reads the bounds' own word whether a box is proved. An offset circle's box is in
        // closed form only where its radius stays positive and its basis is the circle itself; an inward offset past the
        // radius, an offset of a trimmed circle and an offset of an ellipse fall back to samples, and must say so
        var circle = new Kerf.Geometry.CircleCurve2D(new Circle2D(new Axis2D(new Point2D(0.3, -0.2), new Direction2D(1, 0)), 1));
        var ellipse = new Kerf.Geometry.EllipseCurve2D(new Ellipse2D(new Axis2D(new Point2D(0, 0), new Direction2D(0.6, 0.8)), 2, 1));
        var line = new Kerf.Geometry.LineCurve2D(new Line2D(new Point2D(1, 2), new Direction2D(0.3, 0.7)));
        var cases = new (string Name, Kerf.Geometry.Curve2D Curve, double U0, double U1, bool? Proved)[]
        {
            ("line", line, -2, 3, true),
            ("circle", circle, 0.4, 5.9, true),
            ("ellipse", ellipse, 1.0, 4.0, true),
            ("circle trimmed", new Kerf.Geometry.TrimmedCurve2D(circle, 0.4, 2.5), 0.4, 2.5, true),
            ("offset line", new Kerf.Geometry.OffsetCurve2D(line, 0.7), -2, 3, true),
            ("offset circle out", new Kerf.Geometry.OffsetCurve2D(circle, 0.5), 0.4, 5.9, true),
            ("offset circle in", new Kerf.Geometry.OffsetCurve2D(circle, -0.5), 0.4, 5.9, true),
            ("offset of a trimmed circle", new Kerf.Geometry.OffsetCurve2D(new Kerf.Geometry.TrimmedCurve2D(circle, 0.4, 2.5), 0.2), 0.4, 2.5, false),
            ("offset of an ellipse", new Kerf.Geometry.OffsetCurve2D(ellipse, 0.3), 1.0, 4.0, false),
            ("offset circle by +3", new Kerf.Geometry.OffsetCurve2D(circle, 3), 0.4, 5.9, null),
            ("offset circle by -3", new Kerf.Geometry.OffsetCurve2D(circle, -3), 0.4, 5.9, null),
        };
        var proved = new Dictionary<string, bool>();
        foreach (var (name, curve, u0, u1, expected) in cases)
        {
            Kerf.Engine.Geometry.Bounds.Box2d box = new Kerf.Engine.Geometry.Bounds.Computation.Curve2dBounds(curve).Box(u0, u1, 0, out bool isProved);
            proved[name] = isProved;
            output.WriteLine($"{name}: proved {isProved}");
            if (expected is { } e)
            {
                Assert.True(e == isProved, $"{name}: proved {isProved}, expected {e}");
            }

            if (isProved)
            {
                // A box called proved holds the arc: every sample of it, as near as the arc's own rounding
                box.Get(out double x0, out double y0, out double x1, out double y1);
                for (int k = 0; k <= 4000; k++)
                {
                    Point2D p = curve.Evaluate(u0 + (u1 - u0) * k / 4000);
                    Assert.True(p.X >= x0 - 1e-12 && p.X <= x1 + 1e-12 && p.Y >= y0 - 1e-12 && p.Y <= y1 + 1e-12,
                                $"{name}: ({p.X:R}, {p.Y:R}) is outside its proved box");
                }
            }
        }

        // An offset of 3 one way is a circle of radius 4; the other way it passes the centre (radius −2) and is sampled
        Assert.True(proved["offset circle by +3"] != proved["offset circle by -3"], "exactly one way of offsetting by 3 inward past the radius");
    }

    private static Point3D Casteljau(Point3D[] poles, double t)
    {
        var work = (Point3D[])poles.Clone();
        for (int k = work.Length - 1; k > 0; k--)
        {
            for (int i = 0; i < k; i++)
            {
                work[i] = new Point3D(work[i].X + (work[i + 1].X - work[i].X) * t, work[i].Y + (work[i + 1].Y - work[i].Y) * t,
                                      work[i].Z + (work[i + 1].Z - work[i].Z) * t);
            }
        }

        return work[0];
    }
}
