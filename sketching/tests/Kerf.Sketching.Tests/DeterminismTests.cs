using System.Runtime.CompilerServices;
using Kerf.Modeling;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// A solve gives the same numbers bit for bit (decision 2482): solved twice, built in another order, on other threads;
/// and the numbers recorded here, which the browser check (interpreted and AOT) compares with too.
/// </summary>
public class DeterminismTests
{
    public static TheoryData<string> Names => ["rectangle", "slot", "L bracket", "hexagon", "rounded rectangle", "spline profile", "on a spline",
                                               "tangent to an ellipse", "elliptical slot"];

    private static ConstrainedSketch Sketch(string name) => name switch
    {
        "rectangle" => ClassicSketches.RectangleSketch(),
        "slot" => ClassicSketches.SlotSketch(),
        "L bracket" => ClassicSketches.LBracket(),
        "hexagon" => ClassicSketches.Hexagon(),
        "spline profile" => SplineSketches.Profile(),
        "on a spline" => SplineSketches.OnSpline(),
        "tangent to an ellipse" => EllipseTests.TangentToEllipse(),
        "elliptical slot" => EllipseTests.EllipticalSlot(),
        _ => ClassicSketches.RoundedRectangle(),
    };

    [Theory]
    [MemberData(nameof(Names))]
    public void A_sketch_solved_twice_gives_the_same_bits(string name)
    {
        var sketch = Sketch(name);
        Assert.Equal(Bits(Solved(sketch)), Bits(Solved(sketch)));
    }

    [Fact]
    public void The_rectangle_and_slot_in_any_order_give_the_same_bits()
    {
        foreach (var steps in new[] { ClassicSketches.Rectangle(), ClassicSketches.Slot() })
        {
            var entities = steps.Entities;
            var constraints = steps.Constraints;
            long[] expected = Bits(Solved(ClassicSketches.Build([.. entities, .. constraints])));
            var orders = new List<Func<ConstrainedSketch, ConstrainedSketch>[]>();
            orders.Add([.. entities.Reverse(), .. constraints.Reverse()]);
            var random = new Random(31103);
            for (int i = 0; i < 6; i++)
                orders.Add([.. entities.OrderBy(_ => random.Next()), .. constraints.OrderBy(_ => random.Next())]);
            foreach (var order in orders)
            {
                var sketch = ClassicSketches.Build(order);
                Assert.NotEqual(sketch.Constraints.Select(c => c.Id), ClassicSketches.Build([.. entities, .. constraints]).Constraints.Select(c => c.Id));
                Assert.Equal(expected, Bits(Solved(sketch)));
            }
        }
    }

    [Fact]
    public void A_sketch_with_a_point_on_a_spline_built_in_another_order_gives_the_same_bits()
    {
        // The parameters of points on splines are ordered by the constraints' ids, as the rows are (unit 19D2): two points
        // on the spline, their constraints added in opposite orders
        var drawn = new ConstrainedSketch().Spline("s", [new(0, 0), new(5, 10), new(15, -5), new(25, 8), new(30, 0)]).Fix("f", "s")
            .Point("p", new(8, 3)).Point("q", new(21, 2)).HorizontalDistance("hp", "s.start", "p", 7.5);
        var one = drawn.On("a", "p", "s").On("b", "q", "s").Distance("pq", "p", "q", 14);
        var other = drawn.Distance("pq", "p", "q", 14).On("b", "q", "s").On("a", "p", "s");
        Assert.Equal(Bits(Solved(one)), Bits(Solved(other)));
    }

    [Fact]
    public void Solves_on_two_threads_at_once_give_the_same_bits()
    {
        var sketch = ClassicSketches.RoundedRectangle();
        long[] expected = Bits(Solved(sketch));
        var results = new long[2][];
        var threads = Enumerable.Range(0, 2).Select(t => new Thread(() =>
        {
            long[] last = [];
            for (int i = 0; i < 20; i++)
                last = Bits(Solved(sketch));
            results[t] = last;
        })).ToList();
        threads.ForEach(t => t.Start());
        threads.ForEach(t => t.Join());
        Assert.Equal(expected, results[0]);
        Assert.Equal(expected, results[1]);
    }

    /// <summary>
    /// The solved numbers, recorded on Windows x64 (.NET 10, RyuJIT): a hash of their bits. A change here is a change of
    /// results, to be meant and recorded (the browser check prints the same hashes). Unit 17C's sparse solve and Newton
    /// nearest-point phase changed them all (decision 2511): the same positions to within 10⁻¹² mm, other last bits.
    /// The two ellipse sketches are unit 19D1's (EllipseTests), whose rows' derivatives come from <c>Jet</c>.
    /// </summary>
    [Theory]
    [InlineData("rectangle", "c80239da8deb6d9d")]
    [InlineData("slot", "8543e4a8150d14da")]
    [InlineData("L bracket", "bfb9fd82eadd0b04")]
    [InlineData("hexagon", "f9cb60fdcdabde94")]
    [InlineData("rounded rectangle", "03f8bb868756c894")]
    [InlineData("spline profile", "22c5336739b2e858")]
    [InlineData("on a spline", "16fe79eb533479d9")]
    [InlineData("tangent to an ellipse", "4c9c4e6f2096c517")]
    [InlineData("elliptical slot", "d08b6f3b3c50a76e")]
    public void The_solved_bits_are_those_recorded(string name, string hash)
    {
        Assert.Equal(hash, Hash(Bits(Solved(Sketch(name)))));
    }

    /// <summary>
    /// A sketch on projected geometry (unit 19D3): on the plane z = 10, the top edges of a 40 × 30 × 10 plate and its hole's
    /// rim projected, then a 10 × 5 tab in the corner at (40, 30) and a ring about the hole, held by them alone. The
    /// projection uses Kerf.Modeling's geometry, whose numbers may differ in the last bits between platforms
    /// (decision 2602); here every projected number is exact (whole millimetres on a plane of unit axes), so the input
    /// is the same everywhere and so are the solved bits, as for a sketch drawn.
    /// </summary>
    internal static ConstrainedSketch ProjectedSketch()
    {
        var plate = ProjectionTests.Plate();
        Edge Side(double x0, double y0, double x1, double y1) => plate.Edges().Single(e =>
            e.GeometryKind == GeometryKind.Line && Math.Abs(e.StartPoint().Z - 10) < 1e-9 && Math.Abs(e.EndPoint().Z - 10) < 1e-9
            && Math.Abs(Math.Min(e.StartPoint().X, e.EndPoint().X) - x0) < 1e-9 && Math.Abs(Math.Max(e.StartPoint().X, e.EndPoint().X) - x1) < 1e-9
            && Math.Abs(Math.Min(e.StartPoint().Y, e.EndPoint().Y) - y0) < 1e-9 && Math.Abs(Math.Max(e.StartPoint().Y, e.EndPoint().Y) - y1) < 1e-9);
        return Profile(new ConstrainedSketch(Frame3D.XY.Offset(10))
            .Project("back", Side(0, 30, 40, 30)).Project("right", Side(40, 0, 40, 30))
            .Project("hole", plate.Edges().Single(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.ArcCenter!.Value.Z) < 1e-9)));
    }

    /// <summary>The tab and ring of <see cref="ProjectedSketch"/>, on its references "back", "right" and "hole".</summary>
    private static ConstrainedSketch Profile(ConstrainedSketch references)
    {
        return references
            .Circle("outer", new(21, 16), 7).Circle("inner", new(20.5, 15), 3)
            .Concentric("k1", "outer", "hole").Concentric("k2", "inner", "hole").Equal("e", "inner", "hole").Diameter("d", "outer", 16)
            .Line("a", new(31, 29), new(39, 29)).Line("b", new(39, 29), new(39, 26))
            .Line("cc", new(39, 26), new(31, 26)).Line("dd", new(31, 26), new(31, 29))
            .Coincident("j1", "a.end", "b.start").Coincident("j2", "b.end", "cc.start")
            .Coincident("j3", "cc.end", "dd.start").Coincident("j4", "dd.end", "a.start")
            .Collinear("on1", "a", "back").Collinear("on2", "b", "right").Parallel("p1", "cc", "back").Parallel("p2", "dd", "right")
            .Length("w", "a", 10).Length("h", "b", 5);
    }

    [Fact]
    public void A_sketch_on_projected_geometry_is_exact_input_and_gives_the_bits_recorded()
    {
        var sketch = ProjectedSketch();
        var back = (SketchLine)sketch.Entity("back");
        var right = (SketchLine)sketch.Entity("right");
        var hole = (SketchCircle)sketch.Entity("hole");
        Assert.Equal([0.0, 30.0, 40.0, 30.0], new[] { back.Start, back.End }.OrderBy(p => p.X).SelectMany(p => new[] { p.X, p.Y }));
        Assert.Equal([40.0, 0.0, 40.0, 30.0], new[] { right.Start, right.End }.OrderBy(p => p.Y).SelectMany(p => new[] { p.X, p.Y }));
        Assert.Equal((20.0, 15.0, 4.0), (hole.Center.X, hole.Center.Y, hole.Radius));

        var solution = Solved(sketch);
        At(solution, "a.end", 40, 30, 1e-12);
        At(solution, "cc.end", 30, 25, 1e-12);
        Assert.Equal(0, solution.DegreesOfFreedom);
        Assert.Equal(Bits(solution), Bits(Solved(sketch)));
        Assert.Equal("e8ff18d7a2513501", Hash(Bits(solution)));
    }

    [Fact]
    public void Projected_numbers_saved_make_the_same_sketch_again_to_the_bit()
    {
        var projected = ProjectedSketch();
        var back = (SketchLine)projected.Entity("back");
        var right = (SketchLine)projected.Entity("right");
        var hole = (SketchCircle)projected.Entity("hole");
        var rebuilt = Profile(new ConstrainedSketch(projected.Frame)
            .Line("back", back.Start, back.End).Reference("back")
            .Line("right", right.Start, right.End).Reference("right")
            .Circle("hole", hole.Center, hole.Radius).Reference("hole"));
        Assert.Equal(projected.Entities.ToArray(), rebuilt.Entities.ToArray());
        Assert.Equal(Bits(Solved(projected)), Bits(Solved(rebuilt)));
        Assert.Same(rebuilt, rebuilt.Reference("hole"));
    }

    /// <summary>FNV-1a over the bits' bytes, as hex.</summary>

    internal static string Hash(long[] bits)
    {
        ulong h = 14695981039346656037;
        foreach (long b in bits)
        {
            for (int k = 0; k < 8; k++)
            {
                h ^= (ulong)((b >> (8 * k)) & 0xff);
                h *= 1099511628211;
            }
        }

        return h.ToString("x16");
    }

    // ---- No fused multiply-add ----

    // 1 + 2⁻³⁰ squared is 1 + 2⁻²⁹ + 2⁻⁶⁰: rounded, the product is 1 + 2⁻²⁹, so a·a − (1 + 2⁻²⁹) is 0 when the
    // multiplication is rounded on its own, and 2⁻⁶⁰ when it is fused with the subtraction
    private const double A = 1 + 1.0 / (1 << 30);
    private const double C = -(1 + 1.0 / (1 << 29));

    [MethodImpl(MethodImplOptions.NoInlining | MethodImplOptions.AggressiveOptimization)]
    private static double MultiplyAddOptimized(double a, double b, double c) => a * b + c;

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static double MultiplyAdd(double a, double b, double c) => a * b + c;

    [Fact]
    public void The_JIT_rounds_a_multiplication_before_an_addition()
    {
        Assert.Equal(1.0 / (1L << 60), Math.FusedMultiplyAdd(A, A, C));   // what fusing would give
        Assert.Equal(0.0, MultiplyAddOptimized(A, A, C));                  // fully optimised from the start
        double sum = 0;
        for (int i = 0; i < 200_000; i++)
            sum += MultiplyAdd(A, A, C);                                  // tier 0, then tier 1 once hot
        Assert.Equal(0.0, sum);
        double[] values = [A, A, C];
        double inline = 0;
        for (int i = 0; i < 200_000; i++)
            inline += values[0] * values[1] + values[2];                  // inlined in a hot loop
        Assert.Equal(0.0, inline);
    }
}
