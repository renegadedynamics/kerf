using System.Runtime.CompilerServices;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// A solve gives the same numbers bit for bit (decision 2482): solved twice, built in another order, on other threads;
/// and the numbers recorded here, which the browser check (interpreted and AOT) compares with too.
/// </summary>
public class DeterminismTests
{
    public static TheoryData<string> Names => ["rectangle", "slot", "L bracket", "hexagon", "rounded rectangle", "spline profile", "on a spline"];

    private static ConstrainedSketch Sketch(string name) => name switch
    {
        "rectangle" => ClassicSketches.RectangleSketch(),
        "slot" => ClassicSketches.SlotSketch(),
        "L bracket" => ClassicSketches.LBracket(),
        "hexagon" => ClassicSketches.Hexagon(),
        "spline profile" => SplineSketches.Profile(),
        "on a spline" => SplineSketches.OnSpline(),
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
    /// </summary>
    [Theory]
    [InlineData("rectangle", "c80239da8deb6d9d")]
    [InlineData("slot", "8543e4a8150d14da")]
    [InlineData("L bracket", "bfb9fd82eadd0b04")]
    [InlineData("hexagon", "f9cb60fdcdabde94")]
    [InlineData("rounded rectangle", "03f8bb868756c894")]
    [InlineData("spline profile", "22c5336739b2e858")]
    [InlineData("on a spline", "16fe79eb533479d9")]
    public void The_solved_bits_are_those_recorded(string name, string hash)
    {
        Assert.Equal(hash, Hash(Bits(Solved(Sketch(name)))));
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
