using Kerf.Sketching.Numerics;
using Kerf.Sketching.Solving;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Unit 17C's numerics: the rows' second derivatives against differences of their first, and the sparse LDLᵀ against a
/// dense solve. Written fresh.
/// </summary>
public class SparseNumericsTests
{
    // Every kind of term with second derivatives, over 16 variables (eight points)
    public static TheoryData<string> Terms => ["distance", "point-line", "point-line midpoint", "angle", "angle 30", "bisector", "sum",
                                               "spline", "spline quintic",
                                               "ellipse on", "ellipse line", "ellipse normal", "ellipse cross", "ellipse cross circle",
                                               "ellipse bisector", "ellipse shared", "ellipse sum"];

    private static Row RowOf(string name) => name switch
    {
        "distance" => new Row(0, Term.Distance(0, 2, 1.5)),
        "point-line" => new Row(0, Term.PointLine(4, 0, 2, -1)),
        "point-line midpoint" => new Row(0, Term.PointLine(4, 0, 2, 1, 6)),
        "angle" => new Row(0, Term.Angle(0, 2, 4, 6, 0, 1)),
        "angle 30" => new Row(0, Term.Angle(8, 10, 12, 14, Math.Sqrt(3) / 2, 0.5)),
        "bisector" => new Row(0, Term.Bisector(4, 0, 2)),
        "sum" => new Row(0, Term.Distance(0, 2), Term.Angle(0, 2, 4, 6, 1, 0), Term.Linear(3, 2, 5, -1), 0.25),
        "spline" => new Row(0, Term.SplinePoint(1, 6, 3, 15, 1.5), Term.Linear(13, -1)),
        "spline quintic" => new Row(0, Term.SplinePoint(0, 7, 5, 14, -0.75)),
        // Ellipses (unit 19D1): the centre at c, its major axis's end at c + 2, the minor radius at b
        "ellipse on" => new Row(0, Term.EllipseOn(0, 2, 6)),
        "ellipse line" => new Row(0, Term.EllipseLine(0, 2, 4, 8, -1)),
        "ellipse normal" => new Row(0, Term.EllipseNormal(0, 2, 6, 8, 10)),
        "ellipse cross" => new Row(0, Term.EllipseCross(0, 2, 6, 8, 10, 14)),
        "ellipse cross circle" => new Row(0, Term.EllipseCross(0, 2, 6, 8, 10, -1)),
        "ellipse bisector" => new Row(0, Term.EllipseBisector(0, 8, 10, 2, 6)),
        "ellipse shared" => new Row(0, Term.EllipseCross(0, 2, 6, 0, 8, 12)),   // one point on both, as a point On two ellipses
        _ => new Row(0, Term.EllipseOn(4, 0, 15), Term.EllipseNormal(8, 0, 15, 10, 12), Term.Distance(0, 2), 0.5),
    };

    private struct DenseSink(double[,] h) : IHessianSink
    {
        public readonly void Add(int a, int b, double value)
        {
            h[a, b] += value;
            if (a != b)
                h[b, a] += value;
        }
    }

    [Theory]
    [MemberData(nameof(Terms))]
    public void Second_derivatives_match_differences_of_the_first(string name)
    {
        var row = RowOf(name);
        var random = new Random(17031);
        for (int trial = 0; trial < 20; trial++)
        {
            var x = new double[16];
            for (int j = 0; j < 16; j++)
                x[j] = 10 * random.NextDouble() - 5;
            var h = new double[16, 16];
            var sink = new DenseSink(h);
            Equations.AddHessian(row, 2.0, x, ref sink);
            for (int b = 0; b < 16; b++)
            {
                // Central differences of the gradient along variable b
                const double step = 1e-6;
                var plus = (double[])x.Clone();
                var minus = (double[])x.Clone();
                plus[b] += step;
                minus[b] -= step;
                var gPlus = new double[16];
                var gMinus = new double[16];
                Equations.Evaluate(row, plus, gPlus);
                Equations.Evaluate(row, minus, gMinus);
                for (int a = 0; a < 16; a++)
                {
                    double expected = 2.0 * (gPlus[a] - gMinus[a]) / (2 * step);
                    Assert.True(Math.Abs(expected - h[a, b]) <= 1e-5 * (1 + Math.Abs(expected)),
                                $"{name}, trial {trial}: ∂²/∂x{a}∂x{b} is {h[a, b]:R}, differences give {expected:R}");
                }
            }
        }
    }

    [Fact]
    public void A_row_s_variables_are_those_it_reads()
    {
        Assert.Equal([0, 1, 2, 3, 4, 5, 6, 7], Equations.Variables(new Row(0, Term.PointLine(4, 0, 2, 1, 6))));
        Assert.Equal([0, 1, 2, 3, 4, 5, 6, 7], Equations.Variables(RowOf("sum")));
        Assert.Equal([3, 9], Equations.Variables(new Row(0, Term.Linear(9, 1, 3, -1))));
    }

    [Fact]
    public void The_sparse_LDL_solves_a_quasi_definite_system_as_a_dense_solve_does()
    {
        // Twelve variables, nine rows each reading three of them; K = [H Jᵀ; J −G], H and G positive definite
        var random = new Random(17032);
        int n = 12, m = 9;
        var vars = new int[m][];
        for (int i = 0; i < m; i++)
            vars[i] = [.. Enumerable.Range(0, n).OrderBy(_ => random.Next()).Take(3).Order()];
        var pattern = new KktPattern(n, vars);
        int size = n + m;
        var k = new double[size, size];
        var ldl = new SparseLdl(pattern);
        for (int j = 0; j < n; j++)
            k[j, j] = ldl.Diagonal[j] = 1 + random.NextDouble();
        for (int i = 0; i < m; i++)
        {
            k[n + i, n + i] = ldl.Diagonal[n + i] = -0.5;
            for (int t = 0; t < 3; t++)
            {
                double v = 2 * random.NextDouble() - 1;
                k[n + i, vars[i][t]] = k[vars[i][t], n + i] = v;
                ldl.Values[pattern.JacobianSlots[i][t]] = v;
            }

            // H couples a row's variables
            double c = 0.1 * random.NextDouble();
            k[vars[i][0], vars[i][1]] += c;
            k[vars[i][1], vars[i][0]] += c;
            ldl.Values[pattern.HessianSlots[i][0]] += c;
        }

        Assert.True(ldl.Factor());
        Assert.Equal(n, ldl.PositivePivots);
        var b = new double[size];
        for (int i = 0; i < size; i++)
            b[i] = random.NextDouble() - 0.5;
        var z = (double[])b.Clone();
        ldl.Solve(z);
        for (int i = 0; i < size; i++)
        {
            double sum = 0;
            for (int j = 0; j < size; j++)
                sum += k[i, j] * z[j];
            Assert.True(Math.Abs(sum - b[i]) <= 1e-12, $"row {i}: K·z is {sum:R}, b is {b[i]:R}");
        }
    }

    [Fact]
    public void The_pattern_depends_only_on_which_rows_read_which_variables()
    {
        int[][] vars = [[0, 1, 2, 3], [2, 3, 4, 5], [0, 1, 4, 5], [6, 7], [1, 6]];
        var first = new KktPattern(8, vars);
        var second = new KktPattern(8, [.. vars.Select(v => v.ToArray())]);
        Assert.Equal(first.Order, second.Order);
        Assert.Equal(first.ColumnRows, second.ColumnRows);
        Assert.True(first.Matches(8, vars));
        Assert.False(first.Matches(8, [[0, 1, 2, 3], [2, 3, 4, 5], [0, 1, 4, 5], [6, 7], [1, 7]]));
        Assert.False(first.Matches(9, vars));
    }
}
