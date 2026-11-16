using Kerf.Sketching.Diagnostics;
using Kerf.Sketching.Solving;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Unit 17E's sparse basis of a Jacobian's rows against a dense one (17B's method: an unpivoted Householder QR of the
/// rows as columns, the k-th row accepted reflected onto variable k), written here as the reference: the same rows
/// accepted and refused, the same combinations and the same free coordinates, to rounding. Written fresh.
/// </summary>
public class RowBasisTests
{
    /// <summary>The dense reference.</summary>
    private sealed class DenseBasis(int n, double tolerance)
    {
        private readonly List<double[]> _v = [];
        private readonly List<double> _norms2 = [];
        private readonly List<double[]> _r = [];

        public int Rank => _v.Count;

        public bool Offer(double[] row)
        {
            var y = Apply(row);
            int k = Rank;
            double norm2 = 0, rest2 = 0;
            for (int i = 0; i < n; i++)
                norm2 += row[i] * row[i];
            for (int i = k; i < n; i++)
                rest2 += y[i] * y[i];
            if (norm2 == 0 || !(Math.Sqrt(rest2 / norm2) > tolerance) || k == n)
                return false;
            double norm = Math.Sqrt(rest2);
            double alpha = y[k] >= 0 ? -norm : norm;
            var v = new double[n];
            v[k] = y[k] - alpha;
            double vv = v[k] * v[k];
            for (int i = k + 1; i < n; i++)
            {
                v[i] = y[i];
                vv += v[i] * v[i];
            }

            var column = new double[k + 1];
            Array.Copy(y, column, k);
            column[k] = alpha;
            _v.Add(v);
            _norms2.Add(vv);
            _r.Add(column);
            return true;
        }

        public double[] Combination(double[] g)
        {
            var y = Apply(g);
            int k = Rank;
            var a = new double[k];
            for (int i = k - 1; i >= 0; i--)
            {
                double sum = y[i];
                for (int j = i + 1; j < k; j++)
                    sum -= _r[j][i] * a[j];
                a[i] = sum / _r[i][i];
            }

            return a;
        }

        public double ComplementNorm(int j)
        {
            var e = new double[n];
            e[j] = 1;
            var y = Apply(e);
            double s = 0;
            for (int i = Rank; i < n; i++)
                s += y[i] * y[i];
            return Math.Sqrt(s);
        }

        private double[] Apply(double[] g)
        {
            var y = (double[])g.Clone();
            for (int k = 0; k < _v.Count; k++)
            {
                if (_norms2[k] == 0)
                    continue;
                double dot = 0;
                for (int i = k; i < n; i++)
                    dot += _v[k][i] * y[i];
                double f = 2 * dot / _norms2[k];
                for (int i = k; i < n; i++)
                    y[i] -= f * _v[k][i];
            }

            return y;
        }
    }

    public static TheoryData<string> Sketches => ["rectangle", "rectangle redundant", "slot", "hexagon", "rounded rectangle", "rounded rectangle free",
                                                    "chain 50", "grid 50", "profile 52", "profile 52 redundant", "triangle free"];

    private static ConstrainedSketch Make(string name) => name switch
    {
        "rectangle" => ClassicSketches.RectangleSketch(),
        "rectangle redundant" => ClassicSketches.RectangleSketch().Equal("e", "bottom", "top").Length("d", "top", 40),
        "slot" => ClassicSketches.SlotSketch(),
        "hexagon" => ClassicSketches.Hexagon(),
        "rounded rectangle" => ClassicSketches.RoundedRectangle(),
        "rounded rectangle free" => ClassicSketches.RoundedRectangle().Remove("width").Remove("anchor"),
        "chain 50" => TimingSketches.Chain(50),
        "grid 50" => TimingSketches.Grid(10),
        "profile 52" => TimingSketches.Profile(TimingSketches.Corners(52)),
        "profile 52 redundant" => TimingSketches.Profile(TimingSketches.Corners(52)).Equal("again", "line0", "line1"),
        _ => new ConstrainedSketch().Line("a", new(0, 0), new(10, 0.5)).Line("b", new(10, 0.5), new(4, 7)).Coincident("j", "a.end", "b.start").Length("la", "a", 10),
    };

    [Theory]
    [MemberData(nameof(Sketches))]
    public void The_sparse_basis_decides_as_the_dense_one(string name)
    {
        var solved = Make(name).Solve();
        var sketch = (solved.IsSuccess ? solved.Value : solved.TryGetInvalid(out var invalid) ? invalid : null)!.Sketch;
        var system = new SketchSystem(sketch);
        int n = system.VariableCount, m = system.Rows.Length;
        var r = new double[m];
        var dense = new double[m * n];
        SketchSolver.Evaluate(system, system.Start, r, dense);
        const double tolerance = 1e-9;

        // Two orders: the rows as given, and reversed
        foreach (bool reversed in new[] { false, true })
        {
            var reference = new DenseBasis(n, tolerance);
            var sparse = new RowBasis(n, tolerance);
            var refused = new List<int>();
            for (int t = 0; t < m; t++)
            {
                int i = reversed ? m - 1 - t : t;
                var row = dense.AsSpan(i * n, n).ToArray();
                var vars = Equations.Variables(system.Rows[i]);
                var values = vars.Select(v => row[v]).ToArray();
                bool expected = reference.Offer(row);
                Assert.Equal(expected, sparse.Offer(vars, values));
                if (!expected)
                    refused.Add(i);
            }

            Assert.Equal(reference.Rank, sparse.Rank);
            foreach (int i in refused)
            {
                var row = dense.AsSpan(i * n, n).ToArray();
                var vars = Equations.Variables(system.Rows[i]);
                double[] a = reference.Combination(row), b = sparse.Combination(vars, [.. vars.Select(v => row[v])]);
                Assert.Equal(a.Length, b.Length);
                for (int k = 0; k < a.Length; k++)
                    Near(a[k], b[k], 1e-9 * (1 + Math.Abs(a[k])));
            }

            var norms = sparse.ComplementNorms();
            for (int j = 0; j < n; j++)
                Near(reference.ComplementNorm(j), norms[j], 1e-12);
        }
    }

    [Fact]
    public void A_row_in_the_span_is_refused_and_its_combination_found()
    {
        // Rows over 5 variables: e0 + e1, e1 + e2, e3, then (e0 + e1) − 2(e1 + e2) + 3e3, then e4 + 1e-12·e2
        var basis = new RowBasis(5, 1e-9);
        Assert.True(basis.Offer([0, 1], [1, 1]));
        Assert.True(basis.Offer([1, 2], [1, 1]));
        Assert.True(basis.Offer([3], [1]));
        int[] vars = [0, 1, 2, 3];
        double[] values = [1, -1, -2, 3];
        Assert.False(basis.Offer(vars, values));
        var a = basis.Combination(vars, values);
        Near(1, a[0], 1e-14);
        Near(-2, a[1], 1e-14);
        Near(3, a[2], 1e-14);
        Assert.True(basis.Offer([2, 4], [1e-12, 1]));
        Assert.Equal(4, basis.Rank);
        Assert.False(basis.Offer([], []));
        var norms = basis.ComplementNorms();
        Assert.True(norms[2] > 0.5 && norms[4] < 1e-11);
    }
}
