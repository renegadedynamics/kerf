using Kerf.Engine.Numerics;
using System.Runtime.CompilerServices;

namespace Kerf.Modeling;

/// <summary>The coefficients of a <see cref="TaylorModel"/>, held inline (no allocation).</summary>
[InlineArray(TaylorModel.Count)]
internal struct TaylorCoefficients
{
    private double _first;
}

/// <summary>
/// A Taylor model of one variable (Berz–Makino; decision 3207): a polynomial of order <see cref="Order"/> in λ on
/// [−1, 1], and a remainder r with |r| ≤ <see cref="R"/>, standing for every function within R of the polynomial there.
/// Every operation's result stands for every result of the operation on functions its operands stand for: terms past
/// the order and the operands' remainders go into the result's remainder, and so does the rounding of its own floating
/// point arithmetic, bounded a priori (Higham's γ_n of the magnitudes combined; no directed rounding). Polynomial parts
/// combine coefficient by coefficient, so where two models' polynomials cancel (a loft's bending against a face's) the
/// cancellation is exact up to rounding: only the remainders add. A piece of a curve's parameter is mapped onto [−1, 1]
/// by its caller.
/// </summary>
internal struct TaylorModel
{
    /// <summary>The polynomial part's order (decision 3207: 8 is the cheapest at which ordinary pieces resolve at once).</summary>
    public const int Order = 8;

    public const int Count = Order + 1;

    /// <summary>The unit roundoff of a double, 2⁻⁵³.</summary>
    public const double Unit = 1.1102230246251565e-16;

    // A remainder or slack, a sum of nonnegative terms each a product of a few, is computed with a relative error of at
    // most γ_n for n under 60; raised by this factor it is an upper bound
    private const double Inflate = 1 + 128 * Unit;

    public TaylorCoefficients C;

    /// <summary>The remainder's bound: the model stands for functions within this of the polynomial on [−1, 1].</summary>
    public double R;

    /// <summary>
    /// γ_n = n·u / (1 − n·u): the relative error bound of n floating point operations in sequence. Kerf (decision 98203):
    /// computed upward (ProofRounding.Gamma, an ulp outward each step), not to nearest.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static double Gamma(int n) => ProofRounding.Gamma(n);

    // Kerf (decision 98203): the raise past the sum's own roundings (at most 127u of it for the sums here, each of under
    // a hundred nonnegative terms of a few products), its own product then stepped an ulp upward, so the bound never
    // rests on round to nearest
    private static double Up(double x) => ProofRounding.Up(x * Inflate);

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel Constant(double value)
    {
        var t = default(TaylorModel);
        t.C[0] = value;
        return t;
    }

    /// <summary>center + radius·λ, rounding none (both are the doubles given).</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel Affine(double center, double radius)
    {
        var t = default(TaylorModel);
        t.C[0] = center;
        t.C[1] = radius;
        return t;
    }

    /// <summary>
    /// The polynomial Σ coefficients[j]·λʲ, terms past the order into the remainder, with <paramref name="remainder"/>
    /// (the caller's bound on how far its coefficients or its function stray) added.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel Polynomial(ReadOnlySpan<double> coefficients, double remainder = 0)
    {
        var t = default(TaylorModel);
        double tail = 0;
        for (int j = 0; j < coefficients.Length; j++)
            if (j <= Order)
                t.C[j] = coefficients[j];
            else
                tail += Math.Abs(coefficients[j]);
        t.R = Up(tail + remainder);
        return t;
    }

    /// <summary>Σ |c_j|: at least the polynomial part's size anywhere on [−1, 1].</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public readonly double Magnitude()
    {
        double s = 0;
        for (int j = 0; j <= Order; j++)
            s += Math.Abs(C[j]);
        return Up(s);
    }

    /// <summary>The polynomial part at λ (Horner).</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public readonly double At(double lambda)
    {
        double s = C[Order];
        for (int j = Order - 1; j >= 0; j--)
            s = s * lambda + C[j];
        return s;
    }

    /// <summary>This model with <paramref name="more"/> added to its remainder (a function known only within that more).</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public readonly TaylorModel Widened(double more)
    {
        var t = this;
        t.R = Up(R + more);
        return t;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator +(in TaylorModel a, in TaylorModel b)
    {
        var r = default(TaylorModel);
        double slack = 0;
        for (int j = 0; j <= Order; j++)
        {
            r.C[j] = a.C[j] + b.C[j];
            slack += Math.Abs(r.C[j]);
        }
        r.R = Up(a.R + b.R + Unit * slack);
        return r;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator -(in TaylorModel a, in TaylorModel b)
    {
        var r = default(TaylorModel);
        double slack = 0;
        for (int j = 0; j <= Order; j++)
        {
            r.C[j] = a.C[j] - b.C[j];
            slack += Math.Abs(r.C[j]);
        }
        r.R = Up(a.R + b.R + Unit * slack);
        return r;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator -(in TaylorModel a)
    {
        var r = default(TaylorModel);
        for (int j = 0; j <= Order; j++)
            r.C[j] = -a.C[j];
        r.R = a.R;
        return r;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator +(in TaylorModel a, double s)
    {
        var r = a;
        r.C[0] = a.C[0] + s;
        r.R = Up(a.R + Unit * Math.Abs(r.C[0]));
        return r;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator -(in TaylorModel a, double s) => a + -s;

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator +(double s, in TaylorModel a) => a + s;

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator -(double s, in TaylorModel a) => -a + s;

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator *(double s, in TaylorModel a)
    {
        var r = default(TaylorModel);
        double slack = 0;
        for (int j = 0; j <= Order; j++)
        {
            r.C[j] = s * a.C[j];
            slack += Math.Abs(r.C[j]);
        }
        r.R = Up(Math.Abs(s) * a.R + Unit * slack);
        return r;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator *(in TaylorModel a, double s) => s * a;

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorModel operator *(in TaylorModel a, in TaylorModel b)
    {
        var r = default(TaylorModel);
        double tail = 0, ma = 0, mb = 0;
        for (int i = 0; i <= Order; i++)
        {
            ma += Math.Abs(a.C[i]);
            mb += Math.Abs(b.C[i]);
        }
        // Only the coefficients up to each one's last that isn't zero: the products past it are zeros, which add nothing
        // to a coefficient or the tail (a constant, a point's model, costs one product, not 81)
        int na = Order, nb = Order;
        while (na >= 0 && a.C[na] == 0)
            na--;
        while (nb >= 0 && b.C[nb] == 0)
            nb--;
        for (int i = 0; i <= na; i++)
        {
            var ai = a.C[i];
            if (ai == 0)
                continue;
            for (int j = 0; j <= nb; j++)
            {
                var v = ai * b.C[j];
                if (i + j <= Order)
                    r.C[i + j] += v;
                else
                    tail += Math.Abs(v);
            }
        }
        // Each coefficient a sum of at most Order + 1 products: γ of Order + 2 of their magnitudes, at most ma·mb in all
        r.R = Up(tail + a.R * mb + b.R * ma + a.R * b.R + Gamma(Order + 2) * ma * mb + Unit * tail);
        return r;
    }

    /// <summary>
    /// a^α, for a whose polynomial part's constant is positive (or, for α = −1, negative), by the binomial series in
    /// y = (a − a₀)/a₀ to the order, its Lagrange remainder |C(α, K+1)|·q^{K+1}·(1 − q)^{α−K−1} over q = sup |y|, in
    /// Taylor-model arithmetic (Horner's scheme, so the composition's own truncation and rounding are the products');
    /// false where q isn't under 0.9 (the argument strays too far from its centre over the piece, or comes near 0), for
    /// the caller to split the piece.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static bool TryPow(in TaylorModel a, double alpha, out TaylorModel result)
    {
        result = default;
        var c0 = a.C[0];
        if (c0 < 0 && alpha == -1)
        {
            if (!TryPow(-a, -1, out var negated))
                return false;
            result = -negated;
            return true;
        }
        if (!(c0 > 0) || !double.IsFinite(c0) || !(alpha <= 1))
            return false;
        // y = (a − c0)/c0, its rounding (that of 1/c0 among it) in its remainder
        var y = a;
        y.C[0] = 0;
        var inverse = 1 / c0;
        y = inverse * y;
        y.R = Up(y.R + a.R * Unit * Math.Abs(inverse) + 2 * Unit * y.Magnitude());
        // Kerf (decision 98203): q upward, 1 − q downward below
        var q = ProofRounding.AddUp(y.Magnitude(), y.R);
        if (!(q < 0.9))
            return false;
        Span<double> b = stackalloc double[Order + 2];
        b[0] = 1;
        double coefficients = 1;
        for (int n = 1; n <= Order + 1; n++)
        {
            b[n] = b[n - 1] * (alpha - n + 1) / n;
            if (n <= Order)
                coefficients += Math.Abs(b[n]);
        }
        var series = Constant(b[Order]);
        for (int n = Order - 1; n >= 0; n--)
            series = series * y + b[n];
        // The binomial coefficients' own rounding (each within 2n·u), and the series' Lagrange remainder (α − K − 1 < 0, so
        // (1 + ξ)^(α−K−1) is largest at ξ = −q); its own rounding (b's 2(K + 1)u, the two Pows' 8u each, two products) is
        // under 40u, inside the two raises' 256u
        var lagrange = Math.Abs(b[Order + 1]) * Math.Pow(q, Order + 1) * Math.Pow(ProofRounding.Down(1 - q), alpha - Order - 1);
        series.R = Up(series.R + Gamma(2 * Order + 4) * coefficients + Up(Up(lagrange)));
        var scale = alpha == -1 ? 1 / c0 : alpha == -0.5 ? 1 / Math.Sqrt(c0) : alpha == 0.5 ? Math.Sqrt(c0) : Math.Pow(c0, alpha);
        result = scale * series;
        // The scale's own rounding. Kerf (decision 98204): Math.Pow is taken within 4 ulps of the exact (decision 98203; measured
        // within 0.503 ulps on .NET 10's Windows runtime, a platform outside 4 voids it), and an ulp is at most 2u of the
        // value, so 8u; 1/c0, 1/√c0 and √c0 are within 2u
        result.R = Up(result.R + 8 * Unit * Math.Abs(scale) * (series.Magnitude() + series.R));
        return true;
    }

    // Monomial in λ on [−1, 1] to Bernstein of degree Order on s ∈ [0, 1] (λ = 2s − 1): b_k = Σ_i M[k, i]·c_i, and Σ_i |M[k, i]|
    private static readonly double[,] ToBernstein = BernsteinMatrix();

    // The matrix taking a polynomial's power coefficients on [−1, 1] to its Bernstein coefficients, each entry rounded
    // once from its exact value (decision 3216): the entries are sums of rationals over C(n, m), so the integers L·entry
    // (L the binomials' least common multiple) are summed exactly in 64 bits, then divided by L in one rounding (within u
    // of the entry). Summed in doubles they cancelled to 3e-15 of a column's largest entry, more than Range's γ allowed for
    private static double[,] BernsteinMatrix()
    {
        int n = Order;
        static long Binomial(int top, int k)
        {
            long r = 1;
            for (int t = 0; t < k; t++)
                r = r * (top - t) / (t + 1);
            return r;
        }
        static long Gcd(long a, long b) => b == 0 ? a : Gcd(b, a % b);
        long lcm = 1;
        for (int mm = 0; mm <= n; mm++)
            lcm = lcm / Gcd(lcm, Binomial(n, mm)) * Binomial(n, mm);
        var m = new double[n + 1, n + 1];
        for (int k = 0; k <= n; k++)
            for (int i = 0; i <= n; i++)
            {
                // λ^i = Σ_mm C(i, mm)·2^mm·(−1)^(i−mm)·s^mm; s^mm = Σ_{k ≥ mm} C(k, mm)/C(n, mm)·B_k
                long sum = 0;
                for (int mm = 0; mm <= Math.Min(i, k); mm++)
                    sum += Binomial(i, mm) * (1L << mm) * ((i - mm) % 2 == 0 ? 1 : -1) * Binomial(k, mm) * (lcm / Binomial(n, mm));
                m[k, i] = (double)sum / lcm;
            }
        return m;
    }

    /// <summary>
    /// The model's range on [−1, 1]: its polynomial part's Bernstein coefficients' (whose hull holds the polynomial),
    /// widened by their rounding (γ of a few times the order, of the sums' magnitudes) and the remainder; never wider
    /// than the constant ± the other coefficients' magnitudes.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public readonly (double Lo, double Hi) Range()
    {
        // A constant's (a point's model): every Bernstein coefficient is the constant (the matrix's first column is 1s), so
        // the same sums without the zeros (which add nothing)
        var constant = true;
        for (int j = 1; j <= Order && constant; j++)
            constant = C[j] == 0;
        if (constant)
        {
            var b0 = 0.0 + C[0];
            var slack0 = Up(R + Gamma(4 * Order + 8) * Math.Abs(b0));
            var crude0 = Up(0.0 + R + Unit * (Math.Abs(C[0]) + 0.0));
            // Kerf (decision 98203): the ends stepped outward past their own rounding
            return (Math.Max(ProofRounding.Down(b0 - slack0), ProofRounding.Down(C[0] - crude0)),
                    Math.Min(ProofRounding.Up(b0 + slack0), ProofRounding.Up(C[0] + crude0)));
        }
        double lo = double.PositiveInfinity, hi = double.NegativeInfinity, size = 0;
        for (int k = 0; k <= Order; k++)
        {
            double b = 0, m = 0;
            for (int i = 0; i <= Order; i++)
            {
                var v = ToBernstein[k, i] * C[i];
                b += v;
                m += Math.Abs(v);
            }
            lo = Math.Min(lo, b);
            hi = Math.Max(hi, b);
            size = Math.Max(size, m);
        }
        var slack = Up(R + Gamma(4 * Order + 8) * size);
        double spread = 0;
        for (int j = 1; j <= Order; j++)
            spread += Math.Abs(C[j]);
        var crude = Up(spread + R + Unit * (Math.Abs(C[0]) + spread));
        // Kerf (decision 98203): the ends stepped outward past their own rounding
        return (Math.Max(ProofRounding.Down(lo - slack), ProofRounding.Down(C[0] - crude)),
                Math.Min(ProofRounding.Up(hi + slack), ProofRounding.Up(C[0] + crude)));
    }

    /// <summary>The largest size the model takes on [−1, 1], from <see cref="Range"/>.</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public readonly double MostAbs()
    {
        var (lo, hi) = Range();
        return Math.Max(Math.Abs(lo), Math.Abs(hi));
    }

    /// <summary>The least size the model takes on [−1, 1] (none where its range holds 0), from <see cref="Range"/>.</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public readonly double LeastAbs()
    {
        var (lo, hi) = Range();
        return lo > 0 ? lo : hi < 0 ? -hi : 0;
    }

    /// <summary>Where on [−1, 1] the polynomial part's size is largest, among 33 even points: where a piece is sampled.</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public readonly double LargestAt()
    {
        double best = -1, at = 0;
        for (int i = 0; i <= 32; i++)
        {
            var x = -1 + i / 16.0;
            var v = Math.Abs(At(x));
            if (v > best)
                (best, at) = (v, x);
        }
        return at;
    }
}

/// <summary>A vector of three <see cref="TaylorModel"/>s.</summary>
internal readonly struct TaylorVector(TaylorModel x, TaylorModel y, TaylorModel z)
{
    public readonly TaylorModel X = x, Y = y, Z = z;

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorVector Constant(double x, double y, double z) => new(TaylorModel.Constant(x), TaylorModel.Constant(y), TaylorModel.Constant(z));

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorVector operator +(in TaylorVector a, in TaylorVector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorVector operator -(in TaylorVector a, in TaylorVector b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorVector operator *(in TaylorModel s, in TaylorVector a) => new(s * a.X, s * a.Y, s * a.Z);

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static TaylorVector operator *(double s, in TaylorVector a) => new(s * a.X, s * a.Y, s * a.Z);

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public TaylorModel Dot(in TaylorVector b) => X * b.X + Y * b.Y + Z * b.Z;

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public TaylorModel Dot(Vector3D b) => X * b.X + Y * b.Y + Z * b.Z;

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public TaylorVector Cross(in TaylorVector b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);

    /// <summary>The vector at λ (its polynomial parts).</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public Vector3D At(double lambda) => new(X.At(lambda), Y.At(lambda), Z.At(lambda));

    /// <summary>At least its length anywhere on [−1, 1].</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public double MostLength() => ProofRounding.Up(Math.Sqrt(Square(X.MostAbs()) + Square(Y.MostAbs()) + Square(Z.MostAbs())) * (1 + 8 * TaylorModel.Unit));

    private static double Square(double x) => x * x;
}
