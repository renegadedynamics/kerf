using System.Runtime.CompilerServices;

namespace Kerf.Sketching.Numerics;

/// <summary>
/// A number the ellipse's rows are written in (unit 19D1): <see cref="Real"/>, its value alone; <see cref="Dual"/>, with
/// its gradient; <see cref="Jet"/>, with its gradient and Hessian. A row written once over <typeparamref name="T"/> gives
/// its residual, its derivatives, or its second derivatives, by forward differentiation: each operation is + − × ÷ or √
/// on the value and the same on the derivatives, in the order written, so the value is the same bits in all three and
/// as deterministic as the rest of the solve (decision 2482).
/// </summary>
internal interface IJet<T> where T : struct, IJet<T>
{
    /// <summary>The value.</summary>
    double Value { get; }

    /// <summary>A constant, over <paramref name="count"/> slots.</summary>
    static abstract T Constant(double value, int count);

    /// <summary>The variable in slot <paramref name="slot"/> of <paramref name="count"/>, of value <paramref name="value"/>.</summary>
    static abstract T Variable(double value, int slot, int count);

    static abstract T operator +(in T a, in T b);

    static abstract T operator -(in T a, in T b);

    static abstract T operator -(in T a, double c);

    static abstract T operator *(in T a, double c);

    static abstract T operator *(double c, in T a);

    static abstract T operator *(in T a, in T b);

    static abstract T operator /(in T a, in T b);

    /// <summary>√a; where it is 0, its derivatives are taken as zero, as a distance's are where its points meet.</summary>
    static abstract T Sqrt(in T a);

    /// <summary>−a, as −1·a.</summary>
    static virtual T Negate(in T a) => a * -1.0;
}

/// <summary>A value alone: what a residual without derivatives is written in.</summary>
internal readonly struct Real(double value) : IJet<Real>
{
    public double Value { get; } = value;

    public static Real Constant(double value, int count) => new(value);

    public static Real Variable(double value, int slot, int count) => new(value);

    public static Real operator +(in Real a, in Real b) => new(a.Value + b.Value);

    public static Real operator -(in Real a, in Real b) => new(a.Value - b.Value);

    public static Real operator -(in Real a, double c) => new(a.Value - c);

    public static Real operator *(in Real a, double c) => new(c * a.Value);

    public static Real operator *(double c, in Real a) => new(c * a.Value);

    public static Real operator *(in Real a, in Real b) => new(a.Value * b.Value);

    public static Real operator /(in Real a, in Real b) => new(a.Value / b.Value);

    public static Real Sqrt(in Real a) => new(Math.Sqrt(a.Value));
}

/// <summary>A value and its gradient over a few variables, the slots (at most <see cref="Jet.Capacity"/>).</summary>
internal readonly struct Dual : IJet<Dual>
{
    private readonly Jet.Gradient _g;

    private Dual(double value, int count, in Jet.Gradient g)
    {
        Value = value;
        Count = count;
        _g = g;
    }

    public double Value { get; }

    /// <summary>How many slots the gradient is over.</summary>
    public int Count { get; }

    /// <summary>∂/∂ slot <paramref name="i"/>.</summary>
    public double D(int i) => _g[i];

    public static Dual Constant(double value, int count) => new(value, count, default);

    public static Dual Variable(double value, int slot, int count)
    {
        var g = default(Jet.Gradient);
        g[slot] = 1;
        return new(value, count, g);
    }

    public static Dual operator +(in Dual a, in Dual b)
    {
        Unsafe.SkipInit(out Jet.Gradient g);
        for (int i = 0; i < a.Count; i++)
            g[i] = a._g[i] + b._g[i];
        return new(a.Value + b.Value, a.Count, g);
    }

    public static Dual operator -(in Dual a, in Dual b)
    {
        Unsafe.SkipInit(out Jet.Gradient g);
        for (int i = 0; i < a.Count; i++)
            g[i] = a._g[i] - b._g[i];
        return new(a.Value - b.Value, a.Count, g);
    }

    public static Dual operator -(in Dual a, double c) => new(a.Value - c, a.Count, a._g);

    public static Dual operator *(in Dual a, double c)
    {
        Unsafe.SkipInit(out Jet.Gradient g);
        for (int i = 0; i < a.Count; i++)
            g[i] = c * a._g[i];
        return new(c * a.Value, a.Count, g);
    }

    public static Dual operator *(double c, in Dual a) => a * c;

    public static Dual operator *(in Dual a, in Dual b)
    {
        Unsafe.SkipInit(out Jet.Gradient g);
        double av = a.Value, bv = b.Value;
        for (int i = 0; i < a.Count; i++)
            g[i] = a._g[i] * bv + av * b._g[i];
        return new(av * bv, a.Count, g);
    }

    public static Dual operator /(in Dual a, in Dual b)
    {
        Unsafe.SkipInit(out Jet.Gradient g);
        double bv = b.Value;
        double q = a.Value / bv;
        for (int i = 0; i < a.Count; i++)
            g[i] = (a._g[i] - q * b._g[i]) / bv;
        return new(q, a.Count, g);
    }

    public static Dual Sqrt(in Dual a)
    {
        double v = Math.Sqrt(a.Value);
        if (!(v > 0))
            return Constant(v, a.Count);
        Unsafe.SkipInit(out Jet.Gradient g);
        double twice = 2 * v;
        for (int i = 0; i < a.Count; i++)
            g[i] = a._g[i] / twice;
        return new(v, a.Count, g);
    }
}

/// <summary>
/// A value with its gradient and Hessian over a few variables, the slots (at most <see cref="Capacity"/>), the Hessian
/// kept as its upper triangle. A jet is a value: every operation returns a new one, and writes every element it covers
/// (those of the first <see cref="Count"/> slots), so the rest, never read, needn't be cleared.
/// </summary>
internal readonly struct Jet : IJet<Jet>
{
    /// <summary>The most variables a jet differentiates by: two ellipses and a point on each.</summary>
    public const int Capacity = 14;

    private const int TriangleCapacity = Capacity * (Capacity + 1) / 2;

    private readonly Gradient _g;
    private readonly Triangle _h;

    private Jet(double value, int count, in Gradient g, in Triangle h)
    {
        Value = value;
        Count = count;
        _g = g;
        _h = h;
    }

    public double Value { get; }

    /// <summary>How many slots the derivatives are over.</summary>
    public int Count { get; }

    /// <summary>∂/∂ slot <paramref name="i"/>.</summary>
    public double D(int i) => _g[i];

    /// <summary>∂²/∂ slot i ∂ slot j, i ≤ j.</summary>
    public double DD(int i, int j) => _h[Index(i, j)];

    private static int Index(int i, int j) => i * Capacity - i * (i - 1) / 2 + (j - i);

    public static Jet Constant(double value, int count) => new(value, count, default, default);

    public static Jet Variable(double value, int slot, int count)
    {
        var g = default(Gradient);
        g[slot] = 1;
        return new(value, count, g, default);
    }

    public static Jet operator +(in Jet a, in Jet b)
    {
        Unsafe.SkipInit(out Gradient g);
        Unsafe.SkipInit(out Triangle h);
        int n = a.Count;
        for (int i = 0; i < n; i++)
        {
            g[i] = a._g[i] + b._g[i];
            for (int j = i; j < n; j++)
            {
                int k = Index(i, j);
                h[k] = a._h[k] + b._h[k];
            }
        }

        return new(a.Value + b.Value, n, g, h);
    }

    public static Jet operator -(in Jet a, in Jet b)
    {
        Unsafe.SkipInit(out Gradient g);
        Unsafe.SkipInit(out Triangle h);
        int n = a.Count;
        for (int i = 0; i < n; i++)
        {
            g[i] = a._g[i] - b._g[i];
            for (int j = i; j < n; j++)
            {
                int k = Index(i, j);
                h[k] = a._h[k] - b._h[k];
            }
        }

        return new(a.Value - b.Value, n, g, h);
    }

    public static Jet operator -(in Jet a, double c) => new(a.Value - c, a.Count, a._g, a._h);

    public static Jet operator *(in Jet a, double c)
    {
        Unsafe.SkipInit(out Gradient g);
        Unsafe.SkipInit(out Triangle h);
        int n = a.Count;
        for (int i = 0; i < n; i++)
        {
            g[i] = c * a._g[i];
            for (int j = i; j < n; j++)
            {
                int k = Index(i, j);
                h[k] = c * a._h[k];
            }
        }

        return new(c * a.Value, n, g, h);
    }

    public static Jet operator *(double c, in Jet a) => a * c;

    // (ab)' = a'b + ab'; (ab)'' = a''b + ab'' + a'b'ᵀ + b'a'ᵀ
    public static Jet operator *(in Jet a, in Jet b)
    {
        Unsafe.SkipInit(out Gradient g);
        Unsafe.SkipInit(out Triangle h);
        int n = a.Count;
        double av = a.Value, bv = b.Value;
        for (int i = 0; i < n; i++)
        {
            g[i] = a._g[i] * bv + av * b._g[i];
            for (int j = i; j < n; j++)
            {
                int k = Index(i, j);
                h[k] = a._h[k] * bv + av * b._h[k] + (a._g[i] * b._g[j] + b._g[i] * a._g[j]);
            }
        }

        return new(av * bv, n, g, h);
    }

    // q = a/b, from a = qb: q' = (a' − q·b')/b; q'' = (a'' − q·b'' − q'b'ᵀ − b'q'ᵀ)/b
    public static Jet operator /(in Jet a, in Jet b)
    {
        Unsafe.SkipInit(out Gradient g);
        Unsafe.SkipInit(out Triangle h);
        int n = a.Count;
        double bv = b.Value;
        double q = a.Value / bv;
        for (int i = 0; i < n; i++)
            g[i] = (a._g[i] - q * b._g[i]) / bv;
        for (int i = 0; i < n; i++)
        {
            for (int j = i; j < n; j++)
            {
                int k = Index(i, j);
                h[k] = (a._h[k] - q * b._h[k] - (g[i] * b._g[j] + b._g[i] * g[j])) / bv;
            }
        }

        return new(q, n, g, h);
    }

    // √a, from a = v²: v' = a'/(2v); v'' = (a'' − 2v'v'ᵀ)/(2v)
    public static Jet Sqrt(in Jet a)
    {
        double v = Math.Sqrt(a.Value);
        if (!(v > 0))
            return Constant(v, a.Count);
        Unsafe.SkipInit(out Gradient g);
        Unsafe.SkipInit(out Triangle h);
        int n = a.Count;
        double twice = 2 * v;
        for (int i = 0; i < n; i++)
            g[i] = a._g[i] / twice;
        for (int i = 0; i < n; i++)
        {
            for (int j = i; j < n; j++)
            {
                int k = Index(i, j);
                h[k] = (a._h[k] - 2 * (g[i] * g[j])) / twice;
            }
        }

        return new(v, n, g, h);
    }

    [InlineArray(Capacity)]
    internal struct Gradient
    {
        private double _element;
    }

    [InlineArray(TriangleCapacity)]
    private struct Triangle
    {
        private double _element;
    }
}
