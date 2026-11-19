using System.Runtime.CompilerServices;

namespace Kerf.Sketching.Numerics;

/// <summary>
/// A value with its gradient and, if asked for, its Hessian over a few variables (unit 19D1): forward differentiation to
/// second order, for the ellipse's rows, whose second derivatives written out by hand would be long and easy to get
/// wrong. Each operation is + − × ÷ or √ on the value and the same on the derivatives, in the order written, so a jet is
/// as deterministic as the rest of the solve (decision 2482).
/// </summary>
/// <remarks>
/// The derivatives are over <see cref="Count"/> slots (at most <see cref="Capacity"/>), each a variable of the sketch;
/// the Hessian is kept as its upper triangle, by <see cref="Index"/>. A jet is a value: every operation returns a new one.
/// </remarks>
internal readonly struct Jet
{
    /// <summary>The most variables a jet differentiates by: two ellipses and a point on each.</summary>
    public const int Capacity = 14;

    private const int TriangleCapacity = Capacity * (Capacity + 1) / 2;

    private readonly Gradient _g;
    private readonly Triangle _h;

    private Jet(double value, int count, bool second, in Gradient g, in Triangle h)
    {
        Value = value;
        Count = count;
        Second = second;
        _g = g;
        _h = h;
    }

    /// <summary>The value.</summary>
    public double Value { get; }

    /// <summary>How many slots the derivatives are over.</summary>
    public int Count { get; }

    /// <summary>Whether the Hessian is kept.</summary>
    public bool Second { get; }

    /// <summary>∂/∂ slot <paramref name="i"/>.</summary>
    public double D(int i) => _g[i];

    /// <summary>∂²/∂ slot i ∂ slot j, i ≤ j.</summary>
    public double DD(int i, int j) => _h[Index(i, j)];

    /// <summary>Where (i, j), i ≤ j, is in the upper triangle.</summary>
    public static int Index(int i, int j) => i * Capacity - i * (i - 1) / 2 + (j - i);

    /// <summary>A constant.</summary>
    public static Jet Constant(double value, int count, bool second) => new(value, count, second, default, default);

    /// <summary>The variable in slot <paramref name="slot"/>, of value <paramref name="value"/>.</summary>
    public static Jet Variable(double value, int slot, int count, bool second)
    {
        var g = default(Gradient);
        g[slot] = 1;
        return new(value, count, second, g, default);
    }

    public static Jet operator +(in Jet a, in Jet b)
    {
        var g = default(Gradient);
        var h = default(Triangle);
        int n = a.Count;
        for (int i = 0; i < n; i++)
            g[i] = a._g[i] + b._g[i];
        if (a.Second)
        {
            for (int i = 0; i < n; i++)
            {
                for (int j = i; j < n; j++)
                {
                    int k = Index(i, j);
                    h[k] = a._h[k] + b._h[k];
                }
            }
        }

        return new(a.Value + b.Value, n, a.Second, g, h);
    }

    public static Jet operator -(in Jet a, in Jet b)
    {
        var g = default(Gradient);
        var h = default(Triangle);
        int n = a.Count;
        for (int i = 0; i < n; i++)
            g[i] = a._g[i] - b._g[i];
        if (a.Second)
        {
            for (int i = 0; i < n; i++)
            {
                for (int j = i; j < n; j++)
                {
                    int k = Index(i, j);
                    h[k] = a._h[k] - b._h[k];
                }
            }
        }

        return new(a.Value - b.Value, n, a.Second, g, h);
    }

    public static Jet operator -(in Jet a) => a * -1.0;

    public static Jet operator -(in Jet a, double c) => new(a.Value - c, a.Count, a.Second, a._g, a._h);

    public static Jet operator *(in Jet a, double c)
    {
        var g = default(Gradient);
        var h = default(Triangle);
        int n = a.Count;
        for (int i = 0; i < n; i++)
            g[i] = c * a._g[i];
        if (a.Second)
        {
            for (int i = 0; i < n; i++)
            {
                for (int j = i; j < n; j++)
                {
                    int k = Index(i, j);
                    h[k] = c * a._h[k];
                }
            }
        }

        return new(c * a.Value, n, a.Second, g, h);
    }

    public static Jet operator *(double c, in Jet a) => a * c;

    // (ab)' = a'b + ab'; (ab)'' = a''b + ab'' + a'b'ᵀ + b'a'ᵀ
    public static Jet operator *(in Jet a, in Jet b)
    {
        var g = default(Gradient);
        var h = default(Triangle);
        int n = a.Count;
        double av = a.Value, bv = b.Value;
        for (int i = 0; i < n; i++)
            g[i] = a._g[i] * bv + av * b._g[i];
        if (a.Second)
        {
            for (int i = 0; i < n; i++)
            {
                for (int j = i; j < n; j++)
                {
                    int k = Index(i, j);
                    h[k] = a._h[k] * bv + av * b._h[k] + (a._g[i] * b._g[j] + b._g[i] * a._g[j]);
                }
            }
        }

        return new(av * bv, n, a.Second, g, h);
    }

    // q = a/b, from a = qb: q' = (a' − q·b')/b; q'' = (a'' − q·b'' − q'b'ᵀ − b'q'ᵀ)/b
    public static Jet operator /(in Jet a, in Jet b)
    {
        var g = default(Gradient);
        var h = default(Triangle);
        int n = a.Count;
        double bv = b.Value;
        double q = a.Value / bv;
        for (int i = 0; i < n; i++)
            g[i] = (a._g[i] - q * b._g[i]) / bv;
        if (a.Second)
        {
            for (int i = 0; i < n; i++)
            {
                for (int j = i; j < n; j++)
                {
                    int k = Index(i, j);
                    h[k] = (a._h[k] - q * b._h[k] - (g[i] * b._g[j] + b._g[i] * g[j])) / bv;
                }
            }
        }

        return new(q, n, a.Second, g, h);
    }

    /// <summary>
    /// √a, from a = v²: v' = a'/(2v); v'' = (a'' − 2v'v'ᵀ)/(2v). At 0, where the root has no derivative, the derivatives
    /// are taken as zero, as a distance's are where its points meet.
    /// </summary>
    public static Jet Sqrt(in Jet a)
    {
        double v = Math.Sqrt(a.Value);
        if (!(v > 0))
            return Constant(v, a.Count, a.Second);
        var g = default(Gradient);
        var h = default(Triangle);
        int n = a.Count;
        double twice = 2 * v;
        for (int i = 0; i < n; i++)
            g[i] = a._g[i] / twice;
        if (a.Second)
        {
            for (int i = 0; i < n; i++)
            {
                for (int j = i; j < n; j++)
                {
                    int k = Index(i, j);
                    h[k] = (a._h[k] - 2 * (g[i] * g[j])) / twice;
                }
            }
        }

        return new(v, n, a.Second, g, h);
    }

    [InlineArray(Capacity)]
    private struct Gradient
    {
        private double _element;
    }

    [InlineArray(TriangleCapacity)]
    private struct Triangle
    {
        private double _element;
    }
}
