// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf;

/// <summary>
/// A number a <see cref="Diagnostic"/> carries, by name: the most a fillet's radius can be (<see cref="Limit"/>), a size no
/// more than which can work (<see cref="Bound"/>), the step of a sequence that failed (<see cref="Step"/>). A program reads
/// it with <see cref="Diagnostic.TryGetValue"/> rather than from the message's words, which may be reworded. Each code's
/// documentation says which names it carries. A shared name makes one promise, the same for every code that carries it.
/// </summary>
/// <remarks>A name has the form of a diagnostic code's (<c>limit</c>, <c>step</c>): lower case, in words of letters,
/// digits and hyphens. Lengths are in the model's units, as the operation's own sizes are.</remarks>
public readonly record struct DiagnosticValue
{
    /// <summary>
    /// Where the operation stops working: a size a thousandth under it builds, and no size beyond it can. At it exactly,
    /// the code's documentation says (a fillet that uses up a face's whole width can't be built yet). Carried only where
    /// Kerf knows both sides, from the geometry or by building just under it, never as a guess; where it knows only the
    /// second, it carries <see cref="Bound"/> instead.
    /// </summary>
    public const string Limit = "limit";

    /// <summary>
    /// A size no more than which can work: beyond it the operation can't succeed, but less may still fail, as the real limit
    /// may be lower and isn't known. A program can offer less than it, never more, and must not present it as what fits.
    /// </summary>
    public const string Bound = "bound";

    /// <summary>
    /// Which step of a sequence the diagnostic is about, counted from 0: a selector's step that couldn't be applied. Always a
    /// whole number, held as a double as every value is.
    /// </summary>
    public const string Step = "step";

    /// <summary>A named number.</summary>
    /// <exception cref="ArgumentException"><paramref name="name"/> isn't of a code's form, or <paramref name="value"/> isn't
    /// finite.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="name"/> is null.</exception>
    public DiagnosticValue(string name, double value)
    {
        KernelArgumentNullException.ThrowIfNull(name);
        if (!DiagnosticCode.IsWellFormed(name))
            throw new KernelArgumentException($"'{name}' isn't a value's name: lower-case words of letters, digits and hyphens", nameof(name));
        if (!double.IsFinite(value))
            throw new KernelArgumentException($"The value '{name}' must be a finite number, not {value}", nameof(value));
        Name = name;
        Value = value;
    }

    /// <summary>The name, of a code's form: <c>limit</c>.</summary>
    public string Name { get; }

    /// <summary>The number.</summary>
    public double Value { get; }

    /// <summary>The value as <c>limit = 10</c>.</summary>
    public override string ToString() => $"{Name} = {Value.ToString(System.Globalization.CultureInfo.InvariantCulture)}";
}
