// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf;

/// <summary>
/// A number a <see cref="Diagnostic"/> carries, by name: the most a fillet's radius can be (<see cref="Limit"/>), the step
/// of a sequence that failed (<see cref="Step"/>). A program reads it with <see cref="Diagnostic.TryGetValue"/> rather
/// than from the message's words, which may be reworded. Each code's documentation says which names it carries.
/// </summary>
/// <remarks>A name has the form of a diagnostic code's (<c>limit</c>, <c>step</c>): lower case, in words of letters,
/// digits and hyphens. Lengths are in the model's units, as the operation's own sizes are.</remarks>
public readonly record struct DiagnosticValue
{
    /// <summary>
    /// The most a size can be: a size above it can't fit, as said where the code is documented. A size at it may not be
    /// buildable either (a fillet that uses up the whole width of a face).
    /// </summary>
    public const string Limit = "limit";

    /// <summary>Which step of a sequence the diagnostic is about, from 0: a selector's step that couldn't be applied.</summary>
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
