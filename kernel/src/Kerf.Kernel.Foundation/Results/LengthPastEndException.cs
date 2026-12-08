// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// A point by length that can't be given (decision 2988): a length within a curve whose search came back past its end, or
/// a length past its end whose run on along the curve came back within it, where the curve's extension turns back. A
/// caller sees an <see cref="InvalidOperationException"/> whose message is the diagnostic's (<c>measurement.length-past-end</c>),
/// turned back into that diagnostic by <see cref="Diagnostic.FromException"/>; <see cref="Diagnostic.IsKernelFailure"/> knows
/// it, so Kerf.Modeling's operations say it as a failure.
/// </summary>
internal sealed class LengthPastEndException(Diagnostic diagnostic) : InvalidOperationException(diagnostic.ToString())
{
    /// <summary>The code: <c>measurement.length-past-end</c>.</summary>
    internal static DiagnosticCode Code { get; } = new("measurement.length-past-end");

    /// <summary>The error a <see cref="Result{T}"/> would carry.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
