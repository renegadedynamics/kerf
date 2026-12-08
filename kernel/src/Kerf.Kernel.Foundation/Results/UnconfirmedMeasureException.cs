// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// An area, volume or centre that couldn't be confirmed to the precision asked for (decision 2460): an
/// <see cref="ArithmeticException"/> whose message is the diagnostic's. The kernel's own checks and proofs catch it and fail,
/// so no figure that isn't known passes one; the engine's own callers catch it, and at a public member's boundary it is the result's error (unit A1b-K, decisions
/// 42001 and 42003): no public member of the kernel throws it.
/// </summary>
internal sealed class UnconfirmedMeasureException(Diagnostic diagnostic) : ArithmeticException(diagnostic.ToString())
{
    /// <summary>The error a <see cref="Result{T}"/> would carry: <c>measurement.accuracy-unconfirmed</c> and why.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
