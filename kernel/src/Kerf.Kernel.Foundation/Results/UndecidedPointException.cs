// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// A point the solid classifier couldn't decide is inside, outside or on a solid (decision 2941): every line it tried
/// touched a curved face (B-spline, Bézier, revolved or extruded) too closely to prove where it crosses, or the proof's work for the point ran out.
/// Thrown by the classifier to the kernel's own callers, so none can read it as outside: an
/// <see cref="ArithmeticException"/> whose message is the diagnostic's (<c>measurement.classification-unknown</c>); the engine's own callers catch it, and at a public member's boundary it is the result's error (unit A1b-K, decisions
/// 3008 and 42003): no public member of the kernel throws it.
/// It isn't one of the engine's failures, so the ported algorithms' handlers of those don't catch it and carry on.
/// </summary>
internal sealed class UndecidedPointException(Diagnostic diagnostic) : ArithmeticException(diagnostic.ToString())
{
    /// <summary>The error a <see cref="Result{T}"/> would carry: <c>measurement.classification-unknown</c> and the point.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
