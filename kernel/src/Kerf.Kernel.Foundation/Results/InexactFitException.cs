// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// An approximation kept further off than its tolerance where nothing was watching for it (decision 11306): a routine
/// reported it (<see cref="Kerf.InexactFits.Report"/>) outside every scope, so there was no operation to warn of it, and
/// rather than drop it the report fails what was running. A caller sees an <see cref="ArithmeticException"/> whose message
/// is the diagnostic's (<c>geometry.conversion-inexact</c>, with <c>largest</c> and <c>tolerance</c>), turned back into
/// it by <c>Diagnostic.FromException</c>. It is one of the engine's failures (decision 11306, the review of f7c483590), so
/// that every handler of those, at every public boundary that returns a <see cref="Result{T}"/>, turns it into a failed
/// result without being listed: the property that it never escapes is the failures' own, not a list of places. A ported
/// algorithm that catches it and carries on abandons the step it was in, and with it the fit, which is then in nothing
/// it returns.
/// </summary>
internal sealed class InexactFitException(Diagnostic diagnostic) : FailureException(diagnostic.ToString())
{
    /// <summary>The error a <see cref="Result{T}"/> would carry.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
