// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// An approximation kept further off than its tolerance where nothing was watching for it (decision 11306): a routine
/// reported it (<see cref="Kerf.InexactFits.Report"/>) outside every scope, so there was no operation to warn of it, and
/// rather than drop it the report fails what was running. A caller sees an <see cref="ArithmeticException"/> whose message
/// is the diagnostic's (<c>geometry.conversion-inexact</c>, with <c>largest</c> and <c>tolerance</c>), turned back into
/// it by <c>Diagnostic.FromException</c>. Like <see cref="UndecidedPointException"/>, it isn't one of the engine's failures,
/// so the ported algorithms' handlers of those don't catch it and carry on.
/// </summary>
internal sealed class InexactFitException(Diagnostic diagnostic) : ArithmeticException(diagnostic.ToString())
{
    /// <summary>The error a <see cref="Result{T}"/> would carry.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
