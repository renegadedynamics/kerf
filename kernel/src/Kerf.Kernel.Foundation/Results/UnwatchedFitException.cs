// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// An approximation kept past its tolerance where no operation was watching for it (decision 5002): a public entry point
/// that doesn't open an <see cref="InexactFits"/> scope reached a routine that keeps such a fit. Thrown as the measures'
/// and the classifier's are (decisions 2460, 9501): a caller sees an <see cref="ArithmeticException"/> whose message is
/// the diagnostic's (<c>geometry.conversion-inexact</c>, an error), turned back into that diagnostic by
/// <see cref="Diagnostic.FromException"/>, and Kerf.Modeling's failure. It isn't one of the engine's failures, so the
/// ported algorithms' handlers of those don't catch it and carry on with the fit.
/// </summary>
internal sealed class UnwatchedFitException(Diagnostic diagnostic) : ArithmeticException(diagnostic.ToString())
{
    /// <summary>The error a <see cref="Result{T}"/> would carry: <c>geometry.conversion-inexact</c>, with <c>largest</c>
    /// and <c>tolerance</c>.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
