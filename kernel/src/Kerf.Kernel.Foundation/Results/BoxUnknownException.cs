// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// The size or enclosure of a box asked where it isn't known (<see cref="Kerf.Geometry.ShapeBox"/>, decision 5051): a caller
/// sees an <see cref="InvalidOperationException"/> whose message is the diagnostic's (<c>measurement.box-unknown</c>), turned
/// back into that diagnostic by <see cref="Diagnostic.FromException"/>, and Kerf.Modeling's operations return it as a
/// failure. An unknown box is never a figure.
/// </summary>
internal sealed class BoxUnknownException(Diagnostic diagnostic) : InvalidOperationException(diagnostic.ToString())
{
    /// <summary>The error a <see cref="Result{T}"/> would carry: <c>measurement.box-unknown</c> and why.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
