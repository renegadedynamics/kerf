// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// The size or enclosure of a box asked where it isn't known (<see cref="Kerf.Geometry.ShapeBox"/>, decision 2679): a caller
/// sees an <see cref="InvalidOperationException"/> whose message is the diagnostic's (<c>measurement.box-unknown</c>): misuse,
/// as reading <see cref="Nullable{T}.Value"/> of a null is, since the box says whether it is known. An unknown box is never a
/// figure.
/// </summary>
internal sealed class BoxUnknownException(Diagnostic diagnostic) : InvalidOperationException(diagnostic.ToString())
{
    /// <summary>The error a <see cref="Result{T}"/> would carry: <c>measurement.box-unknown</c> and why.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
