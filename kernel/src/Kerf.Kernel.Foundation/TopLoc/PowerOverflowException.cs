// New in Kerf (decision 5106): an item of a placement made to a power past what it holds. Not a port.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

namespace Kerf.Engine.Topology;

/// <summary>
/// A placement's item would be raised to a power past the 2,147,483,647 either way that it holds (decision 5106): raising
/// a placement of one item to a power multiplies the powers, and composing two placements adds the powers where a datum
/// meets itself. OCCT's <c>TopLoc_ItemLocation</c> holds the power in a <c>Standard_Integer</c> too, and wraps past it
/// without a word, which gives a placement the data never said; Kerf refuses it. A public member gives it held in the
/// .NET exception of its kind (<see cref="Refusal"/>), as every guard of a public type does.
/// </summary>
internal sealed class PowerOverflowException(long power)
    : NumericOverflowException(FormattableString.Invariant(
        $"A placement's item would be raised to the power {power}, past the {int.MaxValue} either way that an item holds: a datum met itself so many times over that the composed power can't be held."))
{
    /// <summary>The power the item would have held, worked out in 64 bits.</summary>
    public long Power { get; } = power;

    /// <summary>The power, if an item holds it.</summary>
    /// <exception cref="ArgumentException">It is past what an item holds: the placements composed, or the placement and
    /// the power it is raised to, make an item no item can hold (the exception holds this failure).</exception>
    public static int Checked(long power)
        => power is > int.MaxValue or < -int.MaxValue ? throw Refusal.Argument(new PowerOverflowException(power)) : (int)power;

    /// <summary>The failure an exception holds, if it is this one: thrown as itself, or held by a refusal.</summary>
    public static PowerOverflowException? In(Exception exception) => Refusal.Of(exception) as PowerOverflowException;
}
