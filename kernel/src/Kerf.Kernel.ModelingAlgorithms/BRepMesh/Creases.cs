// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Meshing;

/// <summary>
/// The parameters at which a surface (or, in U, a curve) made of Bézier patches is only continuous: its first derivatives
/// jump there, so <see cref="PoleBounds"/>' bounds on its second derivatives hold on each side but not across (decision
/// 83601).
/// </summary>
/// <remarks>
/// What a search by branch and bound has to do about them: a box with a crease strictly inside (<see cref="InsideU"/>) has
/// only the bounds that need no second derivatives, and is divided at the crease, not at its middle; and where the distance
/// slopes all across a box towards a side of it that is a crease (<see cref="AtU"/>), its least is on the crease, which is
/// searched as a box of no width. Elsewhere such a box holds no nearest point: past its side the distance goes on falling.
/// </remarks>
internal sealed class Creases(double[] u, double[] v, double lengthU, double lengthV)
{
    /// <summary>The crease strictly inside (lo, hi) of the U parameters nearest the middle, or null.</summary>
    public double? InsideU(double lo, double hi) => Inside(u, lo, hi, lengthU);

    /// <summary>The crease strictly inside (lo, hi) of the V parameters nearest the middle, or null.</summary>
    public double? InsideV(double lo, double hi) => Inside(v, lo, hi, lengthV);

    /// <summary>Whether a box's side, a U parameter, is a crease.</summary>
    public bool AtU(double at) => Array.BinarySearch(u, at) >= 0;

    /// <summary>Whether a box's side, a V parameter, is a crease.</summary>
    public bool AtV(double at) => Array.BinarySearch(v, at) >= 0;

    /// <summary>The creases along U and along V, ascending.</summary>
    public (IReadOnlyList<double> U, IReadOnlyList<double> V) All => (u, v);

    // Within a rounding of the box's end a crease isn't inside it: a face that starts at one may start a rounding before it
    private static double? Inside(double[] creases, double lo, double hi, double length)
    {
        double slack = 1e-13 * (length + Math.Abs(lo) + Math.Abs(hi)), middle = 0.5 * (lo + hi);
        if (creases.Length == 0 || !(hi - lo > 2 * slack))
        {
            return null;
        }

        int at = Array.BinarySearch(creases, middle);
        at = at < 0 ? ~at : at;
        double? found = null;
        for (int i = Math.Max(0, at - 1); i <= Math.Min(creases.Length - 1, at); i++)
        {
            if (creases[i] > lo + slack && creases[i] < hi - slack && (found is not { } f || Math.Abs(creases[i] - middle) < Math.Abs(f - middle)))
            {
                found = creases[i];
            }
        }

        return found;
    }
}
