// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Topology;

namespace Kerf.Engine.Foundation;

/// <summary>
/// The check by volume behind "a valid result that is wrong fails loudly" for the local operations (decisions 3085 and
/// 3139): a result whose volume changed by more than the operation could change it is wrong, whatever the
/// validity check says. Each operation bounds what it can change; this compares.
/// </summary>
internal static class ResultVolumes
{
    // Volumes as Booleans measure them (BooleanVolumes.VolumeOf, kept for a frozen shape, decision 3020); the margin is theirs,
    // of the larger volume, for the integration on B-spline faces (decision 1861)
    internal const double Margin = 1e-4;

    /// <summary>
    /// A failure (<c>kerf.invalid-result</c>) if <paramref name="made"/>'s volume differs from <paramref name="shape"/>'s by more
    /// than <paramref name="most"/> and the margin; null if not, or if there's no volume to compare: the shape has no solid, or
    /// a volume couldn't be confirmed (nothing is proved either way, decision 2460). A result with no solid, from a shape with
    /// one, holds none: a feature that left nothing of the shape where it couldn't take it all is caught so. <paramref
    /// name="what"/> names the result ("The draft's result"), <paramref name="reach"/> what bounded the change ("a draft of these
    /// faces at these angles").
    /// </summary>
    internal static Diagnostic? ChangeProblem(Shape shape, Shape made, double most, string what, string reach) =>
        Problem(shape, made, most, most, false, what, reach);

    /// <summary>
    /// The same where the operation bounds what it can take apart from what it can add (a fillet or a chamfer, decision 3579):
    /// a failure if the volume fell by more than <paramref name="mostLost"/> and the margin, or rose by more than
    /// <paramref name="mostGained"/> and the margin.
    /// </summary>
    internal static Diagnostic? ChangeProblem(Shape shape, Shape made, double mostLost, double mostGained, string what, string reach) =>
        Problem(shape, made, mostLost, mostGained, true, what, reach);

    /// <summary>The same where the volumes are known: measured as the faces the two shapes don't share, not over both.</summary>
    internal static Diagnostic? ChangeProblem(double before, double after, double mostLost, double mostGained, string what, string reach) =>
        Problem(before, after, mostLost, mostGained, true, what, reach);

    private static Diagnostic? Problem(Shape shape, Shape made, double mostLost, double mostGained, bool eachWay, string what, string reach)
    {
        double most = Math.Max(mostLost, mostGained);
        if (!double.IsFinite(most) || shape.AllSolids().Length == 0)
        {
            return null;
        }
        double before, after;
        try
        {
            before = BooleanVolumes.VolumeOf(shape);
            after = made.IsDefault || made.AllSolids().Length == 0 ? 0 : BooleanVolumes.VolumeOf(made);
        }
        catch (ArithmeticException)
        {
            return null;
        }
        return Problem(before, after, mostLost, mostGained, eachWay, what, reach);
    }

    private static Diagnostic? Problem(double before, double after, double mostLost, double mostGained, bool eachWay, string what, string reach)
    {
        double most = Math.Max(mostLost, mostGained);
        double changed = Math.Abs(after - before);
        bool lost = after < before;
        if (!double.IsFinite(changed) || changed <= (lost ? mostLost : mostGained) + Margin * Math.Max(Math.Abs(before), Math.Abs(after)))
        {
            return null;
        }
        if (eachWay && mostLost != mostGained)
        {
            // Which way it went, and what bounds that way
            double way = lost ? mostLost : mostGained;
            string bound = way > 0 ? string.Create(CultureInfo.InvariantCulture, $"can {(lost ? "take" : "add")} at most {way:G4}")
                : lost ? "can only add to it" : "can only take from it";
            return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"{what} is wrong: its volume is {after:G6} where the shape's was {before:G6}, a {(lost ? "loss" : "gain")} of {changed:G4}, and {reach} {bound}."));
        }
        string limit = most > 0 ? string.Create(CultureInfo.InvariantCulture, $"can change it by at most {most:G4}") : "can't change it";
        return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
            $"{what} is wrong: its volume is {after:G6} where the shape's was {before:G6}, a change of {changed:G4}, and {reach} {limit}."));
    }
}
