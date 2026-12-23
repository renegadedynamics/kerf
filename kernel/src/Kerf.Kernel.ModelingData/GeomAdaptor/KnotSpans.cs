// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Adaptors;

/// <summary>
/// Kerf (decision 83401): the knot spans of a curve or a surface, for code that samples them, bounds them or fits a
/// polynomial to each. An adaptor's intervals of <see cref="Continuity.CN"/> aren't them: a B-spline whose degree exceeds
/// its knots' multiplicities by four or more is called CN whole (OCCT's rule: smoothness is counted to C3 and then
/// said to be CN), and the adaptor answers with one interval however many spans it has. As a question of continuity that
/// answer stays; code that wants the spans asks here.
/// </summary>
internal static class KnotSpans
{
    /// <summary>
    /// The order past every continuity: the adaptors' <c>NbIntervals</c> and <c>Intervals</c> asked for it break at every
    /// distinct knot, whatever the continuity there, and an adaptor built on others (an offset, a curve on a surface, a
    /// wire) asks it of them. It is no continuity a curve has, and is never answered. Where the intervals of CN are the
    /// spans already, the bounds are the same, bit for bit (but for a knot within 1e-9 of a trimmed range's end).
    /// </summary>
    public const Continuity EveryKnot = (Continuity)((int)Continuity.CN + 1);

    /// <summary>The bounds of the spans of <paramref name="curve"/> over its range, from 1, both ends included.</summary>
    public static NCollection_Array1<double> Of(CurveAdaptorBase curve)
    {
        var bounds = new NCollection_Array1<double>(1, curve.NbIntervals(EveryKnot) + 1);
        curve.Intervals(bounds, EveryKnot);
        return bounds;
    }

    /// <summary>The bounds of the spans of a 2D <paramref name="curve"/>, as those of a curve.</summary>
    public static NCollection_Array1<double> Of(Curve2DAdaptorBase curve)
    {
        var bounds = new NCollection_Array1<double>(1, curve.NbIntervals(EveryKnot) + 1);
        curve.Intervals(bounds, EveryKnot);
        return bounds;
    }
}
