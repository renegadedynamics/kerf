using System.Globalization;

namespace Kerf.Modeling;

// A ring's last gap (decision 83303). The corners are paired gap by gap round the ring, each gap the way its two sections
// lie nearest; the last gap has no such choice, as it must bring each corner back to the one it started from. Where the
// sections turn on the way round by one of their symmetries (four squares each a quarter of 90° further round), the last
// gap turns back all the others' twist, and said nothing of it.
internal static partial class ControlledLoft
{
    /// <summary>
    /// How much further the ring's last gap must twist than its two sections would lofted alone for the loft to warn, in
    /// degrees (decision 83303). Straight sides between a section and itself turned θ pass cos(θ/2) as far from the middle
    /// half way, so the gap holds (2 + cos θ)/3 of what it would untwisted: 0.5% less at 10°, 2.5% at 22.5°, 21% at 67.5°.
    /// Below it the last gap is within what rounding, a many-sided section's corners (1.4° apart round a 256-gon) and a
    /// smooth section's chosen seam move it.
    /// </summary>
    private const double RingTwistWarning = 10;

    /// <summary>
    /// Warns (<see cref="ModelingDiagnostics.LoftRingTwistsBack"/>) of each loop whose last gap, the one the seams chosen
    /// round the ring leave no choice, twists more than <see cref="RingTwistWarning"/> further than its two sections do
    /// lofted alone. Seams or connectors given for it, or corners paired as drawn, are as asked, and aren't warned of.
    /// </summary>
    private static void WarnRingTwist(List<Loop> loops, List<Kerf.Geometry.Angle> outerTwists, ModelLoftOptions options, LoftPairing pairing)
    {
        foreach (var loop in loops)
        {
            if (loop.C.LeftOver is not { } gap)
                continue;
            var (a, b) = (loop.Sections[gap], loop.Sections[(gap + 1) % loop.Sections.Count]);
            var twist = (ReferenceEquals(loop, loops[0]) ? outerTwists : Twists(loop.Sections, loop.C, pairing))[gap].Degrees;
            if (!(Math.Abs(twist) > RingTwistWarning) || AloneTwist(a, b, options, pairing) is not { } alone
                || !(Math.Abs(twist) - Math.Abs(alone) > RingTwistWarning))
                continue;
            var (from, to) = (gap + 1, (gap + 1) % loop.Sections.Count + 1);
            var where = a.Hole >= 0 ? $" round hole {a.Hole + 1}" : "";
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.LoftRingTwistsBack, string.Create(CultureInfo.InvariantCulture,
                $"Between sections {from} and {to}{where} the loft twists {twist:F1}°, where those two lofted alone twist {alone:F1}°: a ring brings each corner back to the one it started from, so its last gap turns back what the others turned. Turn the sections so that they come round to the first, or loft the ring in two open halves and join them."))
                .WithValue("section", gap).WithValue("twist", twist).WithValue("alone", alone).WithShapes(a.Given, b.Given));
        }
    }

    // The twist of two sections paired as an open loft of them alone pairs them, in degrees; null where that is refused
    // (then there is nothing to compare). The sections' seams and joins are the ring's again after
    private static double? AloneTwist(Section a, Section b, ModelLoftOptions options, LoftPairing pairing)
    {
        var (seams, joins, matched) = ((a.Seam, b.Seam), (a.CornerJoins, b.CornerJoins), SmoothJoinsMatched.Value);
        try
        {
            (a.CornerJoins, b.CornerJoins) = (null, null);
            var alone = Correspond([a, b], new ModelLoftOptions { Pairing = options.Pairing, CornerPairing = options.CornerPairing });
            return Twists([a, b], alone, pairing)[0].Degrees;
        }
        catch (ModelingException)
        {
            return null;
        }
        finally
        {
            ((a.Seam, b.Seam), (a.CornerJoins, b.CornerJoins)) = (seams, joins);
            SmoothJoinsMatched.Value = matched;
        }
    }
}
