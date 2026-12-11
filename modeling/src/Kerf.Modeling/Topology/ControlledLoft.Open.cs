using System.Globalization;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    // The better way of running an open section must score under this share of the worse, else it can't be told
    private const double DirectionRatio = 0.5;

    /// <summary>
    /// Which way each open section runs (decision 88003): an open section has no "anticlockwise", so each is run whichever
    /// way pairs better with the one before it, start to start against start to end, each scored as a chosen seam is (the
    /// two compared about their centers, scaled to size, and turned plane to plane where both have a plane), the first
    /// as given. Where the better score isn't under half the worse (two segments square to each other), the loft fails with
    /// <see cref="ModelingDiagnostics.LoftDirectionAmbiguous"/>; the way out is <see cref="ModelLoftOptions.Seams"/>, which
    /// on an open section names the end it starts from (any other point fails with
    /// <see cref="ModelingDiagnostics.LoftOptionsConflict"/>). Round a ring, the last must run on into the first as it is:
    /// one that comes back reversed (a Möbius band) fails with <see cref="ModelingDiagnostics.LoftRingTwisted"/>.
    /// </summary>
    private static void Directions(List<Section> sections, ModelLoftOptions options, int first)
    {
        var k = sections.Count;
        if (!options.Seams.IsDefaultOrEmpty)
        {
            for (int i = 0; i < k; i++)
            {
                var section = sections[i];
                var total = section.Length(LoftPairing.ArcLength);
                var at = Resolve(section, options.Seams[i + first], LoftPairing.ArcLength);
                if (Math.Abs(at - total) <= 1e-9 * total)
                    section.Reverse();
                else if (!(Math.Abs(at) <= 1e-9 * total))
                    throw Refusal(ModelingDiagnostics.LoftOptionsConflict, string.Create(CultureInfo.InvariantCulture,
                        $"Section {section.Index + 1} is open, so its seam is the end it starts from, and the seam given lies {at / total:P1} of the way along it: give one of its ends."),
                        [("section", section.Index)], section.Given);
            }
            return;
        }
        for (int i = 1; i <= (options.Closed ? k : k - 1); i++)
        {
            var (a, b) = (sections[i - 1], sections[i % k]);
            var (along, back) = (DirectionScore(a, b, false), DirectionScore(a, b, true));
            var (better, worse) = (Math.Min(along, back), Math.Max(along, back));
            if (!(better < DirectionRatio * worse))
                throw Refusal(ModelingDiagnostics.LoftDirectionAmbiguous, string.Create(CultureInfo.InvariantCulture,
                    $"Which way open section {b.Index + 1} runs beside section {a.Index + 1} can't be told: start to start pairs them {along:G3} apart, start to end {back:G3}, not twice as near either way. Give its seam at the end it starts from."),
                    [("section", b.Index), ("ratio", worse > 0 ? better / worse : 1)], a.Given, b.Given);
            if (back < along)
            {
                // Round a ring, the first is as given: the last running into it backwards is a Möbius band
                if (i == k)
                    throw Refusal(ModelingDiagnostics.LoftRingTwisted,
                        $"Followed round the ring, open section {a.Index + 1} runs into the first section backwards, so the loft would close as a Möbius band: run the sections alike round the ring.",
                        [("section", a.Index)], a.Given, b.Given);
                b.Reverse();
            }
        }
    }

    /// <summary>
    /// How far apart two open sections pair, one run as it is and the other forwards or backwards: at 64 points by arc
    /// length, about their centers, scaled to size, the first turned into the second's plane where both have one.
    /// </summary>
    private static double DirectionScore(Section a, Section b, bool backwards)
    {
        var (na, nb) = (a.Normal, b.Normal);
        var turned = !a.Straight && !b.Straight;
        if (turned && na.Dot(nb) < 0)
            nb = -nb;
        double sum = 0;
        for (int i = 0; i < 64; i++)
        {
            var f = (i + 0.5) / 64;
            var x = (a.AtFraction(f, LoftPairing.ArcLength) - a.Centroid) / a.Size;
            if (turned)
                x = Turn(x, na, nb);
            var y = (b.AtFraction(backwards ? 1 - f : f, LoftPairing.ArcLength) - b.Centroid) / b.Size;
            var d = x - y;
            sum += d.Dot(d);
        }
        return sum;
    }
}
