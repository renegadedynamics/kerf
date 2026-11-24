// Swarf's unfiled fault U2 and its request 44 (kernel decision 9601): a threaded hole's sleeve, cut as Swarf cuts it, failed
// "Unorientable shape" at M3, M5, M6 and M10, left-hand blind most often, and with its lead-in cone in the same cut at every
// size; Swarf retried with another screw, and cut the cone by a second cut. The face
// builder made the screw's inner wall, a face ruled between two one-turn helices, into loops of two edges closed in 3D but
// not on the face, as the wall meets itself at one vertex at two places of its parameters.
using Kerf.Booleans;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class ThreadCutTests
{
    // ISO 261's coarse pitches, M3 to M12
    private static readonly (double Major, double Pitch)[] Sizes = [(3, 0.5), (4, 0.7), (5, 0.8), (6, 1), (8, 1.25), (10, 1.5), (12, 1.75)];

    /// <summary>
    /// Every case without a lead-in that failed before decision 9601 (on Kerf's integration at 947933aa8, with the classifier's
    /// proofs of decision 9501), four of those with one, and three that didn't fail: size, allowance, depth in diameters,
    /// through, left-hand, lead-in.
    /// </summary>
    public static TheoryData<double, double, double, int, bool, bool, bool> Failed() => new()
    {
        { 3, 0.5, 0, 3, false, false, false }, { 3, 0.5, 0.2, 3, false, false, false },
        { 3, 0.5, 0, 1, false, true, false }, { 3, 0.5, 0, 2, false, true, false }, { 3, 0.5, 0, 3, false, true, false },
        { 3, 0.5, 0.2, 1, false, true, false }, { 3, 0.5, 0.2, 2, false, true, false }, { 3, 0.5, 0.2, 3, false, true, false },
        { 5, 0.8, 0, 2, true, false, false }, { 5, 0.8, 0, 2, true, true, false },
        { 6, 1, 0, 3, false, false, false }, { 6, 1, 0.2, 3, false, false, false },
        { 6, 1, 0, 1, false, true, false }, { 6, 1, 0, 2, false, true, false }, { 6, 1, 0, 3, false, true, false },
        { 6, 1, 0.2, 1, false, true, false }, { 6, 1, 0.2, 2, false, true, false }, { 6, 1, 0.2, 3, false, true, false },
        { 10, 1.5, 0, 3, false, true, false }, { 10, 1.5, 0.2, 3, false, true, false },
        // With the lead-in in the same cut (request 44): every right-hand through hole three or four diameters deep failed, at
        // every size and both allowances; four of the 28
        { 3, 0.5, 0, 3, true, false, true }, { 5, 0.8, 0.2, 4, true, false, true }, { 8, 1.25, 0, 3, true, false, true },
        { 12, 1.75, 0.2, 4, true, false, true },
        // Cut before as now
        { 5, 0.8, 0.2, 4, false, true, false }, { 8, 1.25, 0.2, 2, true, false, false }, { 4, 0.7, 0, 2, false, true, true },
    };

    [Theory]
    [MemberData(nameof(Failed))]
    public void A_threaded_holes_sleeve_cuts_first_time_to_its_volume(double major, double pitch, double allowance, int diameters, bool through,
                                                                      bool leftHanded, bool leadIn) =>
        CutsFirstTime(new ThreadSleeve(major, pitch, allowance, diameters * major, through, leftHanded, leadIn));

    // Request 44's example: a 20 × 20 × 8 box less an M3 screw with a 0.2 allowance through it, its core and the cone of a
    // lead-in, in one cut
    [Fact]
    public void A_thread_and_its_lead_in_cut_in_one_go_as_in_request_44() =>
        CutsFirstTime(new ThreadSleeve(3, 0.5, 0.2, 8, Through: true, LeftHanded: false) { InBox = true, Cone = (0.83, 2.225, 1.39, -0.89) });

    // Request 44's other cones: half-angles of 30°, 45° and 60°, tips at three radii inside the thread's minor radius, each
    // reaching a quarter pitch past the major radius at the top and going on half a millimetre above it
    [Theory]
    [InlineData(30, 0.6)]
    [InlineData(30, 0.83)]
    [InlineData(30, 1.0)]
    [InlineData(45, 0.6)]
    [InlineData(45, 0.83)]
    [InlineData(45, 1.0)]
    [InlineData(60, 0.6)]
    [InlineData(60, 0.83)]
    [InlineData(60, 1.0)]
    public void An_m3_thread_and_a_cone_cut_in_one_go(double halfAngle, double tip)
    {
        double slope = Math.Tan(halfAngle * Math.PI / 180), mouth = (3 + 0.2) / 2 + 0.5 / 4, foot = -(mouth - tip) / slope;
        CutsFirstTime(new ThreadSleeve(3, 0.5, 0.2, 8, Through: true, LeftHanded: false)
        {
            InBox = true, Cone = (tip, tip + (0.5 - foot) * slope, 0.5 - foot, foot),
        });
    }

    /// <summary>
    /// The whole sweep, M3 to M12 at both allowances, one to four diameters deep, either hand, blind and through, with and
    /// without the lead-in in the same cut: 448 cuts, about 15 minutes on one thread, so only with KERF_THREAD_SWEEP=1.
    /// </summary>
    [Fact]
    public void Every_size_hand_depth_and_allowance_cuts_first_time()
    {
        if (Environment.GetEnvironmentVariable("KERF_THREAD_SWEEP") != "1")
        {
            return;
        }

        var wrong = new List<string>();
        foreach (var (major, pitch) in Sizes)
        {
            foreach (bool leadIn in new[] { false, true })
            {
                foreach (bool through in new[] { false, true })
                {
                    foreach (bool left in new[] { false, true })
                    {
                        foreach (double allowance in new[] { 0, 0.2 })
                        {
                            for (int k = 1; k <= 4; k++)
                            {
                                var sleeve = new ThreadSleeve(major, pitch, allowance, k * major, through, left, leadIn);
                                try
                                {
                                    CutsFirstTime(sleeve);
                                }
                                catch (Exception e) when (e is Xunit.Sdk.XunitException or ModelingException)
                                {
                                    wrong.Add($"{sleeve}: {e.Message}");
                                }
                            }
                        }
                    }
                }
            }
        }

        Assert.Empty(wrong);
    }

    // The cut succeeds without being made again (no warning that it was made the other way round, with a fuzzy value or with
    // its crossings apart), is valid, and takes what the tools' outline does
    private static void CutsFirstTime(ThreadSleeve sleeve)
    {
        Part blank = sleeve.Blank();
        Result<Part> made = blank.Subtract(sleeve.Tools());
        Assert.True(made.IsSuccess, $"{sleeve}: {string.Join(" ", made.Diagnostics.Select(d => d.Message))}");
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanOperations.BuiltOtherWayRound || d.Code == BooleanOperations.BuiltWithFuzzyValue
                                                      || d.Code == BooleanOperations.BuiltWithCrossingsApart);
        Part cut = made.Value;
        Assert.True(cut.IsValid, sleeve.ToString());
        double expected = sleeve.BlankVolume - sleeve.Removed();
        Assert.True(Math.Abs(cut.Volume - expected) <= 1e-6 * sleeve.BlankVolume, $"{sleeve}: {cut.Volume} against {expected}");
    }
}
