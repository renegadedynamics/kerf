// Swarf's unfiled fault U2 and its request 44 (kernel decision 2943): a threaded hole's sleeve, cut as Swarf cuts it, failed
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
    /// Every case without a lead-in that failed before decision 2943 (on Kerf's integration at 947933aa8, with the classifier's
    /// proofs of decision 2941), four of those with one, and three that didn't fail: size, allowance, depth in diameters,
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

    // The review's three-start M10 through 12 mm, left-hand: on Kerf's integration and on decision 2943's branch it removed
    // nothing, the blank whole (1246.4 for 464.7), valid and a success. Its raw result's vertex grows to 10.9 and its builders
    // leave faces out (kernel decision 2944, occt-issues.md); it now fails with a code, and would pass here if made right. Only
    // with KERF_THREAD_SWEEP=1, as it takes the longest of any
    [Fact]
    public void A_three_start_thread_cuts_right_or_fails_with_a_code()
    {
        if (Environment.GetEnvironmentVariable("KERF_THREAD_SWEEP") != "1")
        {
            return;
        }

        var sleeve = new ThreadSleeve(10, 1.5, 0, 12, Through: true, LeftHanded: true) { Starts = 3 };
        Result<Part> made = sleeve.Blank().Subtract(sleeve.Tools());
        if (!made.TryGetValue(out Part? cut))
        {
            Assert.Equal(DiagnosticCode.InvalidResult, made.Error!.Code);
            return;
        }

        double expected = sleeve.BlankVolume - sleeve.Removed();
        Assert.True(cut.IsValid);
        Assert.True(Math.Abs(cut.Volume - expected) <= 1e-6 * sleeve.BlankVolume, $"{cut.Volume} against {expected}");
    }

    // The review's sphere of radius 25 at y = 1e-5 less everything above y = 0 (OCCT #825's second sphere, by a box): the cut
    // as made is invalid, the whole sphere with a vertex of 49.9, and Kerf.Modeling returned it, a success, as its clean
    // was proved wrong and the result as made stood in without being validated. It's now made again and right
    [Fact]
    public void A_sphere_a_hair_off_the_cut_through_its_middle_loses_its_half()
    {
        const double r = 25, y = 1e-5;
        Part sphere = new Sphere(r).Moved(Placement.Translation(new Vector3D(0, y, 0)));
        Result<Part> made = sphere.Subtract(new Box(120, 60, 120, align: new Alignment(Align.Center, Align.Minimum, Align.Center)).Shape);
        double expected = 4.0 / 3 * Math.PI * r * r * r - Math.PI * (r + y) * (r + y) * (3 * r - (r + y)) / 3;
        if (!made.TryGetValue(out Part? cut))
        {
            Assert.Fail(made.Error!.Message);
            return;
        }

        Assert.True(cut.IsValid);
        Assert.Equal(1, cut.Volume / expected, 1e-6);
    }

    // The third review: the same sphere 2e-5, 5e-6 and 1e-6 off the box, whose first result is right (32724.8845 for
    // 32724.8842 at 2e-5), was refused by decision 2945's first version. A point 18.75 inside the removed half was held by
    // the result's degenerate face at the pole, whose 2D classifier said inside, and so counted as on the result's
    // boundary. The check passes a first result that's right, and refuses one that's wrong; and one right by volume whose
    // edges' tolerance the Boolean grew to a large part of its size (50 of 75 at 5e-6) it refuses as well, as nothing after it
    // was right (kernel decision 2821: a hole drilled through removed nothing). The checked cut is then made again, right to the
    // tolerance it has, under 1e-4, over its faces (4e-7 of it)
    [Theory]
    [InlineData(2e-5)]
    [InlineData(5e-6)]
    [InlineData(1e-6)]
    public void A_sphere_near_the_cut_through_its_middle_is_judged_right_when_it_is(double y)
    {
        const double r = 25;
        Shape sphere = new Sphere(r).Moved(Placement.Translation(new Vector3D(0, y, 0))).Shape;
        Shape box = new Box(120, 60, 120, align: new Alignment(Align.Center, Align.Minimum, Align.Center)).Shape;
        double expected = 4.0 / 3 * Math.PI * r * r * r - Math.PI * (r + y) * (r + y) * (3 * r - (r + y)) / 3;
        Result<ShapeWithHistory<Shape>> raw = BooleanOperations.Cut([sphere], [box], new BooleanOptions { CheckResult = false });
        Assert.True(raw.IsSuccess);
        Shape made = raw.Value!.Shape;
        bool right = made.IsValid && Math.Abs(made.Volume - expected) <= 1e-7 * expected;
        bool loose = made.Edges().Any(e => !e.IsDegenerate && e.Tolerance > 1);
        Diagnostic? check = BooleanVolumes.Check(global::Kerf.Booleans.BooleanKind.Cut, [sphere], [box], made);
        Assert.True(right && !loose ? check is null : check is not null, $"{made.Volume} against {expected}, valid {made.IsValid}: {check?.Message ?? "passed"}");

        Result<ShapeWithHistory<Shape>> cut = BooleanOperations.Cut([sphere], [box]);
        Assert.True(cut.IsSuccess, cut.Error?.Message);
        Assert.Equal(1, cut.Value!.Shape.Volume / expected, 1e-6);
        Assert.True(cut.Value.Shape.Edges().Max(e => e.Tolerance) < 1e-4);
    }

    /// <summary>
    /// The whole sweep, M3 to M12 at both allowances, one to four diameters deep, either hand, blind and through, with and
    /// without the lead-in in the same cut: 448 cuts, about 15 minutes on one thread, so only with KERF_THREAD_SWEEP=1. One
    /// case at a time, as one test of all of them ran silent past the test runner's hang limit. Without the switch, one
    /// case of each hand stands for them.
    /// </summary>
    public static TheoryData<double, double, double, int, bool, bool, bool> Sweep()
    {
        if (Environment.GetEnvironmentVariable("KERF_THREAD_SWEEP") != "1")
        {
            return new() { { 8, 1.25, 0.2, 1, false, false, true }, { 12, 1.75, 0, 1, true, true, false } };
        }

        var data = new TheoryData<double, double, double, int, bool, bool, bool>();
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
                                data.Add(major, pitch, allowance, k, through, left, leadIn);
                            }
                        }
                    }
                }
            }
        }

        return data;
    }

    [Theory]
    [MemberData(nameof(Sweep))]
    public void Every_size_hand_depth_and_allowance_cuts_first_time(double major, double pitch, double allowance, int diameters, bool through,
                                                                    bool leftHanded, bool leadIn) =>
        CutsFirstTime(new ThreadSleeve(major, pitch, allowance, diameters * major, through, leftHanded, leadIn));

    // The cut succeeds without being made again (no warning that it was made the other way round, with a fuzzy value or with
    // its crossings apart), is valid, and takes what the tools' outline does
    private static void CutsFirstTime(ThreadSleeve sleeve)
    {
        Part blank = sleeve.Blank();
        Result<Part> made = blank.Subtract(sleeve.Tools());
        Assert.True(made.IsSuccess, $"{sleeve}: {string.Join(" ", made.Diagnostics.Select(d => d.Message))}");
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithInputsSwapped || d.Code == BooleanDiagnostics.RetriedWithFuzzyTolerance
                                                      || d.Code == BooleanDiagnostics.RetriedWithSeparateCrossingVertices);
        Part cut = made.Value;
        Assert.True(cut.IsValid, sleeve.ToString());
        double expected = sleeve.BlankVolume - sleeve.Removed();
        Assert.True(Math.Abs(cut.Volume - expected) <= 1e-6 * sleeve.BlankVolume, $"{sleeve}: {cut.Volume} against {expected}");
    }
}

/// <summary>The threads whose tools are a hair off touching the blank, apart from <see cref="ThreadCutTests"/> so that the two run side by side (decision 71002).</summary>
public class ThreadNearTouchTests
{
    /// <summary>
    /// The review's near touches (kernel decision 2944): the screw, its core and its bore moved along the axis by a few
    /// tolerances, so the wall's double corner is near the blank's top instead of on it, at M5 through 10 mm (either hand), M6
    /// blind 6 mm left-hand and M10 through 12.75 mm; each as the whole cut and as the screw alone. The seven the review
    /// named run always; all 112 with KERF_THREAD_SWEEP=1, as they took most of the suite's time.
    /// </summary>
    public static TheoryData<int, double, bool> NearTouches()
    {
        if (Environment.GetEnvironmentVariable("KERF_THREAD_SWEEP") != "1")
        {
            return new()
            {
                { 2, -1e-6, false }, { 2, -5e-7, false }, { 2, 1e-6, true },
                { 0, 1e-6, false }, { 0, -2e-6, true },
                { 1, -2e-6, true },
                { 3, -1e-6, false },
            };
        }

        var data = new TheoryData<int, double, bool>();
        for (int which = 0; which < 4; which++)
        {
            foreach (double shift in new[] { 3e-7, -3e-7, 5e-7, -5e-7, 1e-6, -1e-6, 1.5e-6, -1.5e-6, 2e-6, -2e-6, 3e-6, -3e-6, 5e-6, -5e-6 })
            {
                foreach (bool screwAlone in new[] { false, true })
                {
                    data.Add(which, shift, screwAlone);
                }
            }
        }

        return data;
    }

    // Before decision 2944 these gave, on Kerf's integration and on the branch of decision 2943 alike, valid results of the
    // wrong volume with no diagnostic: the blank whole, or with only the core cut, the screw's faces kept as a shell of their
    // own. Each is now right, or fails with a code; never a success that's wrong
    [Theory]
    [MemberData(nameof(NearTouches))]
    public void A_sleeve_whose_corner_is_near_the_blanks_top_is_cut_right_or_fails_with_a_code(int which, double shift, bool screwAlone) =>
        Assert.Null(NearTouch(which, shift, screwAlone));

    // What's wrong with a near touch's cut: null if it's right or fails with a code
    private static string? NearTouch(int which, double shift, bool screwAlone)
    {
        ThreadSleeve sleeve = which switch
        {
            0 => new(5, 0.8, 0, 10, Through: true, LeftHanded: false),
            1 => new(5, 0.8, 0, 10, Through: true, LeftHanded: true),
            2 => new(6, 1, 0, 6, Through: false, LeftHanded: true),
            _ => new(10, 1.5, 0, 12.75, Through: true, LeftHanded: false),
        };
        sleeve = sleeve with { Shift = shift };
        List<Shape> tools = sleeve.Tools();
        double expected = sleeve.BlankVolume - (screwAlone ? sleeve.ScrewRemoved() : sleeve.Removed());
        return RightOrLoud(sleeve.Blank().Subtract(screwAlone ? tools.Take(1) : tools), expected, sleeve.BlankVolume,
                           $"{sleeve}{(screwAlone ? ", the screw alone" : "")}");
    }

    /// <summary>
    /// Request 44's own box, and the M5 through 10 mm box the review used beside it, with the screw, its core and the cone
    /// moved a hair along the axis (the review of kernel decision 2944).
    /// </summary>
    public static TheoryData<int, double> BoxesMoved()
    {
        var data = new TheoryData<int, double>();
        foreach (int which in new[] { 0, 1, 2 })
        {
            foreach (double shift in new[] { 1e-6, -1e-6, 2e-6, -2e-6, 5e-6 })
            {
                data.Add(which, shift);
            }
        }

        return data;
    }

    // These cut, valid and with no diagnostic, to two solids: the right one and a column of the blank inside the screw's inner
    // wall, 11.10 of it, which the core should have taken (3158.163 for 3147.060; with the cone, 3156.524 for 3146.655).
    // The column's faces are the box's top and bottom and the screw's inner wall, all the result's own and so on its
    // boundary, and the check passed points there as agreeing though they were deep inside the core. They're now right or
    // fail with a code
    [Theory]
    [MemberData(nameof(BoxesMoved))]
    public void Request_44s_box_with_its_tools_moved_a_hair_is_cut_right_or_fails_with_a_code(int which, double shift)
    {
        ThreadSleeve sleeve = which switch
        {
            0 => new(3, 0.5, 0.2, 8, Through: true, LeftHanded: false) { InBox = true },
            1 => new(3, 0.5, 0.2, 8, Through: true, LeftHanded: false) { InBox = true, Cone = (0.83, 2.225, 1.39, -0.89) },
            _ => new(5, 0.8, 0, 10, Through: true, LeftHanded: false) { InBox = true },
        };
        sleeve = sleeve with { Shift = shift };
        Assert.Null(RightOrLoud(sleeve.Blank().Subtract(sleeve.Tools()), sleeve.BlankVolume - sleeve.Removed(), sleeve.BlankVolume, sleeve.ToString()));
    }

    // Null if the cut is valid and of the volume expected, or fails with a code; what's wrong otherwise
    private static string? RightOrLoud(Result<Part> made, double expected, double size, string what)
    {
        if (!made.TryGetValue(out Part? cut))
        {
            return made.Error is { } error && !string.IsNullOrEmpty(error.Code.Value) ? null : $"{what}: failed with no code";
        }

        if (!cut.IsValid)
        {
            return $"{what}: invalid";
        }

        return Math.Abs(cut.Volume - expected) <= 1e-6 * size ? null : $"{what}: {cut.Volume} against {expected}, with no code";
    }
}
