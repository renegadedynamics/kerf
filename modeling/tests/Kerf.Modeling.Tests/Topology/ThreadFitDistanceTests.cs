// Kernel decision 2750: a bolt in its tapped hole, threaded as Swarf threads them, is measured by the screw that carries the
// threads' faces into themselves, and proved to the model's tolerance. Before, the flanks (B-splines ruled between helices)
// were searched only to a thousandth of the gap, so Swarf's Check fit said "at most 0.0999 mm" at M3 to M6 and couldn't
// check M8 to M12 to the end (measurement.distance-unproven). The reference is worked out from the thread form alone
// (ThreadFit.Reference), not by the kernel.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Engine.Measurement.Distance;
using Kerf.Measurement;
using Kerf.Modeling;

public class ThreadFitDistanceTests
{
    private static readonly (double Major, double Pitch)[] Coarse = [(3, 0.5), (4, 0.7), (5, 0.8), (6, 1), (8, 1.25), (10, 1.5), (12, 1.75)];

    private static readonly (double Major, double Pitch)[] Fine = [(8, 1), (10, 1.25), (12, 1.25), (12, 1.5)];

    /// <summary>
    /// The fits measured: four always (M5 in step, M8 a little out of step, M6 left-hand with a lead-in and a chamfered tip,
    /// a fine M10 far out of step); with KERF_THREAD_SWEEP=1 every coarse size from M3 to M12 in step and 0.04 and 0.08 out
    /// of step, left-hand, with the lead-in and chamfer, and four fine pitches. Size, pitch, step, left-hand, lead-in and chamfer.
    /// </summary>
    public static TheoryData<double, double, double, bool, bool> Fits()
    {
        if (Environment.GetEnvironmentVariable("KERF_THREAD_SWEEP") != "1")
        {
            return new()
            {
                { 5, 0.8, 0, false, false }, { 8, 1.25, 0.04, false, false }, { 6, 1, 0, true, true }, { 10, 1.25, 0.08, false, false },
            };
        }

        var data = new TheoryData<double, double, double, bool, bool>();
        foreach (var (major, pitch) in Coarse.Concat(Fine))
        {
            foreach (double step in new[] { 0.0, 0.04, 0.08 })
            {
                data.Add(major, pitch, step, false, false);
            }
        }

        foreach (var (major, pitch) in Coarse)
        {
            data.Add(major, pitch, 0, true, false);
            data.Add(major, pitch, 0, false, true);
            data.Add(major, pitch, -0.04, true, true);
        }

        return data;
    }

    [Theory]
    [MemberData(nameof(Fits))]
    public void A_bolt_in_its_tapped_hole_is_proved_to_the_models_tolerance(double major, double pitch, double step, bool leftHanded, bool ends)
    {
        var fit = new ThreadFit(major, pitch, LeftHanded: leftHanded, OutOfStep: step, LeadIn: ends, Chamfer: ends);
        Shape bolt = fit.Bolt().Shape.Solids().Single(), hole = fit.Hole().Shape.Solids().Single();
        var (reference, radius) = fit.Reference();
        Result<DistanceResult> measured = MeasureOperations.Distance(bolt, hole, new DistanceOptions { Parallel = true });
        Assert.True(measured.IsSuccess, fit.ToString());
        Assert.Empty(measured.Diagnostics);
        DistanceResult result = measured.Value;
        // The least, proved: within a millionth of the reference (within 2.6e-8 measured), and the allowance the solids' twice the
        // model's tolerance, not the thousandth of the gap it was; with a chamfered tip, where the least may be reached on the
        // chamfer's section edges, the distance they keep from their flank, proved (4.6e-6 at M5 in step)
        Assert.True(Math.Abs(result.Value - reference) <= 1e-6, $"{fit}: {result.Value} against {reference}");
        Assert.InRange(result.Uncertainty, 0, ends ? 1e-5 : 1e-6);
        // Swarf's hand figure, which takes the flanks for planes at the radius where the least is: first order, so within 1e-5
        Assert.True(Math.Abs(result.Value - fit.Hand(radius)) <= 1e-5, $"{fit}: {result.Value} against the hand figure {fit.Hand(radius)}");
    }

    [Fact]
    public void The_flanks_alone_are_proved_as_the_solids_are()
    {
        // Swarf measures the faces within the thread on their own, as compounds of faces: no solid, so no classifier's margin
        var fit = new ThreadFit(8, 1.25);
        Shape bolt = fit.Bolt().Shape, hole = fit.Hole().Shape;
        static bool Thread(Face f) => f.GeometryKind is GeometryKind.BSpline;
        Shape a = Compound.Create(bolt.Faces().Where(Thread).Select(f => (Shape)f));
        Shape b = Compound.Create(hole.Faces().Where(Thread).Select(f => (Shape)f));
        Result<DistanceResult> measured = MeasureOperations.Distance(a, b, new DistanceOptions { Parallel = true });
        Assert.Empty(measured.Diagnostics);
        Assert.Equal(fit.Reference().Distance, measured.Value.Value, 8);
        Assert.InRange(measured.Value.Uncertainty, 0, 1e-6);
    }

    [Fact]
    public void A_bolt_and_its_hole_turned_and_moved_anywhere_are_proved_as_on_their_own_axis()
    {
        // The screw is fitted in any frame; the block's faces, seen at an angle, have boxes over the whole thread and are set
        // aside by their planes' distance from the thread's strips
        var fit = new ThreadFit(8, 1.25);
        var axis = Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(1, 1, 0.3));
        Shape Placed(Part p) => new Part(p.Shape.Solids().Single()).Rotated(axis, Angle.FromDegrees(37)).Moved(Placement.Translation(new Vector3D(5, -7, 11))).Shape;
        Result<DistanceResult> measured = MeasureOperations.Distance(Placed(fit.Bolt()), Placed(fit.Hole()), new DistanceOptions { Parallel = true });
        Assert.Empty(measured.Diagnostics);
        Assert.Equal(fit.Reference().Distance, measured.Value.Value, 8);
        Assert.InRange(measured.Value.Uncertainty, 0, 1e-6);
    }

    [Fact]
    public void A_plain_pin_in_a_tapped_hole_is_proved_against_the_threads_crests()
    {
        // The pin's cylinder is a strip of the hole's screw: 0.05 inside the crests, to the crests' own approximation
        var fit = new ThreadFit(8, 1.25);
        Shape pin = new Cylinder(fit.HoleMinor - 0.05, 6, align: new Alignment(Align.Center, Align.Center, Align.Minimum))
            .Moved(Placement.Translation(new Vector3D(0, 0, -6))).Shape.Solids().Single();
        Result<DistanceResult> measured = MeasureOperations.Distance(pin, fit.Hole().Shape.Solids().Single(), new DistanceOptions { Parallel = true });
        Assert.Empty(measured.Diagnostics);
        Assert.Equal(0.05, measured.Value.Value, 7);
        Assert.InRange(measured.Value.Uncertainty, 0, 1e-6);
    }

    [Fact]
    public void A_bolt_off_the_holes_axis_is_not_taken_as_one_screw_with_it()
    {
        // What it guards: an M8 bolt 0.02 off its hole's axis isn't carried by one screw with it (recognising the hole's flanks
        // against the bolt's screw would prove a wrong figure), so it is searched as before, said where it isn't proved
        var fit = new ThreadFit(8, 1.25) { Aside = 0.02 };
        Shape bolt = fit.Bolt().Shape.Solids().Single(), hole = fit.Hole().Shape.Solids().Single();
        var screws = bolt.Faces().Select(f => Helicoids.SheetOf(Kerf.Engine.Topology.ShapeCasts.Face((Shape)f), null)).Where(h => h is not null).ToList();
        Assert.NotEmpty(screws);
        Helicoids.Screw screw = screws[0]!.Screw;
        Assert.All(hole.Faces(), f => Assert.Null(Helicoids.SheetOf(Kerf.Engine.Topology.ShapeCasts.Face((Shape)f), screw)));
        Result<DistanceResult> measured = MeasureOperations.Distance(bolt, hole, new DistanceOptions { Parallel = true });
        Assert.True(measured.IsSuccess);
        DistanceResult result = measured.Value;
        bool unproven = measured.Diagnostics.Any(d => d.Code == MeasurementDiagnostics.DistanceUnproven);
        Assert.True(unproven || result.Uncertainty > 1e-6, $"{result.Value} allowance {result.Uncertainty}");
        Assert.InRange(result.Value, 0.07, 0.0999);
    }

    public static TheoryData<double> TwoStarts() => Environment.GetEnvironmentVariable("KERF_THREAD_SWEEP") == "1" ? new() { 0, 0.04, 0.08 } : new() { 0 };

    [Theory]
    [MemberData(nameof(TwoStarts))]
    public void A_two_start_bolt_in_its_hole_is_proved_as_one_screw_of_its_lead(double step)
    {
        // Each face of a two-start thread is a ruled helicoid of the lead (twice the pitch): the screw of the lead carries
        // both starts, so the pair is proved as a single start is, against the reference with the lead's rise
        var fit = new ThreadFit(8, 1.25, OutOfStep: step) { Starts = 2 };
        Shape bolt = fit.Bolt().Shape.Solids().Single(), hole = fit.Hole().Shape.Solids().Single();
        Result<DistanceResult> measured = MeasureOperations.Distance(bolt, hole, new DistanceOptions { Parallel = true });
        Assert.Empty(measured.Diagnostics);
        var (reference, radius) = fit.Reference();
        Assert.True(Math.Abs(measured.Value.Value - reference) <= 1e-6, $"{fit}: {measured.Value.Value} against {reference}");
        Assert.InRange(measured.Value.Uncertainty, 0, 1e-6);
        Assert.True(Math.Abs(measured.Value.Value - fit.Hand(radius)) <= 1e-5);
    }

    [Fact]
    public void A_ruled_helicoid_is_recognised_by_a_proof_and_a_loft_isnt()
    {
        Edge low = new Helix(1.25, 1.25, 3.2, new Point3D(0, 0, 0)).Edge, high = new Helix(1.25, 1.25, 4, new Point3D(0, 0, 0.4)).Edge;
        Face flank = (Face)global::Kerf.Construction.Sweeps.Ruled(low, high).Value.Shape;
        var sheet = Helicoids.SheetOf(Kerf.Engine.Topology.ShapeCasts.Face((Shape)flank), null);
        Assert.NotNull(sheet);
        Assert.InRange(sheet.Deviation, 0, 1e-8);
        Assert.Equal(1.25 / (2 * Math.PI), Math.Abs(sheet.Screw.C), 9);
        Assert.Equal(3.2, sheet.R0, 7);
        Assert.Equal(4, sheet.R1, 7);

        // Ruled between a helix and one of another pitch: no screw carries it
        Edge other = new Helix(1.5, 1.5, 4, new Point3D(0, 0, 0.4)).Edge;
        Face skew = (Face)global::Kerf.Construction.Sweeps.Ruled(low, other).Value.Shape;
        Assert.Null(Helicoids.SheetOf(Kerf.Engine.Topology.ShapeCasts.Face((Shape)skew), null));

        // A helix is one, a circle's B-spline isn't a rising one
        var helix = Helicoids.HelixOf(Kerf.Engine.Topology.ShapeCasts.Edge((Shape)low), null);
        Assert.NotNull(helix);
        Assert.InRange(helix.Value.Strip.Deviation, 0, 1e-8);
    }

    [Fact]
    public void Two_strips_least_is_proved_against_a_dense_search()
    {
        // Two flanks of an M8 fit's profile as strips of one screw, against the pattern search of ThreadFit.Reference
        double c = 1.25 / (2 * Math.PI);
        var a = new Helicoids.Strip(3.0, -0.1, 3.5, 0.2, 0, 2 * Math.PI, 0);
        var b = new Helicoids.Strip(3.2, 0.1, 3.8, 0.45, -1, 2 * Math.PI + 1, 0);
        var found = Helicoids.Nearest(a, b, c, 10);
        Assert.NotNull(found);
        double F(double s, double t, double d)
        {
            double ra = 3.0 + 0.5 * s, za = -0.1 + 0.3 * s, rb = 3.2 + 0.6 * t, zb = 0.1 + 0.35 * t, w = za - zb - c * d;
            return Math.Sqrt(Math.Max(0, ra * ra + rb * rb - 2 * ra * rb * Math.Cos(d) + w * w));
        }

        // Densely, then refined by a pattern search from the best of the grid, the profile parameters kept in [0, 1]
        (double S, double T, double D, double F) seed = (0, 0, 0, double.PositiveInfinity);
        for (int i = 0; i <= 50; i++)
        {
            for (int j = 0; j <= 50; j++)
            {
                for (int k = -400; k <= 400; k++)
                {
                    double f = F(i / 50.0, j / 50.0, k * Math.PI / 400);
                    if (f < seed.F)
                    {
                        seed = (i / 50.0, j / 50.0, k * Math.PI / 400, f);
                    }
                }
            }
        }

        var (bs, bt, bd, best) = seed;
        for (double step = 0.02; step > 1e-14;)
        {
            bool moved = false;
            for (int ds = -1; ds <= 1; ds++)
            {
                for (int dt = -1; dt <= 1; dt++)
                {
                    for (int dd = -1; dd <= 1; dd++)
                    {
                        double s = Math.Clamp(bs + ds * step, 0, 1), t = Math.Clamp(bt + dt * step, 0, 1), d = bd + dd * step, f = F(s, t, d);
                        if (f < best)
                        {
                            (bs, bt, bd, best, moved) = (s, t, d, f, true);
                        }
                    }
                }
            }

            if (!moved)
            {
                step /= 2;
            }
        }

        // The refined search is no nearer than the proved bound, and the proved pair is the same; the bound within 5e-9 of
        // it (the search proves F to 2e-9 of the distance, twice over)
        Assert.True(found.Value.Lower <= best + 1e-12, $"{found.Value.Lower} above the search's {best}");
        Assert.True(found.Value.Best - found.Value.Lower <= 5e-9, $"{found.Value} against {best}");
        Assert.Equal(best, found.Value.Best, 9);
    }

    [Fact]
    public void A_lead_in_s_section_edges_are_counted_once()
    {
        // Kernel decision 2949: the screw's bound holds over the faces' own regions, so a fit the screw proves adds no edge
        // gaps for its pairs; its round faces' bounds take off each edge's curve's distance from the flank and from the
        // face's own pcurve. Adding the gaps again on top (decision 2949's review, round 2) gave 1.21e-5 where the chamfer's
        // section edge was 4.0e-6 off the flank and the cone and the sound figure about 8e-6. Since kernel decision 91102
        // (lane SW3) that edge, glued from splines by the clean, takes its curves on its faces from its chain's, and is
        // within 1e-7 of both (9.9e-8 and 9.6e-8, measured exactly below, where its curves from the face fix were 3.98e-6
        // off at a tolerance of 1e-7), so the figure is the proof with those gaps, 2.5e-7: smaller, and still a bound
        var fit = new ThreadFit(8, 1.25, LeadIn: true, Chamfer: true);
        Shape bolt = fit.Bolt().Shape.Solids().Single(), hole = fit.Hole().Shape.Solids().Single();
        // Every edge of both on its faces to 1.5e-7, and within its tolerance, measured as the exact check measures
        foreach (var solid in new[] { bolt, hole })
            foreach (var face in ((Kerf.Topology.Shape)solid).SubShapes<Kerf.Topology.Face>())
                foreach (var edge in face.SubShapes<Kerf.Topology.Edge>())
                {
                    Assert.True(Kerf.Engine.Booleans.Tools.AlgoTools.ComputeTolerance(face, edge, out double off, out _));
                    Assert.InRange(off, 0, Math.Min(1.5e-7, Kerf.Engine.Topology.Brep.Tool.Tolerance(edge)));
                }
        Result<DistanceResult> measured = MeasureOperations.Distance(bolt, hole, new DistanceOptions { Parallel = true });
        Assert.Empty(measured.Diagnostics);
        Assert.True(Math.Abs(measured.Value.Value - fit.Reference().Distance) <= 1e-6);
        Assert.InRange(measured.Value.Uncertainty, 1.5e-7, 1e-6);
    }
}
