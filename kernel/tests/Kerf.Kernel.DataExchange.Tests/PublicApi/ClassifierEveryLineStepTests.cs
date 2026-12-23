// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// Decision 97201 (Swarf's "never hang"): <c>trj7_b1-ec-214.stp</c> (OCCT's corpus) has a B-spline face whose last u span
/// is 3.7e-7 wide (knots 0, 1, 1.000000368584, degree 5), its pcurves bulging to u = 1.00089, 2,400 widths past it, where
/// that span's polynomial lands a million millimetres off: the face can't be cut into patches there, and its box is the
/// whole space. Every line from every point may reach it, so none can be proved, and the point is UNKNOWN; the classifier
/// tried all 415 lines first (half a second a point here, 15 seconds in the review's run), freezing Swarf on each pick.
/// Now it says UNKNOWN after the first, and why; and a caller's cancellation stops a classification within a line.
/// </summary>
public class ClassifierEveryLineStepTests
{
    // Points in the solid's box (the probe's seed 1)
    private static readonly Point3D[] Points =
    [
        new(37.0402322942847, -72.46001430737093, 14.799016855021414),
        new(192.57241069783947, 29.322144368617217, 11.653432949942534),
        new(68.39295420443722, 82.62496915436589, -18.813128485905224),
        new(154.1608734039959, -87.74426416719099, -5.325536397650712),
    ];

    private static Shape? Solid()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "step", "trj7_b1-ec-214.stp");
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return null;
        }

        Shape shape = Step.Read(path).Value.ToShape().Value;
        var solids = new List<Shape>();
        for (var e = new Explorer(shape, ShapeKind.Solid); e.More(); e.Next())
        {
            solids.Add(e.Current());
        }

        return Assert.Single(solids);
    }

    [Fact]
    public void A_point_no_line_can_prove_is_unknown_after_one_line()
    {
        if (Solid() is not { } solid)
        {
            return;
        }

        var classifier = new SolidClassifier(solid);
        var watch = Stopwatch.StartNew();
        foreach (Point3D p in Points)
        {
            var route = new List<string>();
            SClassifier.s_route = route;
            try
            {
                classifier.Perform(p, 1e-7);
            }
            finally
            {
                SClassifier.s_route = null;
            }

            Assert.Equal(Containment.Unknown, classifier.StateOrUnknown());
            // One line walked and proved as far as the face that leaves every line unproved, and no other
            Assert.Single(route, r => r.StartsWith("line ", StringComparison.Ordinal));
            Assert.Equal("every line unproved", route[^1]);
            Assert.Contains("can't be cut into patches", classifier.Undecided().Diagnostic.Message, StringComparison.Ordinal);
        }

        // Generous: the four took 2.5 s with the patches made (the first) on a loaded machine, against 4.5 s and over before
        Assert.True(watch.Elapsed < TimeSpan.FromSeconds(30), $"{watch.Elapsed}");

        // Through the public member, with its kept classifier: UNKNOWN, each point well within a second once kept
        Assert.Equal(Containment.Unknown, solid.ClassifyPoint(Points[0], 1e-7).Value);
        watch.Restart();
        foreach (Point3D p in Points)
        {
            Assert.Equal(Containment.Unknown, solid.ClassifyPoint(p, 1e-7).Value);
        }

        Assert.True(watch.Elapsed < TimeSpan.FromSeconds(10), $"{watch.Elapsed}");
    }

    [Fact]
    public void A_caller_cancelling_stops_a_classification_within_a_line()
    {
        if (Solid() is not { } solid)
        {
            return;
        }

        // Every line tried, as before decision 97201: hundreds of lines, each honouring the cancellation
        SClassifier.s_tryEveryLine = true;
        try
        {
            var classifier = new SolidClassifier(solid);
            classifier.Perform(Points[1], 1e-7);
            Assert.Equal(Containment.Unknown, classifier.StateOrUnknown());

            using var cancel = new Kerf.Tests.Shared.SoonCancelled(TimeSpan.FromMilliseconds(50));
            using Cancellation.Scope scope = Cancellation.Use(cancel.Token);
            Assert.ThrowsAny<OperationCanceledException>(() => classifier.Perform(Points[2], 1e-7));
            Assert.True(cancel.Since < TimeSpan.FromSeconds(5), $"{cancel.Since}");
        }
        finally
        {
            SClassifier.s_tryEveryLine = false;
        }
    }

    // Decision 82451: a solid held that the classifier can't decide a point in leaves the distance to the skin, unproved, and
    // doesn't fail the whole (OCCT's bug31430, an invalid solid)
    [Fact]
    public void A_solid_held_that_cant_be_classified_leaves_the_distance_unproved()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "brep", "bug31430.brep");
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return;
        }

        using FileStream data = File.OpenRead(path);
        Shape held = Compound.Create([Brep.Read(data).Value]);
        Result<DistanceResult> result = held.Distance(ShapeFactory.VertexAt(new Point3D(379.81149473715703, 704.8022497888873, 803.9257769851272)));
        Assert.Equal(17.9751518, result.Value.Value, 6);
        Diagnostic warning = Assert.Single(result.Diagnostics);
        Assert.Equal(MeasurementDiagnostics.DistanceUnproven, warning.Code);
        Assert.True(warning.TryGetValue("lower", out double lower) && lower == 0);
    }
}
