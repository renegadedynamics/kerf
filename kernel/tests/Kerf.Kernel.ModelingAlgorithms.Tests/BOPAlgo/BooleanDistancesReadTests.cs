// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// How the Boolean check reads a distance from a point to a shell (decision 3030, placeholder): the value its search found is
/// what the truth may lie below, by the search's uncertainty or, where it says the distance isn't proved, down to the bound it
/// gives; a point counts against a result only where the least it is proved to be reaches the depth, and a refusal that rests
/// on a figure not proved so says it can't show the result right.
/// </summary>
public class BooleanDistancesReadTests
{
    // An offset of a tilted plane: OCCT samples its extrema and can't prove the least (FaceDistanceSearchTests' fixture), the
    // point 5 off it over the face's middle
    private static (Shell Shell, Point3D Point) Unproven()
    {
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0.6, 0.8), new Direction3D(1, 0, 0)));
        Face face = ShapeFactory.FromSurface(new OffsetSurface(plane, 2), (new Interval(0, 10), new Interval(0, 10)), boundary: null).Value;
        return (Kerf.Engine.Topology.Builder.MakeShell([face.AsShape()]), new Point3D(5, 8.2, 2.6));
    }

    [Fact]
    public void A_distance_its_search_couldnt_prove_is_read_down_to_the_bound_it_gives()
    {
        (Shell shell, Point3D point) = Unproven();
        Result<DistanceResult> searched = shell.Distance(Vertex.VertexAt(point));
        Diagnostic warning = Assert.Single(searched.Diagnostics);
        Assert.Equal(MeasurementDiagnostics.DistanceUnproven, warning.Code);
        Assert.True(warning.TryGetValue("lower", out double lower));

        KeptDistances.Reach reach = KeptDistances.Reach.Of(searched)!.Value;
        Assert.Equal(searched.Value.Value, reach.Found);
        Assert.Equal(Math.Min(lower, searched.Value.Value - searched.Value.Uncertainty), reach.Least);
        Assert.True(reach.Least < reach.Found - 1, $"{reach.Least} against {reach.Found}: the fixture proves nearly all of its value");

        // A depth between the two: the check read this point as deep from the shell at 5, which nothing proved. Read first so a
        // refusal rests on proof, it isn't deep; it is excused as one that may be; the second reading is the other way about
        double depth = (reach.Least + reach.Found) / 2;
        var reading = new BooleanVolumes.Reading();
        Assert.False(BooleanVolumes.Deep(reach, depth, reading, excusing: false));
        Assert.True(BooleanVolumes.Deep(reach, depth, reading, excusing: true));
        Assert.Equal(2, reading.Unsure);
        reading.AtFound = true;
        Assert.True(BooleanVolumes.Deep(reach, depth, reading, excusing: false));
        Assert.False(BooleanVolumes.Deep(reach, depth, reading, excusing: true));

        // Below the bound it is deep either way, and above the value neither, and neither is unsure
        var sure = new BooleanVolumes.Reading();
        Assert.True(BooleanVolumes.Deep(reach, reach.Least, sure, excusing: false));
        Assert.False(BooleanVolumes.Deep(reach, Math.BitIncrement(reach.Found), sure, excusing: true));
        Assert.False(BooleanVolumes.Deep(null, 0, sure, excusing: false));
        Assert.Equal(0, sure.Unsure);
    }

    [Fact]
    public void A_point_with_no_distance_is_excused_only_in_the_first_reading()
    {
        // A search that failed proves nothing: never deep against the result, and unsure where deep would excuse, so the
        // first reading lets the point off and the second, the most against the result, doesn't (review 1, finding 5)
        var reading = new BooleanVolumes.Reading();
        Assert.False(BooleanVolumes.Deep(null, 1, reading, excusing: false));
        Assert.Equal(0, reading.Unsure);
        Assert.True(BooleanVolumes.Deep(null, 1, reading, excusing: true));
        Assert.Equal(1, reading.Unsure);
        reading.AtFound = true;
        Assert.False(BooleanVolumes.Deep(null, 1, reading, excusing: true));
        Assert.False(BooleanVolumes.Deep(null, 1, reading, excusing: false));
    }

    [Fact]
    public void A_proved_distance_is_read_down_to_its_uncertainty()
    {
        // A torus, proved to its allowance: the least the distance is proved to be is the value less that
        Shape torus = Primitives.Torus(10, 3).Value.Shape;
        Result<DistanceResult> searched = torus.SubShapes<Shell>().First().Distance(Vertex.VertexAt(new Point3D(3, 4, 5)));
        Assert.Empty(searched.Diagnostics);
        KeptDistances.Reach reach = KeptDistances.Reach.Of(searched)!.Value;
        Assert.Equal(searched.Value.Value, reach.Found);
        Assert.Equal(searched.Value.Value - searched.Value.Uncertainty, reach.Least);
        Assert.True(searched.Value.Uncertainty > 0);
    }

    [Fact]
    public void A_search_that_couldnt_prove_its_distance_is_searched_again_and_never_kept()
    {
        // Its result carried a warning, so it isn't kept (decision 3046's rule, kept by decision 3030): each ask searches
        (Shell shell, Point3D point) = Unproven();
        int searched = KeptDistances.s_searched, read = KeptDistances.s_read;
        KeptDistances.Reach? first, second;
        using (KeptDistances.Scope scope = KeptDistances.Keep())
        {
            first = KeptDistances.From(point, shell);
            second = KeptDistances.From(point, shell);
            Assert.Equal(0, scope.Count);
        }
        Assert.Equal(first, second);
        Assert.True(first!.Value.Least < first.Value.Found);
        Assert.Equal(2, KeptDistances.s_searched - searched);
        Assert.Equal(0, KeptDistances.s_read - read);
    }

    [Fact]
    public void A_refusal_only_unsure_figures_make_says_the_result_cant_be_shown_right()
    {
        Diagnostic wrong = Diagnostic.Error(DiagnosticCode.InvalidResult,
            "The cut's result is wrong: it removed nothing, but the point (1, 2, 3) and others are inside the tool and still in the result.");

        // Nothing unsure: the first reading is the verdict, and the second is never made
        int made = 0;
        Assert.Null(BooleanVolumes.Read(BooleanKind.Cut, new BooleanVolumes.Reading(), null, () => null, () => { made++; return wrong; }));
        Assert.Same(wrong, BooleanVolumes.Read(BooleanKind.Cut, new BooleanVolumes.Reading(), wrong, () => null, () => { made++; return null; }));

        // Refused on proved figures: that stands, unsure ones or not
        var refused = new BooleanVolumes.Reading();
        refused.Doubt();
        Assert.Same(wrong, BooleanVolumes.Read(BooleanKind.Cut, refused, wrong, () => null, () => { made++; return null; }));
        Assert.Equal(0, made);

        // Passed on proved figures, and refused by the proofs after the points' (a tolerance grown to a part of the result's
        // size): that refusal is proved, and stands as it was, the second reading never made
        Diagnostic loose = Diagnostic.Error(DiagnosticCode.InvalidResult, "The result's edges' tolerance, 49.774133, grown from its inputs' 1E-07, is 0.66365354 of its size, 75.000178: nothing of it can be shown right.");
        var unsureFirst = new BooleanVolumes.Reading();
        unsureFirst.Doubt();
        Assert.Same(loose, BooleanVolumes.Read(BooleanKind.Cut, unsureFirst, null, () => loose, () => { made++; return wrong; }));
        Assert.Equal(0, made);

        // Passed on proved figures, refused when the unsure ones are read as found: loud, and says why
        var unsure = new BooleanVolumes.Reading();
        unsure.Doubt();
        Diagnostic? said = BooleanVolumes.Read(BooleanKind.Cut, unsure, null, () => null, () => { Assert.True(unsure.AtFound); return wrong; });
        Assert.NotNull(said);
        Assert.Equal(DiagnosticCode.InvalidResult, said.Code);
        Assert.True(said.IsError);
        Assert.Equal("The cut's result can't be shown right: how far its points lie from the shapes' boundaries isn't proved closely "
                     + "enough to tell, and with each such distance read the way that counts most against the result, it removed nothing, "
                     + "but the point (1, 2, 3) and others are inside the tool and still in the result.", said.Message);

        // A second reading that can't show the result right says why once
        var hidden = new BooleanVolumes.Reading();
        hidden.Doubt();
        Diagnostic? unshown = BooleanVolumes.Read(BooleanKind.Cut, hidden, null, () => null, () => Diagnostic.Error(DiagnosticCode.InvalidResult,
            "The cut's result can't be shown right: the point (1, 2, 3) and others are inside the tool, and its tolerance, 5, is too large to tell."));
        Assert.Equal("The cut's result can't be shown right: how far its points lie from the shapes' boundaries isn't proved closely enough to "
                     + "tell, and with each such distance read the way that counts most against the result, the point (1, 2, 3) and others "
                     + "are inside the tool, and its tolerance, 5, is too large to tell.", unshown!.Message);

        // Passed both ways: no reading of the unsure figures refuses it
        var both = new BooleanVolumes.Reading();
        both.Doubt();
        Assert.Null(BooleanVolumes.Read(BooleanKind.Cut, both, null, () => null, () => null));
    }

    [Fact]
    public void The_hollow_spheres_refused_cut_meets_unsure_distances_and_is_refused_on_proved_ones()
    {
        // The draft prism's cut through all at (-6, 6, 0) is refused, then Kerf's Boolean of the prism, then the prism run
        // further is right (decision 3139). Kerf's Boolean, and each way it is made again, now fails boolean.section-edge-lost
        // (decision 89101, placeholder) before its volume check measures a distance, so the extrusion meets none. The checks of
        // its results made with the crossings held apart (decision 2364), as the Boolean made them before, meet distances whose
        // found value reaches the depth and whose proved bound doesn't (the candidates' edges' gaps, decision 2949), which the
        // check read as exact. Each is refused, saying it can't be shown right, as only those figures read the way that counts
        // most against it refuse it; the Boolean as made, unsimplified, is refused on points proved deep
        Shape body = BooleanOperations.Cut([BooleanOperations.Cut([Primitives.Sphere(10).Value.Shape], [Primitives.Sphere(7).Value.Shape]).Value.Shape],
            [Primitives.Box(new Point3D(0, -25, -3), new Point3D(25, 0, 3)).Value.Shape]).Value.Shape;
        Face disc = ShapeFactory.FromWire(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(-6, 6, 0),
            new Direction3D(0, 0, -1)), 2)).Value]).Value).Value;
        int unsure = BooleanVolumes.s_unsure;
        var made = body.ExtrudeUntil(disc, new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(2396.4455, made.Value.Shape.IntegrateVolume().Value, 1e-3);
        Assert.Equal(unsure, BooleanVolumes.s_unsure);

        var prism = new Kerf.Engine.Features.MakeDraftPrism(body, disc, new Face(), 0, 0, false) { ReachPastShape = true, ReachMargin = 0.1 };
        prism.PerformThruAll();
        Shape tool = prism.Prism;
        Assert.Equal(BooleanDiagnostics.SectionEdgeLost, BooleanOperations.Cut([body], [tool]).Error?.Code);
        Result<ShapeWithHistory<Shape>> plain = BooleanOperations.Cut([body], [tool], new BooleanOptions { CheckResult = false, Simplify = false });
        Assert.True(plain.TryGetInvalid(out ShapeWithHistory<Shape>? first));
        Assert.StartsWith("The cut's result is wrong", BooleanVolumes.Check(BooleanKind.Cut, [body], [tool], first.Shape)?.Message, StringComparison.Ordinal);
        int refused = 0;
        foreach ((double Apart, bool Touches, bool SmallPieces) way in BooleanOperations.WaysApart.AsSpan(0, 3))
        {
            Result<ShapeWithHistory<Shape>> apart = BooleanOperations.MadeApart(BooleanKind.Cut, [body], [tool], BooleanOptions.Default, way, false, default);
            if ((apart.TryGetValue(out ShapeWithHistory<Shape>? asMade) || apart.TryGetInvalid(out asMade))
                && BooleanVolumes.CheckAgain(BooleanKind.Cut, [body], [tool], asMade.Shape, 0) is { } wrong)
            {
                refused++;
                Assert.True(wrong.Message.StartsWith("The cut's result is wrong", StringComparison.Ordinal)
                            || wrong.Message.StartsWith("The cut's result can't be shown right", StringComparison.Ordinal), wrong.Message);
            }
        }
        Assert.True(BooleanVolumes.s_unsure - unsure > 0, "no unsure distance met: the test would be vacuous");
        Assert.Equal(3, refused);
    }
}
