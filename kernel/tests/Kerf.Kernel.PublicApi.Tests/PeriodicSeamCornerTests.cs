// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A periodic B-spline with a corner at its seam reads C1, its continuity being its inner knots' as OCCT's (decision
/// 2440). The public operations that read it, run on it and on the same curve clamped (whose corner is a vertex and
/// whose continuity is right): each gives the clamped curve's result, or fails as the clamped one does. The prism's offset
/// inwards fails with a result (decision 2634).
/// </summary>
public class PeriodicSeamCornerTests
{
    private static readonly MassOptions Measured = new() { Tolerance = 1e-9 };

    internal static BSplineCurve3D Periodic() =>
        new([new(0, 0, 0), new(4, 0, 0), new(4, 4, 0), new(0, 4, 0)], [0.0, 1.0, 2.0, 3.0], [2, 1, 1, 2], 2, true);

    internal static Face FaceOf(BSplineCurve3D theCurve) =>
        ShapeFactory.FromWire(ShapeFactory.FromEdges([ShapeFactory.FromCurve(theCurve).Value]).Value).Value;

    private static double Length(Result<ShapeWithHistory<Shape>> theResult)
    {
        Assert.True(theResult.IsSuccess, theResult.Error?.Message);
        Assert.True(theResult.Value.Shape.Validate().IsValid);
        return theResult.Value.Shape.IntegrateLength(Measured).Value;
    }

    private static double Volume(Result<ShapeWithHistory<Shape>> theResult)
    {
        Assert.True(theResult.IsSuccess, theResult.Error?.Message);
        Assert.True(theResult.Value.Shape.Validate().IsValid);
        return theResult.Value.Shape.IntegrateVolume(Measured).Value;
    }

    // The prism offset outwards by 0.3 with round joins. It is convex, so what is within r of it is, exactly, its volume, r times its surface, r^2 times
    // its edges' turns over 2 and a ball of radius r (Steiner's formula). Its base is three Bezier arcs, 38/3 in area and 13.2010677 round:
    //   volume 3 * 38/3                                                = 38
    //   sides  0.3 * (2 * 38/3 + 3 * 13.2010677)                       = 19.4809609
    //   edges  0.09 * (pi * 3 for the uprights + pi/2 * 13.2010677)    =  2.7144870
    //   corners 4/3 * pi * 0.027                                       =  0.1130973
    // 60.3085446 in all. The engine leaves out the round join along the corner's upright and at its two ends, 0.2403318, which leaves the sides 0.3 * sqrt(2)
    // apart there; the measure closes that with a flat strip (decision 3407), 0.1530, so it gave 60.2212130 (60.1277 in decision 2440), for either curve
    internal static void RefusedOrRight(Result<ShapeWithHistory<Shape>> theOffset)
    {
        const double r = 0.3, height = 3, area = 38.0 / 3, round = 13.201067699;
        double right = height * area + r * (2 * area + height * round) + r * r * (Math.PI * height + Math.PI / 2 * round) + 4.0 / 3 * Math.PI * r * r * r;
        Assert.Equal(60.3085446, right, 1e-6);
        if (theOffset.IsSuccess)
        {
            Assert.Equal(right, Volume(theOffset), 1e-4);
            return;
        }
        SaysTheCorner(theOffset, r);
    }

    // Refused, as an edge at the corner lies as far off its face as the two moved sides are apart there
    private static void SaysTheCorner(Result<ShapeWithHistory<Shape>> theOffset, double r)
    {
        Diagnostic wrong = Assert.Single(theOffset.Diagnostics, static d => d.Code == DiagnosticCode.InvalidResult);
        Assert.True(wrong.TryGetValue("gap", out double gap));
        Assert.Equal(r * Math.Sqrt(2), gap, 1e-3);
        Assert.Contains("no join was made at the sharp corner where a face meets itself, at (0, 0, ", wrong.Message, StringComparison.Ordinal);
        Assert.Contains("draw the curve as two edges", wrong.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Offsets_and_fillets_of_a_closed_curve_with_a_corner_at_its_seam_are_the_clamped_curves()
    {
        BSplineCurve3D aPeriodic = Periodic();
        BSplineCurve3D aClamped = aPeriodic.WithNonPeriodic();
        Assert.Equal(Continuity.C1, aPeriodic.Continuity);
        Face aFace = FaceOf(aPeriodic), aClampedFace = FaceOf(aClamped);

        // The 2D offsets (an offset curve over the whole period: the corner is the edge's vertex)
        foreach (double d in new[] { 0.3, -0.3 })
        {
            Assert.Equal(Length(aClampedFace.Offset2D(d)), Length(aFace.Offset2D(d)), 1e-9);
        }

        // The prism's offset, its side face's offset, and the fillet of its top edge
        Shape aSolid = aFace.Extrude(new Vector3D(0, 0, 3)).Value.Shape;
        Shape aClampedSolid = aClampedFace.Extrude(new Vector3D(0, 0, 3)).Value.Shape;
        RefusedOrRight(aClampedSolid.Offset(0.3));
        RefusedOrRight(aSolid.Offset(0.3));
        Face aSide = aSolid.AllFaces().Single(f => f.ToSurface().Value.Kind != SurfaceKind.Plane);
        Face aClampedSide = aClampedSolid.AllFaces().Single(f => f.ToSurface().Value.Kind != SurfaceKind.Plane);
        // The side face alone is one sheet that meets itself in the corner. Moved out it lacks the round between its ends, 0.3 * pi / 2 * 3 of its area, and
        // moved in its ends run on past where they cross, by 1.818 of it
        foreach ((double d, double anArea) in new[] { (0.3, 45.2580699), (-0.3, 33.5436540) })
        {
            foreach (Face aSheet in new[] { aClampedSide, aSide })
            {
                Result<ShapeWithHistory<Shape>> anOffset = ((Shape)aSheet).Offset(d);
                if (anOffset.IsSuccess)
                {
                    Assert.Equal(anArea, anOffset.Value.Shape.IntegrateArea(Measured).Value, 1e-5);
                }
                else
                {
                    SaysTheCorner(anOffset, 0.3);
                }
            }
        }
        Edge Top(Shape s) => s.AllEdges().Single(e => e.ToCurve().Kind == CurveKind.BSplineCurve && e.ToCurve().Evaluate(e.ToCurve().Range.Minimum).Z > 2.9);
        Assert.Equal(Volume(aClampedSolid.Fillet([Top(aClampedSolid)], 0.3)), Volume(aSolid.Fillet([Top(aSolid)], 0.3)), 1e-9);

        // A sweep along it fails as along the clamped curve
        Wire aProfile = ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), 0.05)).Value]).Value;
        foreach (TransitionMode aMode in Enum.GetValues<TransitionMode>())
        {
            var anOptions = new SweepOptions { MakeSolid = true, Transition = aMode };
            Assert.Equal(Sweeps.Sweep(aProfile, aClampedFace.OuterWire().Value, anOptions).IsSuccess, Sweeps.Sweep(aProfile, aFace.OuterWire().Value, anOptions).IsSuccess);
        }
    }

    // What the refusal says to do: the same curve drawn as two edges, the corner a corner between two faces
    [Fact]
    public void The_curve_drawn_as_two_edges_is_offset_right_at_the_corner()
    {
        BSplineCurve3D aClamped = Periodic().WithNonPeriodic();
        foreach (double aSplit in new[] { 1, 1.5 })
        {
            Edge[] aPieces = [ShapeFactory.FromCurve(aClamped, new Interval(0, aSplit)).Value, ShapeFactory.FromCurve(aClamped, new Interval(aSplit, 3)).Value];
            Shape aSolid = ShapeFactory.FromWire(ShapeFactory.FromEdges(aPieces).Value).Value.Extrude(new Vector3D(0, 0, 3)).Value.Shape;
            Result<ShapeWithHistory<Shape>> aRound = aSolid.Offset(0.3);
            Assert.True(aRound.IsSuccess, aRound.Error?.Message);
            RefusedOrRight(aRound);
            // Mitred, the corner is a square of 0.3: (38/3 + 0.3 * 13.2010677 + 0.09 * (3/4 * pi + 1)) * 3.6
            Assert.Equal(60.9445601, Volume(aSolid.Offset(0.3, OffsetOptions.Default with { Join = JoinKind.Intersection })), 1e-5);
            Shape aSheet = HealingOperations.Sew(aSolid.AllFaces().Where(static f => f.ToSurface().Value.Kind != SurfaceKind.Plane).Select(static f => (Shape)f)).Value.Shape;
            foreach ((double d, double anArea) in new[] { (0.3, 45.2580699), (-0.3, 33.5436540) })
            {
                Result<ShapeWithHistory<Shape>> anOffset = aSheet.Offset(d);
                Assert.True(anOffset.IsSuccess, anOffset.Error?.Message);
                Assert.Equal(anArea, anOffset.Value.Shape.IntegrateArea(Measured).Value, 1e-5);
            }
        }
    }

    [Fact]
    public void The_prisms_offset_inwards_fails_with_a_result_where_it_threw()
    {
        // OCCT's join is done and leaves no shape, for either curve: a failure, checked or not (decision 2634), where the check
        // threw InvalidOperationException ("the shape is null") on it
        foreach (BSplineCurve3D aCurve in new[] { Periodic(), Periodic().WithNonPeriodic() })
        {
            Shape aSolid = FaceOf(aCurve).Extrude(new Vector3D(0, 0, 3)).Value.Shape;
            foreach (OffsetOptions anOptions in new[] { OffsetOptions.Default, OffsetOptions.Default with { CheckResult = false } })
            {
                Result<ShapeWithHistory<Shape>> anOffset = aSolid.Offset(-0.3, anOptions);
                Assert.False(anOffset.IsSuccess);
                Assert.Equal(OffsetDiagnostics.Failed, anOffset.Error!.Code);
                Assert.Contains("made no shape", anOffset.Error.Message);
            }
        }
    }

    [Fact]
    public void An_edge_across_the_seams_corner_is_measured_converted_and_discretised_with_the_corner()
    {
        BSplineCurve3D aPeriodic = Periodic();
        BSplineCurve3D aClamped = aPeriodic.WithNonPeriodic();
        Edge anAcross = ShapeFactory.FromCurve(aPeriodic, new Interval(2.5, 3.5)).Value;
        double aPieces = ShapeFactory.FromCurve(aClamped, new Interval(2.5, 3)).Value.IntegrateLength(Measured).Value
                         + ShapeFactory.FromCurve(aClamped, new Interval(0, 0.5)).Value.IntegrateLength(Measured).Value;
        Assert.Equal(aPieces, anAcross.IntegrateLength(Measured).Value, 1e-9);
        Assert.Equal(aPieces, ((Shape)anAcross).ConvertToBSpline().Value.Shape.IntegrateLength(Measured).Value, 1e-9);
        // The discretisation stops at the corner
        Assert.Contains(anAcross.ToCurve().Discretize(1e-3), u => Math.Abs(u - 3.0) < 1e-9);
    }
}
