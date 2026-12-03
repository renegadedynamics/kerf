// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Bounds;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 12701: a box query returns a box. A face whose surface can't be evaluated where its box would be searched (an
/// offset of a turned line across its axis, whose normal isn't defined at the apex) is held by its loose box, decided before
/// any search, and said: <c>measurement.box-fallback</c> on the checked box; a face beside it keeps its own box.
/// </summary>
public class BoxFallbackTests
{
    private static Face AcrossTheApex() =>
        ValidFaceBoxSweepTests.Make(new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, -1)),
                                                                            new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 1),
                                    (-0.5, 0.5, -0.5877, 0.4123), -1, 0);

    private static Face OffTheApex() =>
        ValidFaceBoxSweepTests.Make(new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, -1)),
                                                                            new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 1),
                                    (0.3, 1.2, 0.4123, 1.4123), -1, 0);

    [Fact]
    public void A_face_that_cant_be_evaluated_is_held_by_its_loose_box_and_said()
    {
        Face face = AcrossTheApex();
        Result<BoundingBox> optimal = face.CheckedBoundingBox(optimal: true);
        Assert.True(optimal.IsSuccess);
        Diagnostic warning = Assert.Single(optimal.Diagnostics);
        Assert.Equal(MeasureOperations.BoxFallback, warning.Code);
        Assert.False(warning.IsError);
        // The optimal box is the face's loose box (its offset's basis grown by the distance): finite, and it holds the face
        BoundingBox loose = face.BoundingBox();
        Assert.Equal(loose, optimal.Value);
        Assert.False(optimal.Value.IsInfinite);
        // The plain box gives the same, without a word, as every box read in the kernel does
        Assert.Equal(optimal.Value, face.BoundingBox(optimal: true));
    }

    [Fact]
    public void A_face_beside_it_keeps_its_own_box_and_the_warning_counts_the_one()
    {
        Face across = AcrossTheApex(), off = OffTheApex();
        var both = Compound.Create([across, off]);
        Result<BoundingBox> optimal = both.CheckedBoundingBox(optimal: true);
        Diagnostic warning = Assert.Single(optimal.Diagnostics);
        Assert.Equal(MeasureOperations.BoxFallback, warning.Code);
        // The face off the apex is evaluable, so not said, and bounded by its edges: alone it gives no warning
        Result<BoundingBox> alone = off.CheckedBoundingBox(optimal: true);
        Assert.Empty(alone.Diagnostics);
        BoundingBox expected = across.BoundingBox().Union(alone.Value);
        Assert.Equal(expected, optimal.Value);
    }

    [Fact]
    public void A_face_that_can_be_evaluated_gives_no_warning()
    {
        Face face = ValidFaceBoxSweepTests.Make(new SphericalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5),
                                                (0.3, 1.5, -0.5, 0.5), 2, 0.3);
        Assert.Empty(face.CheckedBoundingBox(optimal: true).Diagnostics);
        Assert.Empty(face.CheckedBoundingBox().Diagnostics);
    }
}
