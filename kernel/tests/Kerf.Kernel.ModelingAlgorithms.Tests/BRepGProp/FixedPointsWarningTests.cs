// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 61004 (the owner's rulings of 7 and 9 December 2026): an area, volume or centre asked for at
/// <see cref="MassOptions.Tolerance"/> 0, OCCT's fixed Gauss points, unchecked, carries
/// <see cref="MeasurementDiagnostics.AccuracyUnchecked"/> where a face measured so isn't a plane, cylinder, cone, sphere or
/// torus, or is bounded by a B-spline or Bézier edge; the figure is the same to the bit.
/// </summary>
public class FixedPointsWarningTests
{
    private static readonly MassOptions Fixed = new() { Tolerance = 0 };

    private static bool Warned<T>(Result<T> result) => result.Diagnostics.Any(d => d.Code == MeasurementDiagnostics.AccuracyUnchecked);

    private static Shape Ring(double r, double z) =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value.AsShape();

    private static Shape Loft() =>
        Sweeps.Loft([Ring(8, 0), Ring(9, 6), Ring(11, 12)], LoftOptions.Default with { MakeSolid = true }).Value.Shape;

    // A plane bounded by a cubic and two lines
    private static Face PlaneWithASpline()
    {
        var spline = new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(2, 10, 0), new Point3D(5, 7, 0), new Point3D(10, 0, 0)], [0, 1], [4, 4], 3);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(spline).Value, ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(5, -1, 0)).Value,
            ShapeFactory.Line(new Point3D(5, -1, 0), new Point3D(0, 0, 0)).Value]).Value;
        return ShapeFactory.FromWire(wire, planarOnly: true).Value;
    }

    [Fact]
    public void Elementary_faces_bounded_by_lines_and_conics_are_not_warned_of()
    {
        foreach (Shape s in new[] { Solid.Box(10, 20, 30).Value.Shape, Solid.Cylinder(3, 7).Value.Shape, Solid.Sphere(4).Value.Shape, Solid.Torus(6, 2).Value.Shape })
        {
            Assert.False(Warned(s.IntegrateVolume(Fixed)));
            Assert.False(Warned(s.IntegrateArea(Fixed)));
            Assert.False(Warned(s.Measure(Dimension.Volume, Fixed)));
            Assert.False(Warned(s.CenterOfArea(Fixed)));
        }
    }

    [Fact]
    public void A_spline_face_at_tolerance_0_is_warned_of_with_the_same_figure()
    {
        Shape loft = Loft();
        Result<double> volume = loft.IntegrateVolume(Fixed);
        Assert.True(volume.IsSuccess);
        Diagnostic warning = volume.Diagnostics.Single(d => d.Code == MeasurementDiagnostics.AccuracyUnchecked);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.True(warning.TryGetValue("faces", out double faces) && faces == 3, warning.Message);
        Assert.True(warning.TryGetValue("tolerance", out double tolerance) && tolerance == 0);
        // The lateral face, and the two caps, bounded by the loft's sections made B-splines
        Assert.Contains("face 1 (a BSplineSurface) isn't a plane, cylinder, cone, sphere or torus (3 faces in all are so)", warning.Message);
        // The figure is the same to the bit as the engine's own form, which never warns
        Assert.Equal(BitConverter.DoubleToInt64Bits(loft.IntegrateVolumeOrThrow(Fixed)), BitConverter.DoubleToInt64Bits(volume.Value));
        Assert.Equal(BitConverter.DoubleToInt64Bits(loft.IntegrateAreaOrThrow(Fixed)), BitConverter.DoubleToInt64Bits(loft.IntegrateArea(Fixed).Value));

        Assert.True(Warned(loft.IntegrateArea(Fixed)));
        Assert.True(Warned(loft.Measure(Dimension.Area, Fixed)));
        Assert.True(Warned(loft.Measure(Dimension.Volume, Fixed)));
        Result<Point3D> center = loft.CenterOfArea(Fixed);
        Assert.True(Warned(center));
        // Review 1, R1-5: the centre's warning names the centre
        Assert.StartsWith("The center of area is OCCT's fixed Gauss points", center.Diagnostics.Single(d => d.Code == MeasurementDiagnostics.AccuracyUnchecked).Message);
    }

    [Fact]
    public void A_plane_bounded_by_a_spline_is_warned_of()
    {
        Face face = PlaneWithASpline();
        Result<double> area = face.IntegrateArea(Fixed);
        Diagnostic warning = area.Diagnostics.Single(d => d.Code == MeasurementDiagnostics.AccuracyUnchecked);
        Assert.Contains("bounded by a B-spline or Bézier edge", warning.Message);
    }

    [Fact]
    public void A_tolerance_above_0_and_below_1_or_a_length_is_not_warned_of()
    {
        Shape loft = Loft();
        Assert.False(Warned(loft.IntegrateVolume()));
        Assert.False(Warned(loft.IntegrateArea(new MassOptions { Tolerance = 1e-4 })));
        Assert.False(Warned(loft.IntegrateArea(new MassOptions { Tolerance = 0.01 })));
        Assert.False(Warned(loft.IntegrateArea(new MassOptions { Tolerance = 0.5 })));
        Assert.False(Warned(loft.Measure(Dimension.Length, Fixed)));
        Assert.False(Warned(PlaneWithASpline().IntegrateArea()));
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(5.0)]
    public void A_tolerance_of_1_or_more_is_the_fixed_points_and_is_warned_of(double tolerance)
    {
        // Decision 61006: from 1 up the measure is OCCT's fixed points, unchecked, as at 0
        var options = new MassOptions { Tolerance = tolerance };
        Result<double> volume = Loft().IntegrateVolume(options);
        Assert.True(Warned(volume));
        Diagnostic warning = volume.Diagnostics.Single(d => d.Code == MeasurementDiagnostics.AccuracyUnchecked);
        Assert.Contains("unchecked", warning.Message);
        Assert.Contains("below 1", warning.Message);
        Assert.False(Warned(Solid.Box(10, 20, 30).Value.Shape.IntegrateVolume(options)));
        Assert.True(Warned(PlaneWithASpline().IntegrateArea(options)));
    }
}
