// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A Boolean with an open solid (a half-space, bounded by one face) builds its result from the split faces, as OCCT does,
/// once the solid builder has said it couldn't close the open solid's splits; that warning, which only sent the Boolean
/// that way, is no longer the result's (decision 82001). The same warning from a closed solid's splits still
/// is (Kerf.Modeling's BooleanClosedTests).
/// </summary>
public class OpenSolidWarningTests
{
    private static readonly DiagnosticCode UnusedFaces = new("boolean.solid-builder-unused-faces");

    private static readonly BooleanOptions AsMade = new() { Simplify = false, CheckResult = false };

    // A box 10 x 6 x 17 from z = -9 to 8, and the half-space below or above a 40 x 30 face at z = -8 (Swarf's Up to a face,
    // whose split sorts its pieces by such a half-space)
    private static Shape Prism() =>
        Solid.Box(10, 6, 17).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(-5, -3, -9))));

    private static Shape Half(double side)
    {
        Wire outline = ShapeFactory.Polygon([new Point3D(-20, -15, -8), new Point3D(20, -15, -8), new Point3D(20, 15, -8), new Point3D(-20, 15, -8)], closed: true).Value;
        Face face = Face.FromWire(outline, planarOnly: true).Value;
        return Solid.HalfSpace(face, new Point3D(0, 0, side)).Value.Shape;
    }

    [Theory]
    [InlineData(-100, 60, 960)]
    [InlineData(100, 960, 60)]
    public void A_box_with_a_half_space_is_right_and_carries_no_warning_of_the_half_spaces_unused_faces(double side, double common, double cut)
    {
        foreach (var options in new[] { AsMade, BooleanOptions.Default })
        {
            var shared = BooleanOperations.Intersect([Prism()], [Half(side)], options);
            Assert.True(shared.IsSuccess, shared.Error?.Message);
            Assert.Equal(common, shared.Value.Shape.IntegrateVolume().Value, 6);
            Assert.DoesNotContain(shared.Diagnostics, d => d.Code == UnusedFaces);

            var less = BooleanOperations.Cut([Prism()], [Half(side)], options);
            Assert.True(less.IsSuccess, less.Error?.Message);
            Assert.Equal(cut, less.Value.Shape.IntegrateVolume().Value, 6);
            Assert.DoesNotContain(less.Diagnostics, d => d.Code == UnusedFaces);
        }
    }
}
