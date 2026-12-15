// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Modeling.Tests;

/// <summary>
/// The kernel's check for a section's missed tangential contacts (kernel decision 91201, placeholder) never refuses faces
/// that coincide: review 1's B1, the rowing sensor's lofted jacket (4 B-spline faces) sectioned with itself, or with a
/// copy of itself moved by the identity, was refused, as a global projection that settled on a local minimum 0.051 away
/// made the coincident faces seem to part. Each projection is now local, and any that doesn't settle is no proof.
/// </summary>
public class SectionContactTests
{
    private static Shape Issue(string name)
    {
        using Stream stream = typeof(SectionContactTests).Assembly.GetManifestResourceStream("Topology.Issues." + name)!;
        return Importers.ImportBrep(stream).Value;
    }

    [Fact]
    public void A_lofted_jacket_sectioned_with_itself_is_not_refused()
    {
        Shape jacket = Issue("front-loft.brep");

        Result<ShapeWithHistory<Shape>> itself = BooleanOperations.Section([jacket], [jacket]);
        Result<ShapeWithHistory<Shape>> copy = BooleanOperations.Section([jacket], [jacket.Moved(new Placement(new Transform3D()))]);

        Assert.True(itself.IsSuccess, itself.Error?.Message);
        Assert.True(copy.IsSuccess, copy.Error?.Message);
        Assert.DoesNotContain(itself.Diagnostics, d => d.Code == BooleanDiagnostics.SectionContactMissed);
        Assert.DoesNotContain(copy.Diagnostics, d => d.Code == BooleanDiagnostics.SectionContactMissed);
    }

    // Review 2, B1: at (1e6, -1e6, 1e6), against a copy moved 1.3e-7 along (1, 0.7, 0.3), within the touching distance of
    // 2e-7 everywhere. A projection settles once its miss along the surface is down to the coordinates' rounding, 1e-6
    // there, and that miss counted as a gap, so the faces seemed to part; only the miss along the normal counts now
    [Fact]
    public void A_lofted_jacket_far_from_the_origin_sectioned_with_a_copy_moved_within_the_tolerance_is_not_refused()
    {
        Shape jacket = Issue("front-loft.brep").Transformed(new Transform3D().WithTranslation(new Vector3D(1e6, -1e6, 1e6)), copyGeometry: true).Value.Shape;
        var along = new Vector3D(1, 0.7, 0.3);
        Shape copy = jacket.Moved(new Placement(new Transform3D().WithTranslation(along * (1.3e-7 / along.Magnitude))));

        Result<ShapeWithHistory<Shape>> made = BooleanOperations.Section([jacket], [copy]);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.SectionContactMissed);
    }
}
