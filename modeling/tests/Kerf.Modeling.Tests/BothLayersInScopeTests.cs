// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Code outside Kerf's namespaces with both layers in scope, as Swarf's: each box member has one meaning there (review 1
// of R1 found Bounds and CheckedBounds ambiguous, CS0121, and OrientedBounds binding Kerf.Modeling's on a kernel shape).
// That this file compiles is the test; the assertions say which member each call reaches.
using Kerf;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Modeling;
using Kerf.Topology;

namespace Consumer.BothLayers;

public class BothLayersInScopeTests
{
    [Fact]
    public void A_kernel_shapes_boxes_are_the_kernels_and_a_parts_the_modelling_layers()
    {
        Solid solid = Primitives.Box(1, 2, 3).Value.Shape;
        BoundingBox box = solid.Bounds().Value;
        ShapeBox known = solid.CheckedBounds();
        OrientedBox oriented = solid.OrientedBounds().Value;
        Assert.Equal(box, MeasureOperations.Bounds(solid).Value);
        Assert.Equal(known.Kind, MeasureOperations.CheckedBounds(solid).Kind);
        Assert.Equal(oriented.Size.Magnitude, MeasureOperations.OrientedBounds(solid).Value.Size.Magnitude, 12);

        // A part's are Kerf.Modeling's, tight by default as the kernel's are
        Part part = new Box(1, 2, 3);
        Assert.Equal(part.Bounds().Value, MeasureOperations.Bounds(part.Shape).Value);
        Assert.Equal(part.CheckedBounds().Kind, known.Kind);
        Assert.Equal(oriented.Size.Magnitude, part.OrientedBounds().Size.Magnitude, 9);
    }

    [Fact]
    public void A_kernel_shapes_scale_about_a_point_is_the_kernels_and_about_itself_the_modelling_layers()
    {
        // Review 2 of R1: Scaled(factor, center) on a kernel shape is the kernel's alone (a result with its history);
        // Kerf.Modeling keeps Scaled(factor) about the shape's position, and Scaled(factor, center) on its own shapes
        Solid solid = Primitives.Box(1, 2, 3).Value.Shape;
        Result<ShapeWithHistory<Shape>> about = solid.Scaled(2.0, Point3D.Origin);
        Assert.Equal(48, about.Value.Shape.Volume, 6);
        Solid itself = solid.Scaled(2.0);
        Assert.Equal(48, itself.Volume, 6);
        Part part = new Box(1, 2, 3);
        Part scaled = part.Scaled(2.0, Point3D.Origin);
        Assert.Equal(48, scaled.Volume, 6);
    }
}
