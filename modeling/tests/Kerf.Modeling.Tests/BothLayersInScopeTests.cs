// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Code outside Kerf's namespaces with both layers in scope, as Swarf's: each box member has one meaning there (review 1
// of R1 found Bounds and CheckedBounds ambiguous, CS0121, and OrientedBounds binding Kerf.Modeling's on a kernel shape).
// That this file compiles is the test; the assertions say which member each call reaches.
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
        Solid solid = Solid.MakeBox(1, 2, 3);
        BoundingBox box = solid.Bounds();
        ShapeBox known = solid.CheckedBounds();
        OrientedBox oriented = solid.OrientedBounds();
        Assert.Equal(box, MeasureOperations.Bounds(solid));
        Assert.Equal(known.Kind, MeasureOperations.CheckedBounds(solid).Kind);
        Assert.Equal(oriented.Size.Magnitude, MeasureOperations.OrientedBounds(solid).Size.Magnitude, 12);

        // A part's are Kerf.Modeling's, tight by default as the kernel's are
        Part part = new Box(1, 2, 3);
        Assert.Equal(part.Bounds(), MeasureOperations.Bounds(part.Shape));
        Assert.Equal(part.CheckedBounds().Kind, known.Kind);
        Assert.Equal(oriented.Size.Magnitude, part.OrientedBounds().Size.Magnitude, 9);
    }
}
