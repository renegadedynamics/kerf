// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans;
using Kerf.Engine.Classification;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A split of a degenerated edge in the image of a wire takes the edge's orientation, with no "Unable to orient the
/// shape correctly" warning (decision 65001): a box less the sphere touching its faces, whose poles touch the top and
/// bottom faces and so split the sphere's two degenerated edges.
/// </summary>
public class BOPAlgo_DegeneratedSplitTests
{
    [Theory]
    [InlineData("cut")]
    [InlineData("fuse")]
    [InlineData("common")]
    public void Sphere_touching_the_box_faces_gives_no_orientation_warning(string operation)
    {
        Operation op = operation switch { "cut" => Operation.Cut, "fuse" => Operation.Fuse, _ => Operation.Common };
        Shape box = new MakeBox(new Point3D(-10, -10, -10), 20, 20, 20).Shape();
        Shape sphere = new MakeSphere(10).Shape();
        Bop bop = new();
        bop.AddArgument(box);
        bop.AddTool(sphere);
        bop.SetOperation(op);
        bop.SetRunParallel(false);
        bop.Perform();

        Assert.False(bop.HasErrors);
        Assert.DoesNotContain(bop.GetReport().GetAlerts(Gravity.Warning), a => a is AlertUnableToOrientTheShape);

        // The result: valid, and its volume the independent figure
        Shape result = bop.Shape();
        Assert.True(new Analyzer(result).IsValid());
        double vSphere = 4.0 / 3.0 * Math.PI * 1000.0;
        double expected = op switch { Operation.Cut => 8000.0 - vSphere, Operation.Fuse => 8000.0, _ => vSphere };
        Properties props = new();
        MassPropertiesBuilder.VolumeProperties(result, props);
        Assert.Equal(expected, props.Mass(), expected * 1e-9);

        // Every split of a degenerated edge in a wire's image has the edge's orientation in that wire
        int checkedSplits = 0;
        Dictionary<Shape, NCollection_List<Shape>> images = bop.Images();
        foreach ((Shape wire, NCollection_List<Shape> wireImages) in images)
        {
            if (wire.Type != ShapeKind.Wire)
            {
                continue;
            }
            for (Iterator it = new(wire); it.More(); it.Next())
            {
                Shape e = it.Value();
                if (!Tool.Degenerated(ShapeCasts.Edge(e)) || !images.TryGetValue(e, out NCollection_List<Shape>? splits))
                {
                    continue;
                }
                for (Iterator itIm = new(wireImages.First()); itIm.More(); itIm.Next())
                {
                    foreach (Shape sp in splits)
                    {
                        if (itIm.Value().IsSame(sp))
                        {
                            Assert.Equal(e.Orientation, itIm.Value().Orientation);
                            ++checkedSplits;
                        }
                    }
                }
            }
        }
        // The two poles, one met reversed in its wire and one forward
        Assert.True(checkedSplits >= 2, $"{checkedSplits} splits checked");
    }
}
