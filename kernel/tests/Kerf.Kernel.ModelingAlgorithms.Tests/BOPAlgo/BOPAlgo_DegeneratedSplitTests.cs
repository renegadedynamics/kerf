// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans;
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
/// shape correctly" warning (decision 65001). Where the other argument touches a degenerated edge's vertex, the edge is
/// split; the split used to be left forward, wrong wherever the edge is reversed in its wire: one of a sphere's two poles
/// (a box less the sphere touching its faces), both where a sphere inside a sphere touches it at its pole, and the top
/// end of a revolved profile's axis.
/// </summary>
public class BOPAlgo_DegeneratedSplitTests
{
    private const double SphereVolume10 = 4.0 / 3.0 * Math.PI * 1000.0, SphereVolume5 = 4.0 / 3.0 * Math.PI * 125.0;

    // A profile with both ends on the Z axis, (0, 0, 0), (5, 0, 2), (5, 0, 8), (0, 0, 10), revolved a full turn: two
    // cones of 5 by 2 and a cylinder of 5 by 6, 550π/3
    private const double RevolvedVolume = 550.0 * Math.PI / 3.0;

    private static Shape Revolved()
    {
        MakePolygon polygon = new();
        polygon.Add(new Point3D(0, 0, 0));
        polygon.Add(new Point3D(5, 0, 2));
        polygon.Add(new Point3D(5, 0, 8));
        polygon.Add(new Point3D(0, 0, 10));
        polygon.Close();
        Face face = new MakeFace(polygon.Wire(), false).Face();
        return new ApiMakeRevol(face, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 2 * Math.PI).Shape();
    }

    private static Operation Op(string operation) =>
        operation switch { "cut" => Operation.Cut, "fuse" => Operation.Fuse, _ => Operation.Common };

    [Theory]
    [InlineData("cut", 8000.0 - SphereVolume10)]
    [InlineData("fuse", 8000.0)]
    [InlineData("common", SphereVolume10)]
    public void Sphere_touching_the_box_faces_gives_no_orientation_warning(string operation, double volume) =>
        Check(new MakeBox(new Point3D(-10, -10, -10), 20, 20, 20).Shape(), new MakeSphere(10).Shape(), Op(operation),
              volume, 2);

    // The inner sphere touches the outer at its north pole, where both spheres' degenerated edges are split, each
    // reversed in its wire: both splits were wrong before
    [Theory]
    [InlineData("cut", SphereVolume10 - SphereVolume5)]
    [InlineData("fuse", SphereVolume10)]
    [InlineData("common", SphereVolume5)]
    public void Sphere_inside_a_sphere_touching_its_pole_gives_no_orientation_warning(string operation, double volume) =>
        Check(new MakeSphere(10).Shape(), new MakeSphere(new Point3D(0, 0, 5), 5).Shape(), Op(operation), volume, 2);

    // A box standing on the revolved profile's top end on the axis: the edge there is reversed in its wire, so its split
    // was wrong before
    [Theory]
    [InlineData("cut", RevolvedVolume)]
    [InlineData("fuse", RevolvedVolume + 500.0)]
    public void Box_on_a_revolved_axis_end_gives_no_orientation_warning(string operation, double volume) =>
        Check(Revolved(), new MakeBox(new Point3D(-5, -5, 10), 10, 10, 5).Shape(), Op(operation), volume, 1);

    private static void Check(in Shape argument, in Shape tool, Operation op, double expected, int minSplits)
    {
        Bop bop = new();
        bop.AddArgument(argument);
        bop.AddTool(tool);
        bop.SetOperation(op);
        bop.SetRunParallel(false);
        bop.Perform();

        Assert.False(bop.HasErrors);
        Assert.DoesNotContain(bop.GetReport().GetAlerts(Gravity.Warning), a => a is AlertUnableToOrientTheShape);

        // The result: valid, and its volume the independent figure
        Shape result = bop.Shape();
        Assert.True(new Analyzer(result).IsValid());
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
        Assert.True(checkedSplits >= minSplits, $"{checkedSplits} splits checked, {minSplits} expected at least");
    }
}
