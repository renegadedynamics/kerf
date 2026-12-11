// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// A face no shell holds (decision 89203) with an INTERNAL edge, which has the face on both sides of it (as an imprint or
/// a STEP import leaves), and an EXTERNAL one, which isn't the face's: a point beside the first is on the face, and the
/// second bounds nothing.
/// </summary>
public class LooseFaceEdgeKindsTests
{
    // A 10 × 10 square on the XY plane with a line from (2, 5) to (8, 5) added in the given orientation
    private static Face SquareWith(Orientation orientation)
    {
        Face square = new MakeFace(new Plane3D(), 0, 10, 0, 10).Face();
        Edge line = new MakeEdge(new Point3D(2, 5, 0), new Point3D(8, 5, 0)).Edge();
        var builder = new BrepBuilder();
        Wire wire = new();
        builder.MakeWire(ref wire);
        builder.Add(wire, line.Oriented(orientation));
        var make = new MakeFace(square);
        make.Add(wire);
        return make.Face();
    }

    private static List<Orientation> Orientations(in Face face)
    {
        var found = new List<Orientation>();
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            found.Add(edges.Current().Orientation);
        }
        return found;
    }

    [Fact]
    public void A_point_beside_an_internal_edge_is_on_the_face_either_side()
    {
        Face face = SquareWith(Orientation.Internal);
        Assert.Contains(Orientations(face), o => o == Orientation.Internal);
        foreach (double y in new[] { 5 + 5e-8, 5 - 5e-8, 5 + 3e-7, 5 - 3e-7, 5 + 1e-3, 5 - 1e-3 })
        {
            foreach (double z in new[] { 0.0, 5e-8 })
            {
                var on = face.IsOnFace(new Point3D(5, y, z), 1e-7);
                Assert.True(on.IsSuccess && on.Value, $"y {y}, z {z}: {on.Error?.Message ?? "off"}");
            }
        }

        // By its free end, and still off past the square
        Assert.True(face.IsOnFace(new Point3D(8 + 3e-7, 5 + 3e-7, 0), 1e-7).Value);
        Assert.False(face.IsOnFace(new Point3D(10 + 3e-7, 5, 0), 1e-7).Value);
    }

    [Fact]
    public void An_external_edge_bounds_nothing()
    {
        Face face = SquareWith(Orientation.External);
        Assert.Contains(Orientations(face), o => o == Orientation.External);
        foreach (double y in new[] { 5 + 3e-7, 5 - 3e-7, 5 + 1e-3, 5 - 1e-3 })
        {
            var on = face.IsOnFace(new Point3D(5, y, 0), 1e-7);
            Assert.True(on.IsSuccess && on.Value, $"y {y}: {on.Error?.Message ?? "off"}");
        }
    }
}
