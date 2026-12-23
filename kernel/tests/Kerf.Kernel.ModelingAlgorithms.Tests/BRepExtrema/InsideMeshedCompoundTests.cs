// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Whether a point may be inside a solid a compound holds is read from the solid's own box, never its mesh's, whose stated
/// deflection may be less than its own (decision 82451): two files of OCCT's corpus, with theirs put to 0, missed a point.
/// </summary>
public class InsideMeshedCompoundTests
{
    [Fact]
    public void A_mesh_that_understates_its_deflection_hides_no_point()
    {
        // An octahedron three units within the ball for its mesh, said to be exact
        Shape ball = BrepTools.CopyForWrite(Primitives.Sphere(10).Value.Shape, out _);
        var mesh = new Triangulation(6, 8, false);
        Point3D[] nodes = [new(7, 0, 0), new(0, 7, 0), new(-7, 0, 0), new(0, -7, 0), new(0, 0, 7), new(0, 0, -7)];
        for (int i = 0; i < 6; i++)
        {
            mesh.SetNode(i + 1, nodes[i]);
        }

        for (int i = 0; i < 4; i++)
        {
            mesh.SetTriangle(2 * i + 1, new Triangle1(i + 1, (i + 1) % 4 + 1, 5));
            mesh.SetTriangle(2 * i + 2, new Triangle1((i + 1) % 4 + 1, i + 1, 6));
        }

        var explorer = new Explorer(ball, ShapeKind.Face);
        new BrepBuilder().UpdateFace(ShapeCasts.Face(explorer.Current()), mesh);
        Shape compound = Compound.Create([ball]);
        for (int i = 0; i < 24; i++)
        {
            for (int j = -5; j <= 5; j++)
            {
                double u = 2 * Math.PI * i / 24, v = Math.PI / 12 * j;
                var point = new Point3D(9.99 * Math.Cos(u) * Math.Cos(v), 9.99 * Math.Sin(u) * Math.Cos(v), 9.99 * Math.Sin(v));
                Assert.True(compound.Distance(Vertex.VertexAt(point)).Value.IsInside, $"{point}");
            }
        }
    }
}
