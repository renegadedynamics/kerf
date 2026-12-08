// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Exchange.Documents;
using Kerf.Engine.Exchange.Gltf;
using Kerf.Engine.Exchange.Stl.Api;
using Kerf.Engine.Exchange.ThreeMf;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology.Tools;
using Kerf.Exchange;
using Kerf.Meshing;
using Kerf.Topology;
using Kerf.Geometry;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// The public exchange API writes the bytes the engine wrote the old way (unit 10L3): the modelling layer's glue meshed a
/// private copy of each shape in place and gave it to the engine's writers. STEP's identity is pinned by the modelling
/// layer's native references, which now write through <see cref="Step"/>.
/// </summary>
public class PublicExchangeIdentityTests
{
    private static IEnumerable<Shape> Shapes()
    {
        yield return new MakeBox(10, 20, 30).Shape();
        yield return new ApiMakeCylinder(5, 10).Shape();
        yield return new MakeSphere(7).Shape();
    }

    // The old way: a private copy meshed in place (in parallel), as Kerf.Modeling's MeshedCopy
    private static Shape MeshedCopy(in Shape shape, double linear, double angular, bool relative = false)
        => new IncrementalMesh(new Copy(shape, false, false).Shape(), linear, relative, angular, true).Shape();

    private static MeshOptions Options(double linear, double angular)
        => new() { LinearDeflection = linear, AngularDeflection = Angle.FromRadians(angular), Parallel = true };

    // A binary STL's triangles as their corners, each turned to start at its least corner, in order
    private static List<string> Triangles(byte[] stl)
    {
        int count = BitConverter.ToInt32(stl, 80);
        var triangles = new List<string>(count);
        for (int i = 0; i < count; i++)
        {
            var corners = Enumerable.Range(0, 3).Select(k => string.Join(",", Enumerable.Range(0, 3).Select(c => BitConverter.ToSingle(stl, 84 + 50 * i + 12 + 12 * k + 4 * c) + 0f))).ToArray();
            if (corners.Distinct().Count() < 3)
            {
                continue; // no area: Kerf's writer leaves out a triangle with two corners at one point (a sphere's pole)
            }

            int first = Array.IndexOf(corners, corners.Min(StringComparer.Ordinal));
            triangles.Add(string.Join(" ", Enumerable.Range(0, 3).Select(k => corners[(first + k) % 3])));
        }

        return triangles;
    }

    [Fact]
    public void STL_holds_the_triangles_the_engines_writer_wrote()
    {
        // Kerf writes STL itself now, from the mesh's shared points (decision 2704): the engine's writer wrote the same
        // triangles of a shape drawn at the origin, but for those of no area, at a sphere's poles
        foreach (Shape shape in Shapes())
        {
            var before = new MemoryStream();
            var writer = new ApiWriter();
            writer.SetASCIIMode(false);
            Assert.True(writer.Write(MeshedCopy(shape, 0.01, 0.2), before));

            var after = new MemoryStream();
            Assert.True(Stl.Write(Mesher.Mesh(shape, Options(0.01, 0.2)).Value.ToTriangleMesh()!, after).IsSuccess);
            Assert.Equal(Triangles(before.ToArray()), Triangles(after.ToArray()));
        }
    }

    [Fact]
    public void GlTF_and_3MF_are_written_as_before()
    {
        foreach (Shape shape in Shapes())
        {
            Tree tree = new(new Instance(DocumentProduct.Part(MeshedCopy(shape, 0.01, 0.2).Located(new Placement()), "part"), shape.Placement));
            var glbBefore = new MemoryStream();
            Assert.True(new GltfTreeWriter(new GltfWriterOptions { InputLengthUnit = 0.001, Generator = "Kerf" }).WriteGlb(tree, glbBefore));
            var glbAfter = new MemoryStream();
            Assert.True(Gltf.Write(ModelNode.Part(shape, "part"), glbAfter, new GltfWriteOptions { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.2) }).IsSuccess);
            Assert.Equal(glbBefore.ToArray(), glbAfter.ToArray());

            var mfBefore = new MemoryStream();
            Assert.True(new TreeWriter(new WriteOptions { InputLengthUnit = 0.001 }).Write(tree, mfBefore));
            var mfAfter = new MemoryStream();
            Assert.True(ThreeMf.Write(ModelNode.Part(shape, "part"), mfAfter, new ThreeMfWriteOptions { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.2) }).IsSuccess);
            Assert.Equal(mfBefore.ToArray(), mfAfter.ToArray());
        }
    }

    [Fact]
    public void BREP_is_written_as_before()
    {
        foreach (Shape shape in Shapes())
        {
            var writer = new StringWriter(System.Globalization.CultureInfo.InvariantCulture) { NewLine = "\n" };
            BrepTools.Write(shape, writer, true, false, Kerf.Engine.Exchange.Brep.FormatVersion.FormatVersion_CURRENT);
            var after = new MemoryStream();
            Assert.True(Brep.Write(shape, after).IsSuccess);
            Assert.Equal(Encoding.ASCII.GetBytes(writer.ToString()), after.ToArray());
        }
    }
}
