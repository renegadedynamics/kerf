// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// Decision 84406's guard, on a face of OCCT's tests whose outline truly crosses itself: more points on it bring no whole
/// mesh, only triangles turned over against the surface, so the face keeps the mesh it had.
/// </summary>
public class CrossedOutlineMeshTests
{
    [Fact]
    public void A_face_whose_outline_truly_crosses_itself_is_meshed_as_it_was()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "brep", "OCC935_1.brep");
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return;
        }

        using FileStream data = File.OpenRead(path);
        Shape face = Brep.Read(data).Value;
        ShapeMesh mesh = face.Mesh(new MeshOptions { LinearDeflection = 0.0169, AngularDeflection = Angle.FromRadians(0.5) }).Value;
        Assert.Equal(76, mesh.TriangleCount);
    }
}
