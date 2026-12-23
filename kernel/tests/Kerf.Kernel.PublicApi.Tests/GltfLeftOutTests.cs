// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using Kerf.Exchange;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>What a glTF read passes over is said, and its triangles counted at every place (GitHub issue 126, decision 83507).</summary>
public class GltfLeftOutTests
{
    private static Result<ModelNode> Gltf(string node = "", string mesh = "", string primitive = "", string moreNodes = "", string roots = "0", long most = 100)
    {
        byte[] buffer = new byte[36];
        float[] p = [0, 0, 0, 1, 0, 0, 0, 1, 0];
        Buffer.BlockCopy(p, 0, buffer, 0, 36);
        string json = "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[" + roots + "]}],\"nodes\":[{\"mesh\":0" + node + "}" + moreNodes + "],"
                      + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}" + primitive + "}]" + mesh + "}],"
                      + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[1,1,0]}],"
                      + "\"bufferViews\":[{\"buffer\":0,\"byteLength\":36}],"
                      + $"\"buffers\":[{{\"byteLength\":36,\"uri\":\"data:application/octet-stream;base64,{Convert.ToBase64String(buffer)}\"}}]}}";
        return Kerf.Exchange.Gltf.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)),
                                       new GltfReadOptions { Limits = new ReadLimits { MaxTriangles = most } });
    }

    private const string Targets = ",\"targets\":[{\"POSITION\":0}]";

    [Fact]
    public void A_glTF_read_says_what_it_passes_over()
    {
        (Result<ModelNode> Read, string Says)[] cases =
        [
            (Gltf(",\"extensions\":{\"EXT_mesh_gpu_instancing\":{\"attributes\":{}}}"), "EXT_mesh_gpu_instancing"),
            (Gltf(",\"skin\":0"), "skin"),
            (Gltf("", ",\"weights\":[0.5]", Targets), "morph targets"),
            (Gltf(",\"weights\":[1]", ",\"weights\":[0]", Targets), "morph targets"),
            (Gltf(",\"extensions\":{\"KHR_node_visibility\":{\"visible\":false}}"), "hides"),
            (Gltf(",\"extensions\":{\"ACME_shape\":{}}"), "ACME_shape"),
            (Gltf("", ",\"extensions\":{\"ACME_shape\":{}}"), "ACME_shape"),
            (Gltf("", "", ",\"extensions\":{\"ACME_shape\":{}}"), "ACME_shape"),
        ];
        foreach ((Result<ModelNode> read, string says) in cases)
        {
            Assert.True(read.IsSuccess, read.Error?.Message);
            Diagnostic warned = Assert.Single(read.Diagnostics);
            Assert.Equal(ExchangeDiagnostics.ContentSkipped, warned.Code);
            Assert.Contains(says, warned.Message, StringComparison.Ordinal);
            Assert.True(warned.TryGetValue("count", out double count));
            Assert.Equal(1, count);
        }
    }

    [Fact]
    public void A_glTF_read_says_nothing_of_what_loses_no_shape()
    {
        Result<ModelNode>[] reads =
        [
            Gltf(),
            Gltf("", ",\"weights\":[0]", Targets),
            Gltf("", "", Targets),
            Gltf(",\"weights\":[0]", ",\"weights\":[1]", Targets),
            Gltf(",\"extensions\":{\"KHR_node_visibility\":{\"visible\":true}}"),
            Gltf(",\"extensions\":{\"KHR_lights_punctual\":{\"light\":0},\"MSFT_lod\":{\"ids\":[]}}"),
            Gltf("", ",\"extensions\":{\"EXT_mesh_manifold\":{}}"),
            Gltf("", "", ",\"extensions\":{\"KHR_materials_variants\":{\"mappings\":[]}}"),
        ];
        foreach (Result<ModelNode> read in reads)
        {
            Assert.True(read.IsSuccess, read.Error?.Message);
            Assert.Empty(read.Diagnostics);
        }
    }

    [Fact]
    public void A_glTF_meshs_triangles_count_at_each_place_it_stands()
    {
        const string Four = ",{\"mesh\":0},{\"mesh\":0},{\"mesh\":0},{\"mesh\":0,\"scale\":[2,2,2]}";
        Assert.True(Gltf(moreNodes: Four, roots: "0,1,2,3,4", most: 5).IsSuccess);
        Result<ModelNode> refused = Gltf(moreNodes: Four, roots: "0,1,2,3,4", most: 4);
        Assert.Equal(ExchangeDiagnostics.Malformed, refused.Error!.Code);
        Assert.Contains("limit (4)", refused.Error.Message, StringComparison.Ordinal);
    }
}
