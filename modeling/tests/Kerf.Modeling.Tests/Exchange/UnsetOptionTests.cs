// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Unit R1 merged Kerf.Modeling's export options and mesh tolerances into the kernel's records. A field left unset is
// null, and each layer fills in its own default (the owner's ruling, 8 December 2026, widened after review 1): options
// given to Kerf.Modeling with one field set write the file 0.10.0 wrote with that field set, its other fields Kerf.Modeling's
// (0.01 mm, 0.1 rad, "Kerf.Modeling", glTF as JSON), not the kernel's (0.001, 0.5 rad, "Kerf", GLB).
using Kerf.Exchange;
using Kerf.Meshing;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class UnsetOptionTests
{
    // 0.10.0's settings for every mesh export, given in full
    private static readonly StlWriteOptions Stl010 = new() { Ascii = false, LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.1), Producer = "Kerf.Modeling" };
    private static readonly GltfWriteOptions Gltf010 = new() { Binary = false, LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.1), Producer = "Kerf.Modeling" };
    private static readonly ThreeMfWriteOptions ThreeMf010 = new() { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.1), Producer = "Kerf.Modeling" };

    private static readonly Part Model = new Sphere(5) + Placement.Translation(8, 0, 0) * new Cylinder(2, 6);

    private static byte[] Written(Func<Stream, Result> write)
    {
        var stream = new MemoryStream();
        Assert.True(write(stream).IsSuccess);
        return stream.ToArray();
    }

    [Fact]
    public void The_fields_are_unset_unless_given()
    {
        Assert.Equal((null, null, null), (new StlWriteOptions().LinearDeflection, new StlWriteOptions().AngularDeflection?.Radians, new StlWriteOptions().Producer));
        Assert.Equal((null, null, null, null), (new GltfWriteOptions().Binary, new GltfWriteOptions().LinearDeflection, new GltfWriteOptions().AngularDeflection?.Radians, new GltfWriteOptions().Producer));
        Assert.Equal((null, null, null), (new ThreeMfWriteOptions().LinearDeflection, new ThreeMfWriteOptions().AngularDeflection?.Radians, new ThreeMfWriteOptions().Producer));
        Assert.Equal((null, null), (new MeshOptions().LinearDeflection, new MeshOptions().AngularDeflection?.Radians));
    }

    public static TheoryData<string> StlFields => ["none", "Ascii", "LinearDeflection", "AngularDeflection", "Producer"];

    [Theory]
    [MemberData(nameof(StlFields))]
    public void An_stl_given_one_field_is_0_10s_with_that_field(string field)
    {
        (StlWriteOptions given, StlWriteOptions full) = field switch
        {
            "Ascii" => (new StlWriteOptions { Ascii = true }, Stl010 with { Ascii = true }),
            "LinearDeflection" => (new StlWriteOptions { LinearDeflection = 0.05 }, Stl010 with { LinearDeflection = 0.05 }),
            "AngularDeflection" => (new StlWriteOptions { AngularDeflection = Angle.FromRadians(0.3) }, Stl010 with { AngularDeflection = Angle.FromRadians(0.3) }),
            "Producer" => (new StlWriteOptions { Producer = "My app" }, Stl010 with { Producer = "My app" }),
            _ => (new StlWriteOptions(), Stl010),
        };
        byte[] written = Written(s => Exporters3D.ExportStl(Model, s, given));
        Assert.Equal(Written(s => Exporters3D.ExportStl(Model, s, full)), written);
        if (field == "none")
        {
            // as with no options at all
            Assert.Equal(Written(s => Exporters3D.ExportStl(Model, s)), written);
        }
    }

    public static TheoryData<string> GltfFields => ["none", "Binary", "LinearDeflection", "AngularDeflection", "Producer"];

    [Theory]
    [MemberData(nameof(GltfFields))]
    public void A_gltf_given_one_field_is_0_10s_with_that_field(string field)
    {
        (GltfWriteOptions given, GltfWriteOptions full) = field switch
        {
            "Binary" => (new GltfWriteOptions { Binary = true }, Gltf010 with { Binary = true }),
            "LinearDeflection" => (new GltfWriteOptions { LinearDeflection = 0.05 }, Gltf010 with { LinearDeflection = 0.05 }),
            "AngularDeflection" => (new GltfWriteOptions { AngularDeflection = Angle.FromRadians(0.3) }, Gltf010 with { AngularDeflection = Angle.FromRadians(0.3) }),
            "Producer" => (new GltfWriteOptions { Producer = "My app" }, Gltf010 with { Producer = "My app" }),
            _ => (new GltfWriteOptions(), Gltf010),
        };
        byte[] written = Written(s => Exporters3D.ExportGltf(Model, s, given));
        Assert.Equal(Written(s => Exporters3D.ExportGltf(Model, s, full)), written);
        // JSON unless asked for binary, as in 0.10.0
        Assert.Equal(field == "Binary", written.AsSpan(0, 4).SequenceEqual("glTF"u8));
        if (field == "none")
        {
            Assert.Equal(Written(s => Exporters3D.ExportGltf(Model, s)), written);
        }
    }

    [Fact]
    public void A_gltf_file_given_a_tolerance_is_json_with_its_bin_beside_it()
    {
        string folder = Path.Combine(Path.GetTempPath(), "kerf-unset-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(folder);
        try
        {
            string path = Path.Combine(folder, "part.gltf");
            Assert.True(Exporters3D.ExportGltf(Model, path, new GltfWriteOptions { LinearDeflection = 0.05 }).IsSuccess);
            Assert.Equal((byte)'{', File.ReadAllBytes(path)[0]);
            Assert.True(File.Exists(Path.Combine(folder, "part.bin")));
        }
        finally
        {
            Directory.Delete(folder, recursive: true);
        }
    }

    public static TheoryData<string> ThreeMfFields => ["none", "FileUnit", "LinearDeflection", "AngularDeflection", "Producer"];

    [Theory]
    [MemberData(nameof(ThreeMfFields))]
    public void A_3mf_given_one_field_is_0_10s_with_that_field(string field)
    {
        (ThreeMfWriteOptions given, ThreeMfWriteOptions full) = field switch
        {
            "FileUnit" => (new ThreeMfWriteOptions { FileUnit = LengthUnit.Inch }, ThreeMf010 with { FileUnit = LengthUnit.Inch }),
            "LinearDeflection" => (new ThreeMfWriteOptions { LinearDeflection = 0.05 }, ThreeMf010 with { LinearDeflection = 0.05 }),
            "AngularDeflection" => (new ThreeMfWriteOptions { AngularDeflection = Angle.FromRadians(0.3) }, ThreeMf010 with { AngularDeflection = Angle.FromRadians(0.3) }),
            "Producer" => (new ThreeMfWriteOptions { Producer = "My app" }, ThreeMf010 with { Producer = "My app" }),
            _ => (new ThreeMfWriteOptions(), ThreeMf010),
        };
        byte[] written = Written(s => Exporters3D.ExportThreeMf(Model, s, given));
        Assert.Equal(Written(s => Exporters3D.ExportThreeMf(Model, s, full)), written);
        if (field == "none")
        {
            Assert.Equal(Written(s => Exporters3D.ExportThreeMf(Model, s)), written);
        }
    }

    [Fact]
    public void An_empty_producer_writes_none_and_the_kernel_marks_with_its_own()
    {
        byte[] none = Written(s => Exporters3D.ExportStl(Model, s, new StlWriteOptions { Producer = "" }));
        Assert.All(none.Take(80), b => Assert.Equal(0, b));
        // The kernel's writer, given no producer, marks "Kerf"
        var kernels = new MemoryStream();
        Assert.True(Kerf.Exchange.Stl.Write(ModelNode.Part(Model.Shape), kernels, new StlWriteOptions()).IsSuccess);
        Assert.StartsWith("Kerf", System.Text.Encoding.ASCII.GetString(kernels.ToArray(), 0, 4));
    }

    [Fact]
    public void An_obj_marks_with_the_kernels_producer_unless_told_none()
    {
        // Review 2 of R1: OBJ's Producer means what the others' do; "" writes no comment, never an empty "# " line
        string Text(ObjWriteOptions options)
        {
            var stream = new MemoryStream();
            Assert.True(Kerf.Exchange.Obj.Write(ModelNode.Part(Model.Shape), stream, options: options).IsSuccess);
            return System.Text.Encoding.UTF8.GetString(stream.ToArray());
        }
        Assert.StartsWith("# Kerf\n", Text(new ObjWriteOptions()));
        Assert.StartsWith("# My app\n", Text(new ObjWriteOptions { Producer = "My app" }));
        string none = Text(new ObjWriteOptions { Producer = "" });
        Assert.DoesNotContain("# \n", none);
        Assert.False(none.StartsWith('#'));
    }

    [Fact]
    public void A_modelling_gltf_refuses_a_unit_for_its_shapes_as_step_and_3mf_do()
    {
        KerfAssert.Throws<ArgumentException>(() => Exporters3D.ExportGltf(Model, new MemoryStream(), new GltfWriteOptions { Unit = LengthUnit.Inch }));
    }

    [Fact]
    public void A_mesh_with_its_tolerances_unset_takes_the_modelling_layers_defaults()
    {
        // 0.10.0 had no unset tolerances (MeshTolerances took both); unset is now For(shape)'s, as no tolerances were
        MeshOptions own = MeshOptions.For(Model.Shape);
        Assert.Equal(own, Model.Triangulate(new MeshOptions()).Options);
        Assert.Equal(own with { Parallel = false }, Model.Triangulate(new MeshOptions { Parallel = false }).Options);
        Assert.Equal(own with { AngularDeflection = Angle.FromRadians(0.3) }, Model.Triangulate(new MeshOptions { AngularDeflection = Angle.FromRadians(0.3) }).Options);
        Assert.Equal(new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.2) }, Model.Triangulate(new MeshOptions { LinearDeflection = 0.05 }).Options);
        // A relative deflection must be given, the default being a distance
        KerfAssert.Throws<ArgumentException>(() => Model.Triangulate(new MeshOptions { IsRelative = true }));
    }
}
