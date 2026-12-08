// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Unit R1 merged Kerf.Modeling's export options and mesh tolerances into the kernel's records. A tolerance left unset is
// null, and each layer fills in its own default (the owner's ruling, 8 December 2026): options given to Kerf.Modeling with
// a tolerance unset mesh as 0.10.0's did, to its 0.01 mm and 0.1 rad, not to the kernel's 0.001 and 0.5.
using Kerf.Exchange;
using Kerf.Meshing;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class UnsetToleranceTests
{
    // 0.10.0's settings for every mesh export: a hundredth of a millimetre and a tenth of a radian
    private const double Tolerance = 0.01;
    private const double Angle = 0.1;

    private static readonly Part Model = new Sphere(5) + new Translation(8, 0, 0) * new Cylinder(2, 6);

    private static byte[] Written(Func<Stream, Result> write)
    {
        var stream = new MemoryStream();
        Assert.True(write(stream).IsSuccess);
        return stream.ToArray();
    }

    [Fact]
    public void The_tolerances_are_unset_unless_given()
    {
        Assert.Null(new StlWriteOptions().LinearDeflection);
        Assert.Null(new GltfWriteOptions().AngularDeflection);
        Assert.Null(new ThreeMfWriteOptions().LinearDeflection);
        Assert.Null(new MeshOptions().LinearDeflection);
        Assert.Null(new MeshOptions().AngularDeflection);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void An_stl_with_its_tolerances_unset_meshes_as_in_0_10(bool ascii)
    {
        byte[] unset = Written(s => Exporters3D.ExportStl(Model, s, new StlWriteOptions { Ascii = ascii }));
        byte[] old = Written(s => Exporters3D.ExportStl(Model, s, new StlWriteOptions { Ascii = ascii, LinearDeflection = Tolerance, AngularDeflection = Angle }));
        Assert.Equal(old, unset);
        // Not the kernel's default, which is coarser in angle
        byte[] kernels = Written(s => Exporters3D.ExportStl(Model, s, new StlWriteOptions { Ascii = ascii, LinearDeflection = 1e-3, AngularDeflection = 0.5 }));
        Assert.NotEqual(kernels, unset);
        // One set, the other unset: the unset one is the modelling layer's
        Assert.Equal(old, Written(s => Exporters3D.ExportStl(Model, s, new StlWriteOptions { Ascii = ascii, LinearDeflection = Tolerance })));
        Assert.Equal(old, Written(s => Exporters3D.ExportStl(Model, s, new StlWriteOptions { Ascii = ascii, AngularDeflection = Angle })));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_gltf_with_its_tolerances_unset_meshes_as_in_0_10(bool binary)
    {
        byte[] unset = Written(s => Exporters3D.ExportGltf(Model, s, new GltfWriteOptions { Binary = binary }));
        byte[] old = Written(s => Exporters3D.ExportGltf(Model, s, new GltfWriteOptions { Binary = binary, LinearDeflection = Tolerance, AngularDeflection = Angle }));
        Assert.Equal(old, unset);
        Assert.NotEqual(Written(s => Exporters3D.ExportGltf(Model, s, new GltfWriteOptions { Binary = binary, LinearDeflection = 1e-3, AngularDeflection = 0.5 })), unset);
    }

    [Fact]
    public void A_3mf_with_its_tolerances_unset_meshes_as_in_0_10()
    {
        byte[] unset = Written(s => Exporters3D.ExportThreeMf(Model, s, new ThreeMfWriteOptions { FileUnit = LengthUnit.Inch }));
        byte[] old = Written(s => Exporters3D.ExportThreeMf(Model, s, new ThreeMfWriteOptions { FileUnit = LengthUnit.Inch, LinearDeflection = Tolerance, AngularDeflection = Angle }));
        Assert.Equal(old, unset);
        Assert.NotEqual(Written(s => Exporters3D.ExportThreeMf(Model, s, new ThreeMfWriteOptions { FileUnit = LengthUnit.Inch, LinearDeflection = 1e-3, AngularDeflection = 0.5 })), unset);
    }

    [Fact]
    public void A_mesh_with_its_tolerances_unset_takes_the_modelling_layers_defaults()
    {
        // 0.10.0 had no unset tolerances (MeshTolerances took both); unset is now For(shape)'s, as no tolerances were
        MeshOptions own = MeshOptions.For(Model.Shape);
        Assert.Equal(own, Model.Triangulate(new MeshOptions()).Options);
        Assert.Equal(own with { Parallel = false }, Model.Triangulate(new MeshOptions { Parallel = false }).Options);
        Assert.Equal(own with { AngularDeflection = 0.3 }, Model.Triangulate(new MeshOptions { AngularDeflection = 0.3 }).Options);
        Assert.Equal(new MeshOptions { LinearDeflection = 0.05, AngularDeflection = 0.2 }, Model.Triangulate(new MeshOptions { LinearDeflection = 0.05 }).Options);
        // A relative deflection must be given, the default being a distance
        Assert.Throws<ArgumentException>(() => Model.Triangulate(new MeshOptions { IsRelative = true }));
    }
}
