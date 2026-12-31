// Decision 95360: a face whose surface begins level with its own corners isn't taken to go on where it doesn't. The parts are a bar 40 x 16 x 10 that
// runs smoothly into a cylinder of radius 8, 20 high, with a curvature-continuous round and a corner patch, read from STEP files.
using System.IO.Compression;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class EncloseLevelFacesTests
{
    // The bar's floor is level with the foot of the cylinder's face, which has a foot on its outer half only: the inner half begins 8 to 10 higher.
    // The volumes are 0.13.1's and those of the program the parts came from
    [Theory]
    [InlineData("enclose-bar-corner", 9362.206700)]
    [InlineData("enclose-bar-into-cylinder", 9362.194189)]
    public void A_floor_level_with_the_foot_of_half_a_cylinder_doesnt_cross_it(string name, double volume)
    {
        using var packed = typeof(EncloseLevelFacesTests).Assembly.GetManifestResourceStream($"Exchange.Issues.{name}.step.gz")!;
        using var plain = new GZipStream(packed, CompressionMode.Decompress);
        using var read = new MemoryStream();
        plain.CopyTo(read);
        read.Position = 0;
        var faces = Importers.ImportStep(read).Value!.Faces();
        Assert.Equal(11, faces.Count);
        foreach (double tolerance in (double[])[1e-5, 5.54e-5])
        {
            var made = Enclose(faces.Select(f => (IShape)(ModelShape)(Shape)f), new EncloseOptions { Tolerance = tolerance });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(volume, made.Value!.Volume, 1e-5);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == DiagnosticCode.FacesCross);
        }
    }
}
