using Kerf.Exchange;
using System.Globalization;
using System.Text;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

/// <summary>
/// Swarf's request 40 (the kernel's decision 2707): a file written "in inches" holds the model's millimetres converted
/// to inches, where it held the millimetres labelled as inches, 25.4 times too large.
/// </summary>
public class ExportUnitTests
{
    [Fact]
    public void A_STEP_file_in_inches_round_trips()
    {
        var box = new Box(10, 20, 30);
        var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(box, stream, new StepWriteOptions { FileUnit = LengthUnit.Inch, Timestamp = "2000-01-01T00:00:00" }).IsSuccess);
        string text = Encoding.ASCII.GetString(stream.ToArray());
        Assert.Contains("INCH", text, StringComparison.Ordinal);
        Assert.Contains((5 / 25.4).ToString("0.00000", CultureInfo.InvariantCulture), text, StringComparison.Ordinal); // the half-width, 5 mm

        stream.Position = 0;
        var read = Importers.ImportStep(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(6000, read.Value.Volume, 1e-6);
    }

    [Fact]
    public void A_3MF_in_inches_holds_inches()
    {
        var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportThreeMf(new Box(10, 20, 30), stream, new ThreeMfWriteOptions { FileUnit = LengthUnit.Inch }).IsSuccess);
        var (objects, model) = MeshFileReading.ThreeMf(stream.ToArray());
        Assert.Equal("inch", (string?)model.Root!.Attribute("unit"));
        // The box's half-height, 15 mm, is 0.5906 inches
        Assert.Equal(15 / 25.4, objects[0].Points.Max(p => p.Z), 1e-6);
    }
}
