// Where an edge bends tighter than the offset distance, the kernel's 2D offset puts a polyline in its place (decision 1980),
// and the offset is near its distance, not exact: 7e-4 off for Liberation Sans's S at +0.705 and an ellipse 20 by 2 at
// -0.705, a tenth of a percent of the distance, which nothing said. It now warns, offset.approximated, with the figure,
// until the exact offset replaces the polyline.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class OffsetApproximateTests
{
    private const string Code = "offset.approximated";

    // The furthest a point of the offset is from its distance, at 129 points of each edge, by Kerf's distance to the wire
    private static double Worst(Wire offset, Wire wire, double distance)
    {
        double worst = 0;
        foreach (var edge in offset.Edges())
            for (int i = 0; i <= 128; i++)
                worst = Math.Max(worst, Math.Abs(((Shape)wire).DistanceTo(global::Kerf.Construction.ShapeFactory.VertexAt(edge.PositionAt(i / 128.0))) - Math.Abs(distance)));
        return worst;
    }

    private static Wire S() => Text.Make("S", 10, new ModelTextOptions { Font = "Liberation Sans" }).Value.Faces()[0].OuterWire().Value;

    private static Wire Ellipse() => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 20, 2))).Value]).Value;

    [Theory]
    [InlineData("S", 0.705)]
    [InlineData("ellipse", -0.705)]
    public void An_offset_past_a_tight_bend_warns_with_how_far_it_is_off(string name, double distance)
    {
        var wire = name == "S" ? S() : Ellipse();
        using var warnings = WarningLog.Open();
        var offset = (Wire)wire.Offset2D(distance, asBSpline: false).AsShape();
        var warning = Assert.Single(warnings.Raised, d => d.Code.Value == Code);
        double largest = warning.Values.Single(v => v.Name == "largest").Value;
        Assert.Equal(Math.Abs(distance), warning.Values.Single(v => v.Name == "distance").Value, 12);
        Assert.Equal(0.001 * Math.Abs(distance), warning.Values.Single(v => v.Name == "deflection").Value, 12);
        // The figure is the offset's: within a fifth of the independent measure, and a part in a thousand of the distance
        double measured = Worst(offset, wire, distance);
        Assert.InRange(measured, 1e-4, 1.2e-3);
        Assert.InRange(largest, 0.8 * measured, 1.2 * measured);
        Assert.Contains("near its distance, not exact", warning.Message);
    }

    [Fact]
    public void The_operation_carries_the_warning()
    {
        var made = Offset([global::Kerf.Construction.ShapeFactory.FromWire(Ellipse()).Value], -0.705);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, d => d.Code.Value == Code && !d.IsError);
    }

    [Theory]
    [InlineData(0.7)]
    [InlineData(0.705)]
    public void An_offset_face_whose_outline_comes_out_open_fails_with_a_code(double distance)
    {
        // It threw Face.Make's ArgumentException out of an operation that returns a result
        var made = Offset([global::Kerf.Construction.ShapeFactory.FromWire(S()).Value], distance);
        Assert.True(made.IsFailure);
        Assert.Equal("modeling.offset-failed", made.Error!.Code.Value);
    }

    [Theory]
    [InlineData("circle", -2)]
    [InlineData("rectangle", -2)]
    [InlineData("ellipse", 3)]
    [InlineData("S", -0.1)]
    public void An_exact_offset_says_nothing(string name, double distance)
    {
        // Lines and circles offset exactly, and so does a curve offset to the side it doesn't bend tighter than the distance to
        Wire wire = name switch
        {
            "circle" => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value,
            "rectangle" => global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(20 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(20 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(20 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(20 / -2.0, 10 / 2.0, 0))], closed: true).Value,
            "ellipse" => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 10, 5))).Value]).Value,
            _ => S(),
        };
        using var warnings = WarningLog.Open();
        wire.Offset2D(distance);
        Assert.DoesNotContain(warnings.Raised, d => d.Code.Value == Code);
    }
}
