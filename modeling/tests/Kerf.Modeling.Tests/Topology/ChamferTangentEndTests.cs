using Kerf.Fillets;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Swarf's requests 4 and 5 (unit 16D): a box's vertical edges chamfered after its top edges were filleted. Each runs on, tangent
/// at its top, up the mitre between two fillets to where the faces meet smoothly; Kerf can't end a chamfer there, and native
/// OCCT builds only 0.5 and 0.6 of the lengths tried. The chamfer fails saying so, and at 0.2 no longer throws.
/// </summary>
public class ChamferTangentEndTests
{
    private static (Part Filleted, ShapeList<Edge> Vertical) FilletedBox()
    {
        Part box = new Box(30, 20, 10);
        Part filleted = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
        ShapeList<Edge> vertical = filleted.Edges().ParallelTo(Axis3D.ZAxis);
        Assert.Equal(4, vertical.Count);
        return (filleted, vertical);
    }

    [Theory]
    [InlineData(0.1)]
    [InlineData(0.2)]
    [InlineData(0.3)]
    [InlineData(0.8)]
    [InlineData(1.0)]
    public void The_chamfer_fails_saying_it_runs_on_to_where_the_faces_meet_smoothly(double length)
    {
        (Part filleted, ShapeList<Edge> vertical) = FilletedBox();
        Result<Part> made = Chamfer(filleted, vertical, length);
        Assert.True(made.IsFailure);
        Assert.False(made.TryGetInvalid(out _));
        Assert.Equal(ModelingDiagnostics.ChamferFailed, made.Error!.Code);
        Assert.Equal("The chamfer on 4 edge(s) runs on, along the edges tangent to them, to where the faces beside it meet smoothly at (-13, -8, 5) and 3 more; "
                     + "a chamfer can't be ended at such a vertex, so another length is unlikely to help (one may build by chance). "
                     + "Chamfer those edges before filleting the edges they run into, or fillet them instead.", made.Error.Message);
        Assert.Contains(made.Diagnostics, d => d.Code == FilletDiagnostics.TangentEnd);
        Assert.DoesNotContain("try a smaller", made.Error.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(0.5, 5911.850)]
    [InlineData(0.6, 5909.470)]
    public void At_the_lengths_that_build_the_chamfer_is_unchanged(double length, double volume)
    {
        (Part filleted, ShapeList<Edge> vertical) = FilletedBox();
        Part made = Chamfer(filleted, vertical, length).Value;
        Assert.True(made.IsValid);
        Assert.Equal(22, made.Faces().Count);
        Assert.Equal(volume, made.Volume, 1e-3);
    }

    [Fact]
    public void Chamfering_before_filleting_builds_at_1()
    {
        // The order the message suggests: the vertical edges chamfered first, then the top's outline filleted
        Part box = new Box(30, 20, 10);
        Part chamfered = Chamfer(box, box.Edges().ParallelTo(Axis3D.ZAxis), 1).Value;
        Result<Part> filleted = Fillet(chamfered, chamfered.Edges().GroupBy(Axis3D.ZAxis).Last(), 2);
        Assert.True(filleted.IsSuccess, filleted.Error?.Message);
        Assert.True(filleted.Value.IsValid);
    }
}
