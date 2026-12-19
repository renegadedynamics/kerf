using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Errors;

using Kerf.Modeling;

/// <summary>
/// A modelling call can be stopped, though it takes no token, and a request too large to be meant fails rather than taking
/// the machine's memory (kernel docs/reliability.md; decisions 1855 and 1856).
/// </summary>
public class ReliabilityTests
{
    private static CancellationToken Cancelled()
    {
        using var source = new CancellationTokenSource();
        CancellationToken token = source.Token;
        source.Cancel();
        return token;
    }

    [Fact]
    public void TheTokenInForceStopsAModellingCall()
    {
        Part box = new Box(10, 10, 10);
        Part cylinder = new Cylinder(2, 20);
        Kerf.Topology.Shape shape = box;
        var edges = shape.Edges();
        using (Cancellation.Use(Cancelled()))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => box - cylinder);
            Assert.ThrowsAny<OperationCanceledException>(() => box + cylinder);
            Assert.ThrowsAny<OperationCanceledException>(() => Ops.Fillet(shape, edges, 1));
            Assert.ThrowsAny<OperationCanceledException>(() => Ops.Chamfer(shape, edges, 1));
            Assert.ThrowsAny<OperationCanceledException>(() => Ops.Offset(shape, 1));
            Assert.ThrowsAny<OperationCanceledException>(() => shape.Tessellate(0.1).Value);
            Assert.ThrowsAny<OperationCanceledException>(() => Exporters3D.ExportStep(shape, new MemoryStream()));
        }

        Assert.Equal(1000 - Math.PI * 4 * 10, (box - cylinder).Volume, 3);
    }

    // reliability.md's island 3: a loft from a square to a circle, every edge chamfered by 0.05. ChFi3d failed at its top
    // corners on Windows, where the side faces turn tangent, and Kerf's own construction built it (740.8526; kernel decision
    // 2179); a 2D intersection there lost its crossings after one failed solve (upstream 3270746444), most likely a solve
    // that failed on Windows' arithmetic alone. Since kernel decision 2964 ChFi3d builds it itself on all three, valid, its contacts at the length:
    // 740.85236, the figure Linux and macOS gave. (Its limit was raised once as the construction might run on a loaded
    // machine, kernel decision 2185; there is no time limit now, decision 97502.) That figure was the faces' alone: ChFi3d's edges at the top corners grew to 3.9e-4 (40 of 57
    // past 1e-7), and the faces' figure moved by 7.3e-4 with the point it was taken about. Closed on the edges' curves
    // (kernel decision 3407) it is 740.85258 about every point, as Kerf's own construction made it (740.8526)
    [Fact]
    public void A_lofts_chamfer_is_built_by_ChFi3d_on_every_platform()
    {
        Kerf.Topology.Shape shape = Loft();
        var made = Ops.Chamfer(shape, shape.Edges(), 0.05);
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Kerf.Topology.Shape chamfered = (Kerf.Topology.Shape)made.Value!;
        Assert.True(Kerf.Healing.HealingOperations.Validate(chamfered).IsValid);
        Assert.Equal(740.85258, chamfered.Volume, 5);
    }

    // The loft's chamfer at 0.0105, where ChFi3d fails on all three platforms and Kerf's own construction runs, with a
    // millionth of its work budget (two steps; decision 97504): the layer's failure names the budget and how to raise it,
    // and carries the kernel's fillet.work-limit-reached with its values. Counted, not timed, so the same on any machine
    // (on the real clock a busy runner's thread pool once let the construction run on past a time limit, and the chamfer
    // was built)
    [Fact]
    public void A_lofts_chamfer_past_its_work_budget_fails_naming_it()
    {
        Kerf.Topology.Shape shape = Loft();
        var made = Ops.Chamfer(shape, shape.Edges(), 0.0105, options: new Kerf.Fillets.ChamferOptions { WorkLimitScale = 1e-6 });
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.ChamferFailed, made.Error!.Code);
        Assert.Contains("couldn't be built within its work budget of 2 steps; try another length, or raise ChamferOptions.WorkLimitScale", made.Error.Message, StringComparison.Ordinal);
        var spent = Assert.Single(made.Diagnostics, d => d.Code == FilletDiagnostics.WorkLimitReached);
        Assert.Contains("2 steps (2,000,000 times ChamferOptions.WorkLimitScale, 1E-06)", spent.Message, StringComparison.Ordinal);
        Assert.Equal(2, spent.Values.Single(v => v.Name == "work-limit").Value);
        Assert.True(spent.Values.Single(v => v.Name == "steps").Value > 2);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(-1)]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    public void A_chamfer_work_limit_scale_that_isnt_positive_and_finite_is_refused(double scale)
    {
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Kerf.Fillets.ChamferOptions { WorkLimitScale = scale });
    }

    private static Kerf.Topology.Shape Loft() =>
        KernelLoft.Of([Frame3D.XY * new Rectangle(10, 10), Frame3D.XY.Offset(10) * new Circle(4)]);

    [Theory]
    [InlineData(2_000_000_000)]
    [InlineData(PlacementList.MaxCount + 1)]
    public void APatternTooLargeToBeMeantIsRefused(int count) =>
        KerfAssert.Throws<ArgumentException>(() => new PolarPlacements(10, count));

    [Fact]
    public void APatternOfManyRowsIsRefusedBeforeItsCountOverflows()
    {
        KerfAssert.Throws<ArgumentException>(() => new GridPlacements(1, 1, 100_000, 100_000));
        KerfAssert.Throws<ArgumentException>(() => new HexPlacements(1, 100_000, 100_000));
        Assert.Equal(100, new GridPlacements(1, 1, 10, 10).Count);
    }

    // A spline's pipe at 0.72 failed after 320,000 sections for each end, 5 to 12 s. It should still fail, and the small one still work (decision 1884)
    [Fact]
    public void A_fillet_that_cannot_fit_a_pipe_still_fails_and_a_small_one_works()
    {
        var path = new Spline(new Point3D(0, 0, 0), new Point3D(10, 0, 10), new Point3D(20, 10, 20), new Point3D(20, 20, 30));
        Shape pipe = Ops.Sweep(Frame3D.XY * new Circle(1), path).Value.Shape;
        Assert.False(Ops.Fillet(pipe, pipe.Edges(), 0.72).IsSuccess);
        Assert.True(Ops.Fillet(pipe, pipe.Edges(), 0.1).IsSuccess);
    }
}
