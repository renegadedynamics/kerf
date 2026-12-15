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
    // 740.85236, the figure Linux and macOS gave. The limit is raised as the construction may still run on a loaded machine
    // (kernel decision 2185). That figure was the faces' alone: ChFi3d's edges at the top corners grew to 3.9e-4 (40 of 57
    // past 1e-7), and the faces' figure moved by 7.3e-4 with the point it was taken about. Closed on the edges' curves
    // (kernel decision 90401, placeholder) it is 740.85258 about every point, as Kerf's own construction made it (740.8526)
    [Fact]
    public void A_lofts_chamfer_is_built_by_ChFi3d_on_every_platform()
    {
        Kerf.Topology.Shape shape = Loft();
        var made = Ops.Chamfer(shape, shape.Edges(), 0.05, options: new Kerf.Fillets.ChamferOptions { Timeout = TimeSpan.FromMinutes(10) });
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Kerf.Topology.Shape chamfered = (Kerf.Topology.Shape)made.Value!;
        Assert.True(Kerf.Healing.HealingOperations.Validate(chamfered).IsValid);
        Assert.Equal(740.85258, chamfered.Volume, 5);
    }

    // The loft's chamfer at 0.0105, with a limit of a second: the layer's failure names the limit and how to change it, and
    // carries the kernel's fillet.timed-out. The limit is read on a clock that says it has passed at the construction's first
    // look, and whose timers never fire, so the test is the same on any machine (on the real clock a busy runner's thread
    // pool once let the construction run on past the limit, and the chamfer was built). At 0.05, the test's length until
    // then, ChFi3d builds the chamfer itself on macOS and Linux, where no construction runs and no limit applies; at 0.0105
    // it fails, and the construction runs, on all three
    [Fact]
    public void A_lofts_chamfer_past_its_time_limit_fails_saying_so()
    {
        Kerf.Topology.Shape shape = Loft();
        var clock = LimitClock.PastAtFirstLook();
        Result<Part> made;
        using (Kerf.Fillets.ChamferMeet.ClockScope(clock))
        {
            made = Ops.Chamfer(shape, shape.Edges(), 0.0105, options: new Kerf.Fillets.ChamferOptions { Timeout = TimeSpan.FromSeconds(1) });
        }
        Assert.Equal(2, clock.Readings); // as the construction started, and at its first look, where it stopped
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.ChamferFailed, made.Error!.Code);
        Assert.Contains("time limit of 1 s; try another length, or a longer limit (ChamferOptions.Timeout", made.Error.Message, StringComparison.Ordinal);
        Assert.Contains(made.Diagnostics, d => d.Code == FilletDiagnostics.TimedOut && d.Message.Contains("limit of 1 s", StringComparison.Ordinal));
    }

    [Theory]
    [InlineData(0)]
    [InlineData(-1)]
    [InlineData(50 * 24 * 3600)]
    public void A_chamfer_time_limit_that_isnt_positive_or_off_is_refused(int seconds)
    {
        Part box = new Box(10, 10, 10);
        Kerf.Topology.Shape shape = box;
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Ops.Chamfer(shape, shape.Edges(), 1, options: new Kerf.Fillets.ChamferOptions { Timeout = TimeSpan.FromSeconds(seconds) }));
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
