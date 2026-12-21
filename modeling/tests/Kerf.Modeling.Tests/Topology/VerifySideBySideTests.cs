// Lane HMV (decision 99802): Verify works out its edges' figures side by side; the audit is the same on any number of threads.
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

public class VerifySideBySideTests
{
    private static string Step(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !Directory.Exists(Path.Combine(dir.FullName, "kernel", ".deps")))
            dir = dir.Parent;
        return Path.Combine(dir!.FullName, "kernel", ".deps", "occt-testdata", "opencascade-dataset-7.9.0", "step", name);
    }

    // Two cylinders crossing off centre, of different radii: fitted section curves
    private static Part Crossed()
    {
        var a = new Cylinder(5, 40);
        var b = new Cylinder(3, 40).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Moved(Placement.Translation(new Vector3D(1.3, 0, 0.4)));
        return a.Add(b).Value;
    }

    // An import of 18 solids (126 edges flagged same parameter) and a Boolean of crossing cylinders: every edge's figure, the
    // class, its reason and the warnings, on one thread, on two and on all
    [Theory]
    [InlineData("trj6_as1-pe-214.stp")]
    [InlineData("")]
    public void The_audit_is_the_same_on_any_number_of_threads(string file)
    {
        ModelShape Make()
        {
            if (file.Length > 0)
                return Importers.ImportStep(Step(file)).Value;
            return Crossed();
        }
        if (file.Length > 0 && !File.Exists(Step(file)))
            return;
        Result<ShapeAssurance> all = Make().Verify(), one, two;
        using (Kerf.Engine.Foundation.OsdParallel.ForceSerialScope())
            one = Make().Verify();
        using (Kerf.Engine.Foundation.OsdParallel.MaxDegreeOfParallelismScope(2))
            two = Make().Verify();
        Assert.NotEmpty(all.Value!.Edges);
        foreach (var other in new[] { one, two })
        {
            Assert.Equal(all.Value.Class, other.Value!.Class);
            Assert.Equal(all.Value.Reason, other.Value.Reason);
            Assert.Equal(all.Value.Edges.Length, other.Value.Edges.Length);
            for (int i = 0; i < all.Value.Edges.Length; i++)
            {
                EdgeFigure x = all.Value.Edges[i], y = other.Value.Edges[i];
                Assert.Equal(x.Distance.Basis, y.Distance.Basis);
                Assert.Equal(x.Distance.Value, y.Distance.Value);
                Assert.Equal(x.Tolerance, y.Tolerance);
                Assert.Equal(x.Reason, y.Reason);
            }
            Assert.Equal(all.Diagnostics.Select(d => d.Code.Value + d.Message), other.Diagnostics.Select(d => d.Code.Value + d.Message));
        }
    }

    // Cancelled before it starts, the audit stops loud: no figures, no class
    [Fact]
    public void A_cancelled_audit_throws()
    {
        var fused = Crossed();
        using var cancel = new CancellationTokenSource();
        cancel.Cancel();
        using (Cancellation.Use(cancel.Token))
            Assert.ThrowsAny<OperationCanceledException>(() => fused.Verify());
    }

    // One kernel shape verified by many callers at once from a caller's own Parallel.For, each by an object of its own (an
    // object keeps its audit, so a second call on it does no work, cancelled or not): each gets the audit a lone call
    // gives; a cancelled caller stops loud, its cancel stops no other, and nothing of it is kept: asked again, uncancelled,
    // its object gives the audit
    [Fact]
    public void Verify_inside_a_parallel_loop_gives_the_same_audit_and_honours_each_callers_cancel()
    {
        var shape = Crossed().Shape;
        var alone = ModelShape.For(shape).Verify();
        int callers = 2 * Environment.ProcessorCount;
        var made = new Result<ShapeAssurance>?[callers];
        var stopped = new bool[callers];
        ModelShape[] models = [.. Enumerable.Range(0, callers).Select(_ => ModelShape.For(shape))];
        Parallel.For(0, callers, c =>
        {
            using var cancel = new CancellationTokenSource();
            if (c % 3 == 1)
                cancel.Cancel();
            using (Cancellation.Use(cancel.Token))
            {
                try
                {
                    made[c] = models[c].Verify();
                }
                catch (OperationCanceledException)
                {
                    stopped[c] = true;
                }
            }
        });
        Assert.NotEmpty(alone.Value!.Edges);
        for (int c = 0; c < callers; c++)
        {
            Assert.Equal(c % 3 == 1, stopped[c]);
            var result = made[c] ?? models[c].Verify();
            Assert.Equal(alone.Value!.Class, result.Value!.Class);
            Assert.Equal(alone.Value.Reason, result.Value.Reason);
            Assert.Equal(alone.Value.Edges.Select(e => (e.Distance.Basis, e.Distance.Value, e.Tolerance, e.Reason)),
                         result.Value.Edges.Select(e => (e.Distance.Basis, e.Distance.Value, e.Tolerance, e.Reason)));
            Assert.Equal(alone.Diagnostics.Select(d => d.Code.Value + d.Message), result.Diagnostics.Select(d => d.Code.Value + d.Message));
        }
    }
}
