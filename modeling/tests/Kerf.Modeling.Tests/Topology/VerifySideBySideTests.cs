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
}
