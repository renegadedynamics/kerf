using Kerf.Booleans;

namespace Kerf.Modeling.Tests;

/// <summary>
/// Kernel decision 3574: the pave filler's parallel MakePCurves solvers raise the tolerances of vertices they share
/// (<c>AttachExistingPCurve</c> without a lock, <c>UpdateVertices</c> under one), and a raise is now an atomic maximum, so
/// a Boolean run in parallel from several threads at once gives the serial result, byte for byte, every time.
/// </summary>
public class BooleanSharedVertexTests
{
    private static string Brep(Shape shape)
    {
        using var stream = new MemoryStream();
        Assert.True(Kerf.Exchange.Brep.Write(shape, stream).IsSuccess);
        return Convert.ToBase64String(stream.ToArray());
    }

    // Two equal cylinders of radius 50000, the tool's axis 1e-7 short of the other's (BooleanClosedTests' family): its
    // MakePCurves raises 8 shared vertices from different solvers, to different values
    private static string Cut(bool parallel)
    {
        const double Radius = 50000;
        Part cylinder = new Cylinder(Radius, 2 * Radius);
        Part tool = Placement.At(new Point3D(-1e-7, 0, Radius)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(90)) * new Cylinder(Radius, 4 * Radius));
        var cut = BooleanOperations.Cut([cylinder], [tool], new BooleanOptions { Simplify = false, CheckResult = false, Parallel = parallel });
        // It removes nothing, so it fails (kernel decision 84802), carrying the result as made, which is what's compared
        Assert.True(cut.TryGetInvalid(out var made), cut.Error?.Message);
        return Brep(made.Shape);
    }

    [Fact]
    public void A_Boolean_raising_shared_vertices_in_parallel_gives_the_serial_result_every_time()
    {
        string serial = Cut(parallel: false);
        const int threads = 4, each = 3;
        var differing = new int[1];
        var workers = Enumerable.Range(0, threads).Select(_ => new Thread(() =>
        {
            for (int k = 0; k < each; k++)
            {
                bool same;
                try { same = Cut(parallel: true) == serial; }
                catch (Exception) { same = false; }
                if (!same)
                {
                    Interlocked.Increment(ref differing[0]);
                }
            }
        })).ToArray();
        foreach (var w in workers) w.Start();
        foreach (var w in workers) w.Join();
        Assert.Equal(0, differing[0]);
    }
}
