// A corner filling's proof that it lies within its boundaries (kernel decision 2797) finds its feet near the feet already
// found along the boundary, with the global projection where that search fails, and keeps only a proof that the boundary is
// within; anything else is proved again as before (lane PRF, decision 3561). These pin that the proofs agree with the global
// feet's, that the global projection is now the exception, and that the part is the one it was
using Kerf.Construction;
using Kerf.Engine.Construction.Surfaces;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class FilletCornerSeededFeetTests
{
    // SolidCraft's oracle part 37: a square pyramid lofted to its apex, all 8 edges R2 (perf-0120's slowest case)
    private static Result<Part> PyramidFilleted(ModelFilletOptions? options = null)
    {
        var pts = new[] { new Point3D(-20, -20, 0), new Point3D(20, -20, 0), new Point3D(20, 20, 0), new Point3D(-20, 20, 0) };
        var square = Ops.FillOutline(pts.Select((p, i) => (IShape)(Curve)new Line(p, pts[(i + 1) % 4])).ToList()).Value;
        var pyramid = Ops.Loft(new List<IShape> { square, ShapeFactory.VertexAt(new Point3D(0, 0, 30)) },
                               new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
        var at = new[] { (-20.0, 0.0, 0.0), (0, 20, 0), (20, 0, 0), (0, -20, 0), (-10, -10, 15), (-10, 10, 15), (10, -10, 15), (10, 10, 15) };
        var edges = at.Select(q => pyramid.Edges().OrderBy(e => e.PositionAt(0.5).DistanceTo(new Point3D(q.Item1, q.Item2, q.Item3))).First()).ToList();
        return Ops.Fillet(pyramid, edges, 2, options);
    }

    // The pyramid's inner pyramid (its faces moved in by the radius 2) grown by a ball of 2: V + S r + M r² + 4π r³/3, M
    // the edges' lengths times half their turn (Steiner's formula for a convex polyhedron)
    private static double SteinerVolume()
    {
        const double r = 2;
        double c = 600 - r * Math.Sqrt(1300), a = (c - 20 * r) / 30, h = c / 20 - r;
        double volume = 4 * a * a * h / 3, area = 4 * a * a + 4 * a * Math.Sqrt(h * h + a * a);
        double baseTurn = Math.PI - Math.Acos(20 / Math.Sqrt(1300)), sideTurn = Math.Acos(400.0 / 1300);
        double m = 4 * 2 * a * baseTurn / 2 + 4 * Math.Sqrt(2 * a * a + h * h) * sideTurn / 2;
        return volume + area * r + m * r * r + 4 * Math.PI * r * r * r / 3;
    }

    private static (int Seeded, int Global, int Disagreed) Counted(Func<object> run)
    {
        ConstrainedFilling.s_seededProofs = ConstrainedFilling.s_globalFeet = ConstrainedFilling.s_seededDisagreed = 0;
        ConstrainedFilling.s_compareSeeded = true;
        try
        {
            using (global::Kerf.Engine.Foundation.OsdParallel.ForceSerialScope())
                run();
        }
        finally
        {
            ConstrainedFilling.s_compareSeeded = false;
        }
        return (ConstrainedFilling.s_seededProofs, ConstrainedFilling.s_globalFeet, ConstrainedFilling.s_seededDisagreed);
    }

    [Fact]
    public void ThePyramidsCornersAreProvedAsTheGlobalFeetProveThem()
    {
        Result<Part> made = default;
        // Fitted to OCCT's 1e-4, where every corner is a filling (fitted to 1e-5, the default, the base corners are the ball:
        // below)
        var (seeded, global, disagreed) = Counted(() => made = PyramidFilleted(new ModelFilletOptions { Tolerance = 1e-4 }));
        Assert.True(made.IsSuccess);
        // The part of 0.12.1: 18 faces, its volume to the bit, no warning
        Assert.Equal(18, made.Value.Faces().Count);
        // (off Windows a base corner may come out as the ball, as fitted to the default below: which it is hangs on the last
        // digits, and on macOS the volume is 15463.748; it lies between all fillings and all balls)
        if (OperatingSystem.IsWindows())
            Assert.Equal(15461.37614711252, made.Value.Volume, 9);
        else
            Assert.InRange(made.Value.Volume, 15461.376, 15465.719);
        Assert.Empty(made.Diagnostics);
        // Every corner boundary proved within by the seeded feet, and by the global feet as well
        Assert.True(seeded >= (OperatingSystem.IsWindows() ? 12 : 1), $"{seeded} boundaries proved by seeded feet");
        Assert.Equal(0, disagreed);
        // Pins the gain: before, every foot was global (about 300 a boundary); now about one a boundary, and a few more
        Assert.True(global < 10 * seeded, $"{global} global feet for {seeded} boundaries");
    }

    [Fact]
    public void ThePyramidsBaseCornersAreTheBallFittedToTheDefault()
    {
        // Fitted to 1e-5 (kernel decision 3427) the three fillets at each base corner meet where ChFi3d sees
        // their spines end together, so each base corner is the exact ball, a sphere, where fitted to 1e-4 it was a filling
        // 1.1 mm³ inside it (15461.376, above). The rounded pyramid with every corner a ball is the inner pyramid grown by
        // the ball (Steiner): 15465.575; this is 0.14 above it, the apex's four-fillet corner being a filling, not the ball
        Result<Part> made = PyramidFilleted();
        Assert.True(made.IsSuccess);
        Assert.True(made.Value.IsValid);
        Assert.Equal(18, made.Value.Faces().Count);
        Assert.Equal(4, made.Value.Faces().Count(f => f.GeometryKind == GeometryKind.Sphere));
        Assert.Equal(15465.718435555562, made.Value.Volume, OperatingSystem.IsWindows() ? 1e-9 : 1e-4);
        Assert.Equal(SteinerVolume(), made.Value.Volume, 0.2);
        // Only the info stating the fit's tolerance (decision 3702)
        Assert.Empty(made.Diagnostics.Where(d => d.Code != ModelingDiagnostics.ToleranceApplied));
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(3.0)]
    [InlineData(6.0)]
    public void ABoxsCornersAreProvedAsTheGlobalFeetProveThem(double radius)
    {
        var box = new Box(40, 30, 20);
        Result<Part> made = default;
        var (_, _, disagreed) = Counted(() => made = Ops.Fillet(box, box.Edges(), radius));
        Assert.True(made.IsSuccess);
        Assert.Equal(0, disagreed);
    }
}
