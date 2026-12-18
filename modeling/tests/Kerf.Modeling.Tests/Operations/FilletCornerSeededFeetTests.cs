// A corner filling's proof that it lies within its boundaries (kernel decision 2797) finds its feet near the feet already
// found along the boundary, with the global projection where that search fails, and keeps only a proof that the boundary is
// within; anything else is proved again as before (lane PRF, decision 92203). These pin that the proofs agree with the global
// feet's, that the global projection is now the exception, and that the part is the one it was
using Kerf.Construction;
using Kerf.Engine.Construction.Surfaces;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class FilletCornerSeededFeetTests
{
    // SolidCraft's oracle part 37: a square pyramid lofted to its apex, all 8 edges R2 (perf-0120's slowest case)
    private static Result<Part> PyramidFilleted()
    {
        var pts = new[] { new Point3D(-20, -20, 0), new Point3D(20, -20, 0), new Point3D(20, 20, 0), new Point3D(-20, 20, 0) };
        var square = Ops.FillOutline(pts.Select((p, i) => (IShape)(Curve)new Line(p, pts[(i + 1) % 4])).ToList()).Value;
        var pyramid = Ops.Loft(new List<IShape> { square, ShapeFactory.VertexAt(new Point3D(0, 0, 30)) },
                               new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
        var at = new[] { (-20.0, 0.0, 0.0), (0, 20, 0), (20, 0, 0), (0, -20, 0), (-10, -10, 15), (-10, 10, 15), (10, -10, 15), (10, 10, 15) };
        var edges = at.Select(q => pyramid.Edges().OrderBy(e => e.PositionAt(0.5).DistanceTo(new Point3D(q.Item1, q.Item2, q.Item3))).First()).ToList();
        return Ops.Fillet(pyramid, edges, 2);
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
        var (seeded, global, disagreed) = Counted(() => made = PyramidFilleted());
        Assert.True(made.IsSuccess);
        // The part of 0.12.1: 18 faces, its volume to the bit, no warning
        Assert.Equal(18, made.Value.Faces().Count);
        Assert.Equal(15461.37614711252, made.Value.Volume, 9);
        Assert.Empty(made.Diagnostics);
        // Every corner boundary proved within by the seeded feet, and by the global feet as well
        Assert.True(seeded >= 12, $"{seeded} boundaries proved by seeded feet");
        Assert.Equal(0, disagreed);
        // Pins the gain: before, every foot was global (about 300 a boundary); now about one a boundary, and a few more
        Assert.True(global < 10 * seeded, $"{global} global feet for {seeded} boundaries");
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
