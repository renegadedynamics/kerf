// Swarf's issue 224: a straight wire through a ring where the ring's seam runs through the crossing. The union and the cut took
// nothing off, valid, or were refused, and with a second wire on the far side, which was joined, the first was left whole
// silently (kernel decisions 84801, 84804 and 84805)
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Issues;

using Kerf.Modeling;

public class SwarfIssues2Issue224Tests
{
    // Where the wire crosses the ring's plane, its lean for 1 up, and the volume in both, counted without Kerf over 8,000 lines
    // along the wire
    [Theory]
    [InlineData(40, -0.2, 0.1, 0, 8.867)]
    [InlineData(40.5, 0.2, 0, 0.5, 9.095)]
    [InlineData(40.5, 0.5, -0.2, 1, 11.401)]
    [InlineData(41.5, 1, 0.1, 0, 2.973)]
    public void A_straight_wire_is_joined_to_and_cut_from_a_ring(double x, double y, double leanX, double leanY, double share)
    {
        Part ring = new Torus(40, 1.5), wire = Wire(x, y, leanX, leanY), far = Wire(-40, 0, 0, 0);
        double inFar = far.Intersect(ring).Value.Volume, within = 0.005 * share;

        Part joined = ring.Add(wire).Value;
        Assert.Single(joined.Solids());
        Assert.InRange(ring.Volume + wire.Volume - joined.Volume, share - within, share + within);
        Assert.InRange(ring.Volume - ring.Subtract(wire).Value.Volume, share - within, share + within);
        Assert.InRange(ring.Intersect(wire).Value.Volume, share - within, share + within);

        Part both = ring.Add([wire, far]).Value;
        Assert.Single(both.Solids());
        Assert.InRange(ring.Volume + wire.Volume + far.Volume - both.Volume - inFar, share - within, share + within);
        Assert.InRange(ring.Volume - ring.Subtract([wire, far]).Value.Volume - inFar, share - within, share + within);
    }

    private static Part Wire(double x, double y, double leanX, double leanY) =>
        Extrude((Sketch)(Frame3D.At(new Point3D(x - (20 * leanX), y - (20 * leanY), -20), zDirection: new Direction3D(leanX, leanY, 1)) * new Circle(1)),
            40 * Math.Sqrt((leanX * leanX) + (leanY * leanY) + 1)).Value;
}
