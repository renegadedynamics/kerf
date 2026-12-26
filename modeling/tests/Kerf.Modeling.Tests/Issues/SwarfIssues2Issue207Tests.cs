// Swarf's issue 207: a round wire bent to an arc and sunk about a third of its radius into a ring wasn't joined by Add: two
// solids, the sum of the volumes, valid and nothing said. The loop where they cross runs over the ring's seam, and its short
// piece past the seam was missed (kernel decisions 84801 and 84802)
using Kerf.Booleans;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Issues;

using Kerf.Modeling;

public class SwarfIssues2Issue207Tests
{
    // The overlap by a count of points by their distance to the two centre lines, 400 a side, without Kerf
    public static TheoryData<double, double, double, double, double, int> Wires()
    {
        var data = new TheoryData<double, double, double, double, double, int>();
        foreach (var (bend, radius, ring, gap, overlap) in new[] { (90.0, 0.8, 62.0, 1.3, 0.204699), (140.0, 1.0, 85.0, 1.6, 0.451632), (60.0, 0.5, 40.0, 0.8, 0.0564551) })
        {
            // 97 and 127 degrees were silent, 7 was right
            foreach (int turn in new[] { 7, 97, 127, 247 })
            {
                data.Add(bend, radius, ring, gap, overlap, turn);
            }
        }
        return data;
    }

    [Theory]
    [MemberData(nameof(Wires))]
    public void A_wire_sunk_in_a_ring_is_joined_to_it(double bend, double radius, double ring, double gap, double overlap, int turn)
    {
        double middle = Math.Asin(ring / bend), shrunk = (bend - gap) / bend;
        Point3D On(double t) => new(bend * Math.Sin(t), 0, (bend * Math.Cos(t)) - bend);
        Curve way = new ThreePointArc(On(middle - 0.25), On(middle), On(middle + 0.25));
        Part wire = (Part)Sweep((Sketch)(way.PlacementAt(0) * new Circle(radius)), way).Value.Shape;
        wire = (Part)(Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(turn)) * wire);
        Part torus = Placement.Translation(0, 0, (bend * Math.Cos(middle) * shrunk) - bend) * new Torus(ring * shrunk, radius);
        double both = torus.Volume + wire.Volume, within = 0.005 * overlap;

        Result<Part> joined = torus.Add([(IShape)wire]);
        Assert.True(joined.IsSuccess, joined.Error?.Message);
        Assert.Single(joined.Value.Solids());
        Assert.InRange(both - joined.Value.Volume, overlap - within, overlap + within);

        Result<Part> cut = torus.Subtract([(IShape)wire]), common = torus.Intersect([(IShape)wire]);
        Assert.True(cut.IsSuccess, cut.Error?.Message);
        Assert.InRange(torus.Volume - cut.Value.Volume, overlap - within, overlap + within);
        Assert.True(common.IsSuccess, common.Error?.Message);
        Assert.InRange(common.Value.Volume, overlap - within, overlap + within);
    }
}
