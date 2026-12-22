// The fillet's and chamfer's check by volume (the kernel's decision 3085, placeholder) on right results that review 1 of lane
// loudfix found it refusing: one edge of a tangent chain, which ChFi3d rounds whole, and a chamfer by a length and an angle on
// an edge wider than square. Each is built with the check on and is the same solid as with it off, which is right by its
// closed form.
using Kerf.Fillets;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class FilletVolumeCheckTests
{
    // A plate of 200 × 200 × 10 with its upright edges rounded at 2: its top rim is a closed tangent chain of four lines and four
    // quarter circles, 4 × 196 + 4π long
    private static (global::Kerf.Topology.Shape Plate, global::Kerf.Topology.Edge Arc) RoundedPlate()
    {
        global::Kerf.Topology.Shape box = new Box(200, 200, 10).Shape;
        var uprights = new Part(box).Edges().Where(e => Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 1).Select(e => (global::Kerf.Topology.Edge)e).ToList();
        global::Kerf.Topology.Shape plate = box.Fillet(uprights, 2).Value.Shape;
        var arc = new Part(plate).Edges().First(e => e.GeometryKind == GeometryKind.Circle && e.PositionAt(0.5).Z > 4.9);
        return (plate, (global::Kerf.Topology.Edge)arc);
    }

    [Fact]
    public void One_corner_of_a_rounded_rim_is_filleted_along_the_whole_chain()
    {
        var (plate, arc) = RoundedPlate();
        double before = new Part(plate).Volume;
        var made = plate.Fillet([arc], 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double change = before - new Part(made.Value.Shape).Volume;
        Assert.Equal(before - new Part(plate.Fillet([arc], 1, new FilletOptions { CheckResult = false }).Value.Shape).Volume, change, 9);

        // (1 − π/4)·r² along the rim's straight runs, and by Pappus round its corners of radius 2, the section's centroid
        // (10 − 3π) / (12 − 3π) = 0.2234 in from the rim: (1 − π/4)·(784 + 2π·(2 − 0.2234))
        double section = 1 - Math.PI / 4, inward = (10 - 3 * Math.PI) / (12 - 3 * Math.PI);
        Assert.Equal(section * (784 + 2 * Math.PI * (2 - inward)), change, 4);
    }

    [Fact]
    public void One_corner_of_a_rounded_rim_is_chamfered_along_the_whole_chain()
    {
        var (plate, arc) = RoundedPlate();
        double before = new Part(plate).Volume;
        var made = plate.Chamfer([arc], 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double change = before - new Part(made.Value.Shape).Volume;
        Assert.Equal(before - new Part(plate.Chamfer([arc], 1, new ChamferOptions { CheckResult = false }).Value.Shape).Volume, change, 9);
        // A half on the straight runs, and round the corners by Pappus, the triangle's centroid a third in: ½·(784 + 2π·(2 − ⅓))
        Assert.Equal(0.5 * (784 + 2 * Math.PI * (2 - 1.0 / 3)), change, 4);
    }

    [Theory]
    [InlineData(10.0)]
    [InlineData(30.0)]
    [InlineData(50.0)]
    [InlineData(57.5)]
    [InlineData(58.0)]
    public void A_chamfer_by_a_length_and_an_angle_on_a_wide_edge_is_built(double degrees)
    {
        // A hexagonal prism, its upright edges at 120°: a length of 1 on one face and the angle from it leave a triangle whose
        // other leg is sin θ / sin(120° + θ): 0.23 at 10°, 24.3 at 58° (past that it outruns the face, 30 wide, and ChFi3d fails)
        global::Kerf.Topology.Shape hex = Kerf.Modeling.Operations.Extrude(new RegularPolygon(30, 6), 100).Value.Shape;
        var upright = (global::Kerf.Topology.Edge)new Part(hex).Edges().First(e => Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 50);
        double angle = degrees * Math.PI / 180, opening = 2 * Math.PI / 3;
        var made = hex.Chamfer([EdgeChamfer.DistanceAngle(upright, 1, Angle.FromRadians(angle))]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double leg = Math.Sin(angle) / Math.Sin(opening + angle);
        double change = new Part(hex).Volume - new Part(made.Value.Shape).Volume;
        Assert.Equal(100 * 0.5 * leg * Math.Sin(opening), change, 1e-6 * change);
    }
}
