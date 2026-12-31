// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>A chamfer that opens the part into a space behind a wall says so (decision 189607). Block 20 x 10 x 4, the edge y = 0, z = 4.</summary>
public class ChamferOpensTests
{
    private static Shape Block(params (double Y, double Z)[] section)
    {
        Shape block = Solid.Box(new Point3D(0, 0, 0), new Point3D(20, 10, 4)).Value.Shape;
        Shape space = Face.FromWire(Wire.Polygon([.. section.Select(static p => new Point3D(8, p.Y, p.Z))], closed: true).Value, planarOnly: true).Value
            .Extrude(new Vector3D(2, 0, 0)).Value.Shape;
        return block.Cut(space).Value.Shape;
    }

    private static void Chamfered(Shape part, double length, double volume, bool opens, double tolerance = 1e-6)
    {
        Edge edge = part.AllEdges().First(static e => e.AllVertices().Length == 2 && e.AllVertices().All(static v => v.Point.Y == 0 && v.Point.Z == 4));
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([edge], length);
        Assert.True(made.IsSuccess);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, tolerance);
        Assert.Equal(opens ? 1 : 0, made.Diagnostics.Count(static d => d.Code == FilletDiagnostics.ThroughWall));
    }

    // A slit from the top whose leaning wall lies in the chamfer's plane: the wall is gone, though the slit's mouth starts at the contact. gap: how far the slit
    // is moved from the edge, where a wall stands between, or towards it, where the chamfer goes past the wall
    [Theory]
    [InlineData(0, 618.75, true)]
    [InlineData(5e-8, 618.75, true)]
    [InlineData(1e-6, 618.75, false)]
    [InlineData(1e-3, 618.75, false)]
    [InlineData(0.25, 618.75, false)]
    [InlineData(-1e-3, 618.755, true)]
    [InlineData(-0.25, 620, true)]
    public void A_slit_with_its_wall_in_the_chamfers_plane_is_said_to_be_opened(double gap, double volume, bool opens) =>
        Chamfered(Block((1.5 + gap, 1.5), (4 + gap, 4), (5 + gap, 5), (7 + gap, 5), (7 + gap, 1.5)), 4, volume, opens);

    // An upright slit: silent, but where the chamfer ends in its mouth, its near wall gone at the top (decision 89623)
    [Theory]
    [InlineData(1, 778, false)]
    [InlineData(2, 749, true)] // 89623 decides (lane CRN2)
    [InlineData(3, 702, true)] // 89623 decides (lane CRN2)
    [InlineData(3.9, 643.5, false)]
    [InlineData(4, 636, false)]
    public void A_slit_it_crosses_whole_is_not(double length, double volume, bool endsInIt) => Chamfered(Block((1, 1), (3, 1), (3, 5), (1, 5)), length, volume, endsInIt);

    // A slit 1 wide leaning under the edge, its mouth crossed: the opening was there to see. At 20 degrees the chamfer ends in the mouth (decision 89623)
    [Theory]
    [InlineData(0, false)]
    [InlineData(1, false)]
    [InlineData(20, true)] // 89623 decides (lane CRN2)
    public void Nor_is_a_leaning_slit_whose_mouth_it_crosses(double degrees, bool endsInIt)
    {
        double lean = 4 * Math.Tan(degrees * Math.PI / 180), length = 3.9, taken = 0;
        Shape part = Block((2, 1), (2 + lean, 5), (3 + lean, 5), (3, 1));

        // The slit's share of the wedge, summed over its height
        for (int i = 0; i < 100000; i++)
        {
            double z = 1 + ((i + 0.5) * 3e-5), left = 2 + (lean * (z - 1) / 4);
            taken += Math.Clamp(z - 0.1 - left, 0, 1) * 3e-5 * 2;
        }
        Chamfered(part, length, 800 - 6 - (10 * length * length) + taken, endsInIt, 1e-5);
    }

    // Broken into under an overhang, away from the mouth: a T slot at the corner of its arm, a dovetail under its lip
    [Theory]
    [InlineData(false, 1.7, 752.5, false)]
    [InlineData(false, 2, 741.44, true)]
    [InlineData(false, 3, 692.84, true)]
    [InlineData(true, 2, 748.3, false)]
    [InlineData(true, 3, 698.520588, true)]
    public void A_space_broken_into_under_its_overhang_is(bool dovetail, double length, double volume, bool opens) =>
        Chamfered(dovetail ? Block((4.2, 5), (4.2, 4), (1, 2.5), (7, 2.5), (6, 4), (6, 5))
            : Block((4.5, 5), (4.5, 3.2), (1, 3.2), (1, 1.5), (6, 1.5), (6, 3.2), (5.5, 3.2), (5.5, 5)), length, volume, opens, 1e-5);

    // A step down inside a pocket: its lower walls end at its floor, not at the top, but nothing is over them
    [Fact]
    public void Nor_is_a_stepped_pocket() =>
        Chamfered(Block((1, 5), (1, 3), (2, 3), (2, 1), (3.4, 1), (3.4, 5)), 3.9, 642.86, opens: false);

    // Several edges at once: each edge's own chamfer only, not the one across from it, behind whose plane lies all that is between them
    [Fact]
    public void Nor_is_what_lies_between_two_chamfers()
    {
        Shape part = Block((4, 1), (4, 2), (6, 2), (6, 1));
        Edge[] top = [.. part.AllEdges().Where(static e => e.AllVertices().Length == 2 && e.AllVertices().All(static v => v.Point.Z == 4))];
        Assert.Equal(4, top.Length);
        Result<ShapeWithHistory<Shape>> made = part.Chamfer(top, 1);
        Assert.True(made.IsSuccess);
        Assert.Equal(800 - 4 - 30 + (4.0 / 3), made.Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Empty(made.Diagnostics);
    }

    // A post that widens upwards, standing in a tray lower than it: the tray's rim goes round the post and isn't taken with its edge
    [Fact]
    public void Nor_is_a_rim_round_a_post()
    {
        static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;
        static Shape Spread(Func<double, double, double, Point3D> at, Vector3D along) => Face.FromWire(Wire.Polygon([at(-2, -4, 0.5), at(2, -4, 0.5), at(3, -4, 7), at(-3, -4, 7)], closed: true).Value,
            planarOnly: true).Value.Extrude(along).Value.Shape;
        Shape tray = Box(-8, -8, 0, 8, 8, 4).Cut(Box(-6, -6, 1, 6, 6, 5)).Value.Shape;
        Shape post = Spread(static (across, end, z) => new(across, end, z), new(0, 8, 0)).Intersect(Spread(static (across, end, z) => new(end, across, z), new(8, 0, 0))).Value.Shape;
        Shape part = tray.Fuse(post).Value.Shape;
        Edge edge = part.AllEdges().Single(static e => e.AllVertices() is [var a, var b] && Math.Abs(a.Point.Z - b.Point.Z) > 5.9 && a.Point.X > 0 && a.Point.Y < 0);
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([edge], 1);
        Assert.True(made.IsSuccess);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.ThroughWall);
    }

    // Undercut from its mouth, which starts at the contact: touched along a line, not opened. A V, whose walls can be seen from above
    [Fact]
    public void Nor_is_a_groove_it_comes_up_to()
    {
        Chamfered(Block((4, 4), (3, 2), (7, 2), (6, 4), (6, 5), (4, 5)), 4, 628, opens: false);
        Chamfered(Block((2, 5), (3, 1), (4, 5)), 3.9, 645.548, opens: false, 1e-3);
    }

    // Faces of the part in the chamfer's own plane: the other half, chamfered before; the rest of the edge, cut level with it
    [Theory]
    [InlineData(2, 724)]
    [InlineData(4, 616)]
    public void Nor_is_anything_beside_a_chamfer_it_is_level_with(double length, double volume)
    {
        Shape halves = Solid.Box(new Point3D(0, 0, 0), new Point3D(20, 10, 4)).Value.Shape.Cut(Solid.Box(new Point3D(8, -1, -1), new Point3D(10, 5, 5)).Value.Shape).Value.Shape;
        Edge first = halves.AllEdges().First(static e => e.AllVertices().Length == 2 && e.AllVertices().All(static v => v.Point.Y == 0 && v.Point.Z == 4 && v.Point.X <= 8));
        Chamfered(halves.Chamfer([first], length).Value.Shape, length, volume, opens: false);
    }

    // A T slot's arm opened beside a slot, the edge past the slot chamfered alike before: its chamfer lies in this one's plane (found in review)
    [Theory]
    [InlineData(1.7, 28.9, false)]
    [InlineData(2, 39.96, true)]
    public void A_space_is_opened_beside_a_chamfer_it_is_level_with(double length, double takenAlone, bool opens) =>
        BesideAChamferLevelWithIt(new Point3D(14, -1, 2), new Point3D(15, 11, 5), length, takenAlone, opens);

    // The same, the slot through the bottom: the arm's share of what is taken, 0.04 and 1.44, is taken twice, valid and without an error, and so before 189607
    [Theory(Skip = "a face made in the plane of a face of the part isn't checked for crossings (EdgeCrossings.OnInputPlane): the volume is wrong")]
    [InlineData(2, 39.96)]
    [InlineData(3, 88.56)]
    public void A_space_opened_beside_a_chamfer_level_with_it_is_cut_right(double length, double takenAlone) =>
        BesideAChamferLevelWithIt(new Point3D(14, -1, -1), new Point3D(15, 5, 5), length, takenAlone, opens: true);

    private static void BesideAChamferLevelWithIt(Point3D from, Point3D to, double length, double takenAlone, bool opens)
    {
        Shape part = Block((4.5, 5), (4.5, 3.2), (1, 3.2), (1, 1.5), (6, 1.5), (6, 3.2), (5.5, 3.2), (5.5, 5)).Cut(Solid.Box(from, to).Value.Shape).Value.Shape;
        Edge past = part.AllEdges().First(static e => e.AllVertices().Length == 2 && e.AllVertices().All(static v => v.Point.Y == 0 && v.Point.Z == 4 && v.Point.X >= 15));
        Shape before = part.Chamfer([past], length).Value.Shape;

        // On the whole part it takes 20 of the edge, and here the 14 up to the slot
        Chamfered(before, length, before.IntegrateVolume().Value - takenAlone + (3 * length * length), opens);
    }

    // The same slit, and a chamfer short of its wall or past it
    [Theory]
    [InlineData(2, 745.75, false)]
    [InlineData(3, 695.75, true)]
    public void A_shorter_chamfer_leaves_the_wall(double length, double volume, bool opens) =>
        Chamfered(Block((1.5, 2.5), (3, 4), (4, 5), (7, 5), (7, 2.5)), length, volume, opens);

    // Closed cavities, 2 long: flush with the chamfer, touching the top or the front along a line, and away from it
    [Theory]
    [InlineData("flush", 2.999, 706.05999, false)]
    [InlineData("flush", 3, 706, true)]
    [InlineData("flush", 3.001, 705.943989, true)]
    [InlineData("top", 3, 706, false)]
    [InlineData("top", 3.9, 645.34, true)]
    [InlineData("front", 2, 756, false)]
    [InlineData("front", 3, 706, true)]
    [InlineData("front", 3.9, 646.69, true)]
    [InlineData("front", 4, 639, true)]
    [InlineData("away", 4, 636, false)]
    public void A_closed_cavity_that_is_opened_is_said_to_be(string where, double length, double volume, bool opens) =>
        Chamfered(where switch
        {
            "flush" => Block((.5, 1.5), (2.5, 1.5), (2.5, 3.5)),
            "top" => Block((1.5, 2), (3.5, 2), (3.5, 4)),
            "front" => Block((0, 1), (2, 1), (2, 3)),
            _ => Block((5, 1), (7, 1), (7, 2), (5, 2)),
        }, length, volume, opens);
}
