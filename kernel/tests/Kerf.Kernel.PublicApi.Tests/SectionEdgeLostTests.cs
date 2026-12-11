// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The check that a Boolean of solids kept each edge where an object's face crosses a tool's (decision 89101, placeholder),
/// at the edges of what it looks at: crossings near its least angle, edges near its least length, crossings along edges the
/// inputs have, sheets, solids that touch, a tool holding the object, and inputs of more than one solid. Each is right and
/// none may fire. The rim cases it is for are Kerf.Modeling's RimSeamTests, as Kerf.Modeling makes their shells.
/// </summary>
public class SectionEdgeLostTests
{
    private static Shape Box(double x, double y, double z, double atX = 0, double atY = 0, double atZ = 0) =>
        Solid.Box(x, y, z).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(atX, atY, atZ))));

    private static Shape A => Box(10, 10, 10);

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    // Made, with no word of a lost edge
    private static Shape Made(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.SectionEdgeLost);
        return made.Value.Shape;
    }

    // The three Booleans of the inputs, each made without a lost edge, their volumes agreeing: the cut and the common make
    // up the object, and the fuse is both less their common
    private static (double Cut, double Common, double Fuse) AllThree(IReadOnlyList<Shape> objects, IReadOnlyList<Shape> tools)
    {
        double cut = Volume(Made(BooleanOperations.Cut(objects, tools)));
        double common = Volume(Made(BooleanOperations.Intersect(objects, tools)));
        double fuse = Volume(Made(BooleanOperations.Fuse(objects, tools)));
        double objectVolume = Volume(Kerf.Topology.Compound.Create(objects)), toolVolume = objects.Count == 1 && tools.Count == 1 ? Volume(tools[0]) : double.NaN;
        Assert.Equal(objectVolume, cut + common, 1e-6 * objectVolume);
        if (!double.IsNaN(toolVolume))
        {
            Assert.Equal(objectVolume + toolVolume - common, fuse, 1e-6 * (objectVolume + toolVolume));
        }
        return (cut, common, fuse);
    }

    // A box 30 x 50 x 30 whose bottom, tilted by the angle whose sine is given about the line y = 5, z = 10 along X, crosses
    // the top of A along that line, in the middle of both faces
    private static Shape TiltedOver(double sine)
    {
        Shape box = Box(30, 50, 30, -10, -20, 10);
        var turn = new Transform3D().WithRotation(new Axis3D(new Point3D(0, 5, 10), Direction3D.UnitX), Angle.FromRadians(Math.Asin(sine)));
        return box.Moved(new Placement(turn));
    }

    [Theory]
    [InlineData(0.008)]
    [InlineData(0.0099)]
    [InlineData(0.0101)]
    [InlineData(0.012)]
    [InlineData(0.05)]
    public void Faces_crossing_near_the_least_angle_looked_at_are_right_and_kept(double sine)
    {
        var (_, common, _) = AllThree([A], [TiltedOver(sine)]);
        // The wedge of A above the tilted bottom on one side of the line: 10 long, 5 wide, 5 tan deep at its edge
        double tan = sine / Math.Sqrt(1 - sine * sine);
        Assert.Equal(125 * tan, common, 1e-6 * 125 * tan + 1e-9);
    }

    // A tool overlapping A's corner by d each way, from z = 2 to 8: its bottom and top cross A's side faces in edges d long
    [Theory]
    [InlineData(0.8e-6)]
    [InlineData(1.2e-6)]
    [InlineData(1e-5)]
    public void Edges_near_the_least_length_looked_at_are_right_and_kept(double d)
    {
        var (_, common, _) = AllThree([A], [Box(10, 10, 6, 10 - d, 10 - d, 2)]);
        Assert.Equal(6 * d * d, common, 1e-3);
    }

    // A tool whose face passes through A's top edge at 45 degrees, its other faces crossing A: crossings along an edge A has
    [Fact]
    public void A_crossing_along_an_edge_the_object_has_is_right_and_kept()
    {
        // The frame's Z leans towards A, from a point on its edge y = z = 10; its Y runs along the face across the edge
        var lean = new Direction3D(0, -1, -1);
        var across = new Direction3D(0, -1, 1);
        var frame = new Frame3D(new Point3D(-5, 10, 10) - 3 * new Vector3D(across), lean, Direction3D.UnitX);
        Shape tool = Primitives.Box(20, 6, 6, frame).Value.Shape;
        AllThree([A], [tool]);
    }

    // A tool turned 45 degrees about Z, touching A along its vertical edge x = y = 10 alone
    [Fact]
    public void Solids_touching_along_an_edge_are_right_and_kept()
    {
        var frame = new Frame3D(new Point3D(10, 10, -5), Direction3D.UnitZ, new Direction3D(1, 1, 0));
        Shape tool = Primitives.Box(10, 10, 20, frame).Value.Shape;
        var (cut, common, _) = AllThree([A], [tool]);
        Assert.Equal(1000, cut, 1e-6);
        Assert.Equal(0, common, 1e-6);
    }

    [Fact]
    public void A_fuse_of_solids_touching_on_a_face_is_right_and_kept()
    {
        Assert.Equal(2000, Volume(Made(BooleanOperations.Fuse([A], [Box(10, 10, 10, 10)]))), 1e-6);
        // and touching on part of a face, crossing nothing
        Assert.Equal(2000, Volume(Made(BooleanOperations.Fuse([A], [Box(10, 10, 10, 10, 5, 5)]))), 1e-6);
    }

    [Fact]
    public void A_common_with_a_tool_that_holds_the_object_is_right_and_kept()
    {
        Assert.Equal(1000, Volume(Made(BooleanOperations.Intersect([A], [Box(20, 20, 20, -5, -5, -5)]))), 1e-6);
        // sharing three of its faces
        Assert.Equal(1000, Volume(Made(BooleanOperations.Intersect([A], [Box(20, 20, 20)]))), 1e-6);
    }

    // A sheet and a compound of sheets cut A: not solids, so their crossings aren't looked at
    [Fact]
    public void Sheets_are_not_looked_at()
    {
        var square = Wire.Polygon([new Point3D(-5, -5, 5), new Point3D(15, -5, 5), new Point3D(15, 15, 6), new Point3D(-5, 15, 6)], closed: true).Value;
        Shape sheet = Face.FromWire(square).Value;
        foreach (var made in new[] { BooleanOperations.Cut([A], [sheet]), BooleanOperations.Fuse([A], [sheet]), BooleanOperations.Intersect([A], [sheet]) })
        {
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.SectionEdgeLost);
        }
        Shape twoSheets = Kerf.Topology.Compound.Create([sheet, sheet.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, 2))))]);
        Assert.DoesNotContain(BooleanOperations.Cut([A], [twoSheets]).Diagnostics, d => d.Code == BooleanDiagnostics.SectionEdgeLost);
    }

    // Two tools that overlap: A's crossing with the first's face at x = 5 lies inside the second, so the result rightly has no
    // edge there, and the crossing is classified against the second rather than taken as lost
    [Fact]
    public void A_crossing_inside_another_tool_is_not_taken_as_lost()
    {
        Shape[] tools = [Box(10, 10, 10, 5), Box(10, 10, 10, 3)];
        Assert.Equal(300, Volume(Made(BooleanOperations.Cut([A], tools))), 1e-6);
        Assert.Equal(700, Volume(Made(BooleanOperations.Intersect([A], tools))), 1e-6);
        Assert.Equal(1500, Volume(Made(BooleanOperations.Fuse([A], tools))), 1e-6);
        // and the same with two objects
        Made(BooleanOperations.Cut([Box(10, 10, 10, 5), Box(10, 10, 10, 3)], [A]));
        Made(BooleanOperations.Intersect([Box(10, 10, 10, 5), Box(10, 10, 10, 3)], [A]));
    }
}
