// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>Lane FRM: the frame near an operation's inputs, by placement (decisions 87701, 87702 and 87705).</summary>
public class LocalFrameTests
{
    private static Shape Box(double side) => Solid.Box(side, side, side).Value.Shape.AsShape();

    private static Shape At(Shape shape, double x) => shape.Moved(Placement.Translation(x, 0.3 * x, -0.2 * x));

    // Just under and over 1,024 times the size of a box of 10, 17.32 from corner to corner
    [Theory]
    [InlineData(0, false)]
    [InlineData(17000, false)]
    [InlineData(18500, true)]
    [InlineData(1e8, true)]
    public void A_shape_placed_further_than_1024_times_its_size_has_one(double far, bool expected) =>
        Assert.Equal(expected, LocalFrame.For([At(Box(10), far)]) is not null);

    [Theory]
    [InlineData(3.7e5)]
    [InlineData(1e8)]
    public void It_moves_by_whole_numbers_of_a_power_of_two(double far)
    {
        LocalFrame frame = LocalFrame.For([At(Box(10), far)])!;
        Vector3D shift = frame.Into.Transform.TranslationPart;
        foreach (double c in new[] { shift.X, shift.Y, shift.Z })
        {
            Assert.Equal(0, c % 32);
        }
        Assert.True((frame.Into * frame.Back).IsIdentity);
    }

    [Fact]
    public void What_is_cut_there_and_moved_back_keeps_the_faces_it_left_alone()
    {
        Shape block = At(Box(10), 1e7);
        Shape tool = At(Box(4).Moved(Placement.Translation(3, 3, 8)), 1e7);
        LocalFrame frame = LocalFrame.For([block, tool])!;
        Shape cut = frame.MovedBack(BooleanOperations.Cut(block.Moved(frame.Into), tool.Moved(frame.Into)).Value.Shape);
        Assert.Equal(5, cut.Faces().Count(f => block.Faces().Any(g => g.IsSame(f))));
        Assert.Equal(1000 - 32, cut.IntegrateVolumeOrThrow(), 1e-6);
    }

    // Decision 87707: what was made there has no placement of the frame's, and is where it was, to the bit of the coordinates
    // near the origin: moved in again, its points, edges, faces and meshes meet as they did
    [Theory]
    [InlineData(1e6)]
    [InlineData(1e9)]
    public void What_was_made_there_has_the_placement_it_would_have_had(double far)
    {
        Shape block = At(Box(10), far), tool = At(Solid.Cylinder(2, 30).Value.Shape.AsShape(), far);
        LocalFrame frame = LocalFrame.For([block, tool])!;
        Shape inside = BooleanOperations.Cut(block.Moved(frame.Into), tool.Moved(frame.Into)).Value.Shape;
        inside = new Kerf.Engine.Meshing.IncrementalMesh(inside, 0.05).Shape();
        Shape cut = frame.MovedBack(inside);

        Assert.True(cut.Placement.IsIdentity);
        Assert.All(cut.AllSolids(), s => Assert.True(((Shape)s).Placement.IsIdentity));
        Assert.True(cut.IsSame(frame.MovedBack(inside)));
        Assert.True(cut.Validate().IsValid);
        // The same data is the same outside, in whatever it is held
        Assert.All(inside.AllEdges(), e => Assert.Contains(cut.AllEdges(), o => o.IsSame(frame.MovedBack(e))));

        LocalFrame again = LocalFrame.For([cut])!;
        Shape home = cut.Moved(again.Into);
        Vector3D apart = again.Into.Transform.TranslationPart - frame.Into.Transform.TranslationPart;
        Assert.Equal(inside.AllVertices().Select(v => v.Point + apart), home.AllVertices().Select(v => v.Point));
        Assert.Equal(inside.IntegrateVolumeOrThrow(), home.IntegrateVolumeOrThrow(), 1e-9);
        foreach (Face face in home.AllFaces())
        {
            Kerf.Engine.Meshing.Triangulation mesh = Kerf.Engine.Topology.Brep.Tool.Triangulation(face, out Placement at)!;
            Assert.True(face.TryGetSurface(out Surface? surface));
            for (int i = 1; i <= mesh.NodeCount; i++)
            {
                Assert.True(surface.Value(mesh.UVNode(i).X, mesh.UVNode(i).Y).DistanceTo(mesh.Node(i).Transformed(at.Transform)) < 1e-7 + 1e-15 * far);
            }
        }
    }

    [Fact]
    public void In_one_there_is_no_other_and_points_are_said_outside_it()
    {
        Shape block = At(Box(10), 1e6);
        LocalFrame frame = LocalFrame.For([block])!;
        var corner = new Point3D(1e6, 3e5, -2e5);
        Point3D inside = frame.Into.Transform * corner;
        Assert.Equal(inside, LocalFrame.InWorld(inside));
        using (frame.Use())
        {
            Assert.Null(LocalFrame.For([block]));
            Assert.Equal(corner, LocalFrame.InWorld(inside));
            Assert.Equal("(1000000, 300000, -200000)", LocalFrame.Said(inside, "G9"));
            Assert.True(LocalFrame.InWorld(block.Placement * Placement.Identity).Transform.TranslationPart.X > 1e6);
        }
        Assert.Equal(inside, LocalFrame.InWorld(inside));
        Assert.NotNull(LocalFrame.For([block]));
    }

    // A frame ended out of turn, and one left on another flow
    [Fact]
    public async Task It_ends_with_its_scope_on_its_own_flow()
    {
        Shape block = At(Box(10), 1e6);
        LocalFrame frame = LocalFrame.For([block])!;
        LocalFrame.Scope outer = frame.Use();
        LocalFrame.Scope inner = frame.Use();
        outer.Dispose();
        Assert.Null(LocalFrame.For([block]));
        inner.Dispose();
        Assert.NotNull(LocalFrame.For([block]));
        await Task.Run(() => Assert.Null(UsedHere(frame, block)));
        Assert.NotNull(LocalFrame.For([block]));

        static LocalFrame? UsedHere(LocalFrame frame, Shape block)
        {
            _ = frame.Use();
            return LocalFrame.For([block]);
        }
    }

    // Decision 87706: two cylinders crossed at a slant are valid, and so is a compound of them wherever it is placed
    [Theory]
    [InlineData(0)]
    [InlineData(1e6)]
    [InlineData(1e7)]
    [InlineData(1e8)]
    public void A_compound_of_shapes_placed_far_off_is_checked_near(double far)
    {
        Shape Cylinder(double r, double h) => Solid.Cylinder(r, h).Value.Shape.AsShape();
        Shape cut = BooleanOperations.Cut(Cylinder(9, 30), Cylinder(5, 60).Moved(Placement.Translation(1, 2, 3) * Placement.Rotation(Angle.FromDegrees(71), Angle.FromDegrees(12), Angle.FromDegrees(5)))).Value.Shape;
        for (int i = 0; i < 24; i++)
        {
            Placement world = Placement.Translation(0.62 * far, -0.48 * far, 0.62 * far) * Placement.Rotation(Angle.FromDegrees(15 * i), Angle.FromDegrees(7 * i), Angle.FromDegrees(53));
            Shape placed = Compound.Create([cut.Moved(world)]).AsShape();
            Assert.True(placed.Validate().IsValid, $"turn {i}");
            Assert.True(placed.Moved(Placement.Translation(far, 0, 0)).Validate().IsValid, $"turn {i}, moved again");
        }
    }

    // What is wrong with it is still found, and named where it is: a box with a face missing, made a solid
    [Fact]
    public void What_is_invalid_far_off_is_named_where_it_is()
    {
        Shape box = Box(10);
        Shape open = Solid.Create([Shell.Create(box.Faces().Take(5))]).AsShape();
        Assert.False(open.Validate().IsValid);
        Shape placed = Compound.Create([At(open, 1e7)]).AsShape();
        var near = open.Validate();
        var far = placed.Validate();
        Assert.Equal(near.Problems.Select(p => p.Code), far.Problems.Select(p => p.Code));
        Shape shell = placed.AllShells()[0];
        Assert.Contains(far.Problems, p => p.Shape.IsSame(shell) || p.Context.IsSame(shell));
    }

    [Fact]
    public void Nothing_and_the_shapeless_have_none()
    {
        Assert.Null(LocalFrame.For([]));
        Assert.Null(LocalFrame.For([default]));
        Assert.ThrowsAny<ArgumentNullException>(() => LocalFrame.For(null!));
    }
}
