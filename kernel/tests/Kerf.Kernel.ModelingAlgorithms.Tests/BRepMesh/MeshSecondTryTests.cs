// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The second attempt at a shape with a face whose outline's chords cross is bounded by a count of its work (decision 84406).
/// A cap smaller than its post in one axis only leaves a ring of no width at two places, whose outline crosses however it is
/// divided: the triangulator's walks round it took up to 88 s, and the face was left open all the same.
/// </summary>
public class MeshSecondTryTests
{
    private static Shape Oval(double wide, double narrow, double z) =>
        new MakeWire(new MakeEdge(new Ellipse3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), wide, narrow)).Edge()).Wire();

    private static Shape Post(double wide, double narrow)
    {
        Shape post = Sweeps.Loft([Oval(11, 10.9, 0), Oval(10, 9.9, 20)], new LoftOptions { MakeSolid = true }).Value.Shape;
        Shape cap = Sweeps.Loft([Oval(wide, narrow, 20), Oval(wide, narrow, 26)], new LoftOptions { MakeSolid = true, Ruled = true }).Value.Shape;
        return post.Fuse(cap).Value.Shape;
    }

    private static MeshContext Meshed(Shape shape, bool parallel, double angle, double deflection)
    {
        var context = new MeshContext();
        var mesher = new IncrementalMesh();
        mesher.SetShape(shape);
        mesher.ChangeParameters() = new ToolParameters { Deflection = deflection, Angle = angle, InParallel = parallel, Budget = new MeshBudget(10_000_000) };
        mesher.Perform(context);
        return context;
    }

    // Whatever the step, the outlines of a second attempt grow no more than their bound, and no face's walks take more steps
    // than theirs: counts, so the machine's speed doesn't come into it
    private static (ModelModel First, ModelModel Second, bool Taken) AssertBounded(double wide, double narrow, bool parallel, double angle, double deflection)
    {
        MeshContext context = Meshed(Post(wide, narrow), parallel, angle, deflection);
        ModelModel second = Assert.IsAssignableFrom<ModelModel>(context.SecondModel), first = Assert.IsAssignableFrom<ModelModel>(context.FirstModel);
        for (int i = 0; i < second.FacesNb(); i++)
        {
            FaceModel face = second.GetFace(i);
            long before = CrossedOutlines.Links(first.GetFace(i)), links = CrossedOutlines.Links(face);
            if (first.GetFace(i).Open)
            {
                Assert.InRange(links, 1, CrossedOutlines.MostGrowth * before);
            }

            // (the count is looked at every 64 steps, each of a polygon no longer than the outline and its links inside)
            Assert.InRange(face.Walks.Steps, 0, Delaun.WalkLimit(links) + 64 * 4 * links);
        }

        return (first, second, ReferenceEquals(second, context.GetModel()));
    }

    [Theory]
    [InlineData(9.99975, 9.9, 0.1, 0.2, false)]
    [InlineData(9.99975, 9.9, 0.1, 0.2, true)]
    [InlineData(9.99975, 9.9, 0.3, 0.2, false)]
    [InlineData(10, 9.89975, 0.3, 0.05, false)]
    [InlineData(10, 9.8999, 0.3, 0.05, false)]
    [InlineData(10, 9.89999, 0.3, 0.05, false)]
    [InlineData(10, 9.899999, 0.3, 0.05, false)]
    public void A_ring_of_no_width_at_two_places_is_given_up_before_it_is_meshed(double wide, double narrow, double angle, double deflection, bool parallel)
    {
        var (first, second, taken) = AssertBounded(wide, narrow, parallel, angle, deflection);
        Assert.False(taken);
        for (int i = 0; i < second.FacesNb(); i++)
        {
            Assert.Equal(first.GetFace(i).Open, second.GetFace(i).CrossedStill);
            Assert.Equal(0, second.GetFace(i).Walks.Steps);
            Assert.Null(second.GetFace(i).MadeTriangulation);
        }
    }

    [Theory]
    [InlineData(0.25)]
    [InlineData(0.5)]
    public void A_ring_whose_outlines_are_parted_is_meshed_whole_in_about_as_many_steps_as_it_has_links(double angle)
    {
        var (_, second, taken) = AssertBounded(9.99975, 9.9, false, angle, 0.2);
        Assert.True(taken);
        for (int i = 0; i < second.FacesNb(); i++)
        {
            FaceModel face = second.GetFace(i);
            Assert.False(face.Open || face.IsSet(StatusModel.Failure) || face.CrossedStill);
            Assert.InRange(face.Walks.Steps, 0, 8 * CrossedOutlines.Links(face));
        }
    }
}
