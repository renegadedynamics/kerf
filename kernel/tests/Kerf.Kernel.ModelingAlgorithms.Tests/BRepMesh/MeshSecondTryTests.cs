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
/// The second attempt at a shape with a face whose outline's chords cross is bounded by one count of all its work (decision 84406).
/// A cap smaller than its post in one axis only leaves a ring of no width at two places, whose outline crosses however it is
/// divided: the triangulator's walks round it took up to 88 s, and the face was left open all the same.
/// </summary>
public class MeshSecondTryTests
{
    private static Shape Oval(double wide, double narrow, double z, double x = 0, double y = 0) =>
        new MakeWire(new MakeEdge(new Ellipse3D(new Frame3D(new Point3D(x, y, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), wide, narrow)).Edge()).Wire();

    private static Shape Post(double wide, double narrow, double at = 0, double off = 0)
    {
        Shape post = Sweeps.Loft([Oval(11, 10.9, 0, at), Oval(10, 9.9, 20, at)], new LoftOptions { MakeSolid = true }).Value.Shape;
        Shape cap = Sweeps.Loft([Oval(wide, narrow, 20, at, off), Oval(wide, narrow, 26, at, off)], new LoftOptions { MakeSolid = true, Ruled = true }).Value.Shape;
        return post.Fuse(cap).Value.Shape;
    }

    private static MeshContext Meshed(Shape shape, bool parallel, double angle, double deflection, (long All, long Vain, long Beside)? floors = null)
    {
        var context = new MeshContext { WorkFloors = floors ?? (MeshWork.Floor, MeshWork.VainFloor, MeshWork.BesideFloor) };
        var mesher = new IncrementalMesh();
        mesher.SetShape(shape);
        mesher.ChangeParameters() = new ToolParameters { Deflection = deflection, Angle = angle, InParallel = parallel, Budget = new MeshBudget(10_000_000) };
        mesher.Perform(context);
        return context;
    }

    private static (ModelModel First, ModelModel Second, bool Taken) Models(MeshContext context)
    {
        ModelModel second = Assert.IsAssignableFrom<ModelModel>(context.SecondModel), first = Assert.IsAssignableFrom<ModelModel>(context.FirstModel);
        for (int i = 0; i < second.FacesNb(); i++)
        {
            if (first.GetFace(i).Open)
            {
                Assert.InRange(CrossedOutlines.Links(second.GetFace(i)), 1, Math.Max(CrossedOutlines.SmallOutline, CrossedOutlines.MostGrowth * CrossedOutlines.Links(first.GetFace(i))));
            }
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
        MeshContext context = Meshed(Post(wide, narrow), parallel, angle, deflection);
        var (first, second, taken) = Models(context);
        Assert.False(taken);
        for (int i = 0; i < second.FacesNb(); i++)
        {
            Assert.Equal(first.GetFace(i).Open, second.GetFace(i).CrossedStill);
            Assert.Null(second.GetFace(i).MadeTriangulation);
        }

        // All of it was the search for crossings and the points put on for them, and a small part of what is allowed
        Assert.Equal(context.SecondWork!.Vain, context.SecondWork.Done);
        Assert.InRange(context.SecondWork.Done, 1, MeshWork.VainFloor / 2);
    }

    [Theory]
    [InlineData(0.25, false)]
    [InlineData(0.5, false)]
    [InlineData(0.5, true)]
    public void A_ring_whose_outlines_are_parted_is_meshed_whole_with_next_to_no_work_in_vain(double angle, bool parallel)
    {
        MeshContext context = Meshed(Post(9.99975, 9.9), parallel, angle, 0.2);
        var (_, second, taken) = Models(context);
        Assert.True(taken);
        for (int i = 0; i < second.FacesNb(); i++)
        {
            FaceModel face = second.GetFace(i);
            Assert.False(face.Open || face.IsSet(StatusModel.Failure) || face.CrossedStill);
        }

        Assert.InRange(context.SecondWork!.Vain, 1, MeshWork.VainFloor / 3);
    }

    // The limits are of counts, so the machine's speed and the threads don't come into it: with one step fewer allowed than the
    // attempt takes it is ended, whichever thread takes the last, and the first mesh stands, every face of it
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void An_attempt_is_ended_by_the_first_step_too_many_and_the_first_mesh_stands(bool parallel)
    {
        Shape post = Post(9.99975, 9.9);
        MeshWork took = Meshed(post, !parallel, 0.5, 0.2).SecondWork!;
        Assert.InRange(took.Mended, 1, took.Done - 1);
        foreach ((long all, long vain) in new[] { (took.Mended - 1, took.Vain), (took.Mended, took.Vain - 1), (took.Mended, took.Vain) })
        {
            MeshContext context = Meshed(post, parallel, 0.5, 0.2, (all, vain, took.Done - took.Mended));
            var (first, _, taken) = Models(context);
            Assert.Equal((all, vain) == (took.Mended, took.Vain), taken);
            Assert.NotEqual(taken, context.SecondWork!.IsOver);
            if (taken)
            {
                Assert.Equal((took.Done, took.Vain), (context.SecondWork.Done, context.SecondWork.Vain));
                continue;
            }

            for (int i = 0; i < first.FacesNb(); i++)
            {
                Assert.True(first.GetFace(i).Meshed);
            }
        }
    }

    // A cap that touches the post's edge at one place. Its outline is small and soon free of crossings, but for a node all but on a
    // link, so it is meshed, and most of the work goes in walks and cuts that come to nothing. They are what ends it
    [Fact]
    public void Walks_and_cuts_that_come_to_nothing_are_counted_and_end_the_attempt()
    {
        MeshContext context = Meshed(Post(9.995, 9.895, off: 0.005), false, 0.5, 0.05);
        var (first, second, taken) = Models(context);
        Assert.False(taken);
        Assert.Contains(Enumerable.Range(0, first.FacesNb()), i => first.GetFace(i).Open && !second.GetFace(i).CrossedStill);
        // (steps are handed on some 65,000 at a time, and one step counts its whole polygon)
        Assert.InRange(context.SecondWork!.Vain, MeshWork.VainFloor, MeshWork.VainFloor + (1 << 18));
        Assert.True(context.SecondWork.IsOver);
        for (int i = 0; i < first.FacesNb(); i++)
        {
            Assert.True(first.GetFace(i).Meshed);
        }
    }

    // The faces beside the mended ones have an allowance of their own, and where they pass it, twice what the first mesh took for
    // them: then the attempt is made again, with both counted, and comes out as it would have at once. With the larger angle the
    // first mesh is so coarse that twice its work isn't enough
    [Theory]
    [InlineData(0.25, false, true)]
    [InlineData(0.25, true, true)]
    [InlineData(0.5, false, false)]
    public void Faces_beside_that_pass_their_allowance_are_tried_again_with_twice_what_they_took_first(double angle, bool parallel, bool isEnough)
    {
        Shape post = Post(9.99975, 9.9);
        MeshContext whole = Meshed(post, parallel, angle, 0.2);
        long mended = whole.SecondWork!.Mended, beside = whole.SecondWork.Done - mended;
        MeshContext context = Meshed(post, parallel, angle, 0.2, (mended, MeshWork.VainFloor, beside - 1));
        var (first, second, taken) = Models(context);
        Assert.Equal(isEnough, taken);
        if (!taken)
        {
            Assert.All(Enumerable.Range(0, first.FacesNb()), i => Assert.True(first.GetFace(i).Meshed));
            return;
        }

        // (a face with no new points now takes the first mesh's triangles, as those are made)
        Assert.InRange(context.SecondWork!.Done, (2 * mended) + beside, 2 * (mended + beside));
        for (int i = 0; i < second.FacesNb(); i++)
        {
            Assert.Equal(whole.SecondModel!.GetFace(i).Open, second.GetFace(i).Open);
        }
    }

    [Fact]
    public void An_attempt_made_again_goes_on_with_its_count_and_only_for_a_larger_allowance()
    {
        var work = new MeshWork(1000, 100);
        Assert.True(work.IsMending);
        work.Count(900, 100);
        work.GoBeside(500);
        Assert.False(work.IsMending);
        work.Count(500, 500);
        Assert.Throws<MeshAttemptOverException>(() => work.Count(50, 0));
        Assert.False(work.Again(500));
        Assert.True(work.Again(501));
        Assert.Equal((1400, 0, false, true), (work.Done, work.Vain, work.IsOver, work.IsMending));
        work.Count(900, 100);
        work.GoBeside(501);
        work.Count(501, 0);
        Assert.Throws<MeshAttemptOverException>(() => work.Count(1, 0));

        // What the mending leaves goes to the faces beside, where it is more
        var other = new MeshWork(1000, 100);
        other.Count(100, 0);
        other.GoBeside(500);
        other.Count(900, 0);
        Assert.False(other.Again(900));
        Assert.Throws<MeshAttemptOverException>(() => other.Count(1, 0));
    }

    [Fact]
    public void A_face_given_up_keeps_its_first_mesh_and_the_others_are_mended()
    {
        // Two posts apart, one with a ring whose outlines halving parts, and one with one it doesn't
        MeshContext context = Meshed(Post(9.99975, 9.9).Fuse(Post(9.9999, 9.9, at: 40)).Value.Shape, false, 0.25, 0.2);
        var (first, second, taken) = Models(context);
        Assert.True(taken);
        FaceModel[][] open = [.. Enumerable.Range(0, first.FacesNb()).Where(i => first.GetFace(i).Open).Select(i => new[] { first.GetFace(i), second.GetFace(i) })];
        FaceModel[][] left = [.. open.Where(f => f[1].Open)], mended = [.. open.Where(f => !f[1].Open)];
        Assert.NotEmpty(left);
        Assert.NotEmpty(mended);
        Assert.All(left, f => Assert.Equal(CrossedOutlines.Links(f[0]), CrossedOutlines.Links(f[1])));
        Assert.All(mended, f => Assert.InRange(CrossedOutlines.Links(f[1]), 2 * CrossedOutlines.Links(f[0]), 5000));
    }
}
