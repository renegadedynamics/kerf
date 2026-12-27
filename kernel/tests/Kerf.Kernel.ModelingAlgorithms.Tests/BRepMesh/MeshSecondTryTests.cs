// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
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
    [InlineData(10, 9.899999, 0, 0.3, 0.05, false)]
    [InlineData(10, 9.899999, 0, 0.3, 0.05, true)]
    [InlineData(10, 9.899999, 0, 0.5, 0.05, false)]
    [InlineData(9.99999, 9.89999, 0.00001, 0.3, 0.05, false)]
    [InlineData(9.99999, 9.89999, 0.00001, 0.5, 0.05, false)]
    public void A_ring_of_no_width_at_a_place_or_two_is_given_up_before_it_is_meshed(double wide, double narrow, double off, double angle, double deflection, bool parallel)
    {
        MeshContext context = Meshed(Post(wide, narrow, off: off), parallel, angle, deflection);
        var (first, second, taken) = Models(context);
        Assert.False(taken);
        for (int i = 0; i < second.FacesNb(); i++)
        {
            // (one with 9.899999 is left empty, not open)
            Assert.True(second.GetFace(i).CrossedStill ? first.GetFace(i).Crossed : !first.GetFace(i).Open);
            Assert.Null(second.GetFace(i).MadeTriangulation);
        }

        Assert.Contains(Enumerable.Range(0, second.FacesNb()), i => second.GetFace(i).CrossedStill);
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
        MeshWork took = Meshed(post, !parallel, 0.2, 0.2).SecondWork!;
        Assert.InRange(took.Mended, 1, took.Done - 1);
        foreach ((long all, long vain) in new[] { (took.Mended - 1, took.Vain), (took.Mended, took.Vain - 1), (took.Mended, took.Vain) })
        {
            MeshContext context = Meshed(post, parallel, 0.2, 0.2, (all, vain, took.Done - took.Mended));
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
    // link, so it is meshed, and much of the work goes in walks and cuts that come to nothing. They are what ends it
    [Fact]
    public void Walks_and_cuts_that_come_to_nothing_are_counted_and_end_the_attempt()
    {
        Shape post = Post(9.995, 9.895, off: 0.005);
        MeshWork took = Meshed(post, false, 0.5, 0.05).SecondWork!;
        Assert.False(took.IsOver);
        MeshContext context = Meshed(post, false, 0.5, 0.05, (MeshWork.Floor, took.Vain - 1, MeshWork.BesideFloor));
        var (first, second, taken) = Models(context);
        Assert.False(taken);
        Assert.Contains(Enumerable.Range(0, first.FacesNb()), i => first.GetFace(i).Open && !second.GetFace(i).CrossedStill);
        Assert.True(context.SecondWork!.IsOver);
        // The search for crossings alone can't have taken so much
        long search = Enumerable.Range(0, second.FacesNb()).Sum(i =>
        {
            var checker = new FaceChecker(second.GetFace(i), context.GetParameters(), strict: true, touching: true);
            checker.Perform();
            return checker.Steps;
        });
        Assert.InRange(CrossedOutlines.Rounds * search, 1, took.Vain);
        for (int i = 0; i < first.FacesNb(); i++)
        {
            Assert.True(first.GetFace(i).Meshed);
        }
    }

    // A round post on a round foot, touching its outline from inside at one place (issue 251)
    private static Shape Standing(double foot, double post)
    {
        return Cylinder(0, -5, foot).Fuse(Cylinder(foot - post, 0, post)).Value.Shape;

        static Shape Cylinder(double x, double z, double radius) =>
            new ApiMakeCylinder(new Frame3D(new Point3D(x, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), radius, 5).Shape();
    }

    // Beside the place the second point of the post's circle is on the middle of the foot's first chord. No chords cross, so the first
    // look found nothing, and halving both would leave the same figure at half the size (decision 84451)
    [Theory]
    [InlineData(0.1, false)]
    [InlineData(0.1, true)]
    [InlineData(0.3, false)]
    [InlineData(0.3, true)]
    public void Of_a_node_and_the_chord_it_lies_on_only_the_chord_is_halved(double angle, bool parallel)
    {
        MeshContext context = Meshed(Standing(10, 5), parallel, angle, 0.2);
        var (first, second, taken) = Models(context);
        Assert.True(taken);
        int ring = Assert.Single(Enumerable.Range(0, first.FacesNb()), i => first.GetFace(i).Open);
        Assert.False(first.GetFace(ring).Crossed);
        Assert.False(second.GetFace(ring).Open || second.GetFace(ring).IsSet(StatusModel.Failure));
        int[] was = Points(first.GetFace(ring)), now = Points(second.GetFace(ring));
        Assert.Equal(was.Length, now.Length);
        Assert.Single(was.Zip(now), n => n.First != n.Second);
        Assert.InRange(now.Sum() - was.Sum(), 1, 4);

        static int[] Points(FaceModel face) =>
            [.. Enumerable.Range(0, face.WiresNb()).SelectMany(w => Enumerable.Range(0, face.GetWire(w).EdgesNb()).Select(e => face.GetWire(w).GetEdge(e).GetCurve().ParametersNb()))];
    }

    [Fact]
    public void A_shape_whose_faces_all_come_out_whole_is_meshed_once()
    {
        foreach (Shape shape in new[] { Standing(10, 5), Standing(25, 6), new ApiMakeCylinder(5, 10).Shape() })
        {
            MeshContext context = Meshed(shape, false, 0.3, 0.05);
            Assert.NotNull(context.FirstModel);
            Assert.Null(context.SecondModel);
            Assert.Null(context.SecondWork);
        }
    }

    [Fact]
    public void The_look_for_nodes_on_chords_is_counted()
    {
        MeshContext context = Meshed(Standing(10, 5), false, 0.1, 0.2);
        ModelModel first = Models(context).First;
        FaceModel ring = Enumerable.Range(0, first.FacesNb()).Select(first.GetFace).Single(f => f.Open);
        var checker = new FaceChecker(ring, context.GetParameters(), strict: true, touching: true);
        Assert.False(checker.Perform());
        // Once in the first model, and in the second once with no touches asked for and once with them, before anything is divided
        Assert.InRange(context.SecondWork!.Vain, (2 * checker.Steps) + 1, MeshWork.VainFloor / 10);
    }

    // Where no chords cross every face is meshed before the look for nodes on chords. Twice what the first mesh took is known then,
    // and allowed the faces beside at once, so the attempt isn't made again for it
    [Theory]
    [InlineData(0.05)]
    [InlineData(0.1)]
    [InlineData(0.3)]
    public void Beside_a_node_on_a_chord_twice_the_work_of_the_first_mesh_is_allowed_at_once(double angle)
    {
        // Of the part only the open face and the foot's side, which has the divided edge: with the others the first mesh's own work is
        // enough for all of it
        ModelModel all = Meshed(Standing(10, 5), false, angle, 0.2).FirstModel!;
        FaceModel[] faces = [.. Enumerable.Range(0, all.FacesNb()).Select(all.GetFace)];
        FaceModel ring = Assert.Single(faces, f => f.Open);
        FaceModel side = Assert.Single(faces, f => f != ring && f.GetSurface().GetType() == SurfaceKind.Cylinder && f.GetSurface().Cylinder().Radius > 9);
        Shape two = Builder.MakeCompound(ring.GetFace(), side.GetFace());

        MeshWork whole = Meshed(two, false, angle, 0.2).SecondWork!;
        MeshContext context = Meshed(two, false, angle, 0.2, (whole.Mended, MeshWork.VainFloor, 0));
        Assert.True(Models(context).Taken);
        Assert.Equal((whole.Mended, whole.Done), (context.SecondWork!.Mended, context.SecondWork.Done));
    }

    // The faces beside the mended ones have an allowance of their own, and where they pass it, twice what the first mesh took for
    // them: then the attempt is made again, with both counted, and comes out as it would have at once
    [Theory]
    [InlineData(0.25, false)]
    [InlineData(0.25, true)]
    [InlineData(0.5, false)]
    public void Faces_beside_that_pass_their_allowance_are_tried_again_with_twice_what_they_took_first(double angle, bool parallel)
    {
        Shape post = Post(9.99975, 9.9);
        MeshContext whole = Meshed(post, parallel, angle, 0.2);
        long mended = whole.SecondWork!.Mended, beside = whole.SecondWork.Done - mended;
        MeshContext context = Meshed(post, parallel, angle, 0.2, (mended, MeshWork.VainFloor, beside - 1));
        var (_, second, taken) = Models(context);
        Assert.True(taken);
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

    // Shares are each a part of the limits, given once more, and one that passes its own doesn't end the attempt
    [Fact]
    public void A_face_that_passes_its_share_leaves_the_others_theirs()
    {
        var work = new MeshWork(1000, 100);
        Assert.Throws<MeshAttemptOverException>(() => work.Count(1200, 0));
        Assert.False(work.IsOnlyShareOver);
        MeshWork[] shares = work.Share(2);
        Assert.Equal((1000, 0, false), (work.Done, work.Vain, work.IsOver));
        shares[0].Count(500, 50);
        Assert.False(shares[0].IsOver);
        Assert.Throws<MeshAttemptOverException>(() => shares[0].Count(1, 1));
        Assert.True(shares[0].IsOnlyShareOver);
        Assert.False(work.IsOver);
        shares[1].Count(499, 49);
        Assert.Equal((2000, 100, false), (work.Done, work.Vain, work.IsOver));
        Assert.Throws<MeshAttemptOverException>(() => shares[1].Count(1, 0));
        Assert.True(work.IsOver);
        Assert.False(shares[1].IsOnlyShareOver);
    }

    [Fact]
    public void A_face_given_up_keeps_its_first_mesh_and_the_others_are_mended()
    {
        // Two posts apart, one with a ring whose outlines halving parts, and one with one it doesn't
        MeshContext context = Meshed(Post(9.99975, 9.9).Fuse(Post(9.99999, 9.89999, at: 40, off: 0.00001)).Value.Shape, false, 0.3, 0.05);
        var (first, second, taken) = Models(context);
        Assert.True(taken);
        FaceModel[][] open = [.. Enumerable.Range(0, first.FacesNb()).Where(i => first.GetFace(i).Open).Select(i => new[] { first.GetFace(i), second.GetFace(i) })];
        FaceModel[][] left = [.. open.Where(f => f[1].Open)], mended = [.. open.Where(f => !f[1].Open)];
        Assert.NotEmpty(left);
        Assert.NotEmpty(mended);
        Assert.All(left, f => Assert.Equal(CrossedOutlines.Links(f[0]), CrossedOutlines.Links(f[1])));
        Assert.All(mended, f => Assert.InRange(CrossedOutlines.Links(f[1]), CrossedOutlines.Links(f[0]) + 1, 5000));
    }
}
