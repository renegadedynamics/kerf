// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using Side = Kerf.Kernel.ModelingAlgorithms.Tests.FaceBoundaryBoxTests.Side;
using static Kerf.Kernel.ModelingAlgorithms.Tests.MissingPcurveBoxTests;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 7803: whether a face has an edge it can't read (<c>BrepTools.HasUnreadEdge</c>, decision 2748) is kept with a frozen
/// face, at its placement and orientation: the kept answer is the one worked out afresh, on one thread or several; nothing is
/// kept inside a working overlay or for a face that isn't frozen; another placement or orientation has its own.
/// </summary>
public class UnreadEdgesKeptTests
{
    // Damaged faces (an edge with no pcurve) and their valid twins, on every kind of surface the boxes' tests build
    private static List<(Face Face, bool Unread)> Faces()
    {
        var faces = new List<(Face, bool)>();
        foreach (Kind kind in Enum.GetValues<Kind>())
        {
            Surface surface = Make(kind);
            var r = Rectangle(kind);
            faces.Add((ArchedFace(surface, r, Side.UHigh, 0.3, damaged: true), true));
            faces.Add((ArchedFace(surface, r, Side.UHigh, 0.3, damaged: false), false));
            faces.Add((ArchedFace(surface, r, Side.VLow, 0.3, damaged: true, none: true), true));
        }
        return faces;
    }

    // Worked out afresh: inside an overlay nothing is kept or read
    private static bool Afresh(in Face face)
    {
        using (WorkingOverlay.Begin(face))
        {
            return BrepTools.HasUnreadEdge(face);
        }
    }

    [Fact]
    public void A_kept_answer_is_the_one_worked_out_afresh()
    {
        var faces = Faces();
        BrepTools.UnreadEdges.s_worked = 0;
        foreach (var (face, unread) in faces)
        {
            Assert.Equal(unread, Afresh(face));
            Assert.Equal(unread, BrepTools.HasUnreadEdge(face));
            Assert.Equal(unread, BrepTools.HasUnreadEdge(face));
        }
        // Once in the overlay and once kept, for each face
        Assert.Equal(2 * faces.Count, BrepTools.UnreadEdges.s_worked);
    }

    [Fact]
    public void Threads_asking_shared_faces_get_the_answers_worked_out_afresh()
    {
        var faces = Faces();
        bool[] expected = [.. faces.Select(f => Afresh(f.Face))];
        var got = new bool[faces.Count * 32];
        Parallel.For(0, got.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i => got[i] = BrepTools.HasUnreadEdge(faces[i % faces.Count].Face));
        for (int i = 0; i < got.Length; i++)
        {
            Assert.Equal(expected[i % faces.Count], got[i]);
        }
    }

    [Fact]
    public void An_unfrozen_face_is_worked_out_each_time_and_another_placement_or_orientation_has_its_own()
    {
        var (face, unread) = Faces()[0];
        Assert.True(unread);
        Assert.True(BrepTools.HasUnreadEdge(face));

        // The same TShape moved, and reversed: each worked out once at its own placement and orientation, then kept
        var moved = ShapeCasts.Face(((Shape)face).Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(10, 0, 0)))));
        var reversed = ShapeCasts.Face(((Shape)face).Reversed());
        foreach (Face other in new[] { moved, reversed })
        {
            BrepTools.UnreadEdges.s_worked = 0;
            Assert.True(BrepTools.HasUnreadEdge(other));
            Assert.True(BrepTools.HasUnreadEdge(other));
            Assert.Equal(1, BrepTools.UnreadEdges.s_worked);
        }

        // A face not frozen: worked out every time, as it may change
        Surface surface = Make(Kind.Sphere);
        Face loose = ArchedFace(surface, Rectangle(Kind.Sphere), Side.UHigh, 0.3, damaged: true);
        Face copy = ShapeCasts.Face(((Shape)loose).EmptyCopied());
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        for (var wires = new Kerf.Engine.Topology.Explorer(loose, ShapeKind.Wire); wires.More(); wires.Next())
        {
            builder.Add(copy, wires.Current());
        }
        Assert.False(copy.TShape()!.IsFrozen);
        BrepTools.UnreadEdges.s_worked = 0;
        Assert.True(BrepTools.HasUnreadEdge(copy));
        Assert.True(BrepTools.HasUnreadEdge(copy));
        Assert.Equal(2, BrepTools.UnreadEdges.s_worked);
    }
}
