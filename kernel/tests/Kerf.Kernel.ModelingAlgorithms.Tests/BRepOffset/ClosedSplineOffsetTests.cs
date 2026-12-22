// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Measurement;
using Kerf.Engine.Offsets;
using Kerf.Engine.Offsets.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.JoinKind;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A solid whose side is one closed rational B-spline face with a seam, its surface's end rows' poles the same but their
/// weights in another ratio (a loft joined round its loop, Kerf.Modeling's lane LOC), so the surface doesn't read closed
/// though the face closes across its seam (decision 95501), against the same loft split into two faces.
/// </summary>
public class ClosedSplineOffsetTests
{
    private static Shape Read(string name)
    {
        using Stream stream = typeof(ClosedSplineOffsetTests).Assembly.GetManifestResourceStream($"BRepOffset.Issues.loft-ellipse-square-ends-{name}.brep")!;
        using var reader = new StreamReader(stream);
        BrepTools.Read(out Shape shape, reader);
        return shape;
    }

    private static List<Shape> Faces(in Shape s)
    {
        var list = new List<Shape>();
        for (var e = new Explorer(s, ShapeKind.Face); e.More(); e.Next())
        {
            list.Add(e.Current());
        }
        return list;
    }

    private static Face Side(in Shape s) => ShapeCasts.Face(Faces(s).Single(f => new FaceSurfaceAdaptor(ShapeCasts.Face(f)).GetType() == SurfaceKind.BSplineSurface));

    private static double Volume(in Shape s)
    {
        var p = new Properties();
        MassPropertiesBuilder.VolumeProperties(s, p, 1.0e-9);
        return p.Mass();
    }

    // The opening: the planar end at the top (z = 35)
    private static Shape Top(in Shape s) => Faces(s).Single(f =>
    {
        var a = new FaceSurfaceAdaptor(ShapeCasts.Face(f));
        return a.GetType() == SurfaceKind.Plane && Math.Abs(a.Value(0, 0).Z - 35) < 1e-9;
    });

    private static Shape Shelled(in Shape s, double offset)
    {
        var openings = new NCollection_List<Shape>();
        openings.Append(Top(s));
        var made = new MakeThickSolid();
        made.MakeThickSolidByJoin(s, openings, offset, 1.0e-4, global::Kerf.Engine.Offsets.OffsetMode.Skin, true, false, Arc, true);
        Assert.True(made.IsDone, made.MakeOffset().Error().ToString());
        return made.Shape();
    }

    [Fact]
    public void The_face_closes_across_its_seam_though_its_surface_does_not_read_closed()
    {
        Face side = Side(Read("joined"));
        var surface = (BSplineSurface)Tool.Surface(side)!;
        BrepTools.DetectClosedness(side, out bool seamU, out bool seamV);
        Assert.True(seamU);
        Assert.False(seamV);
        Assert.False(surface.IsUClosed);
        Assert.False(surface.IsUPeriodic);
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        for (int i = 0; i <= 8; i++)
        {
            double v = v1 + (v2 - v1) * i / 8;
            Assert.True(surface.Value(u1, v).DistanceTo(surface.Value(u2, v)) < 1e-12);
        }
    }

    // Carried on as OCCT carries it (along V, at its ends), but not past its seam: the enlarged face spans its U once
    [Fact]
    public void Enlarged_it_is_not_carried_on_past_its_seam()
    {
        Face side = Side(Read("joined"));
        BrepTools.UVBounds(side, out double u1, out double u2, out double v1, out double v2);
        Face enlarged = new();
        Assert.True(OffsetTool.EnLargeFace(side, ref enlarged, true));
        BrepTools.UVBounds(enlarged, out double eu1, out double eu2, out double ev1, out double ev2);
        Assert.Equal(u1, eu1);
        Assert.Equal(u2, eu2);
        Assert.True(ev1 < v1 - 0.1 && ev2 > v2 + 0.1, $"V {ev1}..{ev2} of {v1}..{v2}");
    }

    // Shelled inwards with the top open: before, a ring with crossing wires and no inner floor ("Intersecting wires");
    // now valid, five faces (the side, its offset, the floor, its offset and the ring round the opening) where the split
    // loft's shell has seven, and its volume Kerf.Modeling's hollow of the split loft (564.8195736, lane LOC's review) to
    // 1e-8 (measured 5.4e-9)
    [Fact]
    public void Shelled_with_its_top_open_it_is_the_split_lofts_shell()
    {
        Shape joined = Shelled(Read("joined"), -0.3);
        Shape split = Shelled(Read("split"), -0.3);
        Assert.True(new Analyzer(joined).IsValid());
        Assert.True(new Analyzer(split).IsValid());
        Assert.Equal(7, Faces(split).Count);
        Assert.Equal(5, Faces(joined).Count);
        Assert.Equal(564.8195736, Math.Abs(Volume(joined)), 1e-8 * 564.8195736);
    }
}
