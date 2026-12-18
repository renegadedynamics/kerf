// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// Lane SW3, lead B (decision 93801): the sampled fold check of lofts and sweeps (<c>SurfaceFolds</c>) never compared
/// neighbours across a sample whose normal vanished, and coplanar triangles never cross, so a loft pinched on a sample row
/// and a flat bow-tie built silently. Each sample is now compared with the next one that has a normal. A loft whose side
/// overshoots past a planar cap and back through it is proved exactly (decision 93802), and refused where it crosses itself.
/// </summary>
public class FlatFoldTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Wire Poly(params Point3D[] points) => Wire.Polygon(points, closed: true).Value;

    // A square at z = 0 and the same square at z = 10 turned 180° about its centre: matched corner to corner, every
    // section between is the square scaled by 1 - 2t about its centre, a point at z = 5 (a double pyramid, 2 · 100 · 5 / 3)
    private static readonly Wire Square0 = Poly(P(0, 0, 0), P(10, 0, 0), P(10, 10, 0), P(0, 10, 0));
    private static readonly Wire Square180 = Poly(P(10, 10, 10), P(0, 10, 10), P(0, 0, 10), P(10, 0, 10));

    // A triangle and the next turned 180° about (5, 0): the side between their first edges lies in y = 0, a flat bow-tie
    // pinched at (5, 0, 5), every section between the first scaled by |1 - 2t| (two pyramids of base 50, height 5)
    private static readonly Wire Triangle0 = Poly(P(0, 0, 0), P(10, 0, 0), P(5, 10, 0));
    private static readonly Wire Triangle1 = Poly(P(10, 0, 10), P(0, 0, 10), P(5, -10, 10));

    private static void FoldsAt(Result<ShapeWithHistory<Shape>> loft, double volume, string what)
    {
        Assert.True(loft.IsFailure);
        Assert.Equal(ConstructionDiagnostics.LoftFolds, loft.Error!.Code);
        Assert.Contains(what, loft.Error.Message, StringComparison.Ordinal);
        Assert.True(loft.TryGetInvalid(out ShapeWithHistory<Shape>? made));
        Assert.Equal(volume, made.Shape.IntegrateVolume().Value, 1e-6 * volume);
    }

    [Fact]
    public void A_smooth_loft_pinched_on_a_sample_row_is_refused_as_its_ruled_twin_is()
    {
        // Silent on base: valid, 333.33, its pinch on the sampled row v = 1/2 where no normal is defined
        FoldsAt(Sweeps.Loft([Square0, Square180], new LoftOptions { MakeSolid = true, CheckCompatibility = false }),
                2 * 100 * 5 / 3.0, "turns over near (5, 5, 5)");
        // The ruled twin was refused already, by its mesh
        Assert.Equal(ConstructionDiagnostics.LoftFolds,
                     Sweeps.Loft([Square0, Square180], new LoftOptions { Ruled = true, CheckCompatibility = false }).Error!.Code);
        // Matched as the loft matches by default, the sections are a prism
        Assert.Equal(1000, Sweeps.Loft([Square0, Square180]).Value.Shape.IntegrateVolume().Value, 1e-9);
    }

    [Fact]
    public void A_flat_bow_tie_side_is_refused()
    {
        FoldsAt(Sweeps.Loft([Triangle0, Triangle1], new LoftOptions { CheckCompatibility = false }), 2 * 50 * 5 / 3.0,
                "turns over near (5, 0, 5)");
        // Matched by default: (0,0)–(0,0), (10,0)–(5,-10), (5,10)–(10,0), the sections' area 50 - 50t + 50t², over 10
        Assert.Equal(10 * (50 - 25 + 50 / 3.0), Sweeps.Loft([Triangle0, Triangle1]).Value.Shape.IntegrateVolume().Value, 1e-9);
    }

    // Rings of radius 10 then 7 + 3|sin 0.9i|, centres wobbling, over z from 0 to 20
    private static List<Shape> Rings(int sections, double wobble)
    {
        var rings = new List<Shape>();
        for (int i = 0; i < sections; i++)
        {
            rings.Add(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(Math.Sin(i * 1.3) * 2 * wobble, Math.Cos(i * 0.7) * wobble, i * 20.0 / (sections - 1)),
                Direction3D.UnitZ), i == 0 ? 10 : 7 + 3 * Math.Abs(Math.Sin(i * 0.9)))).Value]).Value);
        }
        return rings;
    }

    [Theory]
    [InlineData(12, 1.0, -1.4)]
    [InlineData(12, 1.7, -2.9)]
    [InlineData(14, 1.0, -1.4)]
    [InlineData(14, 1.7, -2.8)]
    public void A_loft_overshooting_back_through_its_cap_is_refused(int sections, double wobble, double below)
    {
        // Through 12 or 14 rings 1.5 to 1.8 apart the smooth loft's side runs below its first ring and back up through the
        // cap at z = 0 inside its rim, crossing itself: made, valid and silent on base (decision 93802)
        var loft = Sweeps.Loft(Rings(sections, wobble));
        Assert.Equal(ConstructionDiagnostics.LoftFolds, loft.Error!.Code);
        Assert.Contains("passes through itself", loft.Error.Message, StringComparison.Ordinal);
        Assert.True(loft.TryGetInvalid(out ShapeWithHistory<Shape>? made));
        Assert.True(Lowest(made.Shape) < below, $"the side's lowest point is at z = {Lowest(made.Shape)}");
        Assert.True(Sweeps.Loft(Rings(sections, wobble), new LoftOptions { CheckResult = false }).IsSuccess);
    }

    [Fact]
    public void A_loft_between_its_rings_is_made()
    {
        // Through 4 rings the side stays above its first ring and below its last: made as before
        var loft = Sweeps.Loft(Rings(4, 1.0));
        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.True(Lowest(loft.Value.Shape) > -1e-9);
        Assert.Equal(5706.065566, loft.Value.Shape.IntegrateVolume().Value, 1e-5);
    }

    // The lowest of the B-spline faces' points on a 101 by 101 grid
    private static double Lowest(Shape shape)
    {
        double lowest = double.MaxValue;
        for (Explorer faces = new(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            if (Tool.Surface(face, out _) is not BSplineSurface side)
            {
                continue;
            }
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            for (int i = 0; i <= 100; i++)
            {
                for (int j = 0; j <= 100; j++)
                {
                    lowest = Math.Min(lowest, side.Value(u0 + (u1 - u0) * i / 100, v0 + (v1 - v0) * j / 100).Z);
                }
            }
        }
        return lowest;
    }

    [Fact]
    public void Sweeps_that_turn_are_unchanged()
    {
        // A 4 by 2 rectangle round half a circle of radius 20: Pappus, 8 · 20π; a circle of radius 1, π · 20π
        Wire half = ShapeFactory.FromEdges([ShapeFactory.Arc(new Circle3D(Frame3D.XY, 20), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value]).Value;
        Wire rectangle = Poly(P(18, 0, -1), P(22, 0, -1), P(22, 0, 1), P(18, 0, 1));
        Wire circle = ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(P(20, 0, 0), Direction3D.UnitY, Direction3D.UnitX), 1)).Value]).Value;
        Assert.Equal(8 * 20 * Math.PI, Sweeps.Sweep(rectangle, half).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(Math.PI * 20 * Math.PI, Sweeps.Sweep(circle, half).Value.Shape.IntegrateVolume().Value, 1e-4);
    }
}
