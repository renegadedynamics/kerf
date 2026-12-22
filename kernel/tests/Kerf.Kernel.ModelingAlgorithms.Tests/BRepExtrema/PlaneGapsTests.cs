// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepExtrema;

/// <summary>
/// Decision 3024: an edge's proved gap on a plane, whose pcurve is projected for each call and not stored, is kept with the
/// edge by everything the projection and the proof read (the curve, its placement and range, the plane and its placement).
/// The kept figure is the one proved afresh, bit for bit, on one thread or several; another placement has its own; and the
/// cache keeps nothing alive.
/// </summary>
public class PlaneGapsTests
{
    private static Circle3D CircleAt(double x, double y, double r) => new(new Frame3D(new Point3D(x, y, 0), Direction3D.D.Z), r);

    // A D: a circle of 20 with a flat at y = −15, extruded 10. Its caps are planes made from the wire, whose edges have no
    // pcurve on them (each is projected when asked), and its arc's edges are circles, measured at many samples
    private static Shape Part()
    {
        double a = Math.Asin(0.75);
        Point3D right = new(20 * Math.Cos(a), -15, 0), left = new(-20 * Math.Cos(a), -15, 0);
        Face d = Face.FromWire(Wire.FromEdges([Edge.Arc(CircleAt(0, 0, 20), -a, Math.PI + a).Value, Edge.Line(left, right).Value]).Value, planarOnly: true).Value;
        return d.Extrude(new Vector3D(0, 0, 10)).Value.Shape;
    }

    private static Shape Moved(Shape shape, double x) => shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, 0, 0))));

    // Each edge of each face whose pcurve there is projected, as the face's explorer gives it
    private static List<(Kerf.Topology.Edge Edge, Kerf.Topology.Face Face)> Projected(Shape shape)
    {
        var pairs = new List<(Kerf.Topology.Edge, Kerf.Topology.Face)>();
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            Kerf.Topology.Face face = ShapeCasts.Face(faces.Current());
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Kerf.Topology.Edge edge = ShapeCasts.Edge(edges.Current());
                if (Tool.CurveOnSurface(edge, face, out _, out _, out bool stored) is not null && !stored)
                {
                    pairs.Add((edge, face));
                }
            }
        }
        return pairs;
    }

    // The gap proved afresh, as the code did before decision 3024 (the edges here aren't closed on their faces)
    private static double Afresh(in Kerf.Topology.Edge edge, in Kerf.Topology.Face face)
    {
        Assert.False(Tool.IsClosed(edge, face));
        Curve2D pcurve = Tool.CurveOnSurface(edge, face, out double first, out double last, out _)!;
        Surface surface = Tool.Surface(face, out Placement placed)!;
        double gap = EdgeGaps.Measure(edge, pcurve, first, last, surface, placed);
        return double.IsFinite(gap) ? gap : Tool.Tolerance(edge);
    }

    [Fact]
    public void A_kept_gap_on_a_plane_is_the_one_proved_afresh_bit_for_bit()
    {
        Shape part = Part();
        Assert.True(part.TShape()!.IsFrozen);
        var pairs = Projected(part);
        Assert.True(pairs.Count >= 4, $"{pairs.Count} edges projected on the caps");
        EdgeGaps.s_planeProofs = 0;
        foreach (var (edge, face) in pairs)
        {
            double first = EdgeGaps.Band(edge, face);
            double again = EdgeGaps.Band(edge, face);
            Assert.Equal(BitConverter.DoubleToInt64Bits(Afresh(edge, face)), BitConverter.DoubleToInt64Bits(first));
            Assert.Equal(BitConverter.DoubleToInt64Bits(first), BitConverter.DoubleToInt64Bits(again));
            Assert.True(EdgeGaps.KeepsOnPlane(edge));
        }
        // Each edge on a cap proved once, and asked again from the kept figure
        Assert.Equal(pairs.Count, EdgeGaps.s_planeProofs);
    }

    [Fact]
    public void A_distance_measured_again_is_the_first_one_and_a_new_parts_bit_for_bit()
    {
        // Points about the D, near its caps' edges and away from them: each distance's allowance has the caps' gaps in it
        Point3D[] points = [new(0, 0, 12), new(19, 2, -1), new(-21, -16, 5), new(0, -15.5, 10.5), new(5, 25, 0)];
        (double, double)[] Measured(Shape shape) =>
        [
            .. points.Select(p =>
            {
                DistanceResult d = Vertex.VertexAt(p).Distance(shape).Value;
                return (d.Value, d.Uncertainty);
            }),
        ];
        Shape part = Part();
        var first = Measured(part);
        Assert.Equal(first, Measured(part));
        Assert.Equal(first, Measured(Part()));
    }

    [Fact]
    public void Threads_asking_one_part_get_the_gaps_proved_afresh()
    {
        Shape part = Part();
        var pairs = Projected(part);
        long[] expected = [.. pairs.Select(p => BitConverter.DoubleToInt64Bits(Afresh(p.Edge, p.Face)))];
        var got = new long[pairs.Count * 16];
        Parallel.For(0, got.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 },
                     i => got[i] = BitConverter.DoubleToInt64Bits(EdgeGaps.Band(pairs[i % pairs.Count].Edge, pairs[i % pairs.Count].Face)));
        for (int i = 0; i < got.Length; i++)
        {
            Assert.Equal(expected[i % pairs.Count], got[i]);
        }
    }

    [Fact]
    public void Another_placement_has_its_own_gap_and_past_the_most_kept_each_is_proved_again()
    {
        Shape part = Part();
        var pairs = Projected(part);
        foreach (var (edge, face) in pairs)
        {
            EdgeGaps.Band(edge, face);
        }
        // The same edges, moved: the curve and plane are the same objects, the placements new, so each is proved for its place
        for (int k = 1; k <= 12; k++)
        {
            Shape moved = Moved(part, 1000.0 * k);
            var movedPairs = Projected(moved);
            Assert.Equal(pairs.Count, movedPairs.Count);
            EdgeGaps.s_planeProofs = 0;
            foreach (var (edge, face) in movedPairs)
            {
                Assert.Equal(BitConverter.DoubleToInt64Bits(Afresh(edge, face)), BitConverter.DoubleToInt64Bits(EdgeGaps.Band(edge, face)));
            }
            Assert.Equal(pairs.Count, EdgeGaps.s_planeProofs);
        }
    }

    [Fact]
    public void An_edge_s_gaps_on_planes_go_with_it()
    {
        WeakReference held = MeasuredAndLetGo();
        for (int i = 0; i < 3 && held.IsAlive; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }
        Assert.False(held.IsAlive, "the edge is still reachable after its shape was let go");
    }

    // Kept out of line, so that nothing of the shape stays on the test's own stack
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static WeakReference MeasuredAndLetGo()
    {
        var (edge, face) = Projected(Part())[0];
        EdgeGaps.Band(edge, face);
        Assert.True(EdgeGaps.KeepsOnPlane(edge));
        return new WeakReference(edge.TShape());
    }
}
