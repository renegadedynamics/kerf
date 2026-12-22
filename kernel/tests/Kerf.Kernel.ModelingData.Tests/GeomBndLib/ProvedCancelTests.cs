// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 89402: the proved bounds of curves hear a cancellation, in each of the three places a long one is spent: laying
/// out a curve's pieces (<c>ProvedBounds.CurveOf</c>), searching a side (<c>ProvedSearch.Side</c>), and between the pcurves
/// of a face (<c>BrepTools.PcurveReach</c>). Each test's work reads the token in the one place it is about, so it fails
/// where that check is gone; none is timed.
/// </summary>
public class ProvedCancelTests
{
    private static void Cancelled(Action work)
    {
        using var source = new CancellationTokenSource();
        source.Cancel();
        using (Cancellation.Use(source.Token))
        {
            Assert.Throws<OperationCanceledException>(work);
        }
    }

    // A line of a thousand spans: each side's search ends at its first turn (the line's ends are its extremes), so only the
    // laying out of the pieces is long
    [Fact]
    public void A_curve_of_many_spans_stops_while_its_pieces_are_laid_out()
    {
        const int spans = 1000;
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i)];
        int[] multiplicities = [2, .. Enumerable.Repeat(1, spans - 1), 2];
        var curve = new BSplineCurve2D([.. knots.Select(k => new Point2D(k, 2 * k))], knots, multiplicities, 1);

        ProvedBox box = ProvedBounds.Curve(curve, 0, spans)!;
        Assert.Equal(1000, box.Outer[2], 1e-6);
        Assert.Equal(2000, box.Outer[3], 1e-6);

        Cancelled(() => ProvedBounds.Curve(curve, 0, spans));
    }

    // An item whose bound no halving brings down to its points, so a search of it goes on to the most pieces allowed
    private sealed class Endless(Action halved) : SearchItem
    {
        public override double Value(int k, int sign, SearchContext context) => 1;

        public override bool Drop(int k, SearchContext context) => false;

        public override IReadOnlyList<double[]> Points(SearchContext context) => [[0, 0, 0, 0]];

        public override SearchItem[]? Children(SearchContext context)
        {
            halved();
            return context.Spend(2) ? [new Endless(halved), new Endless(halved)] : null;
        }
    }

    [Fact]
    public void A_long_search_of_a_side_stops_when_cancelled_part_way()
    {
        const int pieces = 40_000, before = 1000;
        static ProvedBox Search(Action halved) =>
            ProvedSearch.Run([new Endless(halved)], [], new SearchContext(2, WholeRegion.Instance, new ProvedBudget(MaxPieces: pieces), 0), 0);

        int whole = 0;
        Assert.True(Search(() => whole++).Exhausted);
        Assert.True(whole >= pieces / 2, $"{whole} halvings in all");

        int halvings = 0;
        using var source = new CancellationTokenSource();
        using (Cancellation.Use(source.Token))
        {
            Assert.Throws<OperationCanceledException>(() => Search(() =>
            {
                if (++halvings == before)
                {
                    source.Cancel();
                }
            }));
        }
        // The token is read every 256 turns
        Assert.InRange(halvings, before, before + 256);
    }

    // A pcurve of one span whose poles pass the top of a spline surface's range where the curve doesn't: whether it does is
    // read from its proved box, too short a proof to read the token itself, so only the check between a face's pcurves can
    [Fact]
    public void The_reach_of_a_faces_pcurves_stops_when_cancelled()
    {
        var poles = new NCollection_Array2<Point3D>(1, 2, 1, 2);
        for (int i = 1; i <= 2; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(i - 1, j - 1, 0.1 * (i - 1) * (j - 1));
            }
        }
        var knots = new NCollection_Array1<double>(1, 2);
        var multiplicities = new NCollection_Array1<int>(1, 2);
        (knots[1], knots[2], multiplicities[1], multiplicities[2]) = (0, 1, 2, 2);
        var surface = new BSplineSurface(poles, knots, knots, multiplicities, multiplicities, 1, 1);

        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge);
        builder.UpdateEdge(edge, new BezierCurve2D([new Point2D(0.2, 0.5), new Point2D(0.5, 1.2), new Point2D(0.8, 0.5)]), face, 1e-7);
        builder.Range(edge, 0, 1);
        Wire wire = new();
        builder.MakeWire(ref wire);
        builder.Add(wire, edge);
        builder.Add(face, wire);

        Assert.True(BrepTools.PcurvesReach(face, out _, out _, out _, out double top));
        Assert.InRange(top, 0.85, 1.0);

        Cancelled(() => BrepTools.PcurvesReach(face, out _, out _, out _, out _));
    }
}
