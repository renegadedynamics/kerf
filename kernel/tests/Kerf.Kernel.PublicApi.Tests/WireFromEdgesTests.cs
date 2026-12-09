// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// <c>Wire.FromEdges</c> takes the edges in the order given, each meeting the wire so far, and fails on one that doesn't,
/// naming it; it never leaves an edge out (decision 3000). <c>Wire.FromEdgesInAnyOrder</c> takes them in any order.
/// </summary>
public class WireFromEdgesTests
{
    // A 10 by 10 square's edges, in order round it: bottom, right, top, left
    private static Edge[] SquareEdges() =>
    [
        Edge.Line(new(0, 0, 0), new(10, 0, 0)).Value,
        Edge.Line(new(10, 0, 0), new(10, 10, 0)).Value,
        Edge.Line(new(10, 10, 0), new(0, 10, 0)).Value,
        Edge.Line(new(0, 10, 0), new(0, 0, 0)).Value,
    ];

    [Fact]
    public void Edges_out_of_order_fail_naming_the_edge_that_does_not_meet_the_wire_so_far()
    {
        Edge[] edges = SquareEdges();
        // The top second: it meets neither end of the bottom. OCCT's builder left it out and gave the other three, open
        Result<Wire> made = Wire.FromEdges([edges[0], edges[2], edges[1], edges[3]]);

        Assert.True(made.IsFailure);
        Diagnostic error = made.Error!;
        Assert.Equal("construction.wire-not-connected", error.Code.Value);
        Assert.True(error.TryGetValue("edge", out double index));
        Assert.Equal(1, index);
        Assert.True(error.TryGetValue("gap", out double gap));
        Assert.Equal(10, gap, 12);
        Assert.True(Assert.Single(error.Shapes).IsSame(edges[2]));
        Assert.Equal("Edge 1 doesn't meet the wire of edge 0: its ends, at (10, 10, 0) and (0, 10, 0), are 10 and 10 from "
                     + "the wire's open ends at (0, 0, 0) and (10, 0, 0). Wire.FromEdges takes the edges in the order given, "
                     + "each meeting the wire so far; Wire.FromEdgesInAnyOrder takes them in any order.", error.Message);
    }

    [Fact]
    public void A_later_edge_that_does_not_meet_is_named_by_its_index()
    {
        Edge[] edges = SquareEdges();
        Edge away = Edge.Line(new(20, 0, 0), new(30, 0, 0)).Value;
        Result<Wire> made = Wire.FromEdges([edges[0], edges[1], edges[2], away]);

        Assert.True(made.Error!.TryGetValue("edge", out double index));
        Assert.Equal(3, index);
        Assert.True(made.Error.TryGetValue("gap", out double gap));
        Assert.Equal(20, gap, 12);   // (20, 0, 0) from the open end at the origin: (10, 0, 0) is a corner, not an end
        Assert.StartsWith("Edge 3 doesn't meet the wire of edges 0 to 2:", made.Error.Message);
    }

    [Fact]
    public void Edges_in_order_make_the_closed_square()
    {
        Edge[] edges = SquareEdges();
        Wire square = Wire.FromEdges(edges).Value;

        Assert.Equal(4, square.AllEdges().Length);
        Assert.Equal(4, square.AllVertices().Length);   // closed: each corner shared by two edges
        Assert.Equal(100, Math.Abs(Face.FromWire(square).Value.IntegrateArea().Value), 9);
    }

    [Fact]
    public void An_open_chain_in_order_is_made_whole()
    {
        Edge[] edges = SquareEdges();
        Wire chain = Wire.FromEdges([edges[0], edges[1], edges[2]]).Value;

        Assert.Equal(3, chain.AllEdges().Length);
        Assert.Equal(4, chain.AllVertices().Length);
        Assert.Equal(30, chain.IntegrateLength().Value, 9);
    }

    [Fact]
    public void A_gap_past_the_tolerance_fails_and_one_within_it_is_closed()
    {
        Edge first = Edge.Line(new(0, 0, 0), new(1, 0, 0)).Value;
        Edge apart = Edge.Line(new(1.001, 0, 0), new(2, 0, 0)).Value;
        Result<Wire> broken = Wire.FromEdges([first, apart]);
        Assert.True(broken.Error!.TryGetValue("gap", out double gap));
        Assert.Equal(0.001, gap, 12);

        // Within the vertices' tolerance (1e-7) the ends are merged
        Edge near = Edge.Line(new(1 + 1e-8, 0, 0), new(2, 0, 0)).Value;
        Wire joined = Wire.FromEdges([first, near]).Value;
        Assert.Equal(2, joined.AllEdges().Length);
        Assert.Equal(3, joined.AllVertices().Length);
    }

    [Fact]
    public void An_edge_meeting_a_closed_wire_nowhere_is_measured_from_its_vertices()
    {
        Edge[] edges = SquareEdges();
        Edge away = Edge.Line(new(0, 13, 0), new(0, 20, 0)).Value;
        Result<Wire> made = Wire.FromEdges([.. edges, away]);

        Assert.True(made.Error!.TryGetValue("edge", out double index));
        Assert.Equal(4, index);
        Assert.True(made.Error.TryGetValue("gap", out double gap));
        Assert.Equal(3, gap, 12);
        Assert.Contains("the nearest vertex of the wire, which has no open end", made.Error.Message);
    }

    // A closed edge's two ends are one point, said once
    [Fact]
    public void A_closed_edge_that_does_not_meet_has_its_one_end_said_once()
    {
        Edge[] edges = SquareEdges();
        Edge circle = Edge.Circle(new Circle3D(new Frame3D(new Point3D(20, 0, 0), Direction3D.UnitZ, Direction3D.UnitX), 5)).Value;
        Result<Wire> made = Wire.FromEdges([edges[0], edges[1], circle]);

        Assert.True(made.Error!.TryGetValue("edge", out double index));
        Assert.Equal(2, index);
        Assert.Contains("Edge 2 doesn't meet the wire of edges 0 to 1: both its ends, at (25, 0, 0), are 18 from the wire's "
                        + "open ends at ", made.Error.Message);
    }

    // Three or more open ends (a branching wire) are listed "A, B and C"
    [Fact]
    public void Three_open_ends_are_listed_with_commas()
    {
        Edge[] branching =
        [
            Edge.Line(new(0, 0, 0), new(10, 0, 0)).Value,
            Edge.Line(new(10, 0, 0), new(20, 0, 0)).Value,
            Edge.Line(new(10, 0, 0), new(10, 10, 0)).Value,
        ];
        Edge away = Edge.Line(new(50, 0, 0), new(60, 0, 0)).Value;
        Result<Wire> made = Wire.FromEdges([.. branching, away]);

        Assert.True(made.Error!.TryGetValue("edge", out double index));
        Assert.Equal(3, index);
        Assert.Matches(@"from the wire's open ends at \([^)]*\), \([^)]*\) and \([^)]*\)\. ", made.Error.Message);
    }

    [Fact]
    public void FromEdgesInAnyOrder_takes_the_edges_in_any_order()
    {
        Edge[] edges = SquareEdges();
        Wire connected = Wire.FromEdgesInAnyOrder([edges[0], edges[2], edges[1], edges[3]]).Value;

        Assert.Equal(4, connected.AllEdges().Length);
        Assert.Equal(100, Math.Abs(Face.FromWire(connected).Value.IntegrateArea().Value), 9);
        // An edge meeting none of the others fails it, never left out
        Edge away = Edge.Line(new(20, 0, 0), new(30, 0, 0)).Value;
        Assert.Equal("construction.wire-not-connected", Wire.FromEdgesInAnyOrder([edges[0], edges[2], away, edges[1], edges[3]]).Error!.Code.Value);
    }

    [Fact]
    public void No_edges_are_an_empty_wire()
    {
        Assert.Equal("construction.empty-wire", Wire.FromEdges([]).Error!.Code.Value);
    }
}
