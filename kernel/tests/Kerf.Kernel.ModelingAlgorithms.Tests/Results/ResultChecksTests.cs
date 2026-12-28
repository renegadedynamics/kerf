// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Results;

/// <summary>The checks of any operation's result (decision 88201) on what Kerf.Modeling can't make; its GeneralChecksTests hold the rest.</summary>
public class ResultChecksTests
{
    [Fact]
    public void An_outline_joined_at_a_tip_by_an_edge_of_no_length_closes()
    {
        // A quarter of a cone's side, its two straight edges each with a corner of its own at the tip, as in the test file GEN539_nofog.rle
        Face side = Side(new ApiMakeCone(5, 0, 10, Math.PI / 2).Shape());
        Assert.Equal(CheckOutcome.Passed, Outline(TipParted(side, joined: true)));
        // Without the edge between them it is open
        Assert.Equal(CheckOutcome.Failed, Outline(TipParted(side, joined: false)));
    }

    private static CheckOutcome Outline(Shape shape) =>
        ResultChecks.CheckResult(shape, []).Single(c => c.Code == DiagnosticCode.InvalidResult).Outcome;

    private static Face Side(Shape cone)
    {
        for (var faces = new Explorer(cone, ShapeKind.Face); faces.More(); faces.Next())
        {
            for (var edges = new Explorer(faces.Current(), ShapeKind.Edge); edges.More(); edges.Next())
            {
                if (Tool.Degenerated((Edge)edges.Current()))
                {
                    return (Face)faces.Current().Oriented(Orientation.Forward);
                }
            }
        }
        throw new InvalidOperationException("no tip");
    }

    // The face with a second corner at its tip, taken by the edge of no length's far end and by the edge that goes on from there
    private static Shape TipParted(Face face, bool joined)
    {
        var builder = new BrepBuilder();
        Shape made = face.EmptyCopied(), wire = new Iterator(face).Value(), outline = wire.EmptyCopied();
        Vertex tip = default, second = default;
        for (var edges = new Explorer(wire, ShapeKind.Edge); edges.More(); edges.Next())
        {
            if (Tool.Degenerated((Edge)edges.Current()))
            {
                tip = (Vertex)new Iterator(edges.Current()).Value();
                builder.MakeVertex(ref second, Tool.Pnt(tip), Tool.Tolerance(tip));
            }
        }
        bool moved = false;
        for (var edges = new Iterator(wire); edges.More(); edges.Next())
        {
            Shape edge = edges.Value();
            bool none = Tool.Degenerated((Edge)edge), changed = false;
            Shape copy = edge.EmptyCopied();
            for (var ends = new Iterator(edge); ends.More(); ends.Next())
            {
                Shape end = ends.Value();
                bool takes = end.IsSame(tip) && (none ? end.Orientation == Orientation.Reversed : !moved);
                changed |= takes;
                builder.Add(copy, takes ? second.Oriented(end.Orientation) : end);
            }
            moved |= changed && !none;
            if (!none || joined)
            {
                builder.Add(outline, changed ? copy : edge);
            }
        }
        builder.Add(made, outline);
        return made;
    }
}
