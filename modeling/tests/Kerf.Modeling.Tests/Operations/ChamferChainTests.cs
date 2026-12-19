// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Modeling;
using Kerf.Topology;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// A chamfer of two lengths round a tangent chain, no face given (lane CHP's review, decision 96902): each edge's reference
/// face is its own first face, so they differ along the chain, and ChFi3d builds the chain from the first edge's spec. The
/// kernel's check of the contacts holds the chain to that spec, as built; it held each edge to its own and refused it.
/// </summary>
public class ChamferChainTests
{
    [Theory]
    [InlineData(1.0, 0.55)]
    [InlineData(0.55, 1.0)]
    public void A_two_length_chamfer_round_a_tangent_chain_is_built_and_exact(double a, double b)
    {
        // A box 20 x 12 x 5, its four upright edges rounded by 3: the top loop of four lines and four quarter arcs, chamfered
        Part box = new Box(20, 12, 5);
        Part rounded = Ops.Fillet(box, box.Edges().Where(e => Math.Abs(e.Center().Z) < 1e-6), 3).Value;
        Shape shape = rounded;
        List<Edge> top = [.. shape.Edges().Where(e => e.Center().Z > 2.4)];
        Assert.Equal(8, top.Count);
        Result<Part> made = Ops.Chamfer(rounded, top, a, b);
        Assert.True(made.IsSuccess, made.Error?.Message);

        // The base built 15.8668506 and 15.6076692: the prism of the section along the lines, 2 * (14 + 6) * a * b / 2 = 11,
        // and round the arcs, Pappus, the section's area a * b / 2 at its centroid's radius
        double removed = shape.Volume - ((Shape)made.Value).Volume;
        double expected = 11 + (0.275 * 2 * Math.PI * (3 - (b / 3)));
        Assert.Equal(expected, removed, 1e-5);
    }
}
