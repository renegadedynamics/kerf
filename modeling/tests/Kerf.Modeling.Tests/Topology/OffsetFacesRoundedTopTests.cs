using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// One side moved of a box whose four top edges are rounded. The answer is the box of the new size with its top edges rounded, or a refusal: at
/// ab4ad50cb the two sharp uprights beside the side came out rounded too, with only offset.unverified said, where 0.13.1 refused.
/// </summary>
public class OffsetFacesRoundedTopTests
{
    [Theory(Skip = "Open: the uprights beside the moved side come out rounded; machine 1's moving and drafting lane")]
    [InlineData(70, 50, 23, 3, -2)]
    [InlineData(75, 50, 28, 2, 1)]
    [InlineData(65, 40, 14, 3, 2)]
    public void A_side_moved_beside_rounded_top_edges_is_right_or_refused(double w, double d, double h, double r, double by)
    {
        Part box = new Box(w, d, h);
        Part rounded = Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis)[^1], r).Value;
        Face side = rounded.Faces().Where(GeometryKind.Plane).Single(f => f.NormalAt().Y > 0.9);
        Result<Part> made = OffsetFaces(rounded, [side], by);
        if (made.IsFailure)
        {
            return;
        }
        // Each edge loses r^2 (1 - pi/4) of its length, and two of them share r^3 (5/3 - pi/2) at each corner
        double expected = w * (d + by) * h - r * r * (1 - Math.PI / 4) * 2 * (w + d + by) + 4 * r * r * r * (5.0 / 3 - Math.PI / 2);
        Assert.Equal(expected, made.Value.Volume, 1e-2);
        Assert.Equal(10, made.Value.Faces().Count);
    }
}
