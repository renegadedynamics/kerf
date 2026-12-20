// Review 2 of split seams (point 7, S2, S3): the pieces of a split whose edges' tolerances grew measured low; a split of an
// inside-out shape returned pieces of negative volume; and a plane split of NIST's CTC-05 returned invalid pieces, each as a
// success (decisions 3407 and 3410).
using Kerf.Exchange;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SplitGrownToleranceTests
{
    // The review's plate (here 10 by 10 holes, more than the 64 faces a Boolean's own check of closure reaches): at a scale of
    // 1e-3 the split's edges grow to some 1.85e-5, and each piece measured some 4e-4 low
    private static Shape Plate(double s, int n = 10)
    {
        Shape plate = new Box(n * 10 * s, n * 10 * s, 4 * s).Shape;
        var holes = new List<Shape>();
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                var at = new Point3D((i - n / 2.0 + 0.5) * 10 * s, (j - n / 2.0 + 0.5) * 10 * s, 0);
                holes.Add(new Cylinder(3 * s, 10 * s, placement: Placement.FromFrame(Frame3D.At(at, Direction3D.UnitX, Direction3D.UnitZ))).Shape);
            }
        }
        return global::Kerf.Booleans.BooleanOperations.Cut([plate], holes).Value.Shape;
    }

    private static double[] PieceVolumes(double s)
    {
        var plane = Frame3D.At(new Point3D(0.1 * s, 0, 1 * s), null, new Vector3D(0.05, 0.1, 1));
        Shape pieces = Split(new Part(Plate(s)), plane, Keep.Both).Value.Shape;
        return [.. pieces.AllSolids().Select(p => ((Shape)p).Volume).Order()];
    }

    [Fact]
    public void The_pieces_of_a_split_whose_edges_grew_measure_what_they_do_at_a_scale_where_they_didnt()
    {
        const double scale = 1e-3;
        double[] small = PieceVolumes(scale), whole = PieceVolumes(1);
        Assert.Equal(2, small.Length);
        for (int i = 0; i < 2; i++)
        {
            double truth = whole[i] * scale * scale * scale;
            Assert.True(Math.Abs(small[i] - truth) <= 1e-6 * truth, $"piece {i}: {small[i]:R} against {truth:R}, {(small[i] - truth) / truth:G3}");
        }
    }

    [Fact]
    public void A_split_of_an_inside_out_shape_fails_rather_than_return_pieces_of_negative_volume()
    {
        // Review 2's S2: the compound reversed, every piece came back measuring less than nought, as a success
        Shape inner = Offset(new Part(new Box(20, 10, 5)), 1).Value.Shape;
        Shape far = new Box(5, 5, 5, placement: Placement.FromFrame(Frame3D.At(new Point3D(50, 0, 0), Direction3D.UnitX, Direction3D.UnitZ))).Shape;
        Shape insideOut = Compound.Create([inner, far]).Reversed();
        var plane = Frame3D.At(new Point3D(0.5, 0.2, 0.1), null, new Vector3D(1, 0.2, 0.1));
        var face = (Face)global::Kerf.Construction.ShapeFactory.FromPlane(new Plane3D(plane.Origin, plane.ZDirection)).Value;
        foreach (var keep in new[] { Keep.Top, Keep.Bottom, Keep.Both, Keep.All })
        {
            foreach (var split in new[] { Split(new Part(insideOut), plane, keep), Split(new Part(insideOut), face, keep) })
            {
                Assert.False(split.IsSuccess, $"{keep}: a success");
                Assert.Equal(DiagnosticCode.InvalidInput, split.Error!.Code);
                Assert.Contains("inside out", split.Error.Message, StringComparison.Ordinal);
            }
        }

        // The same shape the right way out splits
        Assert.True(Split(new Part(Compound.Create([inner, far])), plane, Keep.Both).IsSuccess);
    }

    [Fact]
    public void A_plane_split_of_NISTs_CTC_05_gives_valid_pieces()
    {
        // Review 2's S3: NIST's CTC-05 split across its middle by the plane normal to (1, 1, 1) gave pieces with an
        // unorientable shell and an open wire, as a success; the split checks its pieces and failed, kerf.invalid-result.
        // Since the import states its edges' tolerances honestly (kernel decisions 98101, 98102: the largest 0.0905 for
        // 0.0861) the same split gives two valid pieces whose volumes sum to the solid's (to 2e-10); the split's own
        // check of its pieces (decision 3410) still stands between invalid pieces and a success
        string path = Path.Combine(AppContext.BaseDirectory, "Reference", "Nist", "nist_ctc_05_asme1_rd.stp");
        Shape solid = Importers.ImportStep(path).Value.Shape.AllSolids()[0];
        BoundingBox box = solid.Bounds(optimal: false).Value;
        Point3D middle = box.Minimum + 0.5 * (box.Maximum - box.Minimum);
        var split = Split(new Part(solid), Frame3D.At(middle, null, new Vector3D(1, 1, 1)), Keep.Both);
        Assert.True(split.IsSuccess, split.Error?.Message);
        var pieces = split.Value.Shape.AllSolids();
        Assert.Equal(2, pieces.Length);
        Assert.All(pieces, p => Assert.True(((Shape)p).IsValid));
        Assert.Equal(solid.Volume, pieces.Sum(p => ((Shape)p).Volume), 1e-8 * solid.Volume);
    }
}
