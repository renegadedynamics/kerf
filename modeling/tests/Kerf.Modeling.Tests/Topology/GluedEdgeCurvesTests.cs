// Swarf's request 77: a cut that cleaned on Windows x64 and was refused its clean (modeling.not-cleaned) on macOS arm64. A
// block 40 × 40 × 20 bored through by a cylinder of radius 10, and a hole of radius 1.7, 3 deep, into the bore's wall at
// (10, 0, 0), along the wall's normal. Swarf asks besides what the hole's tool cuts behind the face it starts on: the common
// of the bored block with the tool's half above the start, a sliver between the bore and the plane x = 10 that touches the
// bore along the bore's seam, so two pieces meeting along a line, each wall of zero height at its ends. The clean glued each
// piece's two spline edges into one, and the face fix projected that edge's curve on the hole's cylinder 5e-5 off it while
// its tolerance stayed 1e-7; the wall's two edges, tangent where they meet, then crossed in the face's parameters, and the
// check called the face self-intersecting or not by where its intersector put the touch, which a cosine one bit apart moved
// (kernel decision 3364). Each figure here is worked out apart from Kerf.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Healing;
using Kerf.Modeling;
using KEdge = Kerf.Topology.Edge;
using KFace = Kerf.Topology.Face;
using KShape = Kerf.Topology.Shape;

public class GluedEdgeCurvesTests
{
    private const double Bore = 10, Radius = 1.7, Depth = 3;

    private static Part Bored()
    {
        Part block = new Box(40, 40, 20);
        Part bore = new Cylinder(Bore, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        var bored = block.Subtract(bore.Translated(new Vector3D(0, 0, -10)));
        Assert.True(bored.IsSuccess, bored.Error?.Message);
        return bored.Value;
    }

    // Where a hole goes into the bore's wall at (10, 0, 0): on the wall, Z out of the solid (Swarf's Hole node)
    private static Placement Start(Part bored)
    {
        var point = new Point3D(Bore, 0, 0);
        return Assert.Single(bored.Faces(), f => f.IsInside(point, 1e-5)).PlacementAt(point);
    }

    // ∫∫ (10 − √(100 − y²)) over the hole's disc: the bore's material above the plane x = 10 inside the hole. With y = a sin θ
    // the chords' integral is smooth and periodic, so Simpson's rule over θ in 2000 panels is far past 1e-12
    private static double Sliver()
    {
        const int n = 2000;
        double h = Math.PI / n, sum = 0;
        for (int i = 0; i <= n; i++)
        {
            double t = -Math.PI / 2 + i * h, y = Radius * Math.Sin(t), chord = 2 * Radius * Math.Cos(t);
            double f = chord * (Bore - Math.Sqrt(Bore * Bore - y * y)) * Radius * Math.Cos(t);
            sum += f * (i == 0 || i == n ? 1 : i % 2 == 1 ? 4 : 2);
        }
        return sum * h / 3;
    }

    // Every edge of every face within its tolerance of the face, measured as the exact check does
    private static void EdgesOnTheirFaces(Part part)
    {
        foreach (var face in ((KShape)part.Shape).SubShapes<KFace>())
            foreach (var edge in face.SubShapes<KEdge>())
            {
                Assert.True(Kerf.Engine.Booleans.Tools.AlgoTools.ComputeTolerance(face, edge, out double off, out _));
                double tolerance = Kerf.Engine.Topology.Brep.Tool.Tolerance(edge);
                Assert.True(off <= tolerance, $"an edge is {off:G3} off its face, at a tolerance of {tolerance:G3}");
            }
    }

    [Fact]
    public void The_sliver_independent_figure_is_its_series()
    {
        // 10 − √(100 − y²) = y²/20 + y⁴/8000 + y⁶/1.6e6 + …; ∫∫ y^2k over a disc of radius a by its chords: π a⁴/8 · 2, …
        double a = Radius, series = Math.PI * Math.Pow(a, 4) / 80 + Math.PI * Math.Pow(a, 6) / 64000 + 10 * Math.PI * Math.Pow(a, 8) / (128 * 1.6e6);
        Assert.Equal(series, Sliver(), 2e-7); // the next term, y⁸, adds 1.4e-7
    }

    // The hole Swarf drills: a success, no warning, the block less the bore and less the hole's material, which is the tool's
    // cylinder from the wall's plane to 3 deep and the sliver above it
    [Fact]
    public void A_hole_into_a_bores_wall_cuts_clean()
    {
        var bored = Bored();
        var hole = Start(bored) * (Part)new Hole(Radius, Depth);
        var cut = bored.Subtract(hole);
        Assert.True(cut.IsSuccess, cut.Error?.Message);
        Assert.Empty(cut.Diagnostics);
        double expected = 40 * 40 * 20 - Math.PI * Bore * Bore * 20 - Math.PI * Radius * Radius * Depth - Sliver();
        Assert.Equal(expected, cut.Value.Volume, 1e-6);
        Assert.True(cut.Value.Shape.Validate(new ValidationOptions { Exact = true }).IsValid);
    }

    // What Swarf asks of it after: the block's material within the tool above the start. Cleaned, valid to the exact check,
    // every edge within its tolerance of its faces (the glued wall's edge was 5e-5 off at 1e-7), the two pieces' six faces
    [Fact]
    public void The_sliver_behind_a_holes_start_is_cleaned_valid_and_right()
    {
        var bored = Bored();
        Part tool = new Hole(Radius, Depth);
        var upper = new Box(2 * Radius + 2, 2 * Radius + 2, Depth + 1, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        var above = tool.Intersect(upper);
        Assert.True(above.IsSuccess, above.Error?.Message);
        var sliver = bored.Intersect(Start(bored) * above.Value);
        Assert.True(sliver.IsSuccess, sliver.Error?.Message);
        Assert.DoesNotContain(sliver.Diagnostics, d => d.Code == ModelingDiagnostics.NotCleaned);
        Assert.Equal(Sliver(), sliver.Value.Volume, 1e-8);
        Assert.Equal(6, sliver.Value.Faces().Count());
        Assert.True(sliver.Value.Shape.Validate(new ValidationOptions { Exact = true }).IsValid);
        EdgesOnTheirFaces(sliver.Value);
    }

    // The review's fuzz (kernel decision 3366): a prism on a periodic spline cut by a cylinder turned about X, and the two pieces
    // fused again. Each piece's clean glues its spline edges with their chain's curves on the faces (3364), close to their
    // tolerance; the fuse attaches one piece's curve on the side face to the other's coincident edge, and SameParameter set that
    // edge's tolerance from sample points, 7.665e-7, where the curve is 8.158e-7 off: valid, invalid to the exact check, and
    // said nothing. The whole is the prism, whose volume is measured on the prism alone
    // That curve is the kernel's closed spline, which Kerf's was until decision 84507. Through the same points Kerf's own takes the
    // fuse's second attempt, which it says, and is as right
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_spline_prisms_two_pieces_fused_again_are_valid_to_the_exact_check(bool kernels)
    {
        Point3D[] points = [new Point3D(10, 0, 0), new Point3D(7, 8, 0), new Point3D(-3, 11, 0), new Point3D(-11, 2, 0), new Point3D(-6, -9, 0), new Point3D(5, -8, 0)];
        IShape outline = kernels
            ? KernelSpline.Closed(points)
            : new Spline(points, periodic: true);
        Part prism = Operations.Extrude(Operations.FillOutline(outline).Value, 15).Value;
        Part tool = ((Part)new Cylinder(18.547630183653734 / 2, 60)).Rotated(Axis3D.XAxis, Angle.FromDegrees(83.88690442493507))
            .Translated(new Vector3D(-8.673405907430409, 6.576788721874724, 4.544886976734217));
        var outside = prism.Subtract(tool);
        var inside = prism.Intersect(tool);
        Assert.True(outside.IsSuccess, outside.Error?.Message);
        Assert.True(inside.IsSuccess, inside.Error?.Message);
        var whole = outside.Value.Add(inside.Value);
        Assert.True(whole.IsSuccess, whole.Error?.Message);
        Assert.All(whole.Diagnostics, d => Assert.True(!kernels && d.Code.Value == "boolean.retried-with-inputs-swapped", d.ToString()));
        Assert.Equal(prism.Volume, whole.Value.Volume, 1e-6 * prism.Volume);
        var report = whole.Value.Shape.Validate(new ValidationOptions { Exact = true });
        Assert.True(report.IsValid, string.Join("; ", report.Problems.Select(p => p.Code.ToString())));
        EdgesOnTheirFaces(whole.Value);
    }
}
