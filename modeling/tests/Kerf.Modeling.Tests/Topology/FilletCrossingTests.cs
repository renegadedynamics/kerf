using Kerf.Fillets;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// A fillet whose edges cross fails, carrying the result (kernel decision 2123; OCCT #1570): the kernel's error passes
/// through, with its code <c>fillet.self-intersecting</c> and the edges, as a chamfer's does; OCCT #1570's fillet, on the
/// ball since kernel decision 2160, fails for an edge's tolerance instead, when fitted to OCCT's 1e-4 (at Kerf's 1e-5,
/// decision 93201, it is clean).
/// </summary>
public class FilletCrossingTests
{
    // OCCT #1570's part, as the kernel's FilletIssueTests hold it
    private static Part Issue1570()
    {
        using Stream stream = typeof(FilletCrossingTests).Assembly.GetManifestResourceStream("Topology.Issues.1570.brep")!;
        return new Part([.. Importers.ImportBrep(stream).Value.Solids()]);
    }

    [Fact]
    public void A_fillet_whose_edges_cross_fails_with_the_kernels_code_carrying_the_result()
    {
        Part part = Issue1570();
        var edges = part.Edges();
        // Fitted to OCCT's 1e-4: the walk leaves slivers where the fillets' ends meet
        var occt = new ModelFilletOptions { Tolerance = 1e-4 };
        Result<Part> crossed = Fillet(part, [edges[0], edges[7]], 5.5, occt);
        Assert.True(crossed.IsFailure);
        // On the ball (kernel decision 2160) one of the two slivers where the fillets' ends meet is gone and the other's
        // edge is made with a tolerance of 2.4e10: the kernel's FilletIssueTests hold the same
        Assert.Equal(DiagnosticCode.InvalidResult, crossed.Error!.Code);
        Assert.True(crossed.TryGetInvalid(out Part? invalid));
        Assert.True(invalid!.IsValid);

        // The shorthand throws the same, and the result carries the shape
        var thrown = Assert.Throws<ModelingException>(() => part.FilletedOrThrow(5.5, [edges[0], edges[7]], occt.KernelFor(part.Shape, 5.5)));
        Assert.Equal(DiagnosticCode.InvalidResult, thrown.Diagnostics[0].Code);
        Assert.True(thrown.TryGetInvalid(out _));

        // Below it the fillet is clean
        Assert.True(Fillet(part, [edges[0], edges[7]], 5, occt).IsSuccess);

        // Fitted to the default 1e-5 (kernel decision 93201, placeholder) the walk finds no sliver: clean at 5.5, as the
        // kernel's FilletIssueTests check
        Part clean = Fillet(part, [edges[0], edges[7]], 5.5).Value;
        Assert.True(clean.IsValid);
        Assert.Empty(EdgeCrossings.All(((IShape)part).AsShape(), ((IShape)clean).AsShape()));
    }

    [Fact]
    public void MaxFillet_stops_below_the_radius_whose_edges_cross()
    {
        Part part = Issue1570();
        var edges = part.Edges();
        // Fitted to 1e-5 the fillet builds clean up to about 8.6 (at 8.7 it's refused as invalid); fitted to 1e-4 it stopped
        // at about 5.3, where the slivers began
        double largest = part.FindMaximumFilletRadius([edges[0], edges[7]], tolerance: 0.5).Value;
        Assert.InRange(largest, 8.0, 8.7);
        var filleted = Fillet(part, [edges[0], edges[7]], largest);
        Part made = filleted.Value;
        Assert.True(made.IsValid);
        Assert.Empty(EdgeCrossings.All(((IShape)part).AsShape(), ((IShape)made).AsShape()));
        Assert.Equal(Fillet(part, [edges[0], edges[7]], 5).Value.Faces().Count, made.Faces().Count);
        // No edge grew past half as much again as the fit's tolerance: the rule's for this radius on this part (decision
        // 97805; it was 1e-5 whatever the part), stated by the info
        double fit = AppliedTolerance.From(Assert.Single(filleted.Diagnostics, d => d.Code == ModelingDiagnostics.ToleranceApplied))!.Value.Value;
        Assert.All(made.Edges(), e => Assert.True(e.Tolerance < 1.5 * fit, $"{e.Tolerance} {fit}"));
        // A round takes away its section times its length: the volume falls as the radius squared, so at the largest it is
        // where 5's and 8's put it, to 1 mm³ of the 590 taken away past 5 (it is 0.1 off: no sliver, no bulge)
        double v5 = Fillet(part, [edges[0], edges[7]], 5).Value.Volume, v8 = Fillet(part, [edges[0], edges[7]], 8).Value.Volume;
        Assert.Equal(v5 - (v5 - v8) * (largest * largest - 25) / (64 - 25), made.Volume, 1.0);
        Assert.True(Fillet(part, [edges[0], edges[7]], 8.7).IsFailure);
    }

    [Fact]
    public void A_fillet_whose_face_narrows_to_a_point_is_built()
    {
        // The corpus's blend/simple/X4 (kernel decision 2131): a block with a half round notch of 30 in its front, the front's
        // top edge beside the notch filleted at 30, where the fillet's line on the top just reaches the notch's deepest point. The
        // cylinder's seam is turned away from the notch's edges, as the corpus's file has it
        Part block = new Box(120, 100, 50) - Placement.Translation(0, -50, 0) * Placement.Rotation(z: Angle.FromDegrees(-90)) * new Cylinder(30, 50);
        var edge = block.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.Center().Y + 50) < 1e-9
                                            && Math.Abs(e.Center().Z - 25) < 1e-9 && e.Center().X > 30).Single();
        Result<Part> filleted = Fillet(block, [edge], 30);
        Assert.True(filleted.IsSuccess);
        Part part = filleted.Value;
        Assert.True(part.IsValid);
        Assert.Equal(10, part.Faces().Count);

        // The block less the fillet's corner all along it, less what the notch had already taken, by the section
        double expected = 120.0 * 100 * 50 - Math.PI * 900 / 2 * 50 - 120 * (1 - Math.PI / 4) * 900;
        const int n = 200_000;
        for (int i = 0; i < n; i++)
        {
            double u = 30.0 * (i + 0.5) / n;
            expected += 2 * Math.Sqrt(900 - u * u) * (30 - Math.Sqrt(900 - (30 - u) * (30 - u))) * (30.0 / n);
        }
        Assert.Equal(expected, part.Volume, 0.01);
    }

    // A box 104 x 64 x 42 hollowed to 2 mm walls, its cavity open at the bottom, and its outer top edge at y = 32
    private static (Part Shell, List<Edge> Edge) Shelled()
    {
        var min = new Alignment(Align.Minimum, Align.Minimum, Align.Minimum);
        Part shell = Placement.Translation(-52, -32, 0) * new Box(104, 64, 42, align: min) - Placement.Translation(-50, -30, -1) * new Box(100, 60, 41, align: min);
        return (shell, [.. shell.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Math.Abs(e.Center().Y - 32) < 1e-9 && Math.Abs(e.Center().Z - 42) < 1e-9)]);
    }

    [Fact]
    public void The_largest_fillet_keeps_a_wall_beside_the_edge_closed()
    {
        // A round wider than 4 + 2√2 = 6.828 cuts through the 2 mm wall, which builds with a warning (kernel decision 3179): the
        // largest found is under that, not the whole side, 42, as before lane FF round 2 (review 1's N4)
        var (shell, edge) = Shelled();
        double largest = shell.FindMaximumFilletRadius(edge).Value;
        Assert.InRange(largest, 6.828427 - 0.1, 6.828427);
        Result<Part> rounded = Fillet(shell, edge, largest);
        Assert.True(rounded.IsSuccess);
        Assert.DoesNotContain(rounded.Diagnostics, d => d.Code == FilletDiagnostics.ThroughWall);
        double chamfer = shell.FindMaximumChamferDistance(edge).Value;
        Assert.InRange(chamfer, 4 - 0.1, 4);
    }

    [Fact]
    public void A_contact_tangent_to_a_hole_in_the_reference_block_is_silent()
    {
        // Review 2's S1: block.step's edges 4 and 5 at 2, their contacts tangent to its hole, were right and warned through-wall;
        // nothing is cut through, and they're as ChFi3d made them, silent, as before lane FF round 2 (708.672588)
        Part block = new(Importers.ImportStep(Path.Combine(AppContext.BaseDirectory, "Reference", "Exchange", "block.step")).Value.Solids().First());
        var edges = block.Edges().ToList();
        foreach (int i in new[] { 4, 5 })
        {
            Result<Part> made = Fillet(block, [edges[i]], 2);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(708.672588, made.Value.Volume, 1e-5);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == FilletDiagnostics.ThroughWall);
        }
    }
}
