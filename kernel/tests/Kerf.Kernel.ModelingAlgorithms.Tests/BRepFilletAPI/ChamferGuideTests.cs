// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A chamfer's contacts are kept at their distance from ChFi3d's guide (<c>BlendFunc_Corde</c>), and ChFi3d makes a guide C2 by
/// moving it off its edge as far as a tenth of the edge's length; how far depends on how the edge's curve is parametrized (lane
/// CHP, decisions 96901-96904, placeholders). The shapes: an elliptic tube built on rational circles whose weights are scaled by
/// c^i (each quarter reparametrized, the tube the same whatever c, as lane USD's), its cap edges chamfered. The volume a chamfer
/// of 0.3 takes off a cap is worked out apart from Kerf, in the planes normal to the cap's ellipse: each section's triangle with
/// its side on the tube a polygon of 1,600 points, integrated round the ellipse by the periodic trapezoidal rule on 400 and 200
/// points, which agree to 6e-16 (1,600 against 400 points on the side: 1.7e-8), so 0.9074534851 each.
/// </summary>
public class ChamferGuideTests
{
    private static double Volume(Shape shape) =>
        shape.AllSolids().Sum(s => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value);

    private static readonly double H = Math.Sqrt(0.5);
    private static readonly double[] CX = [1, 1, 0, -1, -1, -1, 0, 1, 1], CY = [0, 1, 1, 1, 0, -1, -1, -1, 0], CW = [1, H, 1, H, 1, H, 1, H, 1];

    private static NCollection_Array1<T> Array<T>(params T[] values) => NCollection_Array1<T>.From(values);

    // An elliptic tube, semi-axes r(t) and 0.7 r(t), r = 4 + 4t(1 − t), z = 10t, on the unit circle's weights times c^i
    private static BSplineSurface Tube(double c)
    {
        double[] r = [4, 6, 4], z = [0, 5, 10];
        var poles = new NCollection_Array2<Point3D>(1, 9, 1, 3);
        var weights = new NCollection_Array2<double>(1, 9, 1, 3);
        for (int i = 1; i <= 9; i++)
        {
            for (int j = 1; j <= 3; j++)
            {
                poles[i, j] = new Point3D(r[j - 1] * CX[i - 1], 0.7 * r[j - 1] * CY[i - 1], z[j - 1]);
                weights[i, j] = CW[i - 1] * Math.Pow(c, i - 1);
            }
        }
        return new BSplineSurface(poles, weights, Array(0.0, 1, 2, 3, 4), Array(0.0, 1), Array(3, 2, 2, 2, 3), Array(3, 3), 2, 2);
    }

    private const double Tol = 1e-7;

    private static Edge EdgeOn(BrepBuilder builder, Curve3D curve, double first, double last, Vertex start, Vertex end)
    {
        var edge = new Edge();
        builder.MakeEdge(ref edge, curve, Tol);
        builder.Add(edge, start.Oriented(Orientation.Forward));
        builder.Add(edge, end.Oriented(Orientation.Reversed));
        builder.Range(edge, first, last);
        return edge;
    }

    // The tube's face, its seam at u = 0, and its two planar caps on its end circles
    private static Shape CappedTube(double c, double scale = 1)
    {
        BSplineSurface surface = Tube(c);
        surface.Scale(new Point3D(0, 0, 0), scale);
        var builder = new BrepBuilder();
        surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        var face = new Face();
        builder.MakeFace(ref face, surface, Tol);
        Vertex At(Point3D p)
        {
            var vertex = new Vertex();
            builder.MakeVertex(ref vertex, p, Tol);
            return vertex;
        }
        Curve2D AlongV(double u) => new LineCurve2D(new Point2D(u, 0), new Direction2D(0, 1));
        Curve2D AlongU(double v) => new LineCurve2D(new Point2D(0, v), new Direction2D(1, 0));
        var shell = new Shell();
        builder.MakeShell(ref shell);
        var wire = new Wire();
        builder.MakeWire(ref wire);
        Vertex bottom = At(surface.Value(u0, v0)), top = At(surface.Value(u0, v1));
        Edge seam = EdgeOn(builder, surface.UIsoCurve(u0), v0, v1, bottom, top);
        builder.UpdateEdge(seam, AlongV(u1), AlongV(u0), face, Tol);
        Edge End(Vertex vertex, double v)
        {
            Edge edge = EdgeOn(builder, surface.VIsoCurve(v), u0, u1, vertex, vertex);
            builder.UpdateEdge(edge, AlongU(v), face, Tol);
            return edge;
        }
        Edge low = End(bottom, v0), high = End(top, v1);
        builder.Add(wire, low);
        builder.Add(wire, seam);
        builder.Add(wire, high.Reversed());
        builder.Add(wire, seam.Reversed());
        builder.Add(face, wire);
        builder.Add(shell, face);
        foreach (Edge end in new[] { low, high })
        {
            var capWire = new Wire();
            builder.MakeWire(ref capWire);
            builder.Add(capWire, end);
            builder.Add(shell, new MakeFace(capWire, true).InternalFace());
        }
        shell.Closed(true);
        var fixer = new ShellFixer(shell);
        fixer.Perform();
        Solid solid = new MakeSolid(fixer.Shell()).Solid();
        if (solid.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value < 0)
        {
            solid = (Solid)solid.Reversed();
        }
        Assert.True(new Analyzer(solid).IsValid());
        return solid;
    }

    // Lane USD's review's part: the tube and a box across its seam
    private static Shape TubeAndBoss(double c) =>
        BooleanOperations.Fuse([CappedTube(c)], [Solid.Box(6, 2, 4, new Frame3D(new Point3D(3, -1, 3), Direction3D.D.Z)).Value.Shape]).Value.Shape;

    // The edges between the tube's face and a plane face: its caps', and the box's where it meets the tube
    private static Edge[] TubeEdges(Shape part)
    {
        Face[] splines = [.. part.AllFaces().Where(f => Tool.Surface(f) is BSplineSurface)];
        Face[] planes = [.. part.AllFaces().Where(f => Tool.Surface(f) is not BSplineSurface)];
        return [.. part.AllEdges().Where(e => !Tool.Degenerated(e) && splines.Any(p => p.AllEdges().Any(x => x.IsSame(e)))
                                             && planes.Count(p => p.AllEdges().Any(x => x.IsSame(e))) == 1)];
    }

    private static readonly double TubeVolume = 2296 * Math.PI / 15;

    // The volume a chamfer of 0.3 takes off each cap, worked out as the summary says
    private const double CapChamfer = 0.9074534851;

    public static TheoryData<double> Scales => [1.0, 1 + 1e-6, 1.15, 0.7];

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_chamfer_of_a_rational_circle_edge_is_the_same_however_the_circle_is_parametrized(double c)
    {
        // Before: 479.04384 at c = 1, 479.07310 at 1.15 (its contacts up to 0.0596 off 0.3), refused "Unorientable" at 0.7;
        // now each within 1.1e-5 of the figure worked out apart, 479.0582085
        Shape tube = CappedTube(c);
        Edge[] caps = TubeEdges(tube);
        Assert.Equal(2, caps.Length);
        Result<ShapeWithHistory<Shape>> chamfered = tube.Chamfer(caps, 0.3);
        Assert.True(chamfered.IsSuccess, chamfered.Error?.Message);
        Assert.True(new Analyzer(chamfered.Value.Shape).IsValid());
        Assert.Equal(TubeVolume - (2 * CapChamfer), Volume(chamfered.Value.Shape), 2e-5);
    }

    [Theory]
    [MemberData(nameof(Scales))]
    public void A_chamfer_round_a_boss_across_a_rational_seam_is_the_same_however_the_tube_is_parametrized(double c)
    {
        // Lane USD's review: 512.5604 at c = 1, 512.5897 at 1.15, refused "Unorientable shape" at 0.7. Now all four within
        // 8.9e-6 of each other; the cap edges' part of it is the figure worked out apart, and the boss's edges, whose curves
        // the Boolean made, were on their distance before (their contacts within 5e-5 of 0.3)
        Shape part = TubeAndBoss(c);
        Edge[] edges = TubeEdges(part);
        Assert.Equal(8, edges.Length);
        Result<ShapeWithHistory<Shape>> chamfered = part.Chamfer(edges, 0.3);
        Assert.True(chamfered.IsSuccess, chamfered.Error?.Message);
        Assert.True(new Analyzer(chamfered.Value.Shape).IsValid());
        Assert.Equal(512.57478, Volume(chamfered.Value.Shape), 2e-5);
    }

    // ChFi3d's own chamfer of the caps, its guides OCCT's or kept to 1e-7 of their edges
    private static MakeChamfer Raw(Shape part, Edge[] edges, double? guide)
    {
        var chamfer = new MakeChamfer(part);
        if (guide is { } tolerance)
        {
            chamfer.InternalBuilder()._guideTolerance = tolerance;
        }
        foreach (Edge edge in edges)
        {
            chamfer.Add(0.3, edge);
        }
        chamfer.Build();
        return chamfer;
    }

    [Theory]
    [InlineData(1.0, 9.40e-3)]
    [InlineData(1.15, 5.96e-2)]
    [InlineData(0.7, 3.02e-1)]
    public void The_contacts_of_a_chamfer_along_a_guide_moved_off_its_edge_are_found_off_and_along_a_guide_kept_to_it_on(double c, double off)
    {
        Shape tube = CappedTube(c);
        Edge[] caps = TubeEdges(tube);
        EdgeChamfer[] specs = [.. caps.Select(static e => EdgeChamfer.Symmetric(e, 0.3))];

        // OCCT's guide: off by as much as the guide is off its edge (measured apart, 4,000 points of the guide projected)
        MakeChamfer occt = Raw(tube, caps, null);
        Assert.True(ChamferMeet.ContactsOff(occt, specs, new Face[specs.Length], out double worst) > 0);
        Assert.Equal(off, worst, 0.01 * off);

        // Kept to the edge: on, a legitimate chamfer not refused (its contacts within 8.8e-6)
        MakeChamfer kept = Raw(tube, caps, 1e-7);
        Assert.True(kept.IsDone);
        Assert.True(ChamferMeet.ContactsOff(kept, specs, new Face[specs.Length], out double near) <= 0);
        Assert.True(near < 1e-5, $"{near}");
    }

    [Fact]
    public void A_chamfer_whose_contacts_are_exact_is_on_its_distance()
    {
        // A box's edges: ChFi3d's planes between planes, the contacts lines at 0.3 exactly; no false refusal
        Shape box = Solid.Box(10, 8, 6).Value.Shape;
        Edge[] edges = [.. box.AllEdges().Take(4)];
        EdgeChamfer[] specs = [.. edges.Select(static e => EdgeChamfer.Symmetric(e, 0.3))];
        MakeChamfer chamfer = Raw(box, edges, null);
        Assert.True(ChamferMeet.ContactsOff(chamfer, specs, new Face[specs.Length], out double worst) <= 0);
        Assert.True(worst < 1e-12, $"{worst}");
    }
    [Fact]
    public void A_chamfer_ChFi3d_fails_along_a_guide_moved_off_its_edge_is_built_along_the_edge()
    {
        // End weights 1 and 0.3^8: ChFi3d's own build fails (before: "The chamfer couldn't be built"); along guides kept to
        // the edges it builds, within 2e-9 of the figure worked out apart
        Shape tube = CappedTube(0.3);
        Result<ShapeWithHistory<Shape>> chamfered = tube.Chamfer(TubeEdges(tube), 0.3);
        Assert.True(chamfered.IsSuccess, chamfered.Error?.Message);
        Assert.True(new Analyzer(chamfered.Value.Shape).IsValid());
        Assert.Equal(TubeVolume - (2 * CapChamfer), Volume(chamfered.Value.Shape), 2e-5);
    }

    [Fact]
    public void A_chamfer_off_its_distance_and_not_built_along_its_edges_is_refused_at_once_and_says_so()
    {
        // The tube a thousand times the size: OCCT's guide is 9.4 off the cap edge and its chamfer of 300 came back valid with
        // its contacts 9.4 off (a silent wrong). Kept to its edge, ChFi3d's contacts are 1.5e-3 off (5e-6 of the length) but
        // the solid isn't closed; the checks after it ran seven minutes before saying so. Refused at once, saying why
        Shape tube = CappedTube(1, 1000);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        Result<ShapeWithHistory<Shape>> chamfered = tube.Chamfer(TubeEdges(tube), 300);
        Assert.False(chamfered.IsSuccess);
        Assert.Equal(FilletDiagnostics.OffDistance, chamfered.Error!.Code);
        Assert.True(watch.Elapsed < TimeSpan.FromSeconds(30), $"{watch.Elapsed}");
    }
    // Two cylinders crossing, radius 3 along z and 2 along x, fused: their four intersection edges, chamfered by 0.4 at the
    // part's size (lane CHP's review). The base built them right at every size; the first branch held the contacts to OCCT's
    // fit tolerance as a length, rebuilt them at 100 times the size (contacts 0.012 off a chamfer of 40, 3e-4 of it), failed
    // along kept guides held to 1e-7 and refused after 72 s, and timed out at 1,000 times. Held now to a share of the length
    [Theory]
    [InlineData(1.0)]
    [InlineData(100.0)]
    [InlineData(1000.0)]
    public void Crossing_cylinders_are_chamfered_the_same_at_any_size(double k)
    {
        Shape part = BooleanOperations.Fuse([Solid.Cylinder(3, 20, new Frame3D(new Point3D(0, 0, -10), Direction3D.D.Z)).Value.Shape],
                                            [Solid.Cylinder(2, 20, new Frame3D(new Point3D(-10, 0, 0), Direction3D.D.X)).Value.Shape]).Value.Shape;
        if (k != 1)
        {
            part = part.Scaled(k, new Point3D(0, 0, 0)).Value.Shape;
        }
        Face[] cylinders = [.. part.AllFaces().Where(f => Tool.Surface(f) is CylindricalSurface)];
        Edge[] edges = [.. part.AllEdges().Where(e => cylinders.Count(f => f.AllEdges().Any(x => x.IsSame(e))) == 2)];
        Assert.Equal(4, edges.Length);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        Result<ShapeWithHistory<Shape>> chamfered = part.Chamfer(edges, 0.4 * k);
        Assert.True(chamfered.IsSuccess, chamfered.Error?.Message);
        Assert.True(watch.Elapsed < TimeSpan.FromSeconds(20), $"{watch.Elapsed}");
        double removed = (Volume(part) - Volume(chamfered.Value.Shape)) / (k * k * k);
        Assert.Equal(-1.9474208, removed, 2e-6 * 1.95);
    }

    [Fact]
    public void A_small_tube_s_chamfer_off_its_length_is_built_again_or_refused()
    {
        // A hundredth the size, a chamfer of 0.003: OCCT's contacts 9.5e-5 off it (3%), its volume 0.8% wrong, and passed under
        // an allowance of OCCT's 1e-4 as a length. Now held to 0.2% of the length: built along kept guides, or refused
        Shape tube = CappedTube(1.15, 0.01);
        Result<ShapeWithHistory<Shape>> chamfered = tube.Chamfer(TubeEdges(tube), 0.003);
        if (chamfered.IsSuccess)
        {
            double removed = Volume(tube) - Volume(chamfered.Value.Shape), expected = 2 * CapChamfer * 1e-6;
            Assert.Equal(expected, removed, 2e-3 * expected);
        }
        else
        {
            Assert.Equal(FilletDiagnostics.OffDistance, chamfered.Error!.Code);
        }
    }
    [Fact]
    public void The_tube_ten_times_the_size_is_built_right_along_its_edges()
    {
        // Ten times the size, chamfers of 3: OCCT's guides are off, so it's built along kept ones. Kept per unit of the spine's
        // length the result wasn't valid (removed over k³ −17.948); kept to 1e-7 as a length, tried first now, it is right
        // (lane CHP's review round 2)
        const double k = 10;
        Shape tube = CappedTube(1, k);
        Result<ShapeWithHistory<Shape>> chamfered = tube.Chamfer(TubeEdges(tube), 0.3 * k);
        Assert.True(chamfered.IsSuccess, chamfered.Error?.Message);
        Assert.True(new Analyzer(chamfered.Value.Shape).IsValid());
        Assert.Equal(2 * CapChamfer, (Volume(tube) - Volume(chamfered.Value.Shape)) / (k * k * k), 2e-5);
    }

    [Theory]
    [InlineData(1.0, 100.0)]
    [InlineData(1.0, 1000.0)]
    [InlineData(1.15, 1000.0)]
    public void The_tube_a_hundred_and_a_thousand_times_the_size_is_built_right_along_guides_kept_relative_to_it(double c, double k)
    {
        // Kept to 1e-7 whatever the size (the default, null), the guides of the tube a hundred and a thousand times the size
        // come out off their distance and the chamfer is refused (fillet.off-distance). Kept to 1e-9 of the edges' size, as
        // Kerf.Modeling's chamfer rule gives (decision 97810; their box is about 22 k across), it is built, valid, within
        // 1e-8 k³ of the figure worked out apart (measured: 1.7e-9 k³ and 2.0e-9 k³ at c = 1, 1.4e-9 k³ at 1.15)
        Shape tube = CappedTube(c, k);
        Result<ShapeWithHistory<Shape>> absolute = tube.Chamfer(TubeEdges(tube), 0.3 * k);
        Assert.Equal(FilletDiagnostics.OffDistance, absolute.Error?.Code);
        Result<ShapeWithHistory<Shape>> chamfered = tube.Chamfer(TubeEdges(tube), 0.3 * k, new ChamferOptions { Tolerance = 1e-9 * 22 * k });
        Assert.True(chamfered.IsSuccess, chamfered.Error?.Message);
        Assert.True(new Analyzer(chamfered.Value.Shape).IsValid());
        Assert.Equal(2 * CapChamfer, (Volume(tube) - Volume(chamfered.Value.Shape)) / (k * k * k), 1e-8);
    }

    [Fact]
    public void A_chamfer_tolerance_that_isnt_positive_and_finite_is_refused()
    {
        foreach (double t in new[] { 0.0, -1e-7, double.NaN, double.PositiveInfinity })
        {
            Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ChamferOptions { Tolerance = t });
        }
    }
}
