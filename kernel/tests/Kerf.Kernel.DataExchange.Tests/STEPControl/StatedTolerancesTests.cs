// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// Decision 98102: a read checks the tolerances its edges state against the every-span measure of their curves' distance,
/// raises those it understates within the read's largest tolerance, and says so (<c>exchange.tolerance-raised</c>), or
/// says it can't (<c>exchange.tolerance-understated</c>).
/// </summary>
public class StatedTolerancesTests(ITestOutputHelper output)
{
    private static NCollection_Array1<T> A<T>(params T[] values) => NCollection_Array1<T>.From(values);

    // A face on z = 0 bounded (loosely: the check reads edges only) by a straight edge whose curve on the plane has a tooth
    // of the height given between the 23 even points, flagged SameParameter at the tolerance given, frozen
    private static (Shape Face, Edge Edge) Toothed(double height, double tol, bool sameParameter = true)
    {
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        var line = new BSplineCurve3D(A(new Point3D(0, 0, 0), new Point3D(2, 0, 0)), A(0.0, 2.0), A(2, 2), 1);
        double c = 1.0337, w = 5e-4;
        var onPlane = new BSplineCurve2D(A(new Point2D(0, 0), new Point2D(c - w, 0), new Point2D(c, height), new Point2D(c + w, 0), new Point2D(2, 0)),
                                         A(0.0, c - w, c, c + w, 2.0), A(2, 1, 1, 1, 2), 1);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, plane, 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, line, tol);
        Vertex v1 = new(), v2 = new();
        builder.MakeVertex(ref v1, new Point3D(0, 0, 0), tol);
        builder.MakeVertex(ref v2, new Point3D(2, 0, 0), tol);
        builder.Add(edge, v1.Oriented(Orientation.Forward));
        builder.Add(edge, v2.Oriented(Orientation.Reversed));
        builder.UpdateEdge(edge, onPlane, face, tol);
        builder.Range(edge, 0, 2);
        builder.SameParameter(edge, sameParameter);
        builder.SameRange(edge, true);
        Wire wire = new();
        builder.MakeWire(ref wire);
        builder.Add(wire, edge);
        builder.Add(face, wire);
        face.TShape()!.FreezeGraph();
        return (face, edge);
    }

    private static Edge OnlyEdge(Shape shape) => ShapeCasts.Edge(new Explorer(shape, ShapeKind.Edge).Current());

    [Fact]
    public void An_understated_edge_is_raised_to_its_measure_and_listed()
    {
        (Shape face, _) = Toothed(0.01, 1e-7);
        var audit = new StatedTolerances(1.0);
        Shape placed = face.Located(new Placement(new Transform3D().WithTranslation(new Vector3D(5, 0, 0))));
        Shape result = audit.Checked(placed, "part");
        Edge edge = OnlyEdge(result);
        Assert.Equal(1, audit.Measured);
        var raise = Assert.Single(audit.Raised);
        Assert.Empty(audit.Understated);
        Assert.Equal(("part", 1), (raise.Part, raise.Index));
        Assert.Equal(1e-7, raise.Stated);
        Assert.InRange(raise.Measured, 0.01 * (1 - 1e-6), 0.01 * (1 + 1e-6));
        Assert.Equal(1.05 * raise.Measured, Tool.Tolerance(edge));
        Assert.All(new[] { Exploration.FirstVertex(edge), Exploration.LastVertex(edge) }, v => Assert.True(Tool.Tolerance(v) >= Tool.Tolerance(edge)));
        Assert.True(result.TShape()!.IsFrozen);
        Assert.True(result.Placement.IsEqual(placed.Placement));
        // The input is untouched
        Assert.Equal(1e-7, Tool.Tolerance(OnlyEdge(face)));
        output.WriteLine($"raised {raise.Stated:G3} -> {Tool.Tolerance(edge):G6} (measured {raise.Measured:G6}, x{raise.Ratio:G4})");
    }

    [Fact]
    public void Past_the_limit_an_edge_is_left_and_listed_as_understated()
    {
        (Shape face, _) = Toothed(0.01, 1e-7);
        var audit = new StatedTolerances(1e-3);
        Shape result = audit.Checked(face, "part");
        Assert.Same(face.TShape(), result.TShape());
        Assert.Empty(audit.Raised);
        var under = Assert.Single(audit.Understated);
        Assert.Equal(1e-7, under.Now);
        Assert.True(under.Ratio > 9e4);
    }

    // Near misses: an edge whose curves agree, and one whose tooth is within its tolerance, are measured and left alone
    [Theory]
    [InlineData(0.0, 1e-7)]
    [InlineData(9e-8, 1e-7)]
    [InlineData(0.009, 0.01)]
    public void An_edge_within_its_tolerance_is_left_as_it_is(double height, double tol)
    {
        (Shape face, _) = Toothed(height, tol);
        var audit = new StatedTolerances(1.0);
        Shape result = audit.Checked(face, "part");
        Assert.Same(face.TShape(), result.TShape());
        Assert.Equal(1, audit.Measured);
        Assert.Empty(audit.Raised);
        Assert.Empty(audit.Understated);
    }

    // Shared: two parts holding the same face, at two places, get one result and the edge is listed once
    [Fact]
    public void A_face_placed_twice_is_checked_once()
    {
        (Shape face, _) = Toothed(0.01, 1e-7);
        var audit = new StatedTolerances(1.0);
        Shape first = audit.Checked(face, "a");
        Shape second = audit.Checked(face.Located(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 9, 0)))).Oriented(Orientation.Reversed), "b");
        Assert.Same(first.TShape(), second.TShape());
        Assert.Equal(Orientation.Reversed, second.Orientation);
        Assert.Single(audit.Raised);
        Assert.Equal(1, audit.Measured);
    }

    // On a plane holding no curve of the edge, the edge lies on it by its projection: a line 5e-7 above the plane states
    // 1e-7 (the corpus's raw reads hold circles so, trj4_s1-ai-214's 5e-7 at 1e-7); 5e-8 above it is within its tolerance
    [Theory]
    [InlineData(5e-7, true)]
    [InlineData(5e-8, false)]
    public void An_edge_off_its_plane_is_measured_by_its_projection(double height, bool raised)
    {
        var plane = new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, plane, 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, new LineCurve3D(new Point3D(0, 0, height), new Direction3D(1, 0, 0)), 1e-7);
        Vertex v1 = new(), v2 = new();
        builder.MakeVertex(ref v1, new Point3D(0, 0, height), 1e-7);
        builder.MakeVertex(ref v2, new Point3D(3, 0, height), 1e-7);
        builder.Add(edge, v1.Oriented(Orientation.Forward));
        builder.Add(edge, v2.Oriented(Orientation.Reversed));
        builder.Range(edge, 0, 3);
        Wire wire = new();
        builder.MakeWire(ref wire);
        builder.Add(wire, edge);
        builder.Add(face, wire);
        face.TShape()!.FreezeGraph();
        var audit = new StatedTolerances(1.0);
        Shape result = audit.Checked(face, "part");
        Assert.Equal(raised ? 1 : 0, audit.Raised.Count);
        if (raised)
        {
            Assert.InRange(audit.Raised[0].Measured, height * (1 - 1e-6), height * (1 + 1e-6));
            Assert.Equal(1.05 * audit.Raised[0].Measured, Tool.Tolerance(OnlyEdge(result)));
        }
        else
        {
            Assert.Same(face.TShape(), result.TShape());
        }
    }

    // Review of SFX (finding 3, decision 98104): an edge of a face left not SameParameter (the healing's stray bound, or a
    // read with Heal off) states a tolerance that is no figure for its curves: listed with its measure at the same
    // parameter and its face, never raised; flagged SameParameter at a tolerance covering it, the same curve isn't listed
    [Theory]
    [InlineData(50.0, false)]
    [InlineData(50.0, true)]
    public void An_edge_left_not_same_parameter_is_listed_with_its_measure(double height, bool flagged)
    {
        (Shape face, Edge edge) = Toothed(height, flagged ? 1.05 * height : 1e-7, sameParameter: flagged);
        var audit = new StatedTolerances(1e9);
        Shape result = audit.Checked(face, "part");
        Assert.Same(face.TShape(), result.TShape());
        Assert.Empty(audit.Raised);
        Assert.Empty(audit.Understated);
        Assert.Empty(audit.CurveMissing);
        if (flagged)
        {
            Assert.Empty(audit.OffEdge);
            Assert.Equal(0, audit.OffEdgeFaces);
            return;
        }
        var off = Assert.Single(audit.OffEdge);
        Assert.Equal(("part", 1, 1e-7), (off.Part, off.Index, off.Stated));
        Assert.InRange(off.Measured, height * (1 - 1e-6), height * (1 + 1e-6));
        Assert.Equal(1, audit.OffEdgeFaces);
        Assert.Equal(1e-7, Tool.Tolerance(OnlyEdge(result)));
    }

    // A face on a ring periodic in u with the count of knot lines given, bounded (loosely) by an edge 1e-6 long whose
    // curve on the ring runs the turns given round it, at the tolerance and flag given, frozen
    private static (Shape Face, Edge Edge) Turning(int lines, double turns, double tol, bool sameParameter)
    {
        var random = new Random(5);
        double[] knots = [.. Enumerable.Range(0, lines + 1).Select(i => (double)i / lines)];
        var poles = new NCollection_Array2<Point3D>(1, lines, 1, 2);
        for (int i = 1; i <= lines; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                poles[i, j] = new Point3D(0, j - 1.0, 0.01 * random.NextDouble());
            }
        }
        var ring = new BSplineSurface(poles, A(knots), A(0.0, 1.0), A([.. knots.Select(_ => 1)]), A(2, 2), 1, 1, true, false);
        var line = new BSplineCurve3D(A(new Point3D(0, 0.5, 0), new Point3D(1e-6, 0.5, 0)), A(0.0, 1.0), A(2, 2), 1);
        var onRing = new BSplineCurve2D(A(new Point2D(0.1, 0.5), new Point2D(0.1 + turns, 0.5)), A(0.0, 1.0), A(2, 2), 1);
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, ring, 1e-7);
        Edge edge = new();
        builder.MakeEdge(ref edge, line, tol);
        Vertex v1 = new(), v2 = new();
        builder.MakeVertex(ref v1, new Point3D(0, 0.5, 0), tol);
        builder.MakeVertex(ref v2, new Point3D(1e-6, 0.5, 0), tol);
        builder.Add(edge, v1.Oriented(Orientation.Forward));
        builder.Add(edge, v2.Oriented(Orientation.Reversed));
        builder.UpdateEdge(edge, onRing, face, tol);
        builder.Range(edge, 0, 1);
        builder.SameParameter(edge, sameParameter);
        builder.SameRange(edge, true);
        Wire wire = new();
        builder.MakeWire(ref wire);
        builder.Add(wire, edge);
        builder.Add(face, wire);
        face.TShape()!.FreezeGraph();
        return (face, edge);
    }

    // Review of HMV round 3 (decision 99801): an edge whose curve on a face crosses more knot lines than are measured
    // (1,000 lines, 20,000 turns) is said to be so, not to have a point that couldn't be evaluated; and where the healing
    // ran, the warning for edges left not SameParameter doesn't say such an edge strayed ten times its size
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void An_edge_past_the_measures_bound_is_said_to_be_so(bool flagged)
    {
        (Shape face, _) = Turning(1000, 20_000, 0.02, flagged);
        var audit = new StatedTolerances(1.0);
        Shape result = audit.Checked(face, "part");
        Assert.Same(face.TShape(), result.TShape());
        Assert.Empty(audit.Raised);
        Assert.Equal(0.02, Tool.Tolerance(OnlyEdge(result)));
        const string reason = "couldn't be measured: a curve of it on a face crosses more knot lines of the surface, or has more kinks, than are measured";
        if (flagged)
        {
            var listed = Assert.Single(audit.Understated);
            Assert.True(listed.PastBound && double.IsPositiveInfinity(listed.Measured));
            Diagnostic warning = Step.ToleranceWarning(audit.Understated, raised: false, 1.0)!;
            Assert.Contains(reason, warning.Message, StringComparison.Ordinal);
            Assert.DoesNotContain("couldn't be evaluated", warning.Message, StringComparison.Ordinal);
            return;
        }
        var off = Assert.Single(audit.OffEdge);
        Assert.True(off.PastBound && double.IsPositiveInfinity(off.Measured));
        foreach (bool heal in new[] { true, false })
        {
            Diagnostic warning = Step.CurveOffEdgeWarning(audit.OffEdge, audit.OffEdgeFaces, heal)!;
            Assert.Contains(reason, warning.Message, StringComparison.Ordinal);
            Assert.DoesNotContain("couldn't be evaluated", warning.Message, StringComparison.Ordinal);
            Assert.DoesNotContain("ten times", warning.Message, StringComparison.Ordinal);
            Assert.False(warning.TryGetValue("largest", out _));
        }
    }

    // The other side: within the bound (100 turns) the same edge is measured and nothing is said of it; and an edge the
    // healing left for straying is still said to have strayed
    [Fact]
    public void An_edge_within_the_measures_bound_is_measured_and_a_stray_one_is_still_said_to_stray()
    {
        (Shape face, _) = Turning(1000, 100, 0.02, true);
        var audit = new StatedTolerances(1.0);
        audit.Checked(face, "part");
        Assert.Empty(audit.Raised);
        Assert.Empty(audit.Understated);
        Assert.Empty(audit.OffEdge);
        (Shape toothed, _) = Toothed(50.0, 1e-7, sameParameter: false);
        var stray = new StatedTolerances(1e9);
        stray.Checked(toothed, "part");
        Assert.False(Assert.Single(stray.OffEdge).PastBound);
        Diagnostic warning = Step.CurveOffEdgeWarning(stray.OffEdge, stray.OffEdgeFaces, heal: true)!;
        Assert.Contains("ten times its edge's size", warning.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("can't measure", warning.Message, StringComparison.Ordinal);
        Assert.True(warning.TryGetValue("largest", out double largest) && largest > 49);
    }

    // Review of SFX (finding 4, decision 98104): an edge with no curve on a face that isn't a plane is listed (a read with
    // Heal off of a file giving only 3D curves); the same edge on a plane, which needs no stored curve, isn't
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void An_edge_with_no_curve_on_a_face_not_a_plane_is_listed(bool onCylinder)
    {
        Surface surface = onCylinder
            ? new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 1.0)
            : new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)));
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        Edge edge = new();
        // A line along z lying on the surface: at x = 1 on the cylinder of radius 1, at x = 0 on the plane x = 0
        double x = onCylinder ? 1.0 : 0.0;
        builder.MakeEdge(ref edge, new LineCurve3D(new Point3D(x, 0, 0), new Direction3D(0, 0, 1)), 1e-7);
        Vertex v1 = new(), v2 = new();
        builder.MakeVertex(ref v1, new Point3D(x, 0, 0), 1e-7);
        builder.MakeVertex(ref v2, new Point3D(x, 0, 3), 1e-7);
        builder.Add(edge, v1.Oriented(Orientation.Forward));
        builder.Add(edge, v2.Oriented(Orientation.Reversed));
        builder.Range(edge, 0, 3);
        Wire wire = new();
        builder.MakeWire(ref wire);
        builder.Add(wire, edge);
        builder.Add(face, wire);
        face.TShape()!.FreezeGraph();
        var audit = new StatedTolerances(1.0);
        audit.Checked(face, "part");
        Assert.Empty(audit.OffEdge);
        if (onCylinder)
        {
            var missing = Assert.Single(audit.CurveMissing);
            Assert.Equal(("part", 1), (missing.Part, missing.Index));
            Assert.Equal(1, audit.CurveMissingFaces);
        }
        else
        {
            Assert.Empty(audit.CurveMissing);
            Assert.Equal(0, audit.CurveMissingFaces);
        }
    }

    // Review of SFX (finding 4): trj9_c2-pe-203 read with Heal off holds four edges not SameParameter (stated 1e-7), their
    // curves on the face up to 4,880 from their 3D curves at the same parameter within both curves' ranges, and said
    // nothing. Now the read says exchange.curve-off-edge with the four and the furthest, which an independent dense measure
    // confirms; with the healing the same file reads clean of it
    [Fact]
    public void A_read_without_healing_says_its_edges_not_same_parameter()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "step", "trj9_c2-pe-203.stp");
        if (!File.Exists(path))
        {
            return;
        }
        Result<ModelNode> read = Step.Read(path, new StepReadOptions { Heal = false });
        Assert.True(read.IsSuccess, read.Error?.Message);
        foreach (Diagnostic d in read.Diagnostics)
        {
            output.WriteLine($"{d.Code}: {d.Message}");
        }
        Diagnostic off = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.CurveOffEdge);
        Assert.True(off.TryGetValue("count", out double count) && count == 4, off.Message);
        Assert.True(off.TryGetValue("faces", out double faces) && faces == 1, off.Message);
        Assert.True(off.TryGetValue("largest", out double largest), off.Message);
        // The independent dense measure of the same uses
        double dense = 0;
        Shape shape = read.Value.ToShape().Value;
        for (var fx = new Explorer(shape, ShapeKind.Face); fx.More(); fx.Next())
        {
            Face face = ShapeCasts.Face(fx.Current());
            for (var ex = new Explorer(face, ShapeKind.Edge); ex.More(); ex.Next())
            {
                Edge edge = ShapeCasts.Edge(ex.Current());
                Assert.False(Tool.SameParameter(edge));
                var c = new EdgeCurveAdaptor(edge);
                Tool.CurveOnSurface(edge, face, out double pf, out double pl);
                output.WriteLine($"edge: same range {Tool.SameRange(edge)}, 3D [{c.FirstParameter():G6}, {c.LastParameter():G6}], on the face [{pf:G6}, {pl:G6}]");
                dense = Math.Max(dense, Dense(c, new EdgeCurve2DAdaptor(edge, face), new FaceSurfaceAdaptor(face, false), c.FirstParameter(), c.LastParameter()));
            }
        }
        output.WriteLine($"largest {largest:G6}, dense {dense:G6}");
        Assert.InRange(largest, 4e3, 6e3);
        Assert.InRange(largest, dense * (1 - 1e-6), dense * (1 + 1e-3));
        Result<ModelNode> healed = Step.Read(path);
        Assert.True(healed.IsSuccess, healed.Error?.Message);
        Assert.DoesNotContain(healed.Diagnostics, d => d.Code == ExchangeDiagnostics.CurveOffEdge || d.Code == ExchangeDiagnostics.CurveOnFaceMissing);
    }

    // A STEP read through the public reader, the healing off: trj4_k1_geo-tc-214's eight edges state 1e-7 where they lie up
    // to 2.65e-5 off their faces (circles off the planes holding no curve of them). After the read no edge flagged
    // SameParameter states less than an independent dense measure, the read says how many it raised, and the read with the
    // check off still understates
    [Fact]
    public void A_corpus_file_read_without_healing_has_its_tolerances_raised()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "step", "trj4_k1_geo-tc-214.stp");
        if (!File.Exists(path))
        {
            return;
        }
        var options = new StepReadOptions { Heal = false };
        Result<ModelNode> read = Step.Read(path, options);
        Assert.True(read.IsSuccess, read.Error?.Message);
        foreach (Diagnostic d in read.Diagnostics)
        {
            output.WriteLine($"{d.Code}: {d.Message}");
        }
        Diagnostic raised = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.ToleranceRaised);
        Assert.True(raised.TryGetValue("count", out double count) && count == 8, raised.Message);
        Assert.True(raised.TryGetValue("ratio", out double ratio) && ratio > 200, raised.Message);
        Assert.Equal(0, Understated(read.Value.ToShape().Value));
        Result<ModelNode> unchecked_;
        using (StatedTolerances.Off())
        {
            unchecked_ = Step.Read(path, options);
        }
        Assert.True(Understated(unchecked_.Value.ToShape().Value) >= 8);
        Assert.DoesNotContain(unchecked_.Diagnostics, d => d.Code == ExchangeDiagnostics.ToleranceRaised);
    }

    // The check measures a shape's edges side by side (lane SFX2): on one thread and on eight it finds the same edges with
    // the same figures, in the same order, and raises the same (trj4_k1_geo-tc-214 read without the healing or the check)
    [Fact]
    public void The_check_is_the_same_on_any_number_of_threads()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "step", "trj4_k1_geo-tc-214.stp");
        if (!File.Exists(path))
        {
            return;
        }
        Result<ModelNode> read;
        using (StatedTolerances.Off())
        {
            read = Step.Read(path, new StepReadOptions { Heal = false });
        }
        Shape shape = read.Value.ToShape().Value;
        var runs = new List<(int Measured, List<StatedTolerances.Raise> Raised, Shape Result)>();
        foreach (int degree in new[] { 1, 8 })
        {
            using (global::Kerf.Engine.Foundation.OsdParallel.MaxDegreeOfParallelismScope(degree))
            {
                var audit = new StatedTolerances(1.0);
                Shape result = audit.Checked(shape, "part");
                runs.Add((audit.Measured, audit.Raised, result));
            }
        }
        Assert.True(runs[0].Measured > 32, $"{runs[0].Measured} edges measured"); // past the serial threshold
        Assert.Equal(runs[0].Measured, runs[1].Measured);
        Assert.Equal(8, runs[0].Raised.Count);
        Assert.Equal(runs[0].Raised, runs[1].Raised);
        Assert.Equal(Tolerances(runs[0].Result), Tolerances(runs[1].Result));

        static List<double> Tolerances(Shape s) => [.. s.AllEdges().Select(e => Tool.Tolerance(e))];
    }

    // With the healing on (decision 98101), the file whose edges the base read stated furthest under (trj4_s1-ug-214: ten
    // edges at 1e-7 lying 0.315 off) reads with every edge's tolerance covering its measure, and nothing to raise
    [Fact]
    public void A_healed_corpus_file_states_its_tolerances_honestly()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "step", "trj4_s1-ug-214.stp");
        if (!File.Exists(path))
        {
            return;
        }
        Result<ModelNode> read = Step.Read(path);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.DoesNotContain(read.Diagnostics, d => d.Code == ExchangeDiagnostics.ToleranceRaised || d.Code == ExchangeDiagnostics.ToleranceUnderstated);
        Assert.Equal(0, Understated(read.Value.ToShape().Value));
    }

    // Lane HMV (decision 99801): bug33261 read with its healing stated one edge (on a surface of extrusion, its 3D curve a
    // cubic with knots at 0.25005 and 0.50009) at ShapeAnalysis's 23-point figure, 4.69383e-6, at least the every-span
    // measure then (4.69377e-6) but under the dense one, 4.69398e-6: the measure's refinement stopped at a knot line's
    // pair of samples. It states at least the dense figure now, and so does every edge on that edge's faces
    [Fact]
    public void Bug33261s_healed_edge_states_at_least_its_dense_distance()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "step", "bug33261.stp");
        if (!File.Exists(path))
        {
            return;
        }
        Result<ModelNode> read = Step.Read(path);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Shape shape = read.Value.ToShape().Value;
        int found = 0;
        var faces = new List<Face>();
        for (var fx = new Explorer(shape, ShapeKind.Face); fx.More(); fx.Next())
        {
            Face face = ShapeCasts.Face(fx.Current());
            for (var ex = new Explorer(face, ShapeKind.Edge); ex.More(); ex.Next())
            {
                Edge edge = ShapeCasts.Edge(ex.Current());
                if (Tool.Degenerated(edge) || !Tool.SameParameter(edge) || Tool.Surface(face) is not ExtrusionSurface
                    || Tool.Curve(edge, out _, out _) is not BSplineCurve3D curve || !curve.Knots.Any(k => Math.Abs(k - 0.500094104387) < 1e-9))
                {
                    continue;
                }
                var c = new EdgeCurveAdaptor(edge);
                var p = new EdgeCurve2DAdaptor(edge, face);
                var s = new FaceSurfaceAdaptor(face, false);
                double dense = Dense(c, p, s, c.FirstParameter(), c.LastParameter());
                output.WriteLine($"edge on an extrusion: tolerance {Tool.Tolerance(edge):R}, dense {dense:R}");
                if (dense > 4.69e-6 && dense < 4.70e-6)
                {
                    found++;
                    Assert.True(Tool.Tolerance(edge) >= dense, $"stated {Tool.Tolerance(edge):R}, dense {dense:R}");
                    faces.Add(face);
                }
            }
        }
        Assert.True(found > 0, "bug33261's edge wasn't found");
        var onThose = new Compound();
        var builder = new BrepBuilder();
        builder.MakeCompound(ref onThose);
        foreach (Face face in faces)
        {
            builder.Add(onThose, face);
        }
        Assert.Equal(0, Understated(onThose));
    }

    // The edges flagged SameParameter (each once) whose tolerance an independent dense measure finds under the distance of
    // their curves: 4,000 even points and 64 a span of both curves' intervals, the five highest rescanned at 400 points
    private static int Understated(Shape shape)
    {
        int understated = 0;
        var seen = new HashSet<(TShape, TShape, Orientation)>();
        for (var fx = new Explorer(shape, ShapeKind.Face); fx.More(); fx.Next())
        {
            Face face = ShapeCasts.Face(fx.Current());
            for (var ex = new Explorer(face, ShapeKind.Edge); ex.More(); ex.Next())
            {
                Edge edge = ShapeCasts.Edge(ex.Current());
                if (Tool.Degenerated(edge) || !Tool.SameParameter(edge) || !seen.Add((edge.TShape()!, face.TShape()!, edge.Orientation)))
                {
                    continue;
                }
                var c = new EdgeCurveAdaptor(edge);
                var p = new EdgeCurve2DAdaptor(edge, face);
                var s = new FaceSurfaceAdaptor(face, false);
                double dense;
                try
                {
                    dense = Dense(c, p, s, c.FirstParameter(), c.LastParameter());
                }
                catch (Exception caught) when (caught is not OperationCanceledException)
                {
                    // A point the adaptors can't evaluate (as the corpus probe skips it)
                    continue;
                }
                if (dense > Tool.Tolerance(edge))
                {
                    understated++;
                }
            }
        }
        return understated;
    }

    private static double Dense(CurveAdaptorBase c, Curve2DAdaptorBase p, SurfaceAdaptorBase s, double f, double l)
    {
        double lo = Math.Min(p.FirstParameter(), p.LastParameter()), hi = Math.Max(p.FirstParameter(), p.LastParameter());
        double D(double t)
        {
            Point2D uv = p.Value(Math.Clamp(t, lo, hi));
            return c.Value(t).DistanceTo(s.Value(uv.X, uv.Y));
        }
        var ts = new SortedSet<double> { f, l };
        for (int i = 0; i <= 4000; i++)
        {
            ts.Add(f + (l - f) * i / 4000);
        }
        foreach (Continuity order in new[] { Continuity.CN })
        {
            foreach (double[] breaks in new[] { Breaks(c.NbIntervals(order), a => c.Intervals(a, order)), Breaks(p.NbIntervals(order), a => p.Intervals(a, order)) })
            {
                for (int k = 0; k + 1 < breaks.Length; k++)
                {
                    for (int i = 0; i <= 64; i++)
                    {
                        double t = breaks[k] + (breaks[k + 1] - breaks[k]) * i / 64;
                        if (t >= f && t <= l)
                        {
                            ts.Add(t);
                        }
                    }
                }
            }
        }
        double[] at = [.. ts];
        double[] d = [.. at.Select(D)];
        double best = d.Max();
        foreach (int i in Enumerable.Range(0, at.Length).OrderByDescending(i => d[i]).Take(5))
        {
            double a = at[Math.Max(0, i - 1)], b = at[Math.Min(at.Length - 1, i + 1)];
            for (int j = 0; j <= 400; j++)
            {
                best = Math.Max(best, D(a + (b - a) * j / 400));
            }
        }
        return best;
    }

    private static double[] Breaks(int count, Action<NCollection_Array1<double>> get)
    {
        if (count <= 1 || count > 100_000)
        {
            return [];
        }
        var a = new NCollection_Array1<double>(1, count + 1);
        get(a);
        return [.. Enumerable.Range(1, count + 1).Select(i => a[i])];
    }

    // A face on a tilted flat patch of cubic splines, 10 lines each way, far from the origin, bounded by four straight
    // edges across its knot lines, each with its line on the patch, the edges the height given off the patch
    private static Shape FarFace(double far, double height)
    {
        const int lines = 10;
        double[] knots = [.. Enumerable.Range(0, lines + 1).Select(i => (double)i / lines)];
        int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == lines ? 4 : 1)];
        // (poles at the knots' averages: the patch is the plane itself, straight in u and v)
        double At(int i) => Enumerable.Range(1, 3).Sum(j => Math.Clamp(i + j - 3, 0, lines)) / (3.0 * lines);
        var poles = new NCollection_Array2<Point3D>(1, lines + 3, 1, lines + 3);
        for (int i = 0; i < lines + 3; i++)
        {
            for (int j = 0; j < lines + 3; j++)
            {
                poles[i + 1, j + 1] = new Point3D(far + 100 * At(i), far + 100 * At(j), far + 30 * At(i) + 17 * At(j));
            }
        }
        var patch = new BSplineSurface(poles, A(knots), A(knots), A(multiplicities), A(multiplicities), 3, 3, false, false);
        Point2D[] corners = [new(0.03, 0.05), new(0.93, 0.12), new(0.88, 0.87), new(0.07, 0.8)];
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, patch, 1e-7);
        var vertices = new Vertex[4];
        var points = new Point3D[4];
        for (int i = 0; i < 4; i++)
        {
            Point3D on = patch.Value(corners[i].X, corners[i].Y);
            points[i] = new Point3D(on.X, on.Y, on.Z + height);
            builder.MakeVertex(ref vertices[i], points[i], 1e-7);
        }
        Wire wire = new();
        builder.MakeWire(ref wire);
        for (int i = 0; i < 4; i++)
        {
            int next = (i + 1) % 4;
            Edge edge = new();
            builder.MakeEdge(ref edge, new BSplineCurve3D(A(points[i], points[next]), A(0.0, 1.0), A(2, 2), 1), 1e-7);
            builder.Add(edge, vertices[i].Oriented(Orientation.Forward));
            builder.Add(edge, vertices[next].Oriented(Orientation.Reversed));
            builder.UpdateEdge(edge, new BSplineCurve2D(A(corners[i], corners[next]), A(0.0, 1.0), A(2, 2), 1), face, 1e-7);
            builder.Range(edge, 0, 1);
            builder.SameRange(edge, true);
            builder.SameParameter(edge, true);
            builder.Add(wire, edge);
        }
        builder.Add(face, wire);
        return face;
    }

    // Review 4 of lane HMV (decision 99803): far from the origin the bound a piece is proved by stands over the distance
    // there by the rounding of the points, 5e-14 of the coordinates, and the measure stated it on an edge with more than
    // four such pieces: 4.9e-7 over at 1e7, 4.8e-8 at 1e6, 4.9e-9 at 1e5. Written to STEP and read back, healing and
    // check on, each edge states its distance from its face as an independent dense measure finds it (the read's own
    // rounding puts the edges up to 2.7e-6 off at 1e7 and 2.7e-7 at 1e6), 5% over as the healing states it, or the
    // 1e-7 it had, and no more; and none is listed as raised
    [Theory]
    [InlineData(1e7, 0.0)]
    [InlineData(1e6, 8e-8)]
    [InlineData(1e5, 9.7e-8)]
    public void Far_from_the_origin_an_edge_read_from_STEP_states_its_distance_and_no_more(double far, double height)
    {
        using var stream = new MemoryStream();
        Result written = Step.Write(FarFace(far, height), stream);
        Assert.True(written.IsSuccess, written.Error?.Message);
        stream.Position = 0;
        Result<ModelNode> read = Step.Read(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Shape shape = read.Value.ToShape().Value;
        Assert.DoesNotContain(read.Diagnostics, d => d.Code == ExchangeDiagnostics.ToleranceRaised || d.Code == ExchangeDiagnostics.ToleranceUnderstated);
        int edges = 0;
        for (var fx = new Explorer(shape, ShapeKind.Face); fx.More(); fx.Next())
        {
            Face face = ShapeCasts.Face(fx.Current());
            for (var ex = new Explorer(face, ShapeKind.Edge); ex.More(); ex.Next())
            {
                Edge edge = ShapeCasts.Edge(ex.Current());
                var c = new EdgeCurveAdaptor(edge);
                double dense = Dense(c, new EdgeCurve2DAdaptor(edge, face), new FaceSurfaceAdaptor(face, false), c.FirstParameter(), c.LastParameter());
                double stated = Tool.Tolerance(edge);
                output.WriteLine($"at {far}, {height} off: an edge states {stated:G6}, lies {dense:G6} off");
                Assert.True(Tool.SameParameter(edge));
                // (a point that far from the origin is itself only known to a rounding step of its coordinates, 1.9e-9
                // at 1e7, and the dense measure is the largest of thousands of them)
                Assert.True(stated >= dense - 4e-16 * far, $"states {stated:R}, lies {dense:R} off");
                Assert.True(stated <= Math.Max(1e-7, 1.06 * dense), $"states {stated:R}, lies {dense:R} off");
                edges++;
            }
        }
        Assert.Equal(4, edges);
    }
}
