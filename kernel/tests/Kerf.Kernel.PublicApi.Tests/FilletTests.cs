// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>Fillets and chamfers, 3D and 2D (docs/api/fillets.md; unit 10L2).</summary>
public class FilletTests
{
    private static bool IsVertical(Edge edge)
    {
        Vertex[] ends = [.. edge.AllVertices()];
        return ends.Length == 2 && Math.Abs(ends[0].Point.Z - ends[1].Point.Z) > 1e-9;
    }

    [Fact]
    public void A_fillet_rounds_its_edges_and_its_history_names_the_new_faces()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Edge[] vertical = [.. box.AllEdges().Where(IsVertical)];
        ShapeWithHistory<Shape> rounded = box.Fillet(vertical, 1).Value;
        Assert.Equal(10, rounded.Shape.AllFaces().Length);
        Assert.Single(rounded.History.Generated(vertical[0]));
        Assert.Equal(ShapeKind.Face, rounded.History.Generated(vertical[0])[0].Type);
        ShapeWithHistory<Shape> varying = FilletOperations.Fillet(box, [new EdgeFillet(vertical[0], 1, EndRadius: 2)]).Value;
        Assert.Equal(7, varying.Shape.AllFaces().Length);
    }

    /// <summary>Two edges in one line have their rounds on one cylinder, and their chamfers on one plane: each has its own
    /// faces, not the other's (decision 77006).</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Edges_in_one_line_each_generate_their_own_face_alone(bool chamfer)
    {
        Solid along = Solid.Box(24, 6, 6).Value;
        Solid bar = Solid.Box(6, 24, 6).Value;
        Shape across = bar.AsShape().Moved(Placement.Translation(9, -9, 0));
        Shape plus = BooleanOperations.Fuse(along, across).Value.Shape;
        Edge[] top = [.. plus.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 6) < 1e-9))];
        Assert.Equal(12, top.Length);
        ShapeWithHistory<Shape> made = chamfer ? FilletOperations.Chamfer(plus, top, 1).Value : FilletOperations.Fillet(plus, top, 1).Value;
        foreach (Edge edge in top)
        {
            Shape face = Assert.Single(made.History.Generated(edge), s => s.Type == ShapeKind.Face);
            Assert.True(MeasureOperations.Distance(face, edge).Value.Value < 1, "the face is another edge's");
        }
    }

    /// <summary>Edges that run on smoothly into one another are rounded in one run: each has the faces along itself, the last one
    /// too, which had none, the one before it having them (decision 77009).</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Each_edge_of_a_smooth_run_generates_the_faces_along_it(bool chamfer)
    {
        var ellipse = new EllipseCurve3D(Frame3D.XY, 10, 5);
        double[] ends = [0, 1, 2, Math.PI];
        Edge[] arcs = [.. ends.Zip(ends.Skip(1)).Select(t => Edge.FromCurve(ellipse, new Interval(t.First, t.Second)).Value)];
        Face face = Face.FromWire(Wire.FromEdges([.. arcs, Edge.Line(new(-10, 0, 0), new(10, 0, 0)).Value]).Value).Value;
        Shape prism = face.Extrude(new Vector3D(0, 0, 5)).Value.Shape;
        // The middle of each arc on top, and the edge there
        Shape[] middles = [.. ends.Zip(ends.Skip(1)).Select(t => (t.First + t.Second) / 2)
            .Select(t => (Shape)ShapeFactory.VertexAt(new Point3D(10 * Math.Cos(t), 5 * Math.Sin(t), 5)))];
        Edge[] run = [.. middles.Select(m => prism.AllEdges().Single(e => MeasureOperations.Distance(e, m).Value.Value < 1e-6))];
        ShapeWithHistory<Shape> made = chamfer ? FilletOperations.Chamfer(prism, run, 0.5).Value : FilletOperations.Fillet(prism, run, 0.5).Value;
        foreach ((Edge edge, Shape middle) in run.Zip(middles))
        {
            Shape[] faces = [.. made.History.Generated(edge).Where(s => s.Type == ShapeKind.Face)];
            Assert.NotEmpty(faces);
            Assert.Contains(faces, f => MeasureOperations.Distance(f, middle).Value.Value < 0.5);
        }
        // None is another's: as many as there are, unless one face spans several edges
        Shape[] all = [.. run.SelectMany(e => made.History.Generated(e)).Where(s => s.Type == ShapeKind.Face)];
        Assert.True(all.Length <= 3, $"{all.Length} faces of 3 edges");
    }

    [Fact]
    public void A_fillet_too_large_fails_and_names_its_edges()
    {
        Solid box = Solid.Box(2, 2, 2).Value;
        Edge edge = box.AllEdges()[0];
        // Past both faces: nothing of the box would be left from 3.41 times its side, and a sliver a little before
        var rounded = box.Fillet([edge], 7);
        Assert.False(rounded.IsSuccess);
        Assert.StartsWith("fillet.", rounded.Error!.Code.Value, StringComparison.Ordinal);
        // By 5 it is built, with a warning (decision 88714): the square 2 x 2 within the disc of 5 about (5, 5) from the corner
        var past = box.Fillet([edge], 5);
        static double F(double t) => (t * Math.Sqrt(25 - t * t) + 25 * Math.Asin(t / 5)) / 2;
        Assert.Equal(2 * (-3 * (2 - 1) + F(4) - F(3)), past.Value.Shape.IntegrateVolume().Value, 1e-8);
        Assert.Contains("BOTH faces", Assert.Single(past.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd).Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_radius_equal_to_a_faces_width_is_built_and_one_above_says_what_fits()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Edge edge = box.AllEdges()[0];
        Assert.Equal(10, box.FilletRadiusBound([edge]).Value?.Value);
        ShapeWithHistory<Shape> rounded = box.Fillet([edge], 10).Value;
        Assert.Equal(5, rounded.Shape.AllFaces().Length);
        Assert.Single(rounded.History.Generated(edge));
        Assert.True(rounded.History.IsRemoved(edge));

        var tooLarge = box.Fillet([edge], 10.001);
        Assert.Equal(FilletDiagnostics.TooLarge, tooLarge.Error!.Code);
        Assert.Contains("the most that fits is 10", tooLarge.Error.Message, StringComparison.Ordinal);
        // Well above, past both faces, it is built, and the warning says what fits (decision 88714)
        var far = box.Fillet([edge], 11);
        static double F(double t) => (t * Math.Sqrt(121 - t * t) + 121 * Math.Asin(t / 11)) / 2;
        double from = 11 - Math.Sqrt(120);
        Assert.Equal(10 * (-(10 - from) + F(11 - from) - F(1)), far.Value.Shape.IntegrateVolume().Value, 1e-6);
        Diagnostic past = Assert.Single(far.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.Contains("BOTH faces", past.Message, StringComparison.Ordinal);
        Assert.Contains("A radius of 10 or less keeps them both", past.Message, StringComparison.Ordinal);
        Assert.Equal(FilletDiagnostics.TooLarge, box.Chamfer([edge], 11).Error!.Code);
        Assert.Equal(5, box.Chamfer([edge], 10).Value.Shape.AllFaces().Length);
        // Two lengths, the longer past its face's end, the other kept: built as if the face went on, saying what fits (decision 3183)
        Assert.Equal(FilletDiagnostics.TooLarge, box.Chamfer([EdgeChamfer.Distances(edge, 11, 2)]).Error!.Code); // but where it's asked to go on (89624)
        var two = box.Chamfer([EdgeChamfer.Distances(edge, 11, 2)], new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue });
        Assert.Equal(1000 - 10 * 120.0 / 11, two.Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Contains(two.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    [Fact]
    public void A_fillet_limit_on_a_rim_is_what_its_faces_allow_and_on_other_curves_nothing()
    {
        Solid cylinder = Solid.Cylinder(5, 20).Value;
        Assert.Equal(5, cylinder.FilletRadiusBound(cylinder.AllEdges().Where(e => e.AllVertices().Length == 1)).Value!.Value.Value, 1e-9);
        Solid sphere = Solid.Sphere(5).Value;
        Assert.Null(sphere.FilletRadiusBound(sphere.AllEdges()).Value?.Value);
    }


    [Fact]
    public void A_fillets_misuse_throws()
    {
        Solid box = Solid.Box(2, 2, 2).Value;
        Edge stranger = Edge.Line(new(0, 0, 9), new(1, 0, 9)).Value;
        KernelAssert.Throws<ArgumentException>(() => box.Fillet([stranger], 1));
        KernelAssert.Throws<ArgumentException>(() => box.Fillet(Array.Empty<Edge>(), 1));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => box.Fillet([box.AllEdges()[0]], 0));
    }

    [Fact]
    public void Chamfers_by_distance_two_distances_or_an_angle()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Edge edge = box.AllEdges()[0];
        Assert.Equal(7, box.Chamfer([edge], 1).Value.Shape.AllFaces().Length);
        Assert.Equal(7, box.Chamfer([EdgeChamfer.Distances(edge, 1, 2)]).Value.Shape.AllFaces().Length);
        Assert.Equal(7, box.Chamfer([EdgeChamfer.DistanceAngle(edge, 1, Angle.FromRadians(Math.PI / 6))]).Value.Shape.AllFaces().Length);
    }

    [Fact]
    public void A_chamfer_spec_is_made_by_its_factories_which_refuse_sizes_that_make_no_chamfer()
    {
        // OPS-A (decision 3103): a second distance and an angle can't both be given, as only the factories make a spec
        Solid box = Solid.Box(10, 10, 10).Value;
        Edge edge = box.AllEdges()[0];
        foreach (double bad in new[] { 0, -1, double.NaN, double.PositiveInfinity })
        {
            KernelAssert.Throws<ArgumentOutOfRangeException>(() => EdgeChamfer.Symmetric(edge, bad));
            KernelAssert.Throws<ArgumentOutOfRangeException>(() => EdgeChamfer.Distances(edge, bad, 1));
            KernelAssert.Throws<ArgumentOutOfRangeException>(() => EdgeChamfer.Distances(edge, 1, bad));
            KernelAssert.Throws<ArgumentOutOfRangeException>(() => EdgeChamfer.DistanceAngle(edge, bad, Angle.FromDegrees(30)));
        }
        foreach (Angle bad in new[] { Angle.Zero, Angle.FromDegrees(-10), Angle.RightAngle, Angle.FromRadians(Math.PI / 2), Angle.FromDegrees(120) })
            KernelAssert.Throws<ArgumentOutOfRangeException>(() => EdgeChamfer.DistanceAngle(edge, 1, bad));
        // A default spec has no edge, and the chamfer refuses it
        KernelAssert.Throws<ArgumentException>(() => box.Chamfer([default(EdgeChamfer)]));
    }

    [Fact]
    public void Fillets_are_cancelled_by_their_token()
    {
        using var source = new CancellationTokenSource();
        source.Cancel();
        Solid box = Solid.Box(10, 10, 10).Value;
        Assert.Throws<OperationCanceledException>(() => box.Fillet([box.AllEdges()[0]], 1, cancellationToken: source.Token));
    }

    [Fact]
    public void A_planar_face_has_its_corners_rounded_and_chamfered()
    {
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        ShapeWithHistory<Face> rounded = square.Fillet2D(square.AllVertices(), 2).Value;
        Assert.Equal(8, rounded.Shape.AllEdges().Length);
        Assert.Single(rounded.History.Generated(square.AllVertices()[0]));
        Assert.NotEmpty(rounded.History.Modified(square.AllEdges()[0]));
        Assert.Equal(5, square.Chamfer2D([square.AllVertices()[0]], 1).Value.Shape.AllEdges().Length);

        var tooLarge = square.Fillet2D([square.AllVertices()[0]], 50);
        Assert.False(tooLarge.IsSuccess);
        Assert.StartsWith("fillet.", tooLarge.Error!.Code.Value, StringComparison.Ordinal);
        KernelAssert.Throws<ArgumentException>(() => square.Fillet2D([Vertex.VertexAt(new Point3D(50, 50, 0))], 1));
    }

    [Fact]
    public void A_chamfer_that_fails_says_which_edges_and_why()
    {
        // OCCT #1632: a chamfer had no way to say which contours failed
        Shape cut = Solid.Sphere(5).Value.Shape.Cut(Solid.Box(5, 5, 5).Value.Shape).Value.Shape;
        Edge[] edges = [.. cut.AllEdges().Where(static e => !e.IsDegenerate)];
        Result<ShapeWithHistory<Shape>> chamfer = cut.Chamfer(edges, 2);
        Assert.True(chamfer.IsFailure);
        Assert.Equal(new DiagnosticCode("fillet.failed"), chamfer.Error!.Code);
        Assert.InRange(chamfer.Error.Shapes.Length, 1, edges.Length);
        Assert.All(chamfer.Error.Shapes, shape => Assert.Contains(edges, edge => edge.IsSame(shape.As<Edge>())));

        // Past the cut faces, quarter discs of 5, it's refused before ChFi3d, naming an edge and the face too narrow for it (decision 89624). No length is given: 5, said
        // till then, doesn't build (189604)
        Result<ShapeWithHistory<Shape>> past = cut.Chamfer(edges, 6);
        Assert.Equal(new DiagnosticCode("fillet.too-large"), past.Error!.Code);
        Assert.Contains("a face beside the edge is too narrow for it", past.Error.Message, StringComparison.Ordinal);
        Assert.False(past.Error.TryGetValue(DiagnosticValue.Limit, out _));
        Assert.Contains(past.Error.Shapes, shape => edges.Any(edge => edge.IsSame(shape)));
        Assert.True(cut.Chamfer(edges, 5).IsFailure);
    }

    [Fact]
    public void A_corner_chamfered_twice_is_a_plain_failure()
    {
        // OCCT #1431: a crash there, and an internal fault here
        Wire outline = Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)], closed: true).Value;
        Face face = Face.FromWire(outline).Value;
        Edge[] edges = [.. face.AllEdges()];
        Edge bottom = edges.First(static e => e.Bounds(optimal: false).Value.Maximum.Y < 1e-3), right = edges.First(static e => e.Bounds(optimal: false).Value.Minimum.X > 9.99);
        Assert.Equal(100 - 0.5, face.Chamfer2D([(bottom, right)], 1).Value.Shape.IntegrateArea().Value, 1e-9);
        Result<ShapeWithHistory<Face>> twice = face.Chamfer2D([(bottom, right), (bottom, right)], 1);
        Assert.True(twice.IsFailure);
        Assert.Equal(new DiagnosticCode("fillet.connection-error"), twice.Error!.Code);
    }

    // Decision 3113: a half disc's arc and diameter meet at both their ends. OCCT's chamfer of a pair of edges takes the
    // first end of the first edge they share, so the corner asked by its vertex was chamfered at the other end
    [Theory]
    [InlineData(5.0)]
    [InlineData(-5.0)]
    public void On_a_face_of_two_corners_a_2D_chamfer_is_at_the_corner_asked(double x)
    {
        Edge arc = Edge.Arc(new Circle3D(Frame3D.XY, 5), Angle.FromRadians(0), Angle.FromRadians(Math.PI)).Value;
        Edge diameter = Edge.Line(new Point3D(-5, 0, 0), new Point3D(5, 0, 0)).Value;
        Face face = Face.FromWire(Wire.FromEdges([arc, diameter]).Value).Value;
        Point3D asked = new(x, 0, 0), other = new(-x, 0, 0);
        Vertex corner = face.AllVertices().First(v => v.Point.IsNear(asked, 1e-9));
        Edge line = face.AllEdges().First(static e => e.Bounds(optimal: false).Value.Maximum.Y < 1e-6);
        Edge round = face.AllEdges().First(static e => e.Bounds(optimal: false).Value.Maximum.Y > 1);

        void AtTheCorner(Result<ShapeWithHistory<Face>> made, double alongLine)
        {
            Point3D[] points = [.. made.Value.Shape.AllVertices().Select(static v => v.Point)];
            Assert.Contains(points, p => p.IsNear(other, 1e-9));
            Assert.DoesNotContain(points, p => p.IsNear(asked, 1e-6));
            Assert.Contains(points, p => Math.Abs(p.Y) < 1e-9 && Math.Abs(p.DistanceTo(asked) - alongLine) < 1e-9);
        }

        AtTheCorner(face.Chamfer2D([corner], 1), 1);
        AtTheCorner(face.Chamfer2D([(corner, line)], 1, 0.5), 1);
        AtTheCorner(face.Chamfer2D([(corner, round)], 0.5, 1), 1);
        // A pair of edges meeting at both ends doesn't say which corner is meant
        Assert.Contains("meet at both their ends", Assert.ThrowsAny<ArgumentException>(() => face.Chamfer2D([(line, round)], 1)).Message);
    }

    // K-39: each failure of a 2D fillet or chamfer a caller can meet has its own code, says what was asked and why it
    // can't be done, and names the corner by where it is: never OCCT's status name or a shape's text ("VERTEX REVERSED")
    private static void SaysWhy(Result<ShapeWithHistory<Face>> made, string code, string message)
    {
        Assert.True(made.IsFailure);
        Assert.Equal(new DiagnosticCode(code), made.Error!.Code);
        Assert.Equal(message, made.Error.Message);
        foreach (string occt in (string[])["VERTEX", "REVERSED", "FORWARD", "Error", "NotAuthorized", "NotPlanar", "Connexion", "Unorientable"])
        {
            Assert.DoesNotContain(occt, made.Error.Message, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void A_2D_fillet_too_large_for_its_corner_says_so_and_where()
    {
        Face square = Face.FromWire(ConstructionTests.Square(10, z: 3)).Value;
        Vertex corner = square.AllVertices().First(static v => v.Point.IsNear(new Point3D(10, 0, 3), 1e-9));
        Result<ShapeWithHistory<Face>> made = square.Fillet2D([corner], 50);
        SaysWhy(made, "fillet.size-not-computed", "A fillet of radius 50 doesn't fit the corner at (10, 0, 3): no arc of that radius was found touching "
                + "both of its edges within their lengths, so the radius may be too large for them (a fillet or chamfer already made at an edge's other end leaves less of it).");
        Assert.True(made.Error!.Shapes[0].IsSame(corner));
    }

    [Fact]
    public void A_2D_fillet_of_a_corner_given_twice_says_the_first_replaced_it()
    {
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        Vertex corner = square.AllVertices().First(static v => v.Point.IsNear(new Point3D(10, 10, 0), 1e-9));
        SaysWhy(square.Fillet2D([corner, corner], 1), "fillet.connection-error", "The vertex at (10, 10, 0) isn't a corner of the face between two of its "
                + "edges, so a fillet of radius 1 can't be made there. A corner given twice is refused this way: the first fillet has already replaced it.");
    }

    [Fact]
    public void A_2D_fillet_where_the_edges_are_tangent_says_there_is_no_corner()
    {
        // A slot's end: the line along y = 0 runs on into the half circle about (10, 5) with the same tangent
        Wire slot = Wire.FromEdges([
            Edge.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value,
            Edge.Arc(new Circle3D(new Frame3D(new Point3D(10, 5, 0), Direction3D.UnitZ), 5), Angle.FromRadians(-Math.PI / 2), Angle.FromRadians(Math.PI / 2)).Value,
            Edge.Line(new Point3D(10, 10, 0), new Point3D(0, 10, 0)).Value,
            Edge.Line(new Point3D(0, 10, 0), new Point3D(0, 0, 0)).Value]).Value;
        Face face = Face.FromWire(slot).Value;
        Vertex smooth = face.AllVertices().First(static v => v.Point.IsNear(new Point3D(10, 0, 0), 1e-9));
        SaysWhy(face.Fillet2D([smooth], 1), "fillet.tangency-error",
                "The edges at the corner at (10, 0, 0) meet smoothly, tangent to each other, so there is no corner there for a fillet of radius 1 to take off.");
    }

    [Fact]
    public void A_2D_fillet_beside_an_ellipse_says_only_lines_and_arcs_are_joined()
    {
        // Half an ellipse closed by its major axis: the corner at (10, 0, 0) is a right angle, but one of its edges is elliptic
        Edge half = Edge.FromCurve(new EllipseCurve3D(Frame3D.XY, 10, 5), new Interval(0, Math.PI)).Value;
        Face face = Face.FromWire(Wire.FromEdges([half, Edge.Line(new Point3D(-10, 0, 0), new Point3D(10, 0, 0)).Value]).Value).Value;
        Vertex corner = face.AllVertices().First(static v => v.Point.IsNear(new Point3D(10, 0, 0), 1e-9));
        SaysWhy(face.Chamfer2D([corner], 1), "fillet.unsupported-edge", "A chamfer of 1 can't be made at the corner at (10, 0, 0): a 2D fillet or chamfer "
                + "joins only straight lines and circular arcs, and not one it has made itself, but an edge there is another kind of curve, or a fillet or chamfer already.");
    }

    [Fact]
    public void A_2D_fillet_of_a_curved_face_says_it_needs_a_plane()
    {
        Solid cylinder = Solid.Cylinder(5, 10).Value;
        Face side = cylinder.AllFaces().First(static f => f.TryGetSurface(out Surface? s) && s is CylindricalSurface);
        SaysWhy(side.Fillet2D([side.AllVertices()[0]], 1), "fillet.not-planar", "The face isn't planar, and a 2D fillet or chamfer rounds or cuts corners "
                + "only within a plane, so a fillet of radius 1 can't be made on it. A solid's edges are filleted or chamfered in 3D.");
    }

    [Fact]
    public void A_2D_fillet_at_a_discs_seam_says_there_is_no_corner()
    {
        // A cylinder's end has one edge, its circle, closed at one vertex: ChFi2d found no arc there, and the message said
        // the radius was too large (K-39, round 2)
        Solid cylinder = Solid.Cylinder(5, 10).Value;
        Face disc = cylinder.AllFaces().First(static f => f.TryGetSurface(out Surface? s) && s is PlaneSurface && f.AllVertices()[0].Point.Z > 5);
        SaysWhy(disc.Fillet2D([disc.AllVertices()[0]], 1), "fillet.connection-error", "The vertex at (5, 0, 10) is the seam of a closed edge of the face, "
                + "where the edge meets itself, not a corner between two of its edges, so a fillet of radius 1 can't be made there.");
    }

    [Fact]
    public void A_2D_fillet_or_chamfer_too_small_to_build_names_a_size_shown_to_build()
    {
        // On a square's corner a radius of 1e-9 failed with "command not done", and one of 1e-12 was built with an arc
        // shorter than the tolerance; a chamfer of 1e-10 made an invalid face (decision 2884)
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        Vertex corner = square.AllVertices().First(static v => v.Point.IsNear(new Point3D(10, 0, 0), 1e-9));
        SaysWhy(square.Fillet2D([corner], 1e-9), "fillet.too-small", "A fillet of radius 1E-09 is too small to build at the corner at (10, 0, 0): the "
                + "kernel couldn't build its edges so near the corner. A radius of 1E-07 was shown to build there.");
        SaysWhy(square.Fillet2D([corner], 1e-12), "fillet.too-small", "A fillet of radius 1E-12 is too small to build at the corner at (10, 0, 0): the "
                + "arc it makes would be 1.57E-12 long, shorter than the kernel's tolerance of 1E-07. A radius of 1E-07 was shown to build there.");
        Assert.True(square.Fillet2D([corner], 1e-7).IsSuccess);
        SaysWhy(square.Chamfer2D([corner], 1e-10), "fillet.too-small", "A chamfer of 1E-10 is too small to build at the corner at (10, 0, 0): the "
                + "edge it makes would be 1.41E-10 long, shorter than the kernel's tolerance of 1E-07. A chamfer of 1E-07 was shown to build there.");
        Assert.True(square.Chamfer2D([corner], 1e-7).IsSuccess);

        // The corner named is the one too small, not the first given
        Vertex other = square.AllVertices().First(static v => v.Point.IsNear(new Point3D(0, 0, 0), 1e-9));
        Result<ShapeWithHistory<Face>> two = square.Fillet2D([other, corner], 1e-12);
        Assert.Equal(FilletDiagnostics.TooSmall, two.Error!.Code);
        Assert.True(two.Error.Shapes[0].IsSame(other));
    }

    [Fact]
    public void A_2D_chamfer_at_a_discs_seam_fails_as_the_fillet_does()
    {
        Solid cylinder = Solid.Cylinder(5, 10).Value;
        Face disc = cylinder.AllFaces().First(static f => f.TryGetSurface(out Surface? s) && s is PlaneSurface && f.AllVertices()[0].Point.Z > 5);
        SaysWhy(disc.Chamfer2D([disc.AllVertices()[0]], 1), "fillet.connection-error", "The vertex at (5, 0, 10) is the seam of a closed edge of the face, "
                + "where the edge meets itself, not a corner between two of its edges, so a chamfer of 1 can't be made there.");
    }

    [Fact]
    public void A_2D_fillet_or_chamfer_that_all_but_uses_an_edge_up_says_so_and_names_the_edge()
    {
        // OCCT's check called each of these an unorientable face; none is a size too small (decision 2884, round 4). At one
        // corner of the square the radius all but uses up both its edges
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        Vertex corner = square.AllVertices().First(static v => v.Point.IsNear(new Point3D(10, 0, 0), 1e-9));
        const string Code = "fillet.leaves-sliver";
        SaysWhy(square.Fillet2D([corner], 9.99999995), Code, "A fillet of radius 9.99999995 would leave only 5E-08 of the edge from (0, 0, 0) to (10, 0, 0), "
                + "less than the kernel's tolerance of 1E-07, as the fillet all but uses that edge up. A size that uses the edge up exactly, or leaves more of it, may build. "
                + "It would do the same to 1 more edge.");
        SaysWhy(square.Chamfer2D([corner], 9.99999995), Code, "A chamfer of 9.99999995 would leave only 5E-08 of the edge from (0, 0, 0) to (10, 0, 0), "
                + "less than the kernel's tolerance of 1E-07, as the chamfer all but uses that edge up. A smaller chamfer, leaving more of the edge, may build. "
                + "It would do the same to 1 more edge.");
        Result<ShapeWithHistory<Face>> all = square.Fillet2D(square.AllVertices(), 4.99999999);
        Assert.Equal(new DiagnosticCode(Code), all.Error!.Code);
        Assert.StartsWith("A fillet of radius 4.99999999 would leave only 2E-08 of the edge from", all.Error.Message, StringComparison.Ordinal);
        Assert.EndsWith("as the fillets at its two ends all but meet. A size that uses the edge up exactly, or leaves more of it, may build. It would do the same to 3 more edges.",
                        all.Error.Message, StringComparison.Ordinal);
        Assert.Equal(4, all.Error.Shapes.Length);
        Assert.True(all.TryGetInvalid(out _));
        Assert.Equal(new DiagnosticCode(Code), square.Chamfer2D(square.AllVertices(), 4.99999999).Error!.Code);
        Face rectangle = Face.FromWire(Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 2, 0), new(0, 2, 0)], closed: true).Value).Value;
        SaysWhy(rectangle.Fillet2D([.. rectangle.AllVertices().Where(static v => v.Point.X > 5)], 0.99999999), Code, "A fillet of radius 0.99999999 would "
                + "leave only 2E-08 of the edge from (10, 0, 0) to (10, 2, 0), less than the kernel's tolerance of 1E-07, as the fillets at its two ends all but "
                + "meet. A size that uses the edge up exactly, or leaves more of it, may build.");

        // and a fillet using the edge up exactly builds, as the message says may; a chamfer doing so is refused, saying why
        Assert.True(square.Fillet2D([corner], 10).IsSuccess);
        Assert.True(square.Fillet2D(square.AllVertices(), 5).IsSuccess);
        Result<ShapeWithHistory<Face>> exact = square.Chamfer2D([corner], 10);
        Assert.Equal(new DiagnosticCode(Code), exact.Error!.Code);
        Assert.StartsWith("A chamfer of 10 would use up the edge from (0, 0, 0) to (10, 0, 0) exactly, which a 2D chamfer can't: the face it makes is left "
                          + "open there, two of its vertices at one point unjoined. A smaller chamfer, leaving more of the edge, may build.", exact.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_2D_chamfer_past_an_edge_by_less_than_the_tolerance_says_it_overruns()
    {
        // Round 5: a size past the edge's length by less than the tolerance gets past the refusal of a chamfer too long, and
        // was said to "leave only" some of the edge
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        Vertex corner = square.AllVertices().First(static v => v.Point.IsNear(new Point3D(10, 0, 0), 1e-9));
        foreach (double size in (double[])[10.00000001, 10.0000001])
        {
            Result<ShapeWithHistory<Face>> past = square.Chamfer2D([corner], size);
            Assert.Equal(FilletDiagnostics.LeavesSliver, past.Error!.Code);
            Assert.Contains("past the far end of the edge from", past.Error.Message, StringComparison.Ordinal);
            Assert.DoesNotContain("leave only", past.Error.Message, StringComparison.Ordinal);
            Assert.DoesNotContain("Unorientable", past.Error.Message, StringComparison.Ordinal);
        }
        Assert.Equal("A chamfer of 10.00000001 would end 1E-08 past the far end of the edge from (0, 0, 0) to (10, 0, 0), within the kernel's tolerance "
                     + "of 1E-07, so it can't be told whether it uses the edge up. A smaller chamfer, leaving more of the edge, may build. It would do the same to "
                     + "1 more edge.", square.Chamfer2D([corner], 10.00000001).Error!.Message);

        Face rectangle = Face.FromWire(Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 2, 0), new(0, 2, 0)], closed: true).Value).Value;
        Face l = Face.FromWire(Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 5, 0), new(5, 5, 0), new(5, 10, 0), new(0, 10, 0)], closed: true).Value).Value;
        foreach ((Face face, Vertex[] corners, double size) in new (Face, Vertex[], double)[]
                 {
                     (square, [.. square.AllVertices()], 5.00000005),
                     (rectangle, [.. rectangle.AllVertices().Where(static v => v.Point.X > 5)], 1.00000001),
                     (l, [.. l.AllVertices()], 2.500000025),
                 })
        {
            Result<ShapeWithHistory<Face>> overlap = face.Chamfer2D(corners, size);
            Assert.Equal(FilletDiagnostics.LeavesSliver, overlap.Error!.Code);
            Assert.Contains("would overlap the chamfer at the other end of the edge from", overlap.Error.Message, StringComparison.Ordinal);
            Assert.DoesNotContain("leave only", overlap.Error.Message, StringComparison.Ordinal);
        }

        // An amount just under the tolerance is printed as under it, not rounded up to it
        Result<ShapeWithHistory<Face>> under = square.Fillet2D([corner], 10 - 9.99e-8);
        Assert.Equal(FilletDiagnostics.LeavesSliver, under.Error!.Code);
        Assert.Contains("would leave only 9.99", under.Error.Message, StringComparison.Ordinal);
    }
}
