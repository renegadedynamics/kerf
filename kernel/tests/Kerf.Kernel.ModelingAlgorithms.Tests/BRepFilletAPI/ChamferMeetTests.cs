// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using Kerf.Tests.Shared;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Chamfers whose corner ChFi3d can't build, built with their faces carried on until they meet (unit 15U): the corpus's
/// shapes, each ChFi3d's failure first, then the public chamfer's result and its proof, read from the result alone.
/// </summary>
public class ChamferMeetTests
{
    // The tests of what the path builds run without the wall-clock limit, so a loaded machine (the gate's suites side by
    // side) can't turn a build into fillet.timed-out; the limit's own tests set theirs
    private static readonly ChamferOptions NoLimit = new() { Timeout = Timeout.InfiniteTimeSpan };

    private static Shape Read(string name)
    {
        using Stream stream = typeof(ChamferMeetTests).Assembly.GetManifestResourceStream($"BRepFilletAPI.Issues.{name}.brep")
                              ?? throw new InvalidOperationException(name);
        BrepTools.Read(out Shape shape, new StreamReader(stream));
        return shape;
    }

    private static Edge EdgeBetween(Shape shape, Point3D a, Point3D b) =>
        shape.AllEdges().Single(e => e.AllVertices().Length == 2
                                     && e.AllVertices().Any(v => v.Point.DistanceTo(a) < 1e-5)
                                     && e.AllVertices().Any(v => v.Point.DistanceTo(b) < 1e-5));

    // OCCT's 8_J1.draw: an open shell of three Bézier faces, a floor at about z 0.3 with a quadrant cut out, and two walls
    // standing on the cut's edges, meeting at a convex corner. The two concave edges where the walls stand are chamfered;
    // ChFi3d fails at the corner, where the chamfers wrap round the walls' corner and meet (chamfer/*_complex/B5 to B7)
    private static readonly Point3D Corner = new(-0.0722033, -0.0230087, 0.307218);

    private static (Shape Shell, Edge Along, Edge Across, Face Floor) EightJ1()
    {
        Shape shell = Read("chamfer-8_J1");
        Edge along = EdgeBetween(shell, new Point3D(-0.0752354, -0.514541, 0.322338), Corner);
        Edge across = EdgeBetween(shell, new Point3D(-0.606778, 0.0116437, 0.226719), Corner);
        Face floor = shell.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(along)) && f.AllEdges().Any(e => e.IsSame(across)));
        return (shell, along, across, floor);
    }

    // The corpus's seven, six of them different: a distance and an angle, two distances, and one distance (equal_dist_complex/B7
    // is B5 again), the distances first on the floor
    public static TheoryData<string, double, double?, double?, double, double?, double?> Corners => new()
    {
        { "dist_angle_complex/B5", 0.1, null, 60, 0.06, null, 60 },
        { "dist_angle_complex/B6", 0.08, null, 60, 0.06, null, 60 },
        { "dist_angle_complex/B7", 0.1, null, 30, 0.08, null, 30 },
        { "dist_dist_complex/B6", 0.1, 0.2, null, 0.1, 0.2, null },
        { "dist_dist_complex/B7", 0.1, 0.11, null, 0.2, 0.21, null },
        { "equal_dist_complex/B5", 0.1, null, null, 0.2, null, null },
    };

    [Theory]
    [MemberData(nameof(Corners))]
    public void Two_chamfers_round_a_corner_of_an_open_shell_are_carried_on_until_they_meet(string corpusCase, double d1, double? e1, double? a1,
                                                                                       double d2, double? e2, double? a2)
    {
        (Shape shell, Edge along, Edge across, Face floor) = EightJ1();
        EdgeChamfer[] specs =
        [
            Spec(along, d1, e1, a1, floor),
            Spec(across, d2, e2, a2, floor),
        ];

        // ChFi3d alone fails at the corner
        MakeChamfer native = Native(shell, specs);
        native.Build();
        Assert.False(native.IsDone, corpusCase);
        Assert.Equal(1, native.InternalBuilder().FaultyVertexCount);

        Shape made = shell.Chamfer(specs, NoLimit).Value.Shape;
        Assert.Equal(ShapeKind.Shell, made.Type);
        Assert.True(made.Validate().IsValid, corpusCase);
        Assert.Equal(5, made.AllFaces().Length); // the three faces cut back, and the two chamfers
        // the proof, of the result alone: its free edges the input's or a chamfer's ends, the contacts at the specs
        Assert.True(ChamferMeet.Proved(shell, made, specs, [floor, floor], native, 1e-4), corpusCase);
        Assert.Null(EdgeCrossings.Problem(shell, made, "The chamfer's result", FilletDiagnostics.SelfIntersecting));
    }

    // chamfer/equal_dist_sequence/B4, its third step: a chamfer of 0.2 whose end runs over the two chamfers of 0.05 made before
    // it and the face at the end; ChFi3d built it invalid, and since unit 15S fails at its corner
    [Fact]
    public void A_chamfer_whose_end_runs_over_three_faces_is_built()
    {
        Shape shape = Read("chamfer-B4-step3");
        Edge edge = EdgeBetween(shape, new Point3D(-0.0210811, -0.603933, -1.23162), new Point3D(-0.0206116, -0.587177, -0.554159));
        EdgeChamfer[] specs = [EdgeChamfer.Symmetric(edge, 0.2)];
        MakeChamfer native = Native(shape, specs);
        native.Build();
        Assert.False(native.IsDone);

        Shape made = shape.Chamfer(specs, NoLimit).Value.Shape;
        Assert.True(made.Validate().IsValid);
        Assert.Equal(6, made.AllFaces().Length);
        Face first = shape.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)));
        Assert.True(ChamferMeet.Proved(shape, made, specs, [first], native, 1e-4));
    }

    // chamfer/dist_dist_sequence/B7 and equal_dist_sequence/B5, their second step on 8_J1: the first wall's foot was chamfered
    // in the first step, and now the second wall's foot, whose contact on the wall runs onto the walls' convex edge before
    // the corner, where the corner's other edges are one convex and one concave (decision 2144). ChFi3d fails; unit 15U2
    // builds it from the faces' formula there, floor or else (the wall or this chamfer) and (the other wall or its chamfer),
    // with the other wall and its chamfer carried on past their edges, so the new chamfer ends against both
    [Theory]
    [InlineData(0.2, 0.21)]
    [InlineData(0.2, null)]
    public void A_corner_of_convex_and_concave_edges_is_built_with_the_faces_beside_it_carried_on(double distance, double? second)
    {
        Shape shape = Read("chamfer-B5-step2");
        Edge edge = EdgeBetween(shape, new Point3D(-0.606778, 0.0116437, 0.226719), Corner);
        Face floor = shape.AllFaces().Single(f => f.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(0.473048, 0.5374, 0.308257)) < 1e-5));
        EdgeChamfer[] specs = [second is { } s ? EdgeChamfer.Distances(edge, distance, s, floor) : EdgeChamfer.Symmetric(edge, distance)];
        MakeChamfer native = Native(shape, specs);
        native.Build();
        Assert.False(native.IsDone);

        Result<ShapeWithHistory<Shape>> made = shape.Chamfer(specs, NoLimit);
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Shape result = made.Value.Shape;
        Assert.Equal(ShapeKind.Shell, result.Type);
        Assert.True(result.Validate().IsValid);
        Assert.Equal(5, result.AllFaces().Length); // the four faces, two of them carried on, and the chamfer
        Assert.True(ChamferMeet.Proved(shape, result, specs, [floor], native, 1e-4));
        Assert.Null(EdgeCrossings.Problem(shape, result, "The chamfer's result", FilletDiagnostics.SelfIntersecting));
        AssertCarriedOn(shape, result, edge);
    }

    // chamfer/dist_dist_sequence/B9 and equal_dist_sequence/B9, their second step on OCCT's 4_L1.draw: a tilted floor, two walls
    // meeting at a convex edge, the foot of one chamfered in the first step; now the other's foot, a chamfer of 1 on the floor
    // and 1.2 on the wall (B9) or 1.1 (equal), whose contact on the wall runs onto the walls' edge before the corner
    [Theory]
    [InlineData(1.0, 1.2)]
    [InlineData(1.1, null)]
    public void The_same_corner_on_4_L1_is_built(double distance, double? second)
    {
        Shape shape = Read("chamfer-4_L1-step2");
        Edge edge = EdgeBetween(shape, new Point3D(3.33333, 5, 0.5), new Point3D(3.33333, 10, 1));
        Face floor = shape.AllFaces().Single(f => f.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(10, 0, 0)) < 1e-5));
        EdgeChamfer[] specs = [second is { } s ? EdgeChamfer.Distances(edge, distance, s, floor) : EdgeChamfer.Symmetric(edge, distance)];
        MakeChamfer native = Native(shape, specs);
        native.Build();
        Assert.False(native.IsDone);

        Result<ShapeWithHistory<Shape>> made = shape.Chamfer(specs, NoLimit);
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Shape result = made.Value.Shape;
        Assert.True(result.Validate().IsValid);
        Assert.Equal(5, result.AllFaces().Length);
        Assert.True(ChamferMeet.Proved(shape, result, specs, [floor], native, 1e-4));
        Assert.Null(EdgeCrossings.Problem(shape, result, "The chamfer's result", FilletDiagnostics.SelfIntersecting));
        AssertCarriedOn(shape, result, edge);
    }

    // The two faces at the corner that aren't the chamfered edge's are carried on past their edges: each is one face of the
    // result, on a surface through all of the input face's vertices, and larger than in the input, as the chamfer ends against it
    private static void AssertCarriedOn(Shape input, Shape result, Edge edge)
    {
        Face[] beside = [.. input.AllFaces().Where(f => !f.AllEdges().Any(e => e.IsSame(edge)))];
        Assert.Equal(2, beside.Length);
        foreach (Face face in beside)
        {
            Face[] same = [.. result.AllFaces().Where(f => face.AllVertices().All(v => OnSurface(f, v.Point)))];
            Assert.Single(same);
            Assert.True(same[0].IntegrateArea().Value > face.IntegrateArea().Value * (1 + 1e-4), $"{same[0].IntegrateArea().Value} against {face.IntegrateArea().Value}");
        }
    }

    private static bool OnSurface(Face face, Point3D p)
    {
        var projection = new ProjectPointOnSurface(p, Tool.Surface(face)!);
        return projection.NbPoints() > 0 && projection.LowerDistance() < 1e-6;
    }

    // chamfer/dist_dist_sequence/A5, its failing step: a solid of 39 faces, mostly planes, an edge between two of them chamfered
    // by 0.03 and 0.06. ChFiKPart makes the chamfer's stripes planes, and at the edge's foot, where an earlier chamfer's face
    // rises out of one of the two across a concave edge, ChFi3d fails. Unit 15U3 takes the planes as patches over their
    // contacts, builds the foot from its faces' formula, and proves the solid by its volume, the foot's box by that formula
    [Fact]
    public void A_chamfer_whose_stripes_are_planes_is_built_on_a_solid_at_a_corner_of_convex_and_concave_edges()
    {
        Shape shape = Read("chamfer-A5-step");
        Edge edge = EdgeBetween(shape, new Point3D(0.365923, 0.301923, 0.365334), new Point3D(0.365923, 0.301923, -0.185155));
        Face[] two = [.. shape.AllFaces().Where(f => f.AllEdges().Any(e => e.IsSame(edge)))];
        Face reference = two.Single(f => f.AllVertices().Any(v => v.Point.Y > 0.32)); // the face the 0.03 is on
        EdgeChamfer[] specs = [EdgeChamfer.Distances(edge, 0.03, 0.06, reference)];
        MakeChamfer native = Native(shape, specs);
        native.Build();
        Assert.False(native.IsDone);

        Result<ShapeWithHistory<Shape>> made = shape.Chamfer(specs, NoLimit);
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Shape result = made.Value.Shape;
        Assert.Equal(ShapeKind.Solid, result.AllSolids().Single().Type);
        Assert.True(result.Validate().IsValid);
        Assert.Equal(39, result.AllFaces().Length); // the chamfer's face, and one of the input's gone under it
        Assert.True(ChamferMeet.Proved(shape, result, specs, [reference], native, 1e-4));
        Assert.Null(EdgeCrossings.Problem(shape, result, "The chamfer's result", FilletDiagnostics.SelfIntersecting));

        // What's taken off is the prism of the two distances along the edge and the one that runs on from it to the foot,
        // 0.5805 long together (5.2244e-4), less what the earlier chamfer's material keeps of it over the last 0.069 at the foot
        var exact = new MassOptions { Tolerance = 1e-8 };
        double removed = MeasureOperations.IntegrateVolume(shape, exact).Value - MeasureOperations.IntegrateVolume(result, exact).Value;
        Assert.Equal(5.01745e-4, removed, 1e-8);
    }

    // chamfer/dist_angle_complex/C1 and dist_dist_complex/C1: OCCT's CCH_001_qhff.rle, a solid of six faces about 0.3 across and
    // 0.1 high, its top and bottom B-spline faces, the four edges of each chamfered by 0.008 to 0.015. Every edge is convex,
    // and ChFi3d fails at a corner. Its stripes along the long curved edges are off their distances too (0.0104 to 0.0147
    // where 0.01 is asked, in native OCCT as here): ChFi3d walks along a guide it has smoothed to C2 through 101 points to
    // 1e-3, whatever the solid's size. Unit 15U4 asks the stripes again along guides kept to their edges, carries them on
    // until they meet, and proves the solid by its volume, its eight corners' boxes cut down to the room they have
    [Theory]
    [InlineData(false, 5.6464939e-5)]
    [InlineData(true, 7.8351674e-5)]
    public void A_small_solid_whose_guides_ChFi3d_smooths_off_their_edges_is_built_and_proved_by_volume(bool angles, double removed)
    {
        Shape shape = Read("chamfer-C1");
        Point3D a0 = new(-0.118375, -0.14323, 0.0273519), a1 = new(-0.118375, -0.14323, 0.127352), b0 = new(0.168673, 0, 0.0273711), b1 = new(0.168673, 0, 0.127371);
        Point3D c0 = new(-0.0361931, -0.0437927, 0.0609999), c1 = new(-0.0361931, -0.0437927, 0.161), d0 = new(0.0750001, 0, 0.061), d1 = new(0.0750001, 0, 0.161);
        Face With(params Point3D[] points) =>
            shape.AllFaces().Single(f => points.All(p => f.AllVertices().Any(v => v.Point.DistanceTo(p) < 1e-5)));
        Face top = With(a1, b1, c1, d1), bottom = With(a0, b0, c0, d0);
        Face Side(Edge edge) => shape.AllFaces().Single(f => !f.IsSame(top) && !f.IsSame(bottom) && f.AllEdges().Any(e => e.IsSame(edge)));

        // The top's four edges from the top, then the bottom's from their side faces: a distance and 30 or 60 degrees, or two
        // distances
        (Point3D From, Point3D To, bool Top, double Distance, double Second, double Degrees)[] asked =
        [
            (a1, b1, true, 0.01, 0.006, 30), (a1, c1, true, 0.008, 0.006, 30), (c1, d1, true, 0.01, 0.012, 60), (b1, d1, true, 0.015, 0.012, 60),
            (a0, b0, false, 0.01, 0.006, 30), (a0, c0, false, 0.008, 0.006, 30), (c0, d0, false, 0.01, 0.012, 60), (b0, d0, false, 0.008, 0.012, 60),
        ];
        EdgeChamfer[] specs = [.. asked.Select(x =>
        {
            Edge edge = EdgeBetween(shape, x.From, x.To);
            return Spec(edge, x.Distance, angles ? null : x.Second, angles ? x.Degrees : null, x.Top ? top : Side(edge));
        })];
        Face[] references = [.. specs.Select(static s => s.ReferenceFace!.Value)];
        MakeChamfer native = Native(shape, specs);
        native.Build();
        Assert.False(native.IsDone);

        Result<ShapeWithHistory<Shape>> made = shape.Chamfer(specs, NoLimit);
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Shape result = made.Value.Shape;
        Assert.Equal(ShapeKind.Solid, result.AllSolids().Single().Type);
        Assert.True(result.Validate().IsValid);
        Assert.Equal(14, result.AllFaces().Length); // the six faces and the eight chamfers
        // each chamfer's contacts on both of its edge's faces, at the specs
        int[,] contacts = ChamferMeet.CheckedContacts(shape, result, specs, references, native, 1e-4)!;
        Assert.Equal(8, contacts.GetLength(0));
        Assert.All(contacts.Cast<int>(), static n => Assert.InRange(n, 15, 19));
        Assert.Null(EdgeCrossings.Problem(shape, result, "The chamfer's result", FilletDiagnostics.SelfIntersecting));
        var exact = new MassOptions { Tolerance = 1e-8 };
        Assert.Equal(removed, MeasureOperations.IntegrateVolume(shape, exact).Value - MeasureOperations.IntegrateVolume(result, exact).Value, 2e-9);
    }

    // The same solid's long top edge chamfered alone, 0.01 on the top and 0.006 on the side: ChFi3d builds it, valid, with its
    // contact on the top 0.0104 to 0.0147 from the edge, as native OCCT does, along the guide it smoothed. That was returned
    // as a success. The public chamfer now sees the stripe off its distance and has ChFi3d build it along the edge itself
    [Fact]
    public void A_chamfer_ChFi3d_builds_off_its_distance_along_a_smoothed_guide_is_built_along_its_edge()
    {
        Shape shape = Read("chamfer-C1");
        Edge edge = EdgeBetween(shape, new Point3D(-0.118375, -0.14323, 0.127352), new Point3D(0.168673, 0, 0.127371));
        Face top = shape.AllFaces().Single(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(0.0750001, 0, 0.161)) < 1e-5));
        EdgeChamfer[] specs = [EdgeChamfer.Distances(edge, 0.01, 0.006, top)];
        MakeChamfer native = Native(shape, specs);
        native.Build();
        Assert.True(native.IsDone);
        Assert.True(native.Shape().Validate().IsValid);
        Assert.True(ChamferMeet.OffItsEdges(shape, native, specs, [top]));
        Assert.False(ChamferMeet.Proved(shape, native.Shape(), specs, [top], native, 1e-4)); // OCCT's own, off its distance

        Result<ShapeWithHistory<Shape>> made = shape.Chamfer(specs, NoLimit);
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Shape result = made.Value.Shape;
        Assert.True(result.Validate().IsValid);
        Assert.Equal(7, result.AllFaces().Length);
        Assert.True(ChamferMeet.Proved(shape, result, specs, [top], native, 1e-4));
    }

    // chamfer/dist_dist_sequence/B8, its third step: the foot of a wall chamfered by 0.2 where the wall meets the first step's
    // bevel of the walls' corner, 15 degrees from the wall. The corner's formula bounds a region with no contact on the floor
    // at 0.2 (decision 2238), which isn't the chamfer asked, so nothing is returned: the owner's ruling for 0.6.0 is that it
    // fails, as ChFi3d does, and says so
    [Fact]
    public void A_chamfer_that_ends_where_its_wall_turns_away_by_less_than_a_right_angle_fails_and_says_so()
    {
        Shape shape = Read("chamfer-B8-step3");
        Edge edge = EdgeBetween(shape, new Point3D(-0.606778, 0.0116437, 0.226719), new Point3D(-0.271909, -0.02926, 0.288136));
        Face floor = shape.AllFaces().Single(f => f.AllVertices().Any(v => v.Point.DistanceTo(new Point3D(0.473048, 0.5374, 0.308257)) < 1e-5));
        EdgeChamfer[] specs = [EdgeChamfer.Distances(edge, 0.2, 0.2, floor)];
        MakeChamfer native = Native(shape, specs);
        native.Build();
        Assert.False(native.IsDone);

        Result<ShapeWithHistory<Shape>> made = shape.Chamfer(specs, NoLimit);
        Assert.False(made.IsSuccess);
        Assert.False(made.TryGetInvalid(out _));
        Assert.Equal(FilletDiagnostics.Failed, made.Error!.Code);
        Assert.Contains("couldn't be built", made.Error.Message, StringComparison.Ordinal);
    }

    // A cube's top chamfered on its four edges by more than half its width: each plane takes the others' contacts on the top
    // away. What the fuse would bound, a pyramid on a block, isn't the chamfer asked, and the path isn't taken (unit 15U3). At
    // half its width, 5, the contacts meet at the top's centre, and that is the chamfer, built by its planes (unit 18C)
    [Theory]
    [InlineData(5.5)]
    [InlineData(6.0)]
    public void Planes_that_take_each_others_contacts_away_arent_built(double length)
    {
        Shape cube = new MakeBox(10, 10, 10).Shape();
        EdgeChamfer[] specs = [.. cube.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9)).Select(e => EdgeChamfer.Symmetric(e, length))];
        Assert.Equal(4, specs.Length);
        Assert.False(cube.Chamfer(specs, NoLimit).IsSuccess);
    }

    // The proof itself refuses that pyramid (unit 15U4; decision 2240): a block of 4 with a pyramid of 5 on it is what the four
    // planes of a chamfer of 6 bound, each plane's contact on the cube's side at its 6 and none of them with a contact on
    // the top, which is gone. The proof counted contacts on either of an edge's faces and passed it; it asks five on each
    // side of a contour now. The same cube chamfered by 2, which ChFi3d builds, has both and passes
    [Fact]
    public void The_proof_refuses_a_chamfer_that_has_lost_one_whole_contact()
    {
        Shape cube = new MakeBox(10, 10, 10).Shape();
        EdgeChamfer[] Top(double length) =>
            [.. cube.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9)).Select(e => EdgeChamfer.Symmetric(e, length))];
        Face[] References(EdgeChamfer[] specs) => [.. specs.Select(s => cube.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(s.Edge))))];

        var pyramid = new ThruSections(true, true);
        pyramid.AddWire(new MakePolygon(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0), true).Wire());
        pyramid.AddWire(new MakePolygon(new Point3D(0, 0, 4), new Point3D(10, 0, 4), new Point3D(10, 10, 4), new Point3D(0, 10, 4), true).Wire());
        pyramid.AddVertex(new MakeVertex(new Point3D(5, 5, 9)).Vertex());
        pyramid.Build();
        Shape lost = pyramid.Shape();
        Assert.True(lost.Validate().IsValid);
        Assert.Equal(400 + (500.0 / 3), MeasureOperations.IntegrateVolume(lost, new MassOptions { Tolerance = 1e-8 }).Value, 1e-6);
        EdgeChamfer[] six = Top(6);
        Assert.False(ChamferMeet.Proved(cube, lost, six, References(six), Native(cube, six), 1e-4));

        EdgeChamfer[] two = Top(2);
        MakeChamfer native = Native(cube, two);
        native.Build();
        Assert.True(native.IsDone);
        Assert.True(ChamferMeet.Proved(cube, native.Shape(), two, References(two), native, 1e-4));
    }

    // The volume proof's sections for a chamfer of two distances, and of a distance and an angle (unit 15U3), on a box's edge:
    // a triangle of the two distances, or of the distance and its tangent's share of it, along the edge
    [Theory]
    [InlineData(0.3, 0.7, null)]
    [InlineData(0.7, 0.3, null)]
    [InlineData(0.4, null, 30.0)]
    [InlineData(0.4, null, 60.0)]
    public void The_sections_along_an_edge_take_two_distances_or_a_distance_and_an_angle(double distance, double? second, double? degrees)
    {
        Shape box = new MakeBox(10, 10, 10).Shape();
        Face[] faces = [.. box.AllFaces()];
        Edge edge = EdgeBetween(box, new Point3D(0, 0, 0), new Point3D(0, 0, 10));
        Face[] two = [.. faces.Where(f => f.AllEdges().Any(e => e.IsSame(edge)))];
        double other = second ?? distance * Math.Tan(degrees!.Value * Math.PI / 180);
        foreach (Face reference in two)
        {
            double? swept = ChamferMeet.SweptVolume(faces, edge, distance, second, degrees * Math.PI / 180, reference);
            Assert.Equal(0.5 * distance * other * 10, swept!.Value, 1e-9);
        }
    }

    // A caller who leaves the check out asks for what ChFi3d makes, and it made nothing
    [Fact]
    public void Without_the_check_the_path_isnt_taken()
    {
        (Shape shell, Edge along, Edge across, Face floor) = EightJ1();
        Result<ShapeWithHistory<Shape>> made = shell.Chamfer([EdgeChamfer.DistanceAngle(along, 0.1, Angle.FromRadians(Math.PI / 3), floor),
                                                   EdgeChamfer.DistanceAngle(across, 0.06, Angle.FromRadians(Math.PI / 3), floor)],
                                                  new ChamferOptions { CheckResult = false });
        Assert.False(made.IsSuccess);
    }

    // A loft from a 10 by 10 square to a circle of radius 4, 10 above (reliability.md's island 3), every edge chamfered. At
    // each top vertex the rim's two arcs are tangent and so are the side faces: ChFi3d's corner of three chamfers fails, and
    // its side stripes are off the length where they meet their faces at a narrow angle. Unit 15V's bands of Kerf's own (the
    // rim one band through its vertices, the sides solved where they lie) build it, valid, at the lengths, without crossings
    // and of the volume the sections give, and the public chamfer returns it (decision 2179). Its 11 to 14 s can pass the
    // default 20 on a loaded machine, so the limit is raised (decision 2185)
    [Fact]
    public void A_loft_whose_side_faces_turn_tangent_at_its_top_corners_is_built_with_kerfs_own_bands()
    {
        const double length = 0.2;
        Shape loft = Loft();
        Edge[] edges = [.. loft.AllEdges()];
        EdgeChamfer[] specs = [.. edges.Select(e => EdgeChamfer.Symmetric(e, length))];
        Face[] references = [.. edges.Select(e => loft.AllFaces().First(f => f.AllEdges().Any(x => x.IsSame(e))))];
        MakeChamfer native = Native(loft, specs);
        native.Build();
        Assert.True(!native.IsDone || !native.Shape().Validate().IsValid);

        Result<ShapeWithHistory<Shape>> chamfered = loft.Chamfer(edges, length, new ChamferOptions { Timeout = TimeSpan.FromMinutes(10) });
        Assert.True(chamfered.IsSuccess, chamfered.Error?.ToString());
        Shape made = chamfered.Value.Shape;
        Assert.Equal(ShapeKind.Solid, made.Type);
        Assert.True(made.Validate().IsValid);
        Assert.Equal(18, made.AllFaces().Length);
        Assert.True(ChamferMeet.Proved(loft, made, specs, references, native, 1e-4));
        Assert.Null(EdgeCrossings.Problem(loft, made, "The chamfer's result", FilletDiagnostics.SelfIntersecting));
    }

    // At 0.05 ChFi3d builds the loft's chamfer itself since its 2D intersections stopped skipping the crossings after a
    // failed solve (upstream 3270746444, decision 2964): before, a crossing it needed at a stripe's end went missing and it
    // failed, so Kerf's bands built it (740.8525, 18 faces). ChFi3d's is valid, of 29 faces (its corner patches, which
    // ChamferMeet.Proved doesn't read), 740.8524, and each of its contact lines lies within 1.2e-5 of the length from the
    // edge it chamfers (the bands' within 3.7e-5); the public chamfer returns it
    [Fact]
    public void A_loft_chamfered_by_005_is_chfi3ds_own_at_its_length()
    {
        const double length = 0.05;
        Shape loft = Loft();
        Edge[] edges = [.. loft.AllEdges()];
        MakeChamfer native = Native(loft, [.. edges.Select(e => EdgeChamfer.Symmetric(e, length))]);
        native.Build();
        Assert.True(native.IsDone);
        Assert.True(native.Shape().Validate().IsValid);

        Result<ShapeWithHistory<Shape>> chamfered = loft.Chamfer(edges, length, new ChamferOptions { Timeout = TimeSpan.FromMinutes(10) });
        Assert.True(chamfered.IsSuccess, chamfered.Error?.ToString());
        Shape made = chamfered.Value.Shape;
        Assert.Single(made.AllSolids()); // ChFi3d's compound of the one solid
        Assert.True(made.Validate().IsValid);
        Assert.Equal(29, made.AllFaces().Length);
        Assert.Null(EdgeCrossings.Problem(loft, made, "The chamfer's result", FilletDiagnostics.SelfIntersecting));

        // Each contact line (an edge of the result on the loft's faces, off its edges) lies at the length from the loft edge it
        // chamfers: sampled where that edge is nearer than any other by 0.02 or more and 0.3 or more from its ends, so away
        // from the corners, where the patches run into the vertex, each sample within 1e-4 of the length, from below as
        // from above (review 1)
        Edge[] loftEdges = [.. loft.AllEdges()];
        int sampled = 0;
        foreach (Edge e in made.AllEdges())
        {
            Assert.True(e.TryGetCurve(out Curve3D? c, out Interval r));
            for (int k = 1; k < 10; k++)
            {
                Vertex v = new MakeVertex(c!.Value(r.Minimum + (r.Maximum - r.Minimum) * k / 10)).Vertex();
                if (new DistanceShapeShape(loft, v).Value() > 1e-6)
                {
                    break; // not on the loft: a chamfer face's edge
                }
                (double Distance, Edge Edge)[] toEdges = [.. loftEdges.Select(le => (new DistanceShapeShape(le, v).Value(), le)).OrderBy(t => t.Item1)];
                if (toEdges[0].Distance < 1e-3 || toEdges[1].Distance - toEdges[0].Distance < 0.02
                    || toEdges[0].Edge.AllVertices().Any(end => new DistanceShapeShape(end, v).Value() < 0.3))
                {
                    continue; // on a loft edge itself, or near a corner: another edge as near, or the chamfered edge's end
                }
                Assert.InRange(toEdges[0].Distance, length - 1e-4, length + 1e-4);
                sampled++;
            }
        }
        Assert.True(sampled > 100, $"{sampled} samples on the contact lines");
    }

    // Near 0.01 the loft's fuse ran 36 to 82 s and its pieces still weren't a chamfer (unit 15Y, decisions 2182 and 2183).
    // The time was each side edge against its own chamfer's band, 0.007 away along its whole length: the edge/face
    // intersection's localisation listed up to 99,873 pairs of samples, now given up at 2,000. The pieces were ChFi3d's bands
    // carried on across by a length, their parameter across running 0 to 10 over a width of 0.02: the fuse's curves on them were
    // up to 0.5 off their surfaces. With that parameter by the band's width they're within 1e-5, and the loft builds as at
    // 0.05; at 0.01, where ChFi3d can't walk one stripe, that stripe takes a band of Kerf's own. Asked of the construction
    // itself with no limit (Timeout.InfiniteTimeSpan), so that a loaded machine can't fail it
    [Theory]
    [InlineData(0.01, 17, 740.964618)]
    [InlineData(0.0122, 18, 740.962334)]
    public void The_lofts_chamfers_near_a_hundredth_are_built(double length, int faces, double volume)
    {
        Shape loft = Loft();
        Edge[] edges = [.. loft.AllEdges()];
        EdgeChamfer[] specs = [.. edges.Select(e => EdgeChamfer.Symmetric(e, length))];
        Face[] references = [.. edges.Select(e => loft.AllFaces().First(f => f.AllEdges().Any(x => x.IsSame(e))))];
        MakeChamfer native = Native(loft, specs);
        native.Build();
        Assert.True(!native.IsDone || !native.Shape().Validate().IsValid);

        EngineOutcome? met = ChamferMeet.Build(loft, native, specs, references, new ChamferOptions { Timeout = Timeout.InfiniteTimeSpan }, out bool late, out _);
        Assert.False(late);
        Assert.NotNull(met);
        Shape made = met.Value.Shape();
        Assert.Equal(ShapeKind.Solid, made.Type);
        Assert.True(made.Validate().IsValid);
        Assert.Equal(faces, made.AllFaces().Length);
        Assert.True(ChamferMeet.Proved(loft, made, specs, references, native, 1e-4));
        Assert.Null(EdgeCrossings.Problem(loft, made, "The chamfer's result", FilletDiagnostics.SelfIntersecting));
        Assert.Equal(volume, Kerf.Measurement.MeasureOperations.IntegrateVolume(made, new Kerf.Measurement.MassOptions { Tolerance = 1e-8 }).Value, 1e-5);
    }

    // From 0.0162 to 0.0171 ChFi3d's result is self-intersecting and one of its side stripes is off its length by just more than
    // the approximation's tolerance between the eight sections it was held to, so the construction kept it and the proof
    // refused what the fuse made of it (unit 15AQ). Held to its length at 32 sections, it's off, takes a band of Kerf's own,
    // and the loft builds, proved. The specs are Kerf.Modeling's (two equal distances on a reference face)
    [Fact]
    public void A_stripe_off_its_length_between_eight_sections_takes_kerfs_own_band()
    {
        const double length = 0.0162501;
        Shape loft = Loft();
        Edge[] edges = [.. loft.AllEdges()];
        Face[] references = [.. edges.Select(e => loft.AllFaces().First(f => f.AllEdges().Any(x => x.IsSame(e))))];
        EdgeChamfer[] specs = [.. edges.Select((e, i) => EdgeChamfer.Distances(e, length, length, references[i]))];
        MakeChamfer native = Native(loft, specs);
        native.Build();

        Result<ShapeWithHistory<Shape>> chamfered = loft.Chamfer(specs, new ChamferOptions { Timeout = Timeout.InfiniteTimeSpan });
        Assert.True(chamfered.IsSuccess, chamfered.Error?.ToString());
        Shape made = chamfered.Value.Shape;
        Assert.Equal(ShapeKind.Solid, made.Type);
        Assert.True(made.Validate().IsValid);
        Assert.True(ChamferMeet.Proved(loft, made, specs, references, native, 1e-4));
        Assert.Null(EdgeCrossings.Problem(loft, made, "The chamfer's result", FilletDiagnostics.SelfIntersecting));
        Assert.Equal(740.956950, Kerf.Measurement.MeasureOperations.IntegrateVolume(made, new Kerf.Measurement.MassOptions { Tolerance = 1e-8 }).Value, 1e-5);
    }

    // The volume proves a solid only where what it allows is a small part of what the chamfers take off (unit 15AP): a
    // twentieth. The loft at 0.05 is built under it; asked to prove it to a ten-thousandth, the construction refuses it and
    // says by how much, which the operation turns into a failure that says why
    [Fact]
    public void A_solid_whose_volume_would_prove_too_little_of_its_chamfers_isnt_built_and_says_so()
    {
        Shape loft = Loft();
        Edge[] edges = [.. loft.AllEdges()];
        EdgeChamfer[] specs = [.. edges.Select(e => EdgeChamfer.Symmetric(e, 0.05))];
        Face[] references = [.. edges.Select(e => loft.AllFaces().First(f => f.AllEdges().Any(x => x.IsSame(e))))];
        MakeChamfer native = Native(loft, specs);
        native.Build();

        EngineOutcome? met = ChamferMeet.Build(loft, native, specs, references, NoLimit, out bool late, out ChamferMeet.Unproved? unproved, share: 1e-4);
        Assert.False(late);
        Assert.Null(met);
        ChamferMeet.Unproved refused = Assert.NotNull(unproved);
        Assert.Equal(0.1167, refused.Removed, 1e-3); // the sections' 0.1171 less the corners' 4e-4
        Assert.InRange(refused.Allowed, 1e-4 * refused.Removed, ChamferMeet.ProvedShare * refused.Removed);

        Diagnostic failure = FilletOperations.UnprovedFailure(refused, specs);
        Assert.Equal(FilletDiagnostics.Failed, failure.Code);
        Assert.Contains("more than a twentieth of the 0.117 the chamfer takes off", failure.Message, StringComparison.Ordinal);
    }

    // A chamfer whose construction runs past the caller's limit stops there: the operation fails with fillet.timed-out, whose
    // message names the limit and how to change it, and ChFi3d's own failure after it (decisions 2180, 2185). No chamfer
    // known takes the default 20 s any more (the loft's near 0.01 did, before unit 15Y), so the limit is set short here. The
    // limit is read on a clock that says it has passed at the construction's first look and whose timers never fire, as where
    // every thread-pool thread is busy: there the limit's timer once came seconds late or not at all, and the loft's chamfer
    // was built past it, or stopped seconds after it, as the machine allowed. Now the construction reads the clock at each
    // look, so it stops at the first, whatever the machine
    [Fact]
    public void A_chamfer_past_its_time_limit_stops_there_and_says_so()
    {
        Shape loft = Loft();
        var clock = LimitClock.PastAtFirstLook();
        Result<ShapeWithHistory<Shape>> chamfered;
        using (ChamferMeet.ClockScope(clock))
        {
            chamfered = loft.Chamfer(loft.AllEdges(), 0.2, new ChamferOptions { Timeout = TimeSpan.FromSeconds(1) });
        }
        Assert.False(chamfered.IsSuccess);
        Assert.Equal(FilletDiagnostics.TimedOut, chamfered.Error!.Code);
        Assert.Contains("limit of 1 s (ChamferOptions.Timeout; Timeout.InfiniteTimeSpan for none)", chamfered.Error.Message, StringComparison.Ordinal);
        Assert.True(chamfered.Diagnostics.Length > 1); // ChFi3d's own failure, or its invalid result's, after it

        // Read as the construction started and at its first look, where it stopped: it went no further
        Assert.Equal(2, clock.Readings);
    }

    // Where the limit hasn't passed by the clock, it doesn't stop the construction, though its timer never fires: the loft's
    // chamfer is built as without a limit
    [Fact]
    public void A_chamfer_within_its_time_limit_is_built()
    {
        Shape loft = Loft();
        var clock = LimitClock.Still();
        Result<ShapeWithHistory<Shape>> chamfered;
        using (ChamferMeet.ClockScope(clock))
        {
            chamfered = loft.Chamfer(loft.AllEdges(), 0.2, new ChamferOptions { Timeout = TimeSpan.FromSeconds(1) });
        }
        Assert.True(chamfered.IsSuccess, chamfered.Error?.ToString());
        Assert.True(clock.Readings > 2);
    }

    // There is no limit by default, so a result doesn't depend on the machine's load (decision 67003, which replaced 2179's
    // 20 s); a limit given is named in the message, a short one to the millisecond
    [Fact]
    public void There_is_no_time_limit_by_default_and_one_given_is_named_in_its_failure()
    {
        Assert.Equal(Timeout.InfiniteTimeSpan, ChamferOptions.Default.Timeout);
        Assert.Equal(Timeout.InfiniteTimeSpan, new ChamferOptions().Timeout);
        Assert.Contains("limit of 20 s ", FilletOperations.LateFailure(TimeSpan.FromSeconds(20)).Message, StringComparison.Ordinal);
        Assert.Contains("limit of 0.25 s ", FilletOperations.LateFailure(TimeSpan.FromMilliseconds(250)).Message, StringComparison.Ordinal);
    }

    // A limit that isn't positive, other than Timeout.InfiniteTimeSpan, or that a deadline can't hold, is refused as an argument
    public static TheoryData<TimeSpan> BadLimits => new()
    {
        TimeSpan.Zero,
        TimeSpan.FromMilliseconds(-2),
        TimeSpan.FromSeconds(-1),
        TimeSpan.MinValue,
        TimeSpan.FromDays(50),
        TimeSpan.MaxValue,
    };

    [Theory]
    [MemberData(nameof(BadLimits))]
    public void A_time_limit_that_isnt_positive_or_off_is_refused(TimeSpan limit)
    {
        Shape box = new MakeBox(10.0, 10.0, 10.0).Shape();
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => box.Chamfer(box.AllEdges(), 1, new ChamferOptions { Timeout = limit }));
    }

    // The caller's own cancellation still stops the construction, and as a cancellation, not the limit (a limit is set, as
    // there is none by default: decision 67003). The caller cancels
    // as the construction first looks at its limit, so the construction has started and is stopped on any machine (a timer
    // of 3 s asked the construction to take longer than that, and the timer to fire on time)
    [Fact]
    public void A_callers_cancellation_stops_the_construction_before_its_limit()
    {
        Shape loft = Loft();
        using var cancel = new CancellationTokenSource();
        var clock = new CancellingClock(cancel);
        using (ChamferMeet.ClockScope(clock))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => loft.Chamfer(loft.AllEdges(), 0.0105,
                new ChamferOptions { Timeout = TimeSpan.FromSeconds(20) }, cancellationToken: cancel.Token));
        }
        Assert.Equal(2, clock.Readings);
    }

    // A clock that stands still, and cancels the caller's token when it's read the second time: at the construction's first look
    private sealed class CancellingClock(CancellationTokenSource caller) : TimeProvider
    {
        private int _readings;

        public int Readings => Volatile.Read(ref _readings);

        public override long GetTimestamp()
        {
            if (Interlocked.Increment(ref _readings) == 2)
            {
                caller.Cancel();
            }
            return 0;
        }
    }

    // The volume proof's sections along an edge (unit 15V) against Pappus: a cylinder's top rim chamfered by d takes off a
    // triangle of d squared over two whose centroid turns at the radius less d over three
    [Theory]
    [InlineData(0.05)]
    [InlineData(0.3)]
    [InlineData(0.8)]
    public void The_sections_along_an_edge_give_pappus_on_a_cylinders_rim(double length)
    {
        Shape cylinder = new ApiMakeCylinder(4.0, 10.0).Shape();
        Face[] faces = [.. cylinder.AllFaces()];
        Edge rim = cylinder.AllEdges().Single(e => !Tool.Degenerated(e) && faces.Count(f => f.AllEdges().Any(x => x.IsSame(e))) == 2
                                                   && e.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        double exact = 2 * Math.PI * (4 - (length / 3)) * length * length / 2;
        Assert.Equal(exact, ChamferMeet.SweptVolume(faces, rim, length)!.Value, 1e-7 * exact);
    }

    private static Shape Loft()
    {
        var square = new MakePolygon(new Point3D(-5, -5, 0), new Point3D(5, -5, 0), new Point3D(5, 5, 0), new Point3D(-5, 5, 0), true);
        var circle = new MakeWire();
        circle.Add(new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 10), new Direction3D(0, 0, 1)), 4)).Edge());
        var loft = new ThruSections(true, false);
        loft.AddWire(square.Wire());
        loft.AddWire(circle.Wire());
        loft.Build();
        return loft.Shape();
    }

    // A box of 30 by 20 by 10 with its top edges filleted by 2, and its four vertical edges (Swarf's requests 4 and 5): each
    // runs on, tangent at its top, up the mitre between two fillets to where it meets the top, and there the vertex's other
    // edges are the fillets' tangent seams. ChFi3d's corner degenerates there, and so does native OCCT's at every length
    // tried but 0.5 and 0.6 (unit 16D)
    private static (Shape Box, EdgeChamfer[] Vertical) FilletedBox(double length)
    {
        Shape box = new MakeBox(30, 20, 10).Shape();
        Shape filleted = box.Fillet(box.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9)), 2).Value.Shape;
        EdgeChamfer[] vertical = [.. filleted.AllEdges().Where(e => e.AllVertices() is [var a, var b] && Math.Abs(a.Point.X - b.Point.X) < 1e-9
                                                                    && Math.Abs(a.Point.Y - b.Point.Y) < 1e-9)
                                                       .Select(e => EdgeChamfer.Symmetric(e, length))];
        Assert.Equal(4, vertical.Length);
        return (filleted, vertical);
    }

    // At 0.2 every stripe was set aside, as off its distance where it grazes the fillet, and none was in a chain, as no face
    // holds both the edge and the mitre: no bands were left, and an empty Max threw. Now the attempt refuses, and the chamfer
    // fails, saying why, as at the lengths that failed before
    [Theory]
    [InlineData(0.1)]
    [InlineData(0.2)]
    [InlineData(0.3)]
    [InlineData(0.8)]
    [InlineData(1.0)]
    public void A_chamfer_that_runs_on_to_a_vertex_where_its_faces_meet_smoothly_fails_saying_so(double length)
    {
        (Shape box, EdgeChamfer[] vertical) = FilletedBox(length);
        Result<ShapeWithHistory<Shape>> made = box.Chamfer(vertical, NoLimit);
        Assert.False(made.IsSuccess);
        Assert.False(made.TryGetInvalid(out _));
        Assert.Equal(FilletDiagnostics.TangentEnd, made.Error!.Code);
        Assert.Equal("The chamfer on 4 edge(s) runs on, along the edges tangent to them, to where the faces beside it meet smoothly at (2, 2, 10) and 3 more; "
                     + "a chamfer can't be ended at such a vertex, so another length is unlikely to help (one may build by chance). "
                     + "Chamfer those edges before filleting the edges they run into, or fillet them instead.", made.Error.Message);
        Assert.Equal(4, made.Error.Shapes.Length);
        Assert.All(made.Error.Shapes, s => Assert.Contains(vertical, v => v.Edge.IsSame(s)));
        Assert.Contains(made.Diagnostics, d => d.Code == FilletDiagnostics.Failed); // ChFi3d's own failure after it

        // Kerf's construction itself gives up rather than throwing
        MakeChamfer native = Native(box, vertical);
        native.Build();
        Assert.False(native.IsDone);
        Assert.Null(ChamferMeet.Build(box, native, vertical, [.. vertical.Select(s => box.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(s.Edge))))], NoLimit,
                                      out bool late, out _));
        Assert.False(late);
    }

    // At 0.5 and 0.6 the contacts happen to end clear of the seams, and Kerf builds what native OCCT does: unchanged
    [Theory]
    [InlineData(0.5, 5.377)]
    [InlineData(0.6, 7.7565)]
    public void The_same_chamfer_at_the_lengths_that_build_is_unchanged(double length, double removed)
    {
        (Shape box, EdgeChamfer[] vertical) = FilletedBox(length);
        Shape made = box.Chamfer(vertical, NoLimit).Value.Shape;
        Assert.True(made.Validate().IsValid);
        Assert.Equal(22, made.AllFaces().Length);
        var exact = new MassOptions { Tolerance = 1e-8 };
        Assert.Equal(removed, MeasureOperations.IntegrateVolume(box, exact).Value - MeasureOperations.IntegrateVolume(made, exact).Value, 1e-3);
    }

    // No stripe set aside is dropped: with the bottom edges asked too, their stripes are ChFi3d's and the vertical ones are set
    // aside and in no chain. The attempt went on without them and only the proof, after the fuse, refused a box chamfered at
    // its bottom alone; now it refuses as soon as a stripe set aside isn't in a chain
    [Fact]
    public void A_stripe_set_aside_and_in_no_chain_refuses_the_attempt()
    {
        (Shape box, EdgeChamfer[] vertical) = FilletedBox(0.2);
        EdgeChamfer[] bottom = [.. box.AllEdges().Where(e => e.AllVertices() is [_, _] && e.AllVertices().All(v => Math.Abs(v.Point.Z) < 1e-9))
                                      .Select(e => EdgeChamfer.Symmetric(e, 0.2))];
        Assert.Equal(4, bottom.Length);
        long refused = ChamferMeet.s_unchainedRefused;
        Result<ShapeWithHistory<Shape>> made = box.Chamfer([.. vertical, .. bottom], NoLimit);
        Assert.True(ChamferMeet.s_unchainedRefused > refused);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TangentEnd, made.Error!.Code);
    }

    private static EdgeChamfer Spec(Edge edge, double distance, double? second, double? degrees, Face reference) =>
        degrees is { } a ? EdgeChamfer.DistanceAngle(edge, distance, Angle.FromRadians(a * Math.PI / 180), reference)
        : second is { } s ? EdgeChamfer.Distances(edge, distance, s, reference) : EdgeChamfer.Symmetric(edge, distance);

    private static MakeChamfer Native(Shape shape, EdgeChamfer[] specs)
    {
        var native = new MakeChamfer(shape);
        foreach (EdgeChamfer spec in specs)
        {
            if (spec.Angle?.Radians is { } angle)
            {
                native.AddDA(spec.Distance, angle, spec.Edge, spec.ReferenceFace!.Value);
            }
            else if (spec.SecondDistance is { } second)
            {
                native.Add(spec.Distance, second, spec.Edge, spec.ReferenceFace!.Value);
            }
            else
            {
                native.Add(spec.Distance, spec.Edge);
            }
        }
        return native;
    }
}
