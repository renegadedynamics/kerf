// Ported from build123d tests/test_direct_api/test_mixin3_d.py (Mixin3D is IShape3D here).
// Box and Cylinder (centred Parts in build123d) are Parts of solids made with the direct API. The radii in the fillet
// messages read 3.0 and 6.0 where build123d's tests pass the ints 3 and 6; a failure is read as a result (Failures.Try,
// as the operations return it) and the kernel's diagnostics follow the layer's, where Python chains OCCT's exception. Omitted:
// - TestFilletFailures.test_operation's builder half: BuildPart (phase 5).
// - TestFilletFailures.test_diagnostic_readback_failure, test_group_failure_reasons,
//   TestMixin3D.test_chamfer_invalid_shape_raises_error: mock the OCP builder or Shape.is_valid.

using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class FilletFailuresTests
{
    const string Advice = " failed; try a smaller radius, or FindMaximumFilletRadius to find the largest that works.";

    const string UsesUp = ", where it uses up the whole width of a face beside the edge.";

    // Kerf: a limit the geometry gives is said first (decision 1849), with the edges build123d's message lists after it
    const string PlateMessage =
        "The fillet with a radius of 3 is too large for these 12 edges: the most that fits is 1" + UsesUp
        + " It failed on 8 of 12 edges "
        + "(too large: [1] at (-10, 0, 1), [3] at (-10, 0, -1), "
        + "[5] at (10, 0, 1), [7] at (10, 0, -1), [8] at (0, -10, -1), "
        + "[9] at (0, -10, 1), [10] at (0, 10, -1), [11] at (0, 10, 1)).";

    static Part Box(double l, double w, double h) => new([global::Kerf.Construction.Primitives.Box(l, w, h, Frame3D.At(new Point3D(-l / 2, -w / 2, -h / 2))).Value.Shape]);

    [Fact]
    public void Plate()
    {
        // Box, Solid and Part share the same diagnostic path
        var box = Box(20, 20, 2);
        foreach (IShape3D shape in new IShape3D[] { box, box.SingleSolid(), new Part(box.Shape) })
        {
            var failed = Failures.Try(() => shape.FilletedOrThrow(3, shape.Edges()));
            Assert.Equal(PlateMessage, failed.Error!.Message);
            Assert.Equal(ModelingDiagnostics.FilletFailed, failed.Error.Code);
            // The shorthand throws the same failure, the kernel's diagnostics following the layer's own
            Assert.Contains(Assert.Throws<ModelingException>(() => shape.FilletedOrThrow(3, shape.Edges())).Diagnostics.Skip(1),
                            d => d.IsError && !d.Code.Value.StartsWith("modeling.", StringComparison.Ordinal));
        }
    }

    /// <summary>
    /// Radius 11 on a 20 mm box: the engine gives what OCCT gives, an invalid shape, so it isn't asked (decision 1898), and a
    /// cell shows what fits and not a shape that can't be used (decision 1740).
    /// </summary>
    [Fact]
    public void A_radius_past_half_the_box_is_refused()
    {
        var box = Box(20, 20, 20);
        var failed = Failures.Try(() => box.FilletedOrThrow(11, box.Edges()));
        Assert.Equal(ModelingDiagnostics.FilletFailed, failed.Error!.Code);
        Assert.Contains("the most that fits is 10,", failed.Error.Message, StringComparison.Ordinal);
        Assert.False(failed.TryGetInvalid(out _));
        Assert.ThrowsAny<InvalidOperationException>(() => failed.Value);
        Assert.False(Assert.Throws<ModelingException>(() => box.FilletedOrThrow(11, box.Edges())).TryGetInvalid(out _));
        Assert.True(box.FilletedOrThrow(9.99, box.Edges()).IsValid);
    }

    [Fact]
    public void Operation()
    {
        // The fillet operation reports the same edges as the method
        var plate = Box(20, 20, 2);
        var failed = Ops.Fillet(plate, plate.Edges(), radius: 3);
        Assert.Equal(PlateMessage, failed.Error!.Message);
    }

    [Fact]
    public void TangentChain()
    {
        // Unselected tangent edges are counted, with a point on a curved selection
        var rounded = Ops.Extrude(new RectangleRounded(20, 10, 3), 2).Value;
        var topEdges = rounded.Edges().GroupBy(Axis3D.ZAxis)[^1];
        (ShapeList<Edge> Selection, string Details)[] cases =
        [
            (topEdges.Where(GeometryKind.Line)[..1],
             "The fillet with a radius of 3 is too large for the edge at (-10, 0, 2): the most that fits is 2" + UsesUp),
            (topEdges.Where(GeometryKind.Circle)[..1],
             "The fillet with a radius of 3 on 1 of 1 edges (no starting solution: [0] at (-9.12132, -4.12132, 2), 7 additional tangent edges)" + Advice),
            (topEdges[..7],
             "The fillet with a radius of 3 is too large for these 7 edges: the most that fits is 2" + UsesUp
             + " It failed on 4 of 7 edges (too large: [0] at (-10, 0, 2), [2] at (0, -5, 2), [4] at (10, 0, 2), [6] at (0, 5, 2))."),
        ];
        foreach (var (selection, details) in cases)
        {
            var failed = Failures.Try(() => rounded.FilletedOrThrow(3, selection));
            Assert.Equal(details, failed.Error!.Message);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlainMessage(bool notchedCase)
    {
        // Failures not traced to a selected contour give no edges: a corner's says where it is and why (kernel decision 195902)
        var cube = Box(10, 10, 10);
        // Every second edge at 0.5, which this was, is built now (kernel decision 95102)
        var notched = (IShape3D)(Box(20, 20, 12) - Placement.Translation(7, 7, 4) * Box(12, 12, 12));
        var (shape, radius, edges, text) = notchedCase
            ? (notched, 2.0, notched.Edges().Where((_, i) => i % 3 == 0).ToList(), "2")
            : ((IShape3D)cube, 6.0, cube.Edges().ToList(), "6");
        var failed = Failures.Try(() => shape.FilletedOrThrow(radius, edges));
        if (notchedCase)
        {
            Assert.StartsWith("The fillet couldn't be built at the corner at (", failed.Error!.Message, StringComparison.Ordinal);
            Assert.Contains("no face was found that closes it there", failed.Error.Message, StringComparison.Ordinal);
        }
        else
        {
            // A radius past half the cube's side: refused from the geometry, where the engine made something invalid (decision 1898)
            Assert.Equal(ModelingDiagnostics.FilletFailed, failed.Error!.Code);
            Assert.Contains($"The fillet with a radius of {text} is too large", failed.Error.Message, StringComparison.Ordinal);
            Assert.Contains("the most that fits is 5,", failed.Error.Message, StringComparison.Ordinal);
            Assert.False(failed.TryGetInvalid(out _));
        }
    }

    [Fact]
    public void GeneratorDuplicatesAndReversedEdges()
    {
        // Indices follow the iterable, including repeated and reversed selections
        var plate = Box(20, 20, 2);
        var edges = plate.Edges();
        var reversedEdge = ((Edge)(edges[1].Reversed()));
        Assert.True(edges[1].IsSame(reversedEdge));
        Assert.False(edges[1].IsSameAndOriented(reversedEdge));
        var selection = new[] { edges[3], edges[0], reversedEdge, edges[1] }.Select(e => e);
        var failed = Failures.Try(() => plate.FilletedOrThrow(3, selection));
        Assert.Equal(
            "The fillet with a radius of 3 is too large for these 3 edges: the most that fits is 1" + UsesUp
            + " It failed on 3 of 4 edges "
            + "(too large: [0] at (-10, 0, -1), "
            + "[2] at (-10, 0, 1), [3] at (-10, 0, 1)).",
            failed.Error!.Message);
    }
}

public class Shape3DTests
{
    static Part Box(double l, double w, double h) => new([global::Kerf.Construction.Primitives.Box(l, w, h, Frame3D.At(new Point3D(-l / 2, -w / 2, -h / 2))).Value.Shape]);

    static Part Cylinder(double r, double h) => new([global::Kerf.Construction.Primitives.Cylinder(r, h, Frame3D.At(new Point3D(0, 0, -h / 2))).Value.Shape]);

    [Fact]
    public void Chamfer()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var chamferBox = box.ChamferedOrThrow(0.1, null, null, box.Edges().OrderBy(Axis3D.ZAxis)[^1..]);
        Check.AlmostEqual(1 - 0.005, chamferBox.Volume, 5);
    }

    [Fact]
    public void ChamferAsymLength()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var chamferBox = box.ChamferedOrThrow(0.1, 0.2, null, box.Edges().OrderBy(Axis3D.ZAxis)[^1..]);
        Check.AlmostEqual(1 - 0.01, chamferBox.Volume, 5);
    }

    [Fact]
    public void ChamferAsymLengthWithFace()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var face = box.Faces().OrderBy(Axis3D.ZAxis)[0];
        var edge = new[] { face.Edges().OrderBy(Axis3D.YAxis)[0] };
        var chamferBox = box.ChamferedOrThrow(0.1, 0.2, null, edge, face: face);
        Check.AlmostEqual(1 - 0.01, chamferBox.Volume, 5);
    }

    [Fact]
    public void ChamferObjectInstanceReturnsTopology()
    {
        var box = Box(1, 1, 1);
        var chamferBox = box.ChamferedOrThrow(0.1, null, null, box.Edges().OrderBy(Axis3D.ZAxis)[^1..]);
        Check.Is<Solid>(chamferBox);
        Assert.True(chamferBox.IsValid);
    }

    [Fact]
    public void FilletObjectInstanceReturnsTopology()
    {
        var box = Box(1, 1, 1);
        var filletBox = box.FilletedOrThrow(0.1, box.Edges().OrderBy(Axis3D.ZAxis)[^1..]);
        var cylinder = Cylinder(1, 1);
        var filletCylinder = cylinder.FilletedOrThrow(0.1, cylinder.Edges().OrderBy(Axis3D.ZAxis)[0..1]);

        Check.Is<Solid>(filletBox);
        Assert.True(filletBox.IsValid);
        Check.Is<Solid>(filletCylinder);
        Assert.True(filletCylinder.IsValid);
    }

    [Fact]
    public void MaxFilletObjectInstance()
    {
        var box = Box(1, 1, 1);
        var maxRadius = box.FindMaximumFilletRadius(box.Edges().OrderBy(Axis3D.ZAxis)[^1..]).Value;
        Assert.True(maxRadius > 0);
    }

    [Fact]
    public void Make3DResultCompound()
    {
        var compound = Compound.Create(((IEnumerable<Solid>)[global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Translated(new Vector3D(2, 0, 0))]).Select(shape => ((IShape)shape).AsShape()));
        var result = Shape3DExtensions.Make3DResult(compound);
        Check.Is<Compound>(result);
        Assert.Equal(2, result.Solids().Count);
        Assert.True(result.IsValid);
    }

    [Fact]
    public void ChamferTooHighLength()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        Assert.Equal(ModelingDiagnostics.ChamferFailed, Failures.Try(() => box.ChamferedOrThrow(2, null, null, box.Edges().OrderBy(Axis3D.ZAxis)[^1..])).Error!.Code);
    }

    [Fact]
    public void ChamferEdgeNotPartOfFace()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var edge = box.Edges().OrderBy(Axis3D.ZAxis)[^1..];
        var face = box.Faces().OrderBy(Axis3D.ZAxis)[0];
        KerfAssert.Throws<ArgumentException>(() => box.ChamferedOrThrow(0.1, null, null, edge, face: face));
    }

    [Fact]
    public void Hollow()
    {
        var shellBox = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Hollow([], thickness: -0.1);
        Check.AlmostEqual(1 - Math.Pow(0.8, 3), shellBox.Volume, 5);

        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        shellBox = box.Hollow(box.Faces().ParallelTo(Axis3D.ZAxis), thickness: 0.1, kind: JoinKind.Intersection);
        Check.AlmostEqual(1 * Math.Pow(1.2, 2) - 1, shellBox.Volume, 5);

        shellBox = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Hollow([], thickness: 0.1, kind: JoinKind.Intersection);
        Check.AlmostEqual(Math.Pow(1.2, 3) - 1, shellBox.Volume, 5);

        KerfAssert.Throws<ArgumentOutOfRangeException>(() => global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Hollow([], thickness: 0.1, kind: JoinKind.Tangent));
    }

    [Fact]
    public void IsInside() => Assert.True(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.IsInside(new Point3D(0.5, 0.5, 0.5)));

    [Fact]
    public void DraftPrism()
    {
        static Solid Block() => global::Kerf.Construction.Primitives.Box(1, 1, 1, Frame3D.At(new Point3D(-0.5, -0.5, 0))).Value.Shape;

        // Face
        var f = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-0.5 * 0.5, 0.5 * 0.5)), checkResult: true).Value;
        var d = Block().DraftPrism(null, [f], additive: false);
        Assert.True(d.IsValid);
        Check.AlmostEqual(1 - Math.Pow(0.5, 2), d.Volume, 5);

        // Face with depth
        d = Block().DraftPrism(null, [f], depth: 0.5, throughAll: false, additive: false);
        Assert.True(d.IsValid);
        Check.AlmostEqual(1 - Math.Pow(0.5, 3), d.Volume, 5);

        // Face until
        var limit = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(0, 0, 0.5))))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        d = Block().DraftPrism(null, [f], upToFace: limit, throughAll: false, additive: false);
        Assert.True(d.IsValid);
        Check.AlmostEqual(1 - Math.Pow(0.5, 3), d.Volume, 5);

        // Wire
        var w = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-0.5 * 0.5, 0.5 * 0.5)), checkResult: true).Value.OuterWire().Value;
        d = Block().DraftPrism(null, [w], additive: false);
        Assert.True(d.IsValid);
        Check.AlmostEqual(1 - Math.Pow(0.5, 2), d.Volume, 5);
    }

    [Fact]
    public void Center()
    {
        Assert.Null(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Center(CenterOf.Geometry));   // a solid has no geometric centre: null, not a throw
        Check.AlmostEqual(new Point3D(0.5, 0.5, 0.5), global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Center(CenterOf.BoundingBox)!.Value, 5);
    }
}
