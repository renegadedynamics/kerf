// Ported from build123d tests/test_direct_api/test_shells.py.
// Omitted:
// - The Shell(foo="bar") check in test_constructor: an argument-type check the compiler rules out.
// Translated: the objects become direct-API shapes (Rectangle, Circle, Spline, Polyline, TangentRadiusArc as three-point
// arcs), and in test_constructor sweep() of a 1D section becomes the Shell.sweep it calls.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class ShellTests
{
    [Fact]
    public void ShellInit()
    {
        var boxFaces = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Faces();
        var boxShell = (Shell)global::Kerf.Healing.HealingOperations.Sew(boxFaces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        Assert.True(boxShell.IsValid);
    }

    [Fact]
    public void ShellInitSingleFace()
    {
        var face = global::Kerf.Construction.Primitives.Cone(1, 0, 2).Value.Shape.Faces().Where(GeometryKind.Cone).First();
        var shell = Shell.Create([face]);
        Assert.True(shell.IsValid);
    }

    [Fact]
    public void ShellInitTolerance()
    {
        // the lid sits 1e-5 above the box's sides: too far for the default tolerance, within reach of a larger one
        var sorted = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Faces().OrderBy(Axis3D.ZAxis);
        Face[] faces = [.. sorted.Take(sorted.Count - 1), sorted.Last().Moved(Placement.Translation(0, 0, 1e-5))];
        Assert.Throws<ArgumentException>(() => (Shell)global::Kerf.Healing.HealingOperations.Sew(faces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape);
        Assert.Throws<ArgumentException>(() => (Shell)global::Kerf.Healing.HealingOperations.Sew(faces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape);
        var sewn = (Shell)global::Kerf.Healing.HealingOperations.Sew(faces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-4 }).Value.Shape;
        Assert.True(sewn.IsManifold);
        Assert.True(global::Kerf.Healing.HealingOperations.MakeSolid(sewn).Value.Shape.IsValid);
        Assert.Throws<ArgumentException>(() => (Shell)global::Kerf.Healing.HealingOperations.Sew(faces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 0 }).Value.Shape);
    }

    [Fact]
    public void Center()
    {
        var boxShell = (Shell)global::Kerf.Healing.HealingOperations.Sew(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Faces().Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        Check.AlmostEqual(new Point3D(0.5, 0.5, 0.5), boxShell.Center(), 5);
    }

    [Fact]
    public void ManifoldShellVolume()
    {
        var boxShell = (Shell)global::Kerf.Healing.HealingOperations.Sew(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Faces().Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        Check.AlmostEqual(1, boxShell.Volume, 5);
    }

    [Fact]
    public void NonmanifoldShellVolume()
    {
        var nmShell = (Shell)global::Kerf.Healing.HealingOperations.Sew(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Faces().Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        var opened = nmShell - nmShell.Faces()[0];
        Check.AlmostEqual(0, opened.Volume, 5);
    }

    [Fact]
    public void Constructor()
    {
        var xSection = Placement.Rotation(Angle.FromDegrees(90)) * new Spline([new Point3D(0, -5, 0), new Point3D(-3, -2, 0), new Point3D(-2, 0, 0), new Point3D(-3, 2, 0), new Point3D(0, 5, 0)]).Edge;
        var surface = Shell.Sweep(xSection, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value]).Value);
        var singleFace = Shell.Create([surface.SingleFace()]);
        Assert.True(singleFace.IsValid);
        singleFace = (Shell)global::Kerf.Healing.HealingOperations.Sew(surface.Faces().Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        Assert.True(singleFace.IsValid);
    }

    [Fact]
    public void Sweep()
    {
        // TangentRadiusArc((0, 0), (-1, 0), 1, 180): a half circle about (0, -1)
        var pathC1 = new ThreePointArc(new Point3D(0, 0, 0), new Point3D(-1, -1, 0), new Point3D(0, -2, 0)).Edge;
        var pathE = pathC1;
        // ... + TangentRadiusArc((0, 0), (1, 0), 2, -90): a clockwise quarter circle about (0, -2)
        var pathC2 = new Curve([pathC1, new ThreePointArc(new Point3D(0, 0, 0), new Point3D(Math.Sqrt(2), -2 + Math.Sqrt(2), 0), new Point3D(2, -2, 0)).Edge]);
        var pathW = Assert.Single(pathC2.Wires());
        var sectionE = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 0.5)).Value;
        var sectionC2 = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0.1, 0, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0.1, 0, 0), new Point3D(0.2, 0.1, 0)).Value]).Value;
        var sectionW = sectionC2;

        var sweepEW = Shell.Sweep((pathW.PlacementAt(0)) * sectionE, pathW);
        var sweepWE = Shell.Sweep((pathE.PlacementAt(0)) * sectionW, pathE);
        var sweepWW = Shell.Sweep((pathW.PlacementAt(0)) * sectionW, pathW);
        var sweepC2C1 = Shell.Sweep((pathC1.PlacementAt(0)) * sectionC2, pathC1);
        var sweepC2C2 = Shell.Sweep((pathC2.PlacementAt(0)) * sectionC2, pathC2);

        Assert.Equal(2, sweepEW.Faces().Count);
        Assert.Equal(2, sweepWE.Faces().Count);
        Assert.Equal(2, sweepC2C1.Faces().Count);
        Assert.Equal(3, sweepWW.Faces().Count);   // 3 with clean, 4 without
        Assert.Equal(3, sweepC2C2.Faces().Count);   // 3 with clean, 4 without
    }

    [Fact]
    public void MakeLoft()
    {
        const double r = 3, h = 2;
        var loft = Shell.MakeLoft([global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(0, 0, h)), r)).Value]).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, r)).Value]).Value]);
        Assert.Equal(0, loft.Volume);   // A shell has no volume
        var cylinderArea = 2 * Math.PI * r * h;
        Check.AlmostEqual(cylinderArea, loft.Area);
    }

    [Fact]
    public void Thicken()
    {
        var rect = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2, 5 / 2, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2, 5 / -2, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2, 5 / -2, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2, 5 / 2, 0))], closed: true).Value;
        var shell = (Shell)global::Kerf.Construction.Sweeps.Extrude(rect, new Vector3D(0, 0, 3)).Value.Shape;
        var thick = Operations.Thicken(shell, 1).Value.Solids()[0];

        Check.Is<Solid>(thick);
        var innerVol = 3 * 10 * 5;
        var outerVol = 3 * 12 * 7;
        Check.AlmostEqual(outerVol - innerVol, thick.Volume);
    }

    [Fact]
    public void LocationAt()
    {
        var shell = global::Kerf.Construction.Primitives.Cylinder(1, 2).Value.Shape.SingleShell();
        var topCenter = shell.PlacementAt(new Point3D(0, 0, 2));
        Check.AlmostEqual(new Point3D(0, 0, 2), topCenter.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), Axis3D.Through(topCenter.Frame.Origin, topCenter.Frame.ZDirection).Direction, 5);
        Check.AlmostEqual(new Vector3D(1, 0, 0), Axis3D.Through(topCenter.Frame.Origin, topCenter.Frame.XDirection).Direction, 5);
    }

    [Fact]
    public void BendsAndFlats()
    {
        // A shell made of planes and cylinders splits into the two, which is how a sheet metal part reads: flats
        // joined by bends.
        var tube = global::Kerf.Construction.Primitives.Cylinder(5, 10).Value.Shape;
        var shell = (Shell)global::Kerf.Healing.HealingOperations.Sew(tube.Faces().Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        Assert.Single(shell.Bends());
        Assert.Equal(2, shell.Flats().Count);
        Assert.Equal(shell.Faces().Where(GeometryKind.Cylinder), shell.Bends());
        Assert.Equal(shell.Faces().Where(GeometryKind.Plane), shell.Flats());
        Assert.Equal(shell.Faces().Count, shell.Bends().Count + shell.Flats().Count);
    }

    [Fact]
    public void BendsAndFlatsIgnoreOtherSurfaces()
    {
        var sphere = (Shell)global::Kerf.Healing.HealingOperations.Sew(global::Kerf.Construction.Primitives.Sphere(5).Value.Shape.Faces().Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        Assert.Empty(sphere.Bends());
        Assert.Empty(sphere.Flats());
    }
}

/// <summary>Sewing behavior of the + operator when a Shell is involved.</summary>
public class ShellAddTests
{
    // A 20 x 20 base in the XY plane and a wall standing on its x=10 edge
    readonly Face _base = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value;
    readonly Face _wall = (Face)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.Line(new Point3D(10, -10, 0), new Point3D(10, 10, 0)).Value, new Vector3D(0, 0, 10)).Value.Shape;

    static Face FarWall() => (Face)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.Line(new Point3D(-10, -10, 0), new Point3D(-10, 10, 0)).Value, new Vector3D(0, 0, 10)).Value.Shape;

    /// <summary>A Rectangle(20, 10) standing on the base's x=10 edge, as a Sketch.</summary>
    static Sketch SketchWall() =>
        Frame3D.At(new Point3D(10, 0, 5), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0)) * new Sketch([global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value]);

    /// <summary>The result is one connected Shell with the expected faces.</summary>
    static void AssertSewn(Shape result, int faceCount)
    {
        Check.Is<Shell>(result);
        Assert.True(result.IsValid);
        Assert.Single(result.Shells());
        Assert.Equal(faceCount, result.Faces().Count);
    }

    [Fact]
    public void ShellPlusFace() => AssertSewn(((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + _wall, 2);

    [Fact]
    public void FacePlusShell() => AssertSewn(_wall + ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape), 2);

    [Fact]
    public void ShellPlusShell() => AssertSewn(((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_wall]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape), 2);

    [Fact]
    public void ShellPlusSketch() => AssertSewn(((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + SketchWall(), 2);

    [Fact]
    public void ShellPlusIterable() => AssertSewn(((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + new Shape[] { _wall, FarWall() }, 3);

    [Fact]
    public void AugmentedAssignment()
    {
        var shell = default(Shell);
        foreach (var face in new[] { _base, _wall })
            shell = (Shell)(shell + face);
        AssertSewn(shell, 2);
    }

    [Fact]
    public void EmptyShellOperands()
    {
        AssertSewn(default(Shell) + _base, 1);
        AssertSewn(((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + Array.Empty<Shape>(), 1);
        AssertSewn(new[] { _base, _wall }.Aggregate(default(Shell), (sum, f) => (Shell)(sum + f)), 2);
    }

    [Fact]
    public void AreaPreserved() => Check.AlmostEqual(600, (((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + _wall).Area, 5);

    [Fact]
    public void CoplanarFacesMergeWhenCleaned()
    {
        // clean() removes the seam between coplanar faces, as BuildSheet does
        var left = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var right = Placement.Translation(10, 0, 0) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        AssertSewn(((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[left]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + right, 1);
    }

    [Fact]
    public void DisjointFacesRaise()
    {
        // Silently returning a Compound would make the result type depend on the geometry, so an unsewable operand is
        // an error
        var far = Placement.Translation(80, 0, 0) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-5 * 0.5, 5 * 0.5), new Interval(-5 * 0.5, 5 * 0.5)), checkResult: true).Value;
        Assert.Throws<ArgumentException>(() => ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + far);
        Assert.Throws<ArgumentException>(() => _base + ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[far]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape));
    }

    [Fact]
    public void NonManifoldRaises()
    {
        // Three faces meeting on one edge can't sew
        var below = (Face)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.Line(new Point3D(10, -10, 0), new Point3D(10, 10, 0)).Value, new Vector3D(0, 0, -10)).Value.Shape;
        Assert.Throws<ArgumentException>(() => ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base, _wall]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + below);
    }

    [Fact]
    public void ResultIsAlwaysAShell()
    {
        // Adding to a Shell either yields a Shell or raises, never a Compound
        var chained = ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + _wall + FarWall();
        AssertSewn(chained, 3);
    }

    [Fact]
    public void AttributesCarriedToResult()
    {
        var shell = new Sketch((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape).WithLabel("sheet").WithColor(Color.Parse("red"));
        var result = shell + _wall;
        Assert.Equal("sheet", result.Label);
        Assert.NotNull(result.Color);
    }

    [Fact]
    public void MismatchedDimensionsRaise()
    {
        Assert.Throws<ArgumentException>(() => ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value);
        Assert.Throws<ArgumentException>(() => ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape) + global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape);
    }

    [Fact]
    public void FacesWithoutAShellAreUnchanged()
    {
        // Sketch algebra keeps fusing: no Shell operand means no sewing
        var left = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        var overlapping = Placement.Translation(3, 0, 0) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        Check.Is<Face>(left + overlapping);
        Assert.IsNotType<Shell>(_base + _wall);
    }

    [Fact]
    public void SketchOnTheLeftIsUnchanged()
    {
        // A Sketch keeps its own operator, so its type never changes
        var result = SketchWall() + ((Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[_base]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape);
        Check.IsShape(result);
        Assert.IsNotType<Shell>(result);
    }
}
