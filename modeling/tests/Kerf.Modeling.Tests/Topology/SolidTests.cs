// Ported from build123d tests/test_direct_api/test_solid.py. Box, Torus, Rectangle, Circle and Spline are made with the
// direct API. Omitted:
// - Part of test_extrude (Solid.extrude of a Solid) and test_constructor (Solid(foo="bar")): type errors the compiler
//   rules out.
// - TestSolidThicken (both cases), TestSolidDraft.test_adddone_failure_raises_draftangleerror and
//   test_build_failure_raises_draftangleerror: mock the OCP builders.
using Kerf.Topology;
using Kerf.Measurement;
using static Kerf.DiagnosticShapes;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class SolidTests
{
    [Fact]
    public void MakeSolid()
    {
        var boxFaces = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Faces();
        var boxShell = (Shell)global::Kerf.Healing.HealingOperations.Sew(boxFaces.Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape;
        var box = global::Kerf.Healing.HealingOperations.MakeSolid(boxShell).Value.Shape;
        Check.AlmostEqual(6, box.Area, 5);
        Check.AlmostEqual(1, box.Volume, 5);
        Assert.True(box.IsValid);
    }

    [Fact]
    public void Extrude()
    {
        var v = (Edge)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 1, 1)), new Vector3D(0, 0, 1)).Value.Shape;
        Check.AlmostEqual(1, v.Length, 5);

        var e = (Face)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 1, 0), new Point3D(2, 0, 0)).Value, new Vector3D(0, 0, 1)).Value.Shape;
        Check.AlmostEqual(1, e.Area, 5);

        var w = (Shell)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(0, 2, 0)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(1, 1, 0), new Point3D(1, 0, 0)).Value]).Value, new Vector3D(0, 0, 1)).Value.Shape;
        Check.AlmostEqual(1 + Math.Sqrt(2), w.Area, 5);

        var f = (Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, new Vector3D(0, 0, 1)).Value.Shape;
        Check.AlmostEqual(1, f.Volume, 5);

        var s = global::Kerf.Construction.Sweeps.Extrude(
            (Shell)global::Kerf.Healing.HealingOperations.Sew(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Located(Placement.At(new Point3D(-2, 1, 0))).Faces().OrderBy(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 1, 1)))[^2..].Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape,
            new Vector3D(0.1, 0.1, 0.1)).Value.Shape;
        Check.AlmostEqual(0.2, s.Volume, 5);
    }

    public static TheoryData<double, double, bool> TaperCases()
    {
        var data = new TheoryData<double, double, bool>();
        foreach (var z in new[] { 2.0, -2.0 })
            foreach (var taper in new[] { 10.0, -10.0 })
                foreach (var flipped in new[] { false, true })
                    data.Add(z, taper, flipped);
        return data;
    }

    [Theory]
    [MemberData(nameof(TaperCases))]
    public void ExtrudeTaper(double directionZ, double taper, bool flipped)
    {
        const double a = 1;
        var rect = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-a * 0.5, a * 0.5), new Interval(-a * 0.5, a * 0.5)), checkResult: true).Value;
        var face = flipped ? (Face)(-rect) : rect;
        var direction = new Vector3D(0, 0, directionZ);
        var offsetAmt = -direction.Magnitude * Math.Tan(taper * Math.PI / 180);
        var taperSolid = Operations.Extrude(face, direction.Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper), Direction = direction, Clean = false }).Value.Solids()[0];
        // V = 1/3 × h × (a² + b² + ab)
        var h = direction.Magnitude;
        var b = a + 2 * offsetAmt;
        var v = h * (a * a + b * b + a * b) / 3;
        Check.AlmostEqual(v, taperSolid.Volume, 5);
        var bbox = taperSolid.Bounds().Value;
        var size = Math.Max(1, b) / 2;
        if (direction.Z > 0)
        {
            Check.AlmostEqual(new Point3D(-size, -size, 0), bbox.Minimum, 1);
            Check.AlmostEqual(new Point3D(size, size, h), bbox.Maximum, 1);
        }
        else
        {
            Check.AlmostEqual(new Point3D(-size, -size, -h), bbox.Minimum, 1);
            Check.AlmostEqual(new Point3D(size, size, 0), bbox.Maximum, 1);
        }
    }

    [Fact]
    public void ExtrudeTaperRecessIsDraftedShortOfItsChange()
    {
        // A cross with rounded inner corners, as cut for a Phillips recess, is drafted short of where its arms, 5.3 / 6 wide, close up: 5.3 / 12 / tan 20° along. Past that the loft was a
        // valid solid whose sides crossed (Swarf's request 32), and it now fails saying so
        var cross = (new Rectangle(5.3, 5.3 / 6) + new Rectangle(5.3 / 6, 5.3)).SingleFace();
        var inner = new ShapeList<Vertex>(cross.Vertices()).OrderByDistanceTo(new Point3D(0, 0, 0))[..4];
        var recess = cross.Fillet2DOrThrow(5.3 / 3, inner);
        var tapered = Operations.Extrude(recess, new Vector3D(0, 0, -1.2).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(20), Direction = new Vector3D(0, 0, -1.2), Clean = false }).Value.Solids()[0];
        Assert.True(tapered.IsValid);
        Check.AlmostEqual(-1.2, tapered.Bounds().Value.Minimum.Z, 5);
        var e = Operations.Extrude(recess, new Vector3D(0, 0, -3.27).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(20), Direction = new Vector3D(0, 0, -3.27), Clean = false });
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, e.Error!.Code);
        Assert.True(e.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
        Check.AlmostEqual(5.3 / 12 / Math.Tan(20 * Math.PI / 180), bound, 4);
    }

    [Fact]
    public void ExtrudeTaperWithHole()
    {
        var rectHole = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 0.25)).Value]).Value.Reversed()]).Value;
        var direction = new Vector3D(0, 0, 0.5);
        const double taper = 10;
        var taperSolid = Operations.Extrude(rectHole, direction.Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper), Direction = direction, Clean = false }).Value.Solids()[0];
        var offsetAmt = -direction.Magnitude * Math.Tan(taper * Math.PI / 180);
        var hole = taperSolid.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis)[^1];
        Check.AlmostEqual(0.25 - offsetAmt, hole.Radius!.Value, 5);
    }

    [Fact]
    public void ExtrudeTaperWithHoleFlipped()
    {
        var rectHole = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 0.25)).Value]).Value.Reversed()]).Value;
        var direction = new Vector3D(0, 0, 1);
        const double taper = 10;
        // The hole tapered the other way is ReverseHoleTaper (the factory's flipInner: false; decision 3045)
        var options = new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper), Direction = direction, Clean = false };
        var taperSolidT = Operations.Extrude(rectHole, direction.Magnitude, options).Value.Solids()[0];
        var taperSolidF = Operations.Extrude(rectHole, direction.Magnitude, options with { ReverseHoleTaper = true }).Value.Solids()[0];
        var holeT = taperSolidT.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis)[^1];
        var holeF = taperSolidF.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis)[^1];
        Assert.True(holeT.Radius > holeF.Radius);
    }

    [Fact]
    public void ExtrudeTaperHoleThroughWall()
    {
        // The hole widens as the walls close in and breaks through them part way up: the draft isn't a solid there, so each
        // wire is ruled and the hole's cut from the outer one's: against its volume worked out here, the rectangle drawn in
        // less the disc widened, clipped to it, integrated along the length. Past where they meet the solid isn't one
        // outline's taper, and it says so: a warning, its bound where the disc of radius 3 + d meets the side 6 − d, d = 1.5
        // (decision 2937, amended)
        var rectHole = global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-12 * 0.5, 12 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 3)).Value]).Value.Reversed()]).Value;
        // The operation carries the warning on its result
        var made = Operations.Extrude(rectHole, new Vector3D(0, 0, 5).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(20), Direction = new Vector3D(0, 0, 5), Clean = false });
        var taperSolid = made.Value.Solids()[0];
        var met = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.TaperChangesShape);
        Assert.True(met.TryGetValue(DiagnosticValue.Bound, out var bound));
        Assert.Equal(1.5 / Math.Tan(20 * Math.PI / 180), bound, 1e-6);
        Assert.True(taperSolid.IsValid);
        var t = Math.Tan(20 * Math.PI / 180);
        static double Clipped(double a, double b, double r)
        {
            // The disc of radius r within the rectangle |x| ≤ a, |y| ≤ b, by Simpson's rule across x
            const int n = 4000;
            var w = Math.Min(a, r);
            double sum = 0;
            for (int k = 0; k <= n; k++)
            {
                var x = -w + 2 * w * k / n;
                sum += (k == 0 || k == n ? 1 : k % 2 == 1 ? 4 : 2) * 2 * Math.Min(b, Math.Sqrt(Math.Max(0, r * r - x * x)));
            }
            return 2 * w / (3 * n) * sum;
        }
        const int slices = 400;
        double volume = 0;
        for (int k = 0; k <= slices; k++)
        {
            var d = 5.0 * k / slices * t;
            var area = (20 - 2 * d) * (12 - 2 * d) - Clipped(10 - d, 6 - d, 3 + d);
            volume += (k == 0 || k == slices ? 1 : k % 2 == 1 ? 4 : 2) * area;
        }
        volume *= 5.0 / (3 * slices);
        Assert.Equal(volume, taperSolid.Volume, 2);
    }

    [Fact]
    public void ExtrudeTaperOblique()
    {
        var rect = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        var rectHole = global::Kerf.Construction.ShapeFactory.WithHoles(rect, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 0.25)).Value]).Value.Reversed()]).Value;
        var oRectHole = rectHole.Moved(Placement.At(new Point3D(0, 0, 0)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(1, 0.1, 0)).ToDirection()), Angle.FromDegrees(77)));
        var taper0 = Operations.Extrude(rectHole, new Vector3D(0, 0, 1).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5), Direction = new Vector3D(0, 0, 1), Clean = false }).Value.Solids()[0];
        var taper1 = Operations.Extrude(oRectHole, oRectHole.NormalAt().Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5), Direction = oRectHole.NormalAt(), Clean = false }).Value.Solids()[0];
        Check.AlmostEqual(taper0.Volume, taper1.Volume, 5);
    }

    [Fact]
    public void ExtrudeTaperFollowsDirection()
    {
        // Issues #553, #987: the winding of the profile must not set the direction
        Point3D[] points = [new Point3D(0, 0, 0), new Point3D(0, -20, 0), new Point3D(-10, -21, 0), new Point3D(-11, 0, 0)];
        foreach (var outline in new[] { points, points.Reverse().ToArray() })
        {
            var profile = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([.. outline], closed: true).Value).Value;
            foreach (var direction in new Vector3D[] { new Vector3D(0, 0, 5), new Vector3D(0, 0, -5) })
            {
                var box = Operations.Extrude(profile, direction.Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(1), Direction = direction, Clean = false }).Value.Solids()[0].Bounds().Value;
                Check.AlmostEqual(5, box.Maximum.Z - box.Minimum.Z, 5);
                Check.AlmostEqual(direction.Z / 2, box.Center.Z, 5);
            }
        }
    }

    [Fact]
    public void ExtrudeTaperKeepsPlanarSides()
    {
        var tapered = Operations.Extrude(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, new Vector3D(0, 0, 5).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-10), Direction = new Vector3D(0, 0, 5), Clean = false }).Value.Solids()[0];
        Assert.All(tapered.Faces(), f => Assert.Equal(GeometryKind.Plane, f.GeometryKind));
    }

    [Fact]
    public void ExtrudeTaperStar()
    {
        // Issue #568: three thin bars crossing at the origin, widening taper
        var bar = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-100 * 0.5, 100 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        var star = (bar + bar.Rotated(Axis3D.ZAxis, Angle.FromDegrees(60)) + bar.Rotated(Axis3D.ZAxis, Angle.FromDegrees(120))).SingleFace();
        var tapered = Operations.Extrude(star, new Vector3D(0, 0, -2).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-15), Direction = new Vector3D(0, 0, -2), Clean = false }).Value.Solids()[0];
        Assert.True(tapered.IsValid);
        Assert.True(tapered.Volume > star.Area * 2);
    }

    [Fact]
    public void ExtrudeTaperCurvedProfile()
    {
        // The sides of an ellipse cannot be drafted, so it is lofted
        var ellipse = global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 8, 4))).Value]).Value).Value;
        var tapered = Operations.Extrude(ellipse, new Vector3D(0, 0, 5).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10), Direction = new Vector3D(0, 0, 5), Clean = false }).Value.Solids()[0];
        Assert.True(tapered.IsValid);
        Assert.True(tapered.Volume < ellipse.Area * 5);
        Check.AlmostEqual(5, tapered.Bounds().Value.Maximum.Z, 5);

        var holed = global::Kerf.Construction.ShapeFactory.WithHoles(ellipse, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value.Reversed()]).Value;
        var taperedHoled = Operations.Extrude(holed, new Vector3D(0, 0, 5).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10), Direction = new Vector3D(0, 0, 5), Clean = false }).Value.Solids()[0];
        Assert.True(taperedHoled.IsValid);
        Assert.True(taperedHoled.Volume < tapered.Volume);
    }

    [Fact]
    public void ExtrudeTaperCollapsingProfile()
    {
        // Issue #567: a 15 degree taper over 2 closes up the 1 wide arms
        var cross = (global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value + global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value).SingleFace();
        Assert.True(Operations.Extrude(cross, new Vector3D(0, 0, 2).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10), Direction = new Vector3D(0, 0, 2), Clean = false }).Value.Solids()[0].IsValid);
        var e = Operations.Extrude(cross, new Vector3D(0, 0, 2).Magnitude, new ModelExtrudeOptions { Taper = Angle.FromDegrees(15), Direction = new Vector3D(0, 0, 2), Clean = false });
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, e.Error!.Code);
    }

    [Fact]
    public void ExtrudeLinearWithRotation()
    {
        static void CheckTwist(Solid twist)
        {
            Check.AlmostEqual(1, twist.Volume, 5);
            var top = twist.Faces().OrderBy(Axis3D.ZAxis)[^1].Rotated(Axis3D.ZAxis, Angle.FromDegrees(45));
            var bottom = twist.Faces().OrderBy(Axis3D.ZAxis)[0];
            var intersect = top.Translated(new Vector3D(0, 0, -1)).Intersect(bottom);
            var area = intersect.SelectMany(s => s.Faces()).Sum(f => f.Area);
            Check.AlmostEqual(1, area, 5);
        }
        // Face
        CheckTwist(ShapeBuilders.TwistedExtrusion(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, center: new Point3D(0, 0, 0), normal: new Vector3D(0, 0, 1), angle: Angle.FromDegrees(45)));
        // Wire
        CheckTwist(ShapeBuilders.TwistedExtrusion(global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value, center: new Point3D(0, 0, 0), normal: new Vector3D(0, 0, 1), angle: Angle.FromDegrees(45)));
    }

    [Fact]
    public void MakeLoft()
    {
        var loft = (Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(0, 0, 1)), 1)).Value]).Value]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape;
        Check.AlmostEqual((4 + Math.PI) / 2, loft.Volume, 1);

        Assert.ThrowsAny<ArgumentException>(() => (Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape);
    }

    [Fact]
    public void MakeLoftWithVertices()
    {
        var loft = (Solid)global::Kerf.Construction.Sweeps.Loft([global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, -1)), global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.5 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.5 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.5 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.5 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 1))], new global::Kerf.Construction.LoftOptions { Ruled = true }).Value.Shape;
        Check.AlmostEqual(1, loft.Volume, 5);

        Assert.Equal("construction.loft-wrong-usage", global::Kerf.Construction.Sweeps.Loft([global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 1)), global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value]).Error!.Code.Value);
        Assert.Equal("construction.loft-wrong-usage", global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Vertex>)[global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 1)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 2))]).Select(shape => ((IShape)shape).AsShape())]).Error!.Code.Value);
        Assert.Equal("construction.loft-wrong-usage",
            global::Kerf.Construction.Sweeps.Loft([global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 1)), global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 2)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 3))]).Error!.Code.Value);

        // Two vertices, but not one at each end of the list
        Assert.Equal("construction.loft-wrong-usage", global::Kerf.Construction.Sweeps.Loft([global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 1)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 2)), global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / 2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(1.0 / -2.0, 1.0 / 2.0, 0))], closed: true).Value]).Error!.Code.Value);
    }

    [Fact]
    public void ExtrudeUntil()
    {
        var square = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        var box = global::Kerf.Construction.Primitives.Box(4, 4, 1, Frame3D.At(new Point3D(-2, -2, 3))).Value.Shape;
        var extrusion = Operations.Extrude(square, Until.Last, box, new ModelExtrudeOptions { Direction = new Vector3D(0, 0, 1), Clean = false }).Value.Solids()[0];
        Check.AlmostEqual(4, extrusion.Volume, 5);

        box = global::Kerf.Construction.Primitives.Box(4, 4, 1, Frame3D.At(new Point3D(-2, -2, -3))).Value.Shape;
        extrusion = Operations.Extrude(square, Until.Previous, box, new ModelExtrudeOptions { Direction = new Vector3D(0, 0, 1), Clean = false }).Value.Solids()[0];
        Check.AlmostEqual(2, extrusion.Volume, 5);
    }

    [Fact]
    public void Sweep()
    {
        var path = new global::Kerf.Modeling.Spline([new Point3D(0, 0, 0), new Point3D(3, 5, 0), new Point3D(7, -2, 0)]).Edge;
        var section = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(path.PositionAt(0), zDirection: path.TangentAt(0)), 1)).Value]).Value;
        var area = global::Kerf.Construction.ShapeFactory.FromWire(section).Value.Area;
        var swept = global::Kerf.Construction.Sweeps.Sweep(section, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([path]).Value).Value.Shape;
        Check.AlmostEqual(path.Length * area, swept.Volume, 0);
    }

    [Fact]
    public void HollowSweep()
    {
        var path = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 5)).Value;
        var section = (global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value - global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-0.1 * 0.5, 0.1 * 0.5), new Interval(-0.1 * 0.5, 0.1 * 0.5)), checkResult: true).Value).Faces()[0];
        var swept = Operations.Sweep(section, path, new ModelSweepOptions { Clean = false }).Value.Shape.Solids()[0];
        Check.AlmostEqual(5 * (1 - 0.1 * 0.1), swept.Volume, 5);
    }

    // Spline(points, tangents=...) is Edge.make_spline with the tangents normalized and scale=True, as the Spline object makes it
    static Edge Spline(Point3D start, Point3D end, Point3D tangent0, Point3D tangent1) =>
        new global::Kerf.Modeling.Spline([new SplinePoint(start) { Tangents = [new SplineTangent.Along(tangent0.ToVector())] }, new SplinePoint(end) { Tangents = [new SplineTangent.Along(tangent1.ToVector())] }]).Edge;

    [Fact]
    public void SweepMulti()
    {
        var f0 = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value;
        var f1 = Placement.Translation(10) * global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value).Value;
        var path = Spline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(0, 0, 1), new Point3D(0, 0, -1));
        var binormal = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 1, 0), new Point3D(10, 1, 0)).Value;
        // Refused since kernel decision 93802 (the owner's ruling): a real crossing. Its side passes through the circle's
        // face, the end cap, 0.005 deep and 0.03 inside the rim of radius 1, near (9.07, 0.27, 0), so the solid crosses
        // itself there. It held 23.862 (23.782 before kernel decision 2917's third round), the sliver too thin to move it
        var guided = Operations.Sweep([f0, f1], path, new ModelSweepOptions { Multisection = true, Frame = ModelSweepFrame.Rail(binormal), Clean = false });
        Assert.Equal(global::Kerf.Construction.ConstructionDiagnostics.SweepFolds, guided.Error!.Code);
        Assert.Contains("a plane it meets, inside its outline", guided.Error.Message, StringComparison.Ordinal);

        path = Spline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(0, 0, 1), new Point3D(1, 0, 0));
        // The path ends along x, in the circle's plane, so the sweep turns the circle edge-on there and folds through itself
        // near (9.77, -0.98, 0), proved by Surfaces.Folds; it held 6.981 where the sections square to the path, guided,
        // held 23.862, made silently until lane SCX (kernel decision 99401, placeholder): the cells there, whose triangles
        // come within their sags of each other, are now asked whether their surfaces cross, and they do, near (9.20, -0.95,
        // 0.06)
        var swept = Operations.Sweep([f0, f1], path, new ModelSweepOptions { Multisection = true, Clean = false });
        Assert.Equal(global::Kerf.Construction.ConstructionDiagnostics.SweepFolds, swept.Error!.Code);
        Assert.Contains("crosses itself", swept.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void SweepFailsWhenInvalid()
    {
        // A sweep that folds over itself isn't a success, but the shape can still be looked at (decision 1742)
        var path = global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(0, 20, 0), new Point3D(20, 20, 0), new Point3D(20, 0, 0)], closed: false).Value;
        var section = Frame3D.At(new Point3D(0, 20, 0), zDirection: new Vector3D(1, 0, 0)) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value;
        // A corner is refused unless a rule is chosen, where the transformed corner it took by default held the wrong
        // volume (kernel decision 3385); mitered, it holds the section's area times the path's length
        var failed = Operations.Sweep(section, path, new ModelSweepOptions { Clean = false });
        Assert.Equal(ModelingDiagnostics.SweepCorner, failed.Error!.Code);
        Assert.ThrowsAny<InvalidOperationException>(() => failed.Value);
        var mitered = Operations.Sweep(section, path, new ModelSweepOptions { Clean = false, Corners = SweepCorners.Mitered }).Value.Shape;
        Assert.True(mitered.IsValid);
        Check.AlmostEqual(100 * 40, mitered.Volume, 6);

        var arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 5), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        var profiles = new[] { 0.0, 1.0 }.Select(u => Frame3D.At(arc.PositionAt(u), zDirection: arc.TangentAt(u)) * global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-30 * 0.5, 30 * 0.5), new Interval(-30 * 0.5, 30 * 0.5)), checkResult: true).Value);
        var multi = Operations.Sweep(profiles, arc, new ModelSweepOptions { Multisection = true, Clean = false });
        // Measured before it is built (kernel decision 3384): the section reaches past the arc's centre
        Assert.Equal(ModelingDiagnostics.SweepTooTight, multi.Error!.Code);
    }

    [Fact]
    public void Offset3D() =>
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.Offset3D(null, 0.1, kind: JoinKind.Tangent));

    [Fact]
    public void Revolve()
    {
        // Solid.Revolve of a wire, deleted (decision 3039): the face of the wire, as the factory made it, revolved
        var wire = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(10, 0, 0))))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.SingleWire();
        var r = global::Kerf.Construction.Sweeps.Revolve(global::Kerf.Construction.ShapeFactory.FromWire(wire, planarOnly: true, fix: true).Value, Axis3D.YAxis, Angle.FromDegrees(180), copyProfile: true).Value.Shape;
        Assert.Equal(6, r.Faces().Count);
    }

    [Fact]
    public void FromBoundingBox()
    {
        var cyl = global::Kerf.Construction.Primitives.Cylinder(0.001, 10).Value.Shape.Located(Placement.FromFrame(Frame3D.Isometric));
        var cyl2 = global::Kerf.Construction.Primitives.Cylinder(1, 10).Value.Shape.Located(Placement.FromFrame(Frame3D.Isometric));
        // Solid.FromBoundingBox, deleted (decision 3039): a box the size of the bounding box, where it is
        var box = cyl.Bounds().Value;
        var rbb = global::Kerf.Construction.Primitives.Box(box.Size.X, box.Size.Y, box.Size.Z).Value.Shape.Located(Placement.At(box.Minimum));
        var oriented = cyl.OrientedBounds().Value;
        var obb = global::Kerf.Construction.Primitives.Box(oriented.Size.X, oriented.Size.Y, oriented.Size.Z, Placement.Translation(-oriented.Size / 2).Frame.Moved(oriented.Placement)).Value.Shape;
        var oriented2 = cyl2.OrientedBounds().Value;
        var obb2 = global::Kerf.Construction.Primitives.Box(oriented2.Size.X, oriented2.Size.Y, oriented2.Size.Z, Placement.Translation(-oriented2.Size / 2).Frame.Moved(oriented2.Placement)).Value.Shape;

        Check.AlmostEqual(Math.Pow(10, 3) * Math.Sqrt(3) / 9, rbb.Volume, 0);
        Assert.True(rbb.Volume > obb.Volume);
        Check.AlmostEqual(40, obb2.Volume, 4);
    }
}

/// <summary>An outward offset with openings comes back as a forward solid.</summary>
/// <remarks>
/// OCCT returns it with inward faces under a REVERSED flag, which volume and validity checks accept but the fillet
/// builder does not.
/// </remarks>
public class OffsetOrientationTests
{
    [Fact]
    public void OffsetCupCanBeFilleted()
    {
        var cone = global::Kerf.Construction.Primitives.Cone(22.5, 33.75, 40).Value.Shape;
        var cup = TopoUtil.As3D(cone.Offset3D(cone.Faces().OrderBy(Axis3D.ZAxis)[^1..], 3, kind: JoinKind.Intersection));
        Assert.Equal(Orientation.Forward, cup.AsShape().Orientation);
        Assert.True(cup.Volume > 0);
        var rim = cup.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis)[0];
        var rounded = cup.FilletedOrThrow(1, [rim]);
        Assert.True(rounded.IsValid);
        Assert.InRange(rounded.Volume, cup.Volume - cup.Volume / 100, cup.Volume + cup.Volume / 100);
        Assert.True(rounded.Volume < cup.Volume);
    }

    [Theory]
    [InlineData(2, JoinKind.Arc)]
    [InlineData(2, JoinKind.Intersection)]
    [InlineData(-2, JoinKind.Arc)]
    [InlineData(-2, JoinKind.Intersection)]
    public void OffsetBoxBothWaysAndKinds(double amount, JoinKind kind)
    {
        var box = global::Kerf.Construction.Primitives.Box(30, 20, 10).Value.Shape;
        var top = box.Faces().OrderBy(Axis3D.ZAxis)[^1..];
        var shelled = TopoUtil.As3D(box.Offset3D(top, amount, kind: kind));
        Assert.Equal(Orientation.Forward, shelled.AsShape().Orientation);
        Assert.True(shelled.Volume > 0);
        // The sharp edges around the opening fillet on every variant
        var rim = shelled.Edges().Where(GeometryKind.Line).GroupBy(Axis3D.ZAxis)[^1];
        var rounded = shelled.FilletedOrThrow(0.5, rim);
        Assert.True(rounded.IsValid);
        Assert.True(rounded.Volume < shelled.Volume);
    }
}

public class SolidDraftTests
{
    readonly Solid _box;
    readonly ShapeList<Face> _sides;
    readonly Face _bottomFace;
    readonly Frame3D _neutralPlane;

    public SolidDraftTests()
    {
        // A simple box to test draft
        _box = global::Kerf.Construction.Primitives.Box(10, 10, 10, Frame3D.At(new Point3D(-5, -5, -5))).Value.Shape;
        _sides = _box.Faces().NotParallelTo(Axis3D.ZAxis);
        _bottomFace = _box.Faces().OrderBy(Axis3D.ZAxis)[0];
        _neutralPlane = Frame3D.Of(_bottomFace);
    }

    [Fact]
    public void SuccessfulDraft()
    {
        // A draft operation completes successfully on planar faces
        var drafted = _box.Draft(_sides, _neutralPlane, Angle.FromDegrees(5));
        Check.Is<Solid>(drafted);
        Assert.NotEqual(_box.Volume, drafted.Volume);
    }

    [Fact]
    public void UnsupportedGeometry()
    {
        // Unsupported face geometry is rejected: a toroidal face
        var torus = global::Kerf.Construction.Primitives.Torus(5, 1).Value.Shape;
        var e = Assert.Throws<ModelingException>(() => torus.Draft([torus.Faces()[0]], _neutralPlane, Angle.FromDegrees(5)));
        Assert.Equal(ModelingDiagnostics.DraftFailed, e.Error.Code);
        Assert.Contains("a draft takes planes, cylinders and cones only", e.Message);
    }

    [Fact]
    public void DraftAngleErrorContents()
    {
        // A failed draft's error (build123d's DraftAngleError until unit 10M2) holds the problematic shape
        var face = _sides[0];
        var shape = _box;
        var err = Failures.Expected(ModelingDiagnostics.DraftFailed, "msg", default, null, face, shape);
        Assert.Equal("msg", err.Message);
        var error = Failures.DiagnosticsOf(err)[0];
        Assert.True(error.Shapes[0].IsSame(face));
        Assert.True(error.Shapes[1].IsSameAndOriented(shape));
    }
}
