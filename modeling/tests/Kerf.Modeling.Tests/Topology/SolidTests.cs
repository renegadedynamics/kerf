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
        var boxFaces = Solid.MakeBox(1, 1, 1).Faces();
        var boxShell = Shell.Make(boxFaces);
        var box = Solid.Make(boxShell);
        Check.AlmostEqual(6, box.Area, 5);
        Check.AlmostEqual(1, box.Volume, 5);
        Assert.True(box.IsValid);
    }

    [Fact]
    public void Extrude()
    {
        var v = Edge.Extrude(Vertex.Make(1, 1, 1), new Vector3D(0, 0, 1));
        Check.AlmostEqual(1, v.Length, 5);

        var e = Face.Extrude(Edge.MakeLine(new Point3D(2, 1, 0), new Point3D(2, 0, 0)), new Vector3D(0, 0, 1));
        Check.AlmostEqual(1, e.Area, 5);

        var w = Shell.Extrude(Wire.Make([Edge.MakeLine(new Point3D(1, 1, 0), new Point3D(0, 2, 0)), Edge.MakeLine(new Point3D(1, 1, 0), new Point3D(1, 0, 0))]), new Vector3D(0, 0, 1));
        Check.AlmostEqual(1 + Math.Sqrt(2), w.Area, 5);

        var f = Solid.Extrude(Face.MakeRect(1, 1), new Vector3D(0, 0, 1));
        Check.AlmostEqual(1, f.Volume, 5);

        var s = Compound.Extrude(
            Shell.Make(Solid.MakeBox(1, 1, 1).Located(Placement.At(new Point3D(-2, 1, 0))).Faces().OrderBy(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 1, 1)))[^2..]),
            new Vector3D(0.1, 0.1, 0.1));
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
        var rect = Face.MakeRect(a, a);
        var face = flipped ? (Face)(-rect) : rect;
        var direction = new Vector3D(0, 0, directionZ);
        var offsetAmt = -direction.Magnitude * Math.Tan(taper * Math.PI / 180);
        var taperSolid = Solid.ExtrudeTaper(face, direction, Angle.FromDegrees(taper));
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
        var recess = cross.Fillet2D(5.3 / 3, inner);
        var tapered = Solid.ExtrudeTaper(recess, new Vector3D(0, 0, -1.2), Angle.FromDegrees(20));
        Assert.True(tapered.IsValid);
        Check.AlmostEqual(-1.2, tapered.Bounds().Value.Minimum.Z, 5);
        var e = Assert.Throws<ModelingException>(() => Solid.ExtrudeTaper(recess, new Vector3D(0, 0, -3.27), Angle.FromDegrees(20)));
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, e.Error.Code);
        Assert.True(e.Error.TryGetValue(DiagnosticValue.Bound, out var bound));
        Check.AlmostEqual(5.3 / 12 / Math.Tan(20 * Math.PI / 180), bound, 4);
    }

    [Fact]
    public void ExtrudeTaperWithHole()
    {
        var rectHole = Face.MakeRect(1, 1).MakeHoles([Wire.MakeCircle(0.25)]);
        var direction = new Vector3D(0, 0, 0.5);
        const double taper = 10;
        var taperSolid = Solid.ExtrudeTaper(rectHole, direction, Angle.FromDegrees(taper));
        var offsetAmt = -direction.Magnitude * Math.Tan(taper * Math.PI / 180);
        var hole = taperSolid.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis)[^1];
        Check.AlmostEqual(0.25 - offsetAmt, hole.Radius!.Value, 5);
    }

    [Fact]
    public void ExtrudeTaperWithHoleFlipped()
    {
        var rectHole = Face.MakeRect(1, 1).MakeHoles([Wire.MakeCircle(0.25)]);
        var direction = new Vector3D(0, 0, 1);
        const double taper = 10;
        var taperSolidT = Solid.ExtrudeTaper(rectHole, direction, Angle.FromDegrees(taper), true);
        var taperSolidF = Solid.ExtrudeTaper(rectHole, direction, Angle.FromDegrees(taper), false);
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
        var rectHole = Face.MakeRect(20, 12).MakeHoles([Wire.MakeCircle(3)]);
        using var warnings = Warnings.Capture();
        var taperSolid = Solid.ExtrudeTaper(rectHole, new Vector3D(0, 0, 5), Angle.FromDegrees(20));
        var met = Assert.Single(warnings.Diagnostics, d => d.Code == ModelingDiagnostics.TaperChangesShape);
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
        var rect = Face.MakeRect(2, 1);
        var rectHole = rect.MakeHoles([Wire.MakeCircle(0.25)]);
        var oRectHole = (Face)rectHole.Moved(Placement.At(new Point3D(0, 0, 0)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(1, 0.1, 0)).ToDirection()), Angle.FromDegrees(77)));
        var taper0 = Solid.ExtrudeTaper(rectHole, new Vector3D(0, 0, 1), Angle.FromDegrees(5));
        var taper1 = Solid.ExtrudeTaper(oRectHole, oRectHole.NormalAt(), Angle.FromDegrees(5));
        Check.AlmostEqual(taper0.Volume, taper1.Volume, 5);
    }

    [Fact]
    public void ExtrudeTaperFollowsDirection()
    {
        // Issues #553, #987: the winding of the profile must not set the direction
        Point3D[] points = [new Point3D(0, 0, 0), new Point3D(0, -20, 0), new Point3D(-10, -21, 0), new Point3D(-11, 0, 0)];
        foreach (var outline in new[] { points, points.Reverse().ToArray() })
        {
            var profile = Face.Make(Wire.MakePolygon(outline));
            foreach (var direction in new Vector3D[] { new Vector3D(0, 0, 5), new Vector3D(0, 0, -5) })
            {
                var box = Solid.ExtrudeTaper(profile, direction, Angle.FromDegrees(1)).Bounds().Value;
                Check.AlmostEqual(5, box.Maximum.Z - box.Minimum.Z, 5);
                Check.AlmostEqual(direction.Z / 2, box.Center.Z, 5);
            }
        }
    }

    [Fact]
    public void ExtrudeTaperKeepsPlanarSides()
    {
        var tapered = Solid.ExtrudeTaper(Face.MakeRect(10, 10), new Vector3D(0, 0, 5), Angle.FromDegrees(-10));
        Assert.All(tapered.Faces(), f => Assert.Equal(GeometryKind.Plane, f.GeomType));
    }

    [Fact]
    public void ExtrudeTaperStar()
    {
        // Issue #568: three thin bars crossing at the origin, widening taper
        var bar = Face.MakeRect(100, 1);
        var star = (bar + bar.Rotated(Axis3D.ZAxis, Angle.FromDegrees(60)) + bar.Rotated(Axis3D.ZAxis, Angle.FromDegrees(120))).SingleFace();
        var tapered = Solid.ExtrudeTaper(star, new Vector3D(0, 0, -2), Angle.FromDegrees(-15));
        Assert.True(tapered.IsValid);
        Assert.True(tapered.Volume > star.Area * 2);
    }

    [Fact]
    public void ExtrudeTaperCurvedProfile()
    {
        // The sides of an ellipse cannot be drafted, so it is lofted
        var ellipse = Face.Make(Wire.Make(Edge.MakeEllipse(8, 4)));
        var tapered = Solid.ExtrudeTaper(ellipse, new Vector3D(0, 0, 5), Angle.FromDegrees(10));
        Assert.True(tapered.IsValid);
        Assert.True(tapered.Volume < ellipse.Area * 5);
        Check.AlmostEqual(5, tapered.Bounds().Value.Maximum.Z, 5);

        var holed = ellipse.MakeHoles([Wire.MakeCircle(1)]);
        var taperedHoled = Solid.ExtrudeTaper(holed, new Vector3D(0, 0, 5), Angle.FromDegrees(10));
        Assert.True(taperedHoled.IsValid);
        Assert.True(taperedHoled.Volume < tapered.Volume);
    }

    [Fact]
    public void ExtrudeTaperCollapsingProfile()
    {
        // Issue #567: a 15 degree taper over 2 closes up the 1 wide arms
        var cross = (Face.MakeRect(10, 1) + Face.MakeRect(1, 10)).SingleFace();
        Assert.True(Solid.ExtrudeTaper(cross, new Vector3D(0, 0, 2), Angle.FromDegrees(10)).IsValid);
        var e = Assert.Throws<ModelingException>(() => Solid.ExtrudeTaper(cross, new Vector3D(0, 0, 2), Angle.FromDegrees(15)));
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, e.Error.Code);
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
        CheckTwist(Solid.ExtrudeLinearWithRotation(Face.MakeRect(1, 1), center: new Point3D(0, 0, 0), normal: new Vector3D(0, 0, 1), angle: Angle.FromDegrees(45)));
        // Wire
        CheckTwist(Solid.ExtrudeLinearWithRotation(Wire.MakeRect(1, 1), center: new Point3D(0, 0, 0), normal: new Vector3D(0, 0, 1), angle: Angle.FromDegrees(45)));
    }

    [Fact]
    public void MakeLoft()
    {
        var loft = Solid.MakeLoft([Wire.MakeRect(2, 2), Wire.MakeCircle(1, Frame3D.At(new Point3D(0, 0, 1)))]);
        Check.AlmostEqual((4 + Math.PI) / 2, loft.Volume, 1);

        Assert.Throws<ArgumentException>(() => Solid.MakeLoft([Wire.MakeRect(1, 1)]));
    }

    [Fact]
    public void MakeLoftWithVertices()
    {
        var loft = Solid.MakeLoft([Vertex.Make(0, 0, -1), Wire.MakeRect(1, 1.5), Vertex.Make(0, 0, 1)], true);
        Check.AlmostEqual(1, loft.Volume, 5);

        Assert.Throws<ArgumentException>(() => Solid.MakeLoft([Wire.MakeRect(1, 1), Vertex.Make(0, 0, 1), Wire.MakeRect(1, 1)]));
        Assert.Throws<ArgumentException>(() => Solid.MakeLoft([Vertex.Make(0, 0, 1), Vertex.Make(0, 0, 2)]));
        Assert.Throws<ArgumentException>(() =>
            Solid.MakeLoft([Vertex.Make(0, 0, 1), Wire.MakeRect(1, 1), Vertex.Make(0, 0, 2), Vertex.Make(0, 0, 3)]));

        // Two vertices, but not one at each end of the list
        var e = Assert.Throws<ArgumentException>(() =>
            Solid.MakeLoft([Vertex.Make(0, 0, 1), Vertex.Make(0, 0, 2), Wire.MakeRect(1, 1)]));
        Assert.Contains("beginning and end of the list", e.Message);
    }

    [Fact]
    public void ExtrudeUntil()
    {
        var square = Face.MakeRect(1, 1);
        var box = Solid.MakeBox(4, 4, 1, Frame3D.At(new Point3D(-2, -2, 3)));
        var extrusion = Solid.ExtrudeUntil(square, box, new Vector3D(0, 0, 1), Until.Last);
        Check.AlmostEqual(4, extrusion.Volume, 5);

        box = Solid.MakeBox(4, 4, 1, Frame3D.At(new Point3D(-2, -2, -3)));
        extrusion = Solid.ExtrudeUntil(square, box, new Vector3D(0, 0, 1), Until.Previous);
        Check.AlmostEqual(2, extrusion.Volume, 5);
    }

    [Fact]
    public void Sweep()
    {
        var path = Edge.MakeSpline([new Point3D(0, 0, 0), new Point3D(3, 5, 0), new Point3D(7, -2, 0)]);
        var section = Wire.MakeCircle(1, Frame3D.At(path.PositionAt(0), zDirection: path.TangentAt(0)));
        var area = Face.Make(section).Area;
        var swept = Solid.Sweep(section, path);
        Check.AlmostEqual(path.Length * area, swept.Volume, 0);
    }

    [Fact]
    public void HollowSweep()
    {
        var path = Edge.MakeLine(new Point3D(0, 0, 0), new Point3D(0, 0, 5));
        var section = (Face.MakeRect(1, 1) - Face.MakeRect(0.1, 0.1)).Faces()[0];
        var swept = Solid.Sweep(section, path);
        Check.AlmostEqual(5 * (1 - 0.1 * 0.1), swept.Volume, 5);
    }

    // Spline(points, tangents=...) is Edge.make_spline with the tangents normalized and scale=True
    static Edge Spline(Point3D start, Point3D end, Point3D tangent0, Point3D tangent1) =>
        Edge.MakeSpline([start, end], [tangent0.ToVector().Normalized(), tangent1.ToVector().Normalized()], scale: true);

    [Fact]
    public void SweepMulti()
    {
        var f0 = Face.MakeRect(1, 1);
        var f1 = Placement.Translation(10) * Face.Make(Wire.MakeCircle(1));
        var path = Spline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(0, 0, 1), new Point3D(0, 0, -1));
        var binormal = Edge.MakeLine(new Point3D(0, 1, 0), new Point3D(10, 1, 0));
        var swept = Solid.SweepMulti([f0, f1], path, isFrenet: true, guide: binormal);
        // 23.782 before kernel decision 2917's third round, when a guided sweep blended its sections by the parameter
        Check.AlmostEqual(23.862, swept.Volume, 2);

        path = Spline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(0, 0, 1), new Point3D(1, 0, 0));
        swept = Solid.SweepMulti([f0, f1], path, isFrenet: true, guide: new Vector3D(5, 0, 1));
        // 20.75 before kernel decision 2917, which blends the sections by length along the path, not by its parameter
        Check.AlmostEqual(19.830, swept.Volume, 2);
    }

    [Fact]
    public void SweepFailsWhenInvalid()
    {
        // A sweep that folds over itself isn't a success, but the shape can still be looked at (decision 1742)
        var path = Wire.MakePolygon([new Point3D(0, 20, 0), new Point3D(20, 20, 0), new Point3D(20, 0, 0)], close: false);
        var section = Frame3D.At(new Point3D(0, 20, 0), zDirection: new Vector3D(1, 0, 0)) * Face.MakeRect(10, 10);
        var failed = Failures.Try(() => Solid.Sweep(section, path));
        Assert.Equal(DiagnosticCode.InvalidResult, failed.Error!.Code);
        Assert.Contains("A path with a sharp corner needs", failed.Error.Message, StringComparison.Ordinal);
        Assert.True(failed.TryGetInvalid(out var folded));
        Assert.False(folded.IsValid);
        Assert.Throws<InvalidOperationException>(() => failed.Value);

        var arc = Edge.MakeCircle(5, startAngle: Angle.FromDegrees(0), endAngle: Angle.FromDegrees(180));
        var profiles = new[] { 0.0, 1.0 }.Select(u => Frame3D.At(arc.PositionAt(u), zDirection: arc.TangentAt(u)) * Face.MakeRect(30, 30));
        var multi = Failures.Try(() => Solid.SweepMulti(profiles, arc));
        Assert.Equal(DiagnosticCode.InvalidResult, multi.Error!.Code);
        Assert.Contains("too large for the curvature", multi.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Offset3D() =>
        Assert.Throws<ArgumentOutOfRangeException>(() => Solid.MakeBox(1, 1, 1).Offset3D(null, 0.1, kind: JoinKind.Tangent));

    [Fact]
    public void Revolve()
    {
        var r = Solid.Revolve(Face.MakeRect(1, 1, Frame3D.At(new Point3D(10, 0, 0))).SingleWire(), Angle.FromDegrees(180), axis: Axis3D.YAxis);
        Assert.Equal(6, r.Faces().Count);
    }

    [Fact]
    public void FromBoundingBox()
    {
        var cyl = (Solid)Solid.MakeCylinder(0.001, 10).Located(Placement.FromFrame(Frame3D.Isometric));
        var cyl2 = (Solid)Solid.MakeCylinder(1, 10).Located(Placement.FromFrame(Frame3D.Isometric));
        var rbb = Solid.FromBoundingBox(cyl.Bounds().Value);
        var obb = Solid.FromBoundingBox(cyl.OrientedBounds().Value);
        var obb2 = Solid.FromBoundingBox(cyl2.OrientedBounds().Value);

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
        var cone = Solid.MakeCone(22.5, 33.75, 40);
        var cup = TopoUtil.As3D(cone.Offset3D(cone.Faces().OrderBy(Axis3D.ZAxis)[^1..], 3, kind: JoinKind.Intersection));
        Assert.Equal(Orientation.Forward, cup.AsShape().Orientation);
        Assert.True(cup.Volume > 0);
        var rim = cup.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis)[0];
        var rounded = cup.Fillet(1, [rim]);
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
        var box = Solid.MakeBox(30, 20, 10);
        var top = box.Faces().OrderBy(Axis3D.ZAxis)[^1..];
        var shelled = TopoUtil.As3D(box.Offset3D(top, amount, kind: kind));
        Assert.Equal(Orientation.Forward, shelled.AsShape().Orientation);
        Assert.True(shelled.Volume > 0);
        // The sharp edges around the opening fillet on every variant
        var rim = shelled.Edges().Where(GeometryKind.Line).GroupBy(Axis3D.ZAxis)[^1];
        var rounded = shelled.Fillet(0.5, rim);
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
        _box = Solid.MakeBox(10, 10, 10, Frame3D.At(new Point3D(-5, -5, -5)));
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
        var torus = Solid.MakeTorus(5, 1);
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
