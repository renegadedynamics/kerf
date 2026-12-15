// Swarf's 0.12 feedback on the loft (lane SW1): a Straight loft's faces and edges as the plain geometry they are (decision
// 91002, Swarf's request 73), CornerPairing.Matched joining smooth joins as it joins corners (decision 91001, request 72),
// and the edge-on refusal naming its section as the other loft refusals do (decision 91003, request 74). Volumes are
// checked against figures worked out here, independently of the loft.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftPlainGeometryTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // A rounded rectangle w × d, corner radius r, at height z, centered on the Z axis: drawn anticlockwise from the
    // right side's lower end, each side then the corner after it (eight edges, every join smooth)
    private static Wire RoundedRectangle(double w, double d, double r, double z, double x = 0)
    {
        var (hx, hy) = (w / 2, d / 2);
        Edge Arc(double cx, double cy, double from) =>
            ShapeFactory.Arc(new Circle3D(new Frame3D(P(x + cx, cy, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r),
                             Angle.FromRadians(from), Angle.FromRadians(from + Math.PI / 2)).Value;
        return ShapeFactory.FromEdges([
            ShapeFactory.Line(P(x + hx, -hy + r, z), P(x + hx, hy - r, z)).Value, Arc(hx - r, hy - r, 0),
            ShapeFactory.Line(P(x + hx - r, hy, z), P(x - hx + r, hy, z)).Value, Arc(-hx + r, hy - r, Math.PI / 2),
            ShapeFactory.Line(P(x - hx, hy - r, z), P(x - hx, -hy + r, z)).Value, Arc(-hx + r, -hy + r, Math.PI),
            ShapeFactory.Line(P(x - hx + r, -hy, z), P(x + hx - r, -hy, z)).Value, Arc(hx - r, -hy + r, 1.5 * Math.PI),
        ]).Value;
    }

    // A rounded rectangle's area, and a straight loft's volume between two whose sides and corners' radii change in step
    // (each a quadratic in the height, so Simpson's rule is exact)
    private static double Area(double w, double d, double r) => w * d - (4 - Math.PI) * r * r;

    private static double Slab(double w0, double d0, double r0, double w1, double d1, double r1, double h) =>
        h / 6 * (Area(w0, d0, r0) + 4 * Area((w0 + w1) / 2, (d0 + d1) / 2, (r0 + r1) / 2) + Area(w1, d1, r1));

    // Gridfinity's foot (Swarf's Examples.GridfinityBin, node foot): the cell's outline, 41.5 mm square with corners of
    // 3.75 mm, brought in all round by an inset, its corners brought in with it, at four levels: 0.8 mm up at 45°, 1.8 mm
    // upright, 2.15 mm at 45°
    private static Shape[] Foot() =>
    [
        RoundedRectangle(35.6, 35.6, 0.8, 0), RoundedRectangle(37.2, 37.2, 1.6, 0.8),
        RoundedRectangle(37.2, 37.2, 1.6, 2.6), RoundedRectangle(41.5, 41.5, 3.75, 4.75),
    ];

    private static readonly double FootVolume = Slab(35.6, 35.6, 0.8, 37.2, 37.2, 1.6, 0.8) + Slab(37.2, 37.2, 1.6, 37.2, 37.2, 1.6, 1.8)
                                                + Slab(37.2, 37.2, 1.6, 41.5, 41.5, 3.75, 2.15);

    private static Solid Built(IEnumerable<Shape> sections, ModelLoftOptions options)
    {
        var result = Loft(sections, options);
        Assert.True(result.IsSuccess, result.Error?.Message);
        var solid = result.Value.Part.Solids().Single();
        Assert.True(solid.IsValid);
        return solid;
    }

    private static Dictionary<GeometryKind, int> Kinds<T>(IEnumerable<T> shapes) where T : IShape =>
        shapes.GroupBy(s => s.GeometryKind).ToDictionary(g => g.Key, g => g.Count());

    private static readonly ModelLoftOptions Straight = new() { Interpolation = LoftInterpolation.Straight };

    // ---- Request 73: a Straight loft's faces planes, cylinders and cones, its edges lines and arcs (decision 91002) ----

    [Theory]
    [InlineData(CornerPairing.DrawingOrder)]
    [InlineData(CornerPairing.Matched)]
    public void TheGridfinityFootIsPlanesCylindersAndConesBoundedByLinesAndArcs(CornerPairing pairing)
    {
        var solid = Built(Foot(), Straight with { CornerPairing = pairing });
        Assert.Equal(FootVolume, solid.Volume, 1e-6);
        // Each band: four sides (planes) and four corners (cones on the slopes, cylinders upright); the two caps
        var faces = Kinds(solid.Faces());
        Assert.Equal(3, faces.Count);
        Assert.Equal(12 + 2, faces[GeometryKind.Plane]);
        Assert.Equal(8, faces[GeometryKind.Cone]);
        Assert.Equal(4, faces[GeometryKind.Cylinder]);
        // The sections' sides and corners as drawn, and the edges up the loft lines
        var edges = Kinds(solid.Edges());
        Assert.Equal(2, edges.Count);
        Assert.Equal(4 * 4 + 3 * 8, edges[GeometryKind.Line]);
        Assert.Equal(4 * 4, edges[GeometryKind.Circle]);
        // A corner's radius reads as drawn, on every section
        var radii = solid.Edges().Where(e => e.GeometryKind == GeometryKind.Circle).Select(e => Math.Round(e.Radius!.Value, 9)).Distinct().Order().ToArray();
        Assert.Equal([0.8, 1.6, 3.75], radii);
        // A sloped corner is the cone the slope makes: 45°
        foreach (var face in solid.Faces().Where(f => f.GeometryKind == GeometryKind.Cone))
        {
            Assert.True(face.TryGetSurface(out var surface));
            Assert.Equal(45, Math.Abs(((ConicalSurface)surface!).SemiAngle.Degrees), 9);
        }
    }

    [Fact]
    public void AFrustumBetweenTwoCirclesIsACone()
    {
        Wire Circle(double r, double z) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(new Frame3D(P(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r)).Value]).Value;
        var solid = Built([Circle(10, 0), Circle(4, 12)], Straight);
        Assert.Equal(Math.PI * 12 / 3 * (100 + 40 + 16), solid.Volume, 1e-6);
        var lateral = solid.Faces().Where(f => f.GeometryKind != GeometryKind.Plane).ToList();
        Assert.All(lateral, f => Assert.Equal(GeometryKind.Cone, f.GeometryKind));
        Assert.All(solid.Edges(), e => Assert.Contains(e.GeometryKind, new[] { GeometryKind.Line, GeometryKind.Circle }));
        // Upright, the same circle twice: a cylinder
        var upright = Built([Circle(10, 0), Circle(10, 12)], Straight);
        Assert.Equal(Math.PI * 100 * 12, upright.Volume, 1e-6);
        Assert.All(upright.Faces().Where(f => f.GeometryKind != GeometryKind.Plane), f => Assert.Equal(GeometryKind.Cylinder, f.GeometryKind));
    }

    [Fact]
    public void ATubeBetweenAnnuliHasConesInsideAndOut()
    {
        Wire Circle(double r, double z) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(new Frame3D(P(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r)).Value]).Value;
        Face Annulus(double r, double hole, double z) => ShapeFactory.FromWires(Circle(r, z), [Circle(hole, z)], fix: true).Value;
        var solid = Built([Annulus(20, 8, 0), Annulus(14, 10, 30)], Straight);
        double Frustum(double a, double b, double h) => Math.PI * h / 3 * (a * a + a * b + b * b);
        Assert.Equal(Frustum(20, 14, 30) - Frustum(8, 10, 30), solid.Volume, 1e-6);
        var cones = solid.Faces().Where(f => f.GeometryKind == GeometryKind.Cone).ToList();
        Assert.Equal(solid.Faces().Count - 2, cones.Count);
        // The hole's faces face into it: each cone's normal points towards the axis there
        foreach (var face in cones)
        {
            var center = face.Center();
            var radial = new Vector3D(center.X, center.Y, 0);
            var inner = radial.Magnitude < 12.5;
            Assert.Equal(inner, face.NormalAt(center).Dot(radial) < 0);
        }
    }

    [Fact]
    public void APrismWithAConcaveSideIsPlanesAndAHollowCylinder()
    {
        // A 20 mm square whose right side is an arc bowing in, about (20, 0) through the side's ends: a quarter turn of
        // radius √200, so the square less a circular segment of area r²/2 (π/2 − 1)
        Wire Section(double z)
        {
            var r = Math.Sqrt(200);
            var arc = ShapeFactory.Arc(new Circle3D(new Frame3D(P(20, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r),
                                       Angle.FromRadians(0.75 * Math.PI), Angle.FromRadians(1.25 * Math.PI)).Value;
            return ShapeFactory.FromEdgesInAnyOrder([
                ShapeFactory.Line(P(-10, -10, z), P(10, -10, z)).Value, arc,
                ShapeFactory.Line(P(10, 10, z), P(-10, 10, z)).Value, ShapeFactory.Line(P(-10, 10, z), P(-10, -10, z)).Value]).Value;
        }
        var solid = Built([Section(0), Section(10)], Straight);
        Assert.Equal((400 - 100 * (Math.PI / 2 - 1)) * 10, solid.Volume, 1e-6);
        var faces = Kinds(solid.Faces());
        Assert.Equal(5, faces[GeometryKind.Plane]);
        Assert.Equal(1, faces[GeometryKind.Cylinder]);
        // The cylinder bows into the solid: its outward normal points towards its axis at (20, 0)
        var bowl = solid.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        var at = bowl.Center();
        Assert.True(bowl.NormalAt(at).Dot(P(20, 0, at.Z) - at) > 0);
    }

    [Fact]
    public void SquaresTwistedKeepTheirLinesWhereTheFacesCantBePlanes()
    {
        Wire Square(double half, double z, double turn) => ShapeFactory.Polygon([.. Enumerable.Range(0, 4).Select(i =>
        {
            var a = turn + (i + 0.5) * Math.PI / 2;
            return P(half * Math.Sqrt(2) * Math.Cos(a), half * Math.Sqrt(2) * Math.Sin(a), z);
        })], closed: true).Value;
        // Scaled, not turned: planes, a frustum of a pyramid, h/3 (A + √(A a) + a)
        var frustum = Built([Square(10, 0, 0), Square(5, 8, 0)], Straight);
        Assert.Equal(8.0 / 3 * (400 + 200 + 100), frustum.Volume, 1e-6);
        Assert.Equal(6, Kinds(frustum.Faces())[GeometryKind.Plane]);
        Assert.Equal(12, Kinds(frustum.Edges())[GeometryKind.Line]);
        // Turned 30°: the sides are twisted, B-splines, and every edge is still a line, its sides' and up the loft
        var twisted = Built([Square(10, 0, 0), Square(10, 8, Math.PI / 6)], Straight);
        Assert.Equal(4, Kinds(twisted.Faces())[GeometryKind.BSpline]);
        Assert.Equal(12, Kinds(twisted.Edges())[GeometryKind.Line]);
    }

    [Fact]
    public void SmoothAndNoOvershootLoftsAreUnchanged()
    {
        // Only a Straight loft's ruled faces are made plain: the other rules' faces stay B-splines
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
        {
            var solid = Built(Foot(), new ModelLoftOptions { Interpolation = rule });
            Assert.Equal(2, solid.Faces().Count(f => f.GeometryKind == GeometryKind.Plane));
            Assert.All(solid.Faces().Where(f => f.GeometryKind != GeometryKind.Plane), f => Assert.Equal(GeometryKind.BSpline, f.GeometryKind));
        }
    }

    // ---- Request 72: Matched joins smooth joins as it joins corners (decision 91001) ----

    [Fact]
    public void MatchedJoinsTheFootsSmoothJoinsVertexToVertex()
    {
        // Paired by arc length, the foot came out 0.89 mm³ short of the standard's profile and its faces crossed from sides
        // to corners; joined vertex to vertex, it is the true slope
        var result = Loft(Foot(), Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.Equal(FootVolume, result.Value.Part.Volume, 1e-6);
        Assert.Equal(8, result.Value.Report.LateralFaceCount);
        // Each pair joins all eight vertices: the seams and seven connectors chosen
        Assert.All(Enumerable.Range(0, 3), p => Assert.Equal(8, result.Value.Report.Connectors.Count(c => c.Section == p)));
    }

    [Fact]
    public void MatchedJoinsAStretchedRoundedRectangleSideToSide()
    {
        // 80 × 20 to 40 × 40, corners of 5: the sides join side to side (parallel lines at different heights: planes), the
        // corners corner to corner, where arc length paired them across
        var solid = Built([RoundedRectangle(80, 20, 5, 0), RoundedRectangle(40, 40, 5, 30)], Straight);
        Assert.Equal(4 + 2, Kinds(solid.Faces())[GeometryKind.Plane]);
        Assert.Equal(Slab(80, 20, 5, 40, 40, 5, 30), solid.Volume, 1e-6);
    }

    [Fact]
    public void MatchedDoesntTwistTwoCirclesToBringTheirJoinsTogether()
    {
        // Two circles each drawn as two half circles, the second's halves a quarter turn round from the first's: joined
        // vertex to vertex, the loft would twist a quarter turn into a waist; they are paired as before, a cylinder
        Wire Halves(double z, double turn) => ShapeFactory.FromEdges([
            ShapeFactory.Arc(new Circle3D(new Frame3D(P(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10), Angle.FromRadians(turn), Angle.FromRadians(turn + Math.PI)).Value,
            ShapeFactory.Arc(new Circle3D(new Frame3D(P(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10), Angle.FromRadians(turn + Math.PI), Angle.FromRadians(turn + 2 * Math.PI)).Value]).Value;
        foreach (var turn in new[] { Math.PI / 2, Math.PI / 4, Math.PI / 12 })
        {
            var solid = Built([Halves(0, 0), Halves(20, turn)], Straight);
            Assert.Equal(Math.PI * 100 * 20, solid.Volume, 1e-6);
            Assert.All(solid.Faces().Where(f => f.GeometryKind != GeometryKind.Plane), f => Assert.Equal(GeometryKind.Cylinder, f.GeometryKind));
        }
    }

    [Theory]
    [InlineData(4.9, true)]
    [InlineData(5.1, false)]
    public void MatchedJoinsSmoothJoinsTurnedUpToFiveDegrees(double degrees, bool joined)
    {
        // The same rounded square, the second turned about the loft's axis: within 5° its joins are joined vertex to
        // vertex (eight faces, the loft twisting as the shape is turned); past it the pair is paired by arc length from
        // the seam the shapes choose, as before (each section's vertices then fall within the other's edges: sixteen)
        var turned = RoundedRectangle(40, 40, 6, 20).Moved(Placement.Rotation(new Axis3D(P(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromDegrees(degrees)));
        var result = Loft([RoundedRectangle(40, 40, 6, 0), turned], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        Assert.Equal(joined ? 8 : 16, result.Value.Report.LateralFaceCount);
    }

    [Fact]
    public void WherePlainFacesCantBeBuiltTheLoftIsAsBeforeAndSaysWhy()
    {
        // The plain faces' try made to fail: the loft is built with B-spline faces, the same solid, and the reason is told
        // (traced; here to the test's hook)
        var told = new List<Exception>();
        var plain = Built(Foot(), Straight);
        ControlledLoft.RuledFellBack = told.Add;
        ControlledLoft.RuledFails.Value = true;
        try
        {
            var fallen = Built(Foot(), Straight);
            Assert.Single(told);
            Assert.Equal(GeometryKind.BSpline, Assert.Single(Kinds(fallen.Faces()).Keys, k => k != GeometryKind.Plane));
            Assert.Equal(plain.Volume, fallen.Volume, 1e-6);
            Assert.Equal(plain.Area, fallen.Area, 1e-6);
        }
        finally
        {
            ControlledLoft.RuledFails.Value = false;
            ControlledLoft.RuledFellBack = null;
        }
    }

    // ---- Request 74: the edge-on refusal names its section by its place among those given (decision 91003) ----

    [Fact]
    public void AnEdgeOnSectionIsNamedByItsPlaceAmongThoseGiven()
    {
        var face = ShapeFactory.FromWires(RoundedRectangle(20, 20, 2, 0), [], fix: true).Value;
        // Two sections in one plane: the first is refused, the value counting from 0, the words from 1
        var flat = Loft([RoundedRectangle(20, 20, 2, 0), RoundedRectangle(20, 20, 2, 0, x: 40)]);
        Assert.Equal(ModelingDiagnostics.LoftSectionEdgeOn, flat.Error!.Code);
        Assert.Equal(0, flat.Error.Values.Single(v => v.Name == "section").Value);
        Assert.StartsWith("Section 1 ", flat.Error.Message);
        // After a point: the face is the second section given, as the value and the words say
        var tipped = Loft([ShapeFactory.VertexAt(P(30, 0, 0)), face]);
        Assert.Equal(ModelingDiagnostics.LoftSectionEdgeOn, tipped.Error!.Code);
        Assert.Equal(1, tipped.Error.Values.Single(v => v.Name == "section").Value);
        Assert.StartsWith("Section 2 ", tipped.Error.Message);
    }
}
