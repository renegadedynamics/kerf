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
    public void MatchedJoinsEqualCountsWhoseOffsetsCancelOneToOne()
    {
        // A rounded square's corners widened from 6 to 11: each corner's two line-to-arc joins move apart, one about 10°
        // back round the square and one about 10° on, so their offsets cancel. Equal counts of real joins are joined vertex
        // to vertex, as corners are (decision 91001): sides to sides, corners to corners, and the section halfway up is the
        // rounded square of corner 8.5, so Simpson's rule on the areas is exact
        var result = Loft([RoundedRectangle(40, 40, 6, 0), RoundedRectangle(40, 40, 11, 20)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        Assert.Equal(8, result.Value.Report.LateralFaceCount);
        Assert.Equal(8, result.Value.Report.Connectors.Count(c => c.Section == 0));
        Assert.Equal(Slab(40, 40, 6, 40, 40, 11, 20), result.Value.Part.Volume, 1e-6);
        // Each join to its own: every connector runs from a vertex of the first to a vertex of the second, at one angle
        // round the loft's axis on both (to the quadrant: a corner's joins to that corner's)
        Assert.All(result.Value.Report.Connectors.Where(c => c.Section == 0), c =>
            Assert.Equal(Math.Atan2(c.From.Y, c.From.X) > 0, Math.Atan2(c.To.Y, c.To.X) > 0));
        Assert.All(result.Value.Report.Connectors.Where(c => c.Section == 0), c => Assert.Equal(Math.Sign(c.From.X), Math.Sign(c.To.X)));
    }

    [Fact]
    public void MatchedJoinsASlotToAWiderSlotSideToSide()
    {
        // A slot of centres ±10 and radius 10 to one of centres ±14 and radius 6: four joins each, which move either way
        // as the slot is reshaped, their mean offset 0, so they are joined (equal counts, decision 91001): sides to sides,
        // ends to ends, the section halfway up the slot of centres ±12 and radius 8. A slot's area is πr² + 4cr, quadratic
        // in the height, so Simpson's rule is exact: 11678.348
        Wire Slot(double c, double r, double z)
        {
            Circle3D Circle(double cx) => new(new Frame3D(P(cx, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r);
            return ShapeFactory.FromEdges([
                ShapeFactory.Arc(Circle(c), Angle.FromRadians(-Math.PI / 2), Angle.FromRadians(Math.PI / 2)).Value,
                ShapeFactory.Line(P(c, r, z), P(-c, r, z)).Value,
                ShapeFactory.Arc(Circle(-c), Angle.FromRadians(Math.PI / 2), Angle.FromRadians(1.5 * Math.PI)).Value,
                ShapeFactory.Line(P(-c, -r, z), P(c, -r, z)).Value]).Value;
        }
        static double SlotArea(double c, double r) => Math.PI * r * r + 4 * c * r;
        var result = Loft([Slot(10, 10, 0), Slot(14, 6, 20)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        Assert.Equal(4, result.Value.Report.Connectors.Count(c => c.Section == 0));
        Assert.Equal(20 / 6.0 * (SlotArea(10, 10) + 4 * SlotArea(12, 8) + SlotArea(14, 6)), result.Value.Part.Volume, 1e-6);
    }

    [Fact]
    public void MatchedJoinsASectionScaledAndTurnedUnderFiveDegrees()
    {
        // A rounded square to itself at 0.75 ×, turned 3°: every join is 3° from its partner, so they are joined one to one
        // and each point goes to its own scaled and turned. The section at t is the first scaled by (1 − t) + t k e^iθ, so
        // the volume is A h (1 + k cos θ + k²)/3, exact
        var (k, theta) = (0.75, 3 * Math.PI / 180);
        var turned = RoundedRectangle(30, 30, 4.5, 20).Moved(Placement.Rotation(new Axis3D(P(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromRadians(theta)));
        var result = Loft([RoundedRectangle(40, 40, 6, 0), turned], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        Assert.Equal(8, result.Value.Report.Connectors.Count(c => c.Section == 0));
        Assert.Equal(Area(40, 40, 6) * 20 * (1 + k * Math.Cos(theta) + k * k) / 3, result.Value.Part.Volume, 1e-6);
    }

    // A closed outline as a dense polyline, anticlockwise, from its pieces: each a function of t from 0 to 1 and a number of
    // points along it (lines and arcs here, whose parameters run evenly), each piece's start a vertex
    private static List<(double X, double Y)> Polyline(params (Func<double, (double X, double Y)> At, int Points)[] pieces) =>
        [.. pieces.SelectMany(p => Enumerable.Range(0, p.Points).Select(i => p.At((double)i / p.Points)))];

    private static (Func<double, (double X, double Y)>, int) LinePiece((double X, double Y) a, (double X, double Y) b) =>
        (t => (a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y)), Math.Max(2, (int)(Math.Sqrt(Math.Pow(b.X - a.X, 2) + Math.Pow(b.Y - a.Y, 2)) * 400)));

    private static (Func<double, (double X, double Y)>, int) ArcPiece(double cx, double cy, double r, double from, double to) =>
        (t => (cx + r * Math.Cos(from + t * (to - from)), cy + r * Math.Sin(from + t * (to - from))), Math.Max(8, (int)(r * Math.Abs(to - from) * 400)));

    private static List<(double X, double Y)> Outline(double w, double d, double r)
    {
        var total = 2 * (w - 2 * r) + 2 * (d - 2 * r) + 2 * Math.PI * r;
        return [.. Enumerable.Range(0, (int)(total * 400)).Select(i => { var q = OutlinePoint(w, d, r, total * i / (int)(total * 400)); return (q.X, q.Y); })];
    }

    // The volume of a Straight loft between two outlines paired by arc length from the seam's two ends: the section halfway
    // is their midpoints, and a ruled loft's section area is quadratic in the height, so Simpson's rule is exact (up to the
    // polylines' own error, about 1e-8 of the area here)
    private static double ArcLengthVolume(List<(double X, double Y)> a, List<(double X, double Y)> b, LoftReport.Connector seam, double h, int n = 100000) =>
        PairedVolume(a, b, [seam], h, n);

    // The same, the outlines paired by arc length between each two connectors in turn (from section 0's report, its seam
    // among them)
    private static double PairedVolume(List<(double X, double Y)> a, List<(double X, double Y)> b, IReadOnlyList<LoftReport.Connector> connectors, double h, int n = 100000)
    {
        static double Shoelace(IReadOnlyList<(double X, double Y)> q)
        {
            var sum = 0.0;
            for (int i = 0; i < q.Count; i++)
                sum += q[i].X * q[(i + 1) % q.Count].Y - q[(i + 1) % q.Count].X * q[i].Y;
            return sum / 2;
        }
        static (double[] Run, double Total) Lengths(List<(double X, double Y)> q)
        {
            var run = new double[q.Count + 1];
            for (int i = 0; i < q.Count; i++)
                run[i + 1] = run[i] + Math.Sqrt(Math.Pow(q[(i + 1) % q.Count].X - q[i].X, 2) + Math.Pow(q[(i + 1) % q.Count].Y - q[i].Y, 2));
            return (run, run[^1]);
        }
        static double Coordinate(List<(double X, double Y)> q, double[] run, Point3D p)
        {
            var (best, at) = (double.PositiveInfinity, 0.0);
            for (int i = 0; i < q.Count; i++)
            {
                var (a, b) = (q[i], q[(i + 1) % q.Count]);
                var (dx, dy) = (b.X - a.X, b.Y - a.Y);
                var t = Math.Clamp(((p.X - a.X) * dx + (p.Y - a.Y) * dy) / (dx * dx + dy * dy), 0, 1);
                var distance = Math.Pow(a.X + t * dx - p.X, 2) + Math.Pow(a.Y + t * dy - p.Y, 2);
                if (distance < best)
                    (best, at) = (distance, run[i] + t * (run[i + 1] - run[i]));
            }
            return at;
        }
        static (double X, double Y) At(List<(double X, double Y)> q, double[] run, double total, double s)
        {
            s -= Math.Floor(s / total) * total;
            var i = Math.Clamp(Array.BinarySearch(run, s) is var k && k >= 0 ? k : ~k - 1, 0, q.Count - 1);
            var t = run[i + 1] > run[i] ? (s - run[i]) / (run[i + 1] - run[i]) : 0;
            var (a, b) = (q[i], q[(i + 1) % q.Count]);
            return (a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y));
        }
        var (runA, totalA) = Lengths(a);
        var (runB, totalB) = Lengths(b);
        // Each connector's place along both, in order round the first from the first connector, each unwrapped to run on
        var places = connectors.Select(c => (A: Coordinate(a, runA, c.From), B: Coordinate(b, runB, c.To))).ToList();
        var start = places[0].A;
        places = [.. places.OrderBy(x => x.A - Math.Floor((x.A - start) / totalA) * totalA - start)];
        var (ua, ub) = (new List<double> { places[0].A }, new List<double> { places[0].B });
        for (int i = 1; i < places.Count; i++)
        {
            var (x, y) = (places[i].A, places[i].B);
            while (x <= ua[^1]) x += totalA;
            while (y <= ub[^1]) y += totalB;
            (ua, ub) = ([.. ua, x], [.. ub, y]);
        }
        ua.Add(ua[0] + totalA);
        ub.Add(ub[0] + totalB);
        var middle = new List<(double, double)>();
        for (int k = 0; k + 1 < ua.Count; k++)
        {
            var m = Math.Max(2, (int)(n * (ua[k + 1] - ua[k]) / totalA));
            for (int i = 0; i < m; i++)
            {
                var t = (double)i / m;
                var (p, q) = (At(a, runA, totalA, ua[k] + t * (ua[k + 1] - ua[k])), At(b, runB, totalB, ub[k] + t * (ub[k + 1] - ub[k])));
                middle.Add(((p.X + q.X) / 2, (p.Y + q.Y) / 2));
            }
        }
        return h / 6 * (Shoelace(a) + 4 * Shoelace(middle) + Shoelace(b));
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
        // The volumes, worked out apart from the loft (review 1 of SW1, S3). Joined, each point goes to its turned self, so
        // the section halfway up is the square scaled by |(1 − t) + t e^iθ| and the volume A h (1 − (1 − cos θ)/3), exact:
        // 31343.716 at 4.9°. Paired by arc length from the seams the loft reports, the section halfway is the two outlines'
        // midpoints (its area from 20000 of them), a quadratic in the height so Simpson's rule is exact: 31386.971 at 5.1°.
        // The step at 5° is the difference, 0.14 %; untwisted, the prism is 31381.95
        var area = Area(40, 40, 6);
        var theta = degrees * Math.PI / 180;
        if (joined)
            Assert.Equal(area * 20 * (1 - (1 - Math.Cos(theta)) / 3), result.Value.Part.Volume, 1e-6);
        else
        {
            var seam = result.Value.Report.Connectors.Single(c => c.Section == 0 && c.IsSeam);
            var (from, to) = (OutlineCoordinate(40, 40, 6, seam.From.X, seam.From.Y), OutlineCoordinate(40, 40, 6, Turned(seam.To, -theta).X, Turned(seam.To, -theta).Y));
            var length = 4 * (40 - 12) + 2 * Math.PI * 6;
            const int n = 20000;
            var middle = Enumerable.Range(0, n).Select(i =>
            {
                var a = OutlinePoint(40, 40, 6, from + length * i / n);
                var b = Turned(OutlinePoint(40, 40, 6, to + length * i / n), theta);
                return ((a.X + b.X) / 2, (a.Y + b.Y) / 2);
            }).ToArray();
            var mid = 0.0;
            for (int i = 0; i < n; i++)
                mid += middle[i].Item1 * middle[(i + 1) % n].Item2 - middle[(i + 1) % n].Item1 * middle[i].Item2;
            Assert.Equal(20 / 6.0 * (2 * area + 4 * mid / 2), result.Value.Part.Volume, 1e-3);
        }
        Assert.Equal(joined ? 31343.716 : 31386.971, result.Value.Part.Volume, 1e-3);
    }

    private static Point3D Turned(Point3D p, double theta) => P(p.X * Math.Cos(theta) - p.Y * Math.Sin(theta), p.X * Math.Sin(theta) + p.Y * Math.Cos(theta), p.Z);

    // The point s along RoundedRectangle(w, d, r)'s outline from its start, anticlockwise (2D), and the length along it of
    // the point nearest (x, y)
    private static Point3D OutlinePoint(double w, double d, double r, double s)
    {
        var (hx, hy) = (w / 2, d / 2);
        var (side, across, quarter) = (d - 2 * r, w - 2 * r, Math.PI / 2 * r);
        double[] lengths = [side, quarter, across, quarter, side, quarter, across, quarter];
        var total = lengths.Sum();
        s -= Math.Floor(s / total) * total;
        Point3D[] centers = [P(hx - r, hy - r, 0), P(-hx + r, hy - r, 0), P(-hx + r, -hy + r, 0), P(hx - r, -hy + r, 0)];
        Point3D[] starts = [P(hx, -hy + r, 0), P(hx - r, hy, 0), P(-hx, hy - r, 0), P(-hx + r, -hy, 0)];
        (double X, double Y)[] ways = [(0, 1), (-1, 0), (0, -1), (1, 0)];
        for (int k = 0; k < 8; k++)
        {
            if (s <= lengths[k] || k == 7)
            {
                if (k % 2 == 0)
                    return P(starts[k / 2].X + ways[k / 2].X * s, starts[k / 2].Y + ways[k / 2].Y * s, 0);
                var a = (k / 2) * Math.PI / 2 + s / r;
                return P(centers[k / 2].X + r * Math.Cos(a), centers[k / 2].Y + r * Math.Sin(a), 0);
            }
            s -= lengths[k];
        }
        throw new InvalidOperationException();
    }

    private static double OutlineCoordinate(double w, double d, double r, double x, double y)
    {
        var total = 2 * (w - 2 * r) + 2 * (d - 2 * r) + 2 * Math.PI * r;
        double best = 0, bestDistance = double.PositiveInfinity;
        for (int i = 0; i < 200000; i++)
        {
            var p = OutlinePoint(w, d, r, total * i / 200000);
            var distance = Math.Pow(p.X - x, 2) + Math.Pow(p.Y - y, 2);
            if (distance < bestDistance)
                (best, bestDistance) = (total * i / 200000, distance);
        }
        return best;
    }

    // A circle of radius r at height z drawn as n arcs of one circle, the first from `start` (radians)
    private static Wire ArcsCircle(double r, double z, int n, double start = 0)
    {
        var circle = new Circle3D(new Frame3D(P(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r);
        return ShapeFactory.FromEdges([.. Enumerable.Range(0, n).Select(i =>
            ShapeFactory.Arc(circle, Angle.FromRadians(start + 2 * Math.PI * i / n), Angle.FromRadians(start + 2 * Math.PI * (i + 1) / n)).Value)]).Value;
    }

    private static double Frustum(double r0, double r1, double h) => Math.PI * h / 3 * (r0 * r0 + r0 * r1 + r1 * r1);

    // Review 1 of SW1, B1: the vertices between arcs of one circle aren't smooth joins (the shape doesn't change there), so
    // circles drawn in pieces are paired by arc length as before and lofted exactly, by Straight and by Smooth
    public static TheoryData<string, double> CirclesInPieces => new()
    {
        { "4 arcs to 3, r 10", Math.PI * 100 * 10 },
        { "4 arcs r 10 to 3 arcs r 6", Frustum(10, 6, 10) },
        { "6 arcs from 0.2 to 4 arcs", Math.PI * 100 * 10 },
        { "half circles, joins 2.9° apart", Math.PI * 100 * 10 },
        { "half circles, joins 4.9° apart", Math.PI * 100 * 10 },
    };

    private static Shape[] Pieces(string name) => name switch
    {
        "4 arcs to 3, r 10" => [ArcsCircle(10, 0, 4), ArcsCircle(10, 10, 3)],
        "4 arcs r 10 to 3 arcs r 6" => [ArcsCircle(10, 0, 4), ArcsCircle(6, 10, 3)],
        "6 arcs from 0.2 to 4 arcs" => [ArcsCircle(10, 0, 6, 0.2), ArcsCircle(10, 10, 4)],
        "half circles, joins 2.9° apart" => [ArcsCircle(10, 0, 2), ArcsCircle(10, 10, 2, 2.9 * Math.PI / 180)],
        _ => [ArcsCircle(10, 0, 2), ArcsCircle(10, 10, 2, 4.9 * Math.PI / 180)],
    };

    [Theory]
    [MemberData(nameof(CirclesInPieces))]
    public void CirclesDrawnInArcsAreLoftedExactlyWhereverTheyAreCut(string name, double volume)
    {
        Assert.Equal(volume, Built(Pieces(name), Straight).Volume, 1e-6);
        Assert.Equal(volume, Built(Pieces(name), new ModelLoftOptions { Interpolation = LoftInterpolation.Smooth }).Volume, 1e-6);
    }

    [Fact]
    public void ARoundedSquareToACircleIsTheSameWhereverTheCircleIsCut()
    {
        // As the base built it for every cut, 22006.46, and as the circle in one piece builds it: the circle's cuts aren't
        // joins, so the square's aren't joined to them
        var whole = Built([RoundedRectangle(40, 40, 8, 0), ArcsCircle(15, 20, 1)], Straight).Volume;
        Assert.Equal(22006.46, whole, 1e-2);
        foreach (var circle in new[] { ArcsCircle(15, 20, 8, Math.PI / 8), ArcsCircle(15, 20, 8), ArcsCircle(15, 20, 4), ArcsCircle(15, 20, 2) })
        {
            Assert.Equal(whole, Built([RoundedRectangle(40, 40, 8, 0), circle], Straight).Volume, 1e-4);
            Assert.Equal(22006.46, Built([RoundedRectangle(40, 40, 8, 0), circle], new ModelLoftOptions { Interpolation = LoftInterpolation.Smooth }).Volume, 1e-2);
        }
    }

    // A circle of radius r at height z drawn as cubic Béziers (not rational) over the given spans, in degrees, from 0: each
    // the usual quarter-circle-like piece, its inner poles 4/3·tan(θ/4)·r along the tangents. Its end curvature depends on
    // its span (a 90° piece's is about 2 % under 1/r, a 45° piece's 0.15 %), so pieces of unequal spans meet with a jump
    private static Wire BezierCircle(double r, double z, double[] spans)
    {
        var edges = new List<Edge>();
        foreach (var (p0, p1, p2, p3) in BezierPoles(r, spans))
            edges.Add(ShapeFactory.FromCurve(new BSplineCurve3D([P(p0.X, p0.Y, z), P(p1.X, p1.Y, z), P(p2.X, p2.Y, z), P(p3.X, p3.Y, z)], [0.0, 1.0], [4, 4], 3)).Value);
        return ShapeFactory.FromEdges(edges).Value;
    }

    private static IEnumerable<((double X, double Y), (double X, double Y), (double X, double Y), (double X, double Y))> BezierPoles(double r, double[] spans)
    {
        var a0 = 0.0;
        foreach (var span in spans)
        {
            var a1 = a0 + span * Math.PI / 180;
            var k = 4.0 / 3 * Math.Tan((a1 - a0) / 4) * r;
            var (p0, p3) = ((r * Math.Cos(a0), r * Math.Sin(a0)), (r * Math.Cos(a1), r * Math.Sin(a1)));
            yield return (p0, (p0.Item1 - k * Math.Sin(a0), p0.Item2 + k * Math.Cos(a0)), (p3.Item1 + k * Math.Sin(a1), p3.Item2 - k * Math.Cos(a1)), p3);
            a0 = a1;
        }
    }

    // The area such a circle bounds, by Green's theorem: x y′ − y x′ is a polynomial of degree 5 on each piece, so Gauss–
    // Legendre's rule of four points is exact on it
    private static double BezierArea(double r, double[] spans)
    {
        double[] nodes = [-0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526];
        double[] weights = [0.3478548451374538, 0.6521451548625461, 0.6521451548625461, 0.3478548451374538];
        var area = 0.0;
        foreach (var (p0, p1, p2, p3) in BezierPoles(r, spans))
            for (int g = 0; g < 4; g++)
            {
                var t = (nodes[g] + 1) / 2;
                var u = 1 - t;
                double At(double a, double b, double c, double d) => u * u * u * a + 3 * u * u * t * b + 3 * u * t * t * c + t * t * t * d;
                double Slope(double a, double b, double c, double d) => 3 * u * u * (b - a) + 6 * u * t * (c - b) + 3 * t * t * (d - c);
                var (x, y) = (At(p0.X, p1.X, p2.X, p3.X), At(p0.Y, p1.Y, p2.Y, p3.Y));
                var (dx, dy) = (Slope(p0.X, p1.X, p2.X, p3.X), Slope(p0.Y, p1.Y, p2.Y, p3.Y));
                area += weights[g] / 2 * (x * dy - y * dx) / 2;
            }
        return area;
    }

    [Theory]
    [InlineData(10.0, 3142.059)]
    [InlineData(6.0, 2052.853)]
    public void CirclesDrawnAsBeziersOfUnequalSpansAreNotTwisted(double second, double pinned)
    {
        // Review 2 of SW1, S4: two circles drawn as cubic Béziers whose spans differ (as SVG, font or mesh-to-CAD outlines
        // draw them), their cuts at 90/135/225/270 and 80/145/215/280, so the offsets between them, −10, +10, −10 and +10,
        // cancel in the mean. Their curvature jumps at each cut by 0.1 % to 1.4 %, under the tenth that makes a smooth join
        // (decision 91001), so they are paired by arc length as before; counted as joins, the mean let them be joined
        // quadrant by quadrant and the loft came out 0.15 % short. The volume is the circles' cylinder or frustum within
        // the Béziers' own error, the most either outline's area differs from its circle's (2.1e-4), worked out here
        double[] first = [90, 45, 90, 45, 90], other = [80, 65, 70, 65, 80];
        var deviation = Math.Max(Math.Abs(BezierArea(10, first) / (Math.PI * 100) - 1), Math.Abs(BezierArea(second, other) / (Math.PI * second * second) - 1));
        Assert.InRange(deviation, 1e-4, 3e-4);
        var exact = Frustum(10, second, 10);
        var result = Loft([BezierCircle(10, 0, first), BezierCircle(second, 10, other)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        Assert.Single(result.Value.Report.Connectors, c => c.Section == 0);
        Assert.InRange(Math.Abs(result.Value.Part.Volume / exact - 1), 0, deviation);
        Assert.Equal(pinned, result.Value.Part.Volume, 1e-3);
    }

    // A four-centre oval about the origin at height z, scaled by k: its sides arcs of radius r about (±d, 0), its top and
    // bottom of radius r(1 + ε) about (0, ∓d), meeting tangent at 45°, so the curvature jumps there by ε/(1 + ε) of the
    // larger. Its area, by Green's theorem on each arc
    private static Wire Oval(double r, double epsilon, double z, double k = 1)
    {
        Edge Arc(double cx, double cy, double radius, double from, double to) =>
            ShapeFactory.Arc(new Circle3D(new Frame3D(P(k * cx, k * cy, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), k * radius), Angle.FromDegrees(from), Angle.FromDegrees(to)).Value;
        return ShapeFactory.FromEdges([.. OvalArcs(r, epsilon).Select(a => Arc(a.Cx, a.Cy, a.Radius, a.From, a.To))]).Value;
    }

    private static (double Cx, double Cy, double Radius, double From, double To)[] OvalArcs(double r, double epsilon)
    {
        var big = r * (1 + epsilon);
        var d = (big - r) / Math.Sqrt(2);
        return [(d, 0, r, -45, 45), (0, -d, big, 45, 135), (-d, 0, r, 135, 225), (0, d, big, 225, 315)];
    }

    private static double OvalArea(double r, double epsilon) => OvalArcs(r, epsilon).Sum(a =>
    {
        var (from, to) = (a.From * Math.PI / 180, a.To * Math.PI / 180);
        return (a.Radius * a.Radius * (to - from) + a.Cx * a.Radius * (Math.Sin(to) - Math.Sin(from)) + a.Cy * a.Radius * (Math.Cos(from) - Math.Cos(to))) / 2;
    });

    [Theory]
    [InlineData(0.05, 1, false)]
    [InlineData(0.11, 1, false)]
    [InlineData(0.112, 1, true)]
    [InlineData(0.3, 1, true)]
    [InlineData(0.3, 1e-4, true)]
    [InlineData(0.3, 1e4, true)]
    public void AnOvalsJoinsAreMatchedOnlyWhereItsCurvatureJumpsByATenth(double epsilon, double scale, bool joined)
    {
        // An oval lofted to itself at 0.7 × (decision 91001; review 2 of SW1, S4): its joins are smooth joins only where
        // the curvature jumps by a tenth of itself or more, ε/(1 + ε) ≥ 0.1, so ε past 1/9, at any scale. Either way the
        // outlines are similar about one centre, each point paired with its own scaled, so the volume is h/3·(A0 + √(A0 A1)
        // + A1) on the areas worked out here
        var result = Loft([Oval(10, epsilon, 0).Scaled(scale), Oval(10, epsilon, 10, 0.7).Scaled(scale)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        Assert.Equal(joined ? 4 : 1, result.Value.Report.Connectors.Count(c => c.Section == 0));
        var (a0, a1) = (OvalArea(10, epsilon), 0.49 * OvalArea(10, epsilon));
        var volume = 10.0 / 3 * (a0 + Math.Sqrt(a0 * a1) + a1) * scale * scale * scale;
        Assert.Equal(1, result.Value.Part.Volume / volume, 1e-9);
    }

    [Fact]
    public void ARoundedRectangleToASlotIsPairedByArcLength()
    {
        // 40 × 20 with corners of 5 to a slot of radius 10, centres ±10: eight joins against four. Matched long sides to long
        // sides, the slot's joins would lie 6.3° and more from their partners, past 5°, so the pair is paired by arc length
        // from its seams, as before 0.12 (the owner's ruling after review 3 of SW1; review 2, S5; decision 91001): 14929.836
        Wire Slot(double z)
        {
            Circle3D Circle(double cx) => new(new Frame3D(P(cx, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10);
            return ShapeFactory.FromEdges([
                ShapeFactory.Arc(Circle(10), Angle.FromRadians(-Math.PI / 2), Angle.FromRadians(Math.PI / 2)).Value,
                ShapeFactory.Line(P(10, 10, z), P(-10, 10, z)).Value,
                ShapeFactory.Arc(Circle(-10), Angle.FromRadians(Math.PI / 2), Angle.FromRadians(1.5 * Math.PI)).Value,
                ShapeFactory.Line(P(-10, -10, z), P(10, -10, z)).Value]).Value;
        }
        var result = Loft([RoundedRectangle(40, 20, 5, 0), Slot(20)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        var seam = Assert.Single(result.Value.Report.Connectors, c => c.Section == 0);
        var slot = Polyline(ArcPiece(10, 0, 10, -Math.PI / 2, Math.PI / 2), LinePiece((10, 10), (-10, 10)), ArcPiece(-10, 0, 10, Math.PI / 2, 1.5 * Math.PI), LinePiece((-10, -10), (10, -10)));
        Assert.Equal(ArcLengthVolume(Outline(40, 20, 5), slot, seam, 20), result.Value.Part.Volume, 1e-4);
        Assert.Equal(14929.836, result.Value.Part.Volume, 1e-3);
    }

    [Theory]
    [InlineData(new double[] { 0, 90, 180, 270 }, new double[] { 10, 170, 270 }, 0.5)]
    [InlineData(new double[] { 0, 90, 180, 270 }, new double[] { 10, 170, 270 }, 2.0)]
    public void CirclesWithFlatsWhoseOffsetsCancelArePairedByArcLength(double[] first, double[] second, double flat)
    {
        // Circles of radius 10 with flats 0.5 or 2 long (they turn 2.9° and 11.5° from the arcs, so they are smooth joins),
        // four flats against three, +10°, −10° and 0 apart: a mean of 0 matched them and twisted the loft 0.15 % to 0.17 %
        // short (review 3 of SW1). Unequal counts have no one-to-one correspondence, so they are judged by the farthest
        // join, 10° from its partner (the owner's ruling, decision 91001), and the pair is paired by arc length from its
        // seams, as before, at Simpson's volume on the outlines
        var result = Loft([Slivers(10, 0, first, flat), Slivers(10, 10, second, flat)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        var seam = Assert.Single(result.Value.Report.Connectors, c => c.Section == 0);
        List<(double X, double Y)> Outline(double[] at)
        {
            var (lines, arcs) = SliverPieces(10, at, flat);
            return Polyline([.. lines.Zip(arcs).SelectMany(x => new[] { LinePiece(x.First.A, x.First.B), ArcPiece(x.Second.Cx, x.Second.Cy, 10, x.Second.From, x.Second.To) })]);
        }
        Assert.Equal(ArcLengthVolume(Outline(first), Outline(second), seam, 10), result.Value.Part.Volume, 1e-4);
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(2.0)]
    public void CirclesWithFlatsOfEqualCountsAreJoinedFlatToFlat(double flat)
    {
        // Three flats against three, +10°, −10° and 0 apart: equal counts are feature to feature, judged by their mean
        // offset, 0 (the owner's ruling, decision 91001), so each flat is joined to its partner and the arcs between by arc
        // length. The volume is Simpson's on the outlines paired so between the connectors the loft reports, worked out here
        double[] first = [0, 120, 240], second = [10, 110, 240];
        var result = Loft([Slivers(10, 0, first, flat), Slivers(10, 10, second, flat)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        var connectors = result.Value.Report.Connectors.Where(c => c.Section == 0).ToList();
        Assert.Equal(6, connectors.Count);
        // Flat to flat (review 4 of SW1, N5): each connector runs from an end of a flat of the first to the same end of the
        // same flat of the second, from the outlines' definitions
        var (linesA, linesB) = (SliverPieces(10, first, flat).Lines, SliverPieces(10, second, flat).Lines);
        var ends = Enumerable.Range(0, 3).SelectMany(i => new[] { (linesA[i].A, linesB[i].A), (linesA[i].B, linesB[i].B) }).ToList();
        Assert.All(connectors, c => Assert.Contains(ends, e =>
            Math.Abs(e.Item1.X - c.From.X) + Math.Abs(e.Item1.Y - c.From.Y) < 1e-6 && Math.Abs(e.Item2.X - c.To.X) + Math.Abs(e.Item2.Y - c.To.Y) < 1e-6));
        List<(double X, double Y)> Outline(double[] at)
        {
            var (lines, arcs) = SliverPieces(10, at, flat);
            return Polyline([.. lines.Zip(arcs).SelectMany(x => new[] { LinePiece(x.First.A, x.First.B), ArcPiece(x.Second.Cx, x.Second.Cy, 10, x.Second.From, x.Second.To) })]);
        }
        Assert.Equal(PairedVolume(Outline(first), Outline(second), connectors, 10), result.Value.Part.Volume, 1e-4);
    }

    // A circle of radius r at height z with tangent slivers: at each angle given (degrees, rising) a line along the tangent,
    // the arcs after it moved along with it, so the outline stays tangent all round. The first lines are delta long, the
    // last two as long as closes the loop. As an import closes its gaps (review 3 of SW1, S6). The pieces, as
    // (line from, line to) or (arc centre, radius, from, to), and the wire
    private static (List<((double X, double Y) A, (double X, double Y) B)> Lines, List<(double Cx, double Cy, double From, double To)> Arcs) SliverPieces(double r, double[] at, double delta)
    {
        var n = at.Length;
        var th = at.Select(a => a * Math.PI / 180).ToArray();
        var d = Enumerable.Repeat(delta, n).ToArray();
        double sx = 0, sy = 0;
        for (int i = 0; i < n - 2; i++)
            (sx, sy) = (sx - d[i] * Math.Sin(th[i]), sy + d[i] * Math.Cos(th[i]));
        var (ax, ay, bx, by) = (-Math.Sin(th[n - 2]), Math.Cos(th[n - 2]), -Math.Sin(th[n - 1]), Math.Cos(th[n - 1]));
        var det = ax * by - ay * bx;
        (d[n - 2], d[n - 1]) = ((-sx * by + sy * bx) / det, (-ax * sy + ay * sx) / det);
        Assert.All(d, x => Assert.True(x > 0));
        var (lines, arcs) = (new List<((double X, double Y), (double X, double Y))>(), new List<(double, double, double, double)>());
        double cx = 0, cy = 0;
        for (int i = 0; i < n; i++)
        {
            var (a0, a1) = (th[i], i + 1 < n ? th[i + 1] : th[0] + 2 * Math.PI);
            var (nx, ny) = (cx - d[i] * Math.Sin(a0), cy + d[i] * Math.Cos(a0));
            lines.Add(((cx + r * Math.Cos(a0), cy + r * Math.Sin(a0)), (nx + r * Math.Cos(a0), ny + r * Math.Sin(a0))));
            (cx, cy) = (nx, ny);
            arcs.Add((cx, cy, a0, a1));
        }
        return (lines, arcs);
    }

    private static Wire Slivers(double r, double z, double[] at, double delta)
    {
        var (lines, arcs) = SliverPieces(r, at, delta);
        return ShapeFactory.FromEdges([.. lines.Zip(arcs).SelectMany(x => new[]
        {
            ShapeFactory.Line(P(x.First.A.X, x.First.A.Y, z), P(x.First.B.X, x.First.B.Y, z)).Value,
            ShapeFactory.Arc(new Circle3D(new Frame3D(P(x.Second.Cx, x.Second.Cy, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r),
                             Angle.FromRadians(x.Second.From), Angle.FromRadians(x.Second.To)).Value,
        })]).Value;
    }

    // Its area, by Green's theorem on each line and arc
    private static double SliverArea(double r, double[] at, double delta)
    {
        var (lines, arcs) = SliverPieces(r, at, delta);
        return lines.Sum(l => (l.A.X * l.B.Y - l.B.X * l.A.Y) / 2)
               + arcs.Sum(a => (r * r * (a.To - a.From) + a.Cx * r * (Math.Sin(a.To) - Math.Sin(a.From)) + a.Cy * r * (Math.Cos(a.From) - Math.Cos(a.To))) / 2);
    }

    [Theory]
    [InlineData(new double[] { 0, 90, 180, 270 }, new double[] { 10, 170, 270 }, 10.0, 1e-3)]
    [InlineData(new double[] { 0, 90, 180, 270 }, new double[] { 20, 160, 270 }, 10.0, 1e-3)]
    [InlineData(new double[] { 0, 90, 180, 270 }, new double[] { 40, 140, 270 }, 10.0, 1e-3)]
    [InlineData(new double[] { 0, 90, 180, 270 }, new double[] { 10, 170, 270 }, 1.0, 1e-2)]
    [InlineData(new double[] { 0, 120, 240 }, new double[] { 10, 110, 240 }, 10.0, 1e-3)]
    public void CirclesWithTangentSliversAreNotTwisted(double[] first, double[] second, double r, double delta)
    {
        // Review 3 of SW1, S6: two circles carrying tangent slivers (8 joins against 6, or 6 against 6), the slivers' offsets
        // +x, −x and 0 cancelling in the mean. A sliver's curvature jumps by all of it, but it turns less than a degree from
        // its neighbour's arc (1e-4 and 1e-2 rad here), so isn't a smooth join (decision 91001), and the pair is paired by
        // arc length as before. Counted as joins, they were joined and twisted: 0.17 % short at ±10°, 2.6 % at ±40°. The
        // volume is h/3·(A0 + √(A0 A1) + A1) on the outlines' areas, worked out here, within 2e-4 (the two outlines are one
        // circle's, their slivers apart, and arc length pairs them as near as that; the twist was 1.7e-3 at the least)
        var (a0, a1) = (SliverArea(r, first, delta), SliverArea(r, second, delta));
        const double deviation = 2e-4;
        var h = r;
        var result = Loft([Slivers(r, 0, first, delta), Slivers(r, h, second, delta)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        Assert.Single(result.Value.Report.Connectors, c => c.Section == 0);
        var volume = h / 3 * (a0 + Math.Sqrt(a0 * a1) + a1);
        Assert.InRange(Math.Abs(result.Value.Part.Volume / volume - 1), 0, deviation);
    }

    // A circle of radius r at height z with flats (2 long, at the angles given, degrees) and optionally a ramp at 315°: a
    // cubic Bézier over a quarter turn, curving as the arc where it starts and at 0.69/r where it ends (one join there),
    // the arcs after each feature moved along with it; the last two flats as long as closes the loop. Drawn from `start`
    // (review 4 of SW1, S8). Its wire and its outline as a polyline, from the same pieces
    private static (Wire Wire, List<(double X, double Y)> Outline) FlatsAndRamp(double z, double[] flats, bool ramp, double start)
    {
        const double r = 10;
        var features = flats.Select(a => (Ramp: false, At: a, Length: 2.0)).Concat(ramp ? [(Ramp: true, At: 315.0, Length: 0.0)] : [])
            .OrderBy(x => ((x.At - start) % 360 + 360) % 360).ToArray();
        var lines = Enumerable.Range(0, features.Length).Where(i => !features[i].Ramp).ToList();
        var lengths = features.Select(x => x.Length).ToArray();
        double sx = 0, sy = 0;
        foreach (var i in lines.Take(lines.Count - 2))
            (sx, sy) = (sx - lengths[i] * Math.Sin(features[i].At * Math.PI / 180), sy + lengths[i] * Math.Cos(features[i].At * Math.PI / 180));
        var (i1, i2) = (lines[^2], lines[^1]);
        var (ax, ay, bx, by) = (-Math.Sin(features[i1].At * Math.PI / 180), Math.Cos(features[i1].At * Math.PI / 180), -Math.Sin(features[i2].At * Math.PI / 180), Math.Cos(features[i2].At * Math.PI / 180));
        var det = ax * by - ay * bx;
        (lengths[i1], lengths[i2]) = ((-sx * by + sy * bx) / det, (-ax * sy + ay * sx) / det);
        var (edges, pieces) = (new List<Edge>(), new List<(Func<double, (double X, double Y)>, int)>());
        double cx = 0, cy = 0, at = start;
        (double X, double Y) On(double deg) => (cx + r * Math.Cos(deg * Math.PI / 180), cy + r * Math.Sin(deg * Math.PI / 180));
        void ArcTo(double deg)
        {
            if (deg - at <= 1e-9)
                return;
            edges.Add(ShapeFactory.Arc(new Circle3D(new Frame3D(P(cx, cy, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r), Angle.FromDegrees(at), Angle.FromDegrees(deg)).Value);
            pieces.Add(ArcPiece(cx, cy, r, at * Math.PI / 180, deg * Math.PI / 180));
            at = deg;
        }
        foreach (var (isRamp, angle, _) in features.Select((f, i) => (f.Ramp, f.At, i)).Select(x => (x.Ramp, x.At, x.i)))
        {
            var a = start + ((angle - start) % 360 + 360) % 360;
            ArcTo(a);
            if (!isRamp)
            {
                var i = Array.FindIndex(features, f => !f.Ramp && f.At == angle);
                var from = On(a);
                (cx, cy) = (cx - lengths[i] * Math.Sin(a * Math.PI / 180), cy + lengths[i] * Math.Cos(a * Math.PI / 180));
                var to = On(a);
                edges.Add(ShapeFactory.Line(P(from.X, from.Y, z), P(to.X, to.Y, z)).Value);
                pieces.Add(LinePiece(from, to));
            }
            else
            {
                var (c, sn) = (Math.Cos((a - 270) * Math.PI / 180), Math.Sin((a - 270) * Math.PI / 180));
                var (ox, oy) = (cx, cy);
                (double X, double Y) L(double x, double y) => (ox + r * (x * c - y * sn), oy + r * (x * sn + y * c));
                (double X, double Y)[] poles = [L(0, -1), L(0.4, -1), L(1, -0.76), L(1, 0)];
                edges.Add(ShapeFactory.FromCurve(new BSplineCurve3D([.. poles.Select(q => P(q.X, q.Y, z))], [0.0, 1.0], [4, 4], 3)).Value);
                pieces.Add((t =>
                {
                    var u = 1 - t;
                    double B(Func<(double X, double Y), double> k) => u * u * u * k(poles[0]) + 3 * u * u * t * k(poles[1]) + 3 * u * t * t * k(poles[2]) + t * t * t * k(poles[3]);
                    return (B(q => q.X), B(q => q.Y));
                }, 20000));
                at = a + 90;
            }
        }
        ArcTo(start + 360);
        return (ShapeFactory.FromEdges(edges).Value, Polyline([.. pieces]));
    }

    [Theory]
    [InlineData(45.0)]
    [InlineData(100.0)]
    public void SevenJoinsAgainstSixAreJudgedAsUnequalWhereverTheSeamIs(double start)
    {
        // Review 4 of SW1, S8: flats at 60°, 180° and 300° and a ramp (seven joins) against flats at 70°, 170° and 300° (six),
        // the farthest 10° from its partner, so the pair is paired by arc length (decision 91001). Drawn from the ramp's
        // join at 45°, the seams' own joins were left out before the counts were compared, six against six, judged by the
        // mean and joined, 0.16 % short; drawn from 100°, as here now from either: one connector, and Simpson's on the
        // outlines paired by arc length from the reported seam, worked out here
        var (a, outlineA) = FlatsAndRamp(0, [60, 180, 300], true, start);
        var (b, outlineB) = FlatsAndRamp(10, [70, 170, 300], false, 45);
        var result = Loft([a, b], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        var seam = Assert.Single(result.Value.Report.Connectors, c => c.Section == 0);
        // (within 2e-4: the ramp's Bézier is paired close to, not exactly by, arc length, as the loft's own
        // loft-pairing-approximate warning says; the mean's twist was 1.6e-3)
        var simpson = ArcLengthVolume(outlineA, outlineB, seam, 10);
        Assert.InRange(Math.Abs(result.Value.Part.Volume / simpson - 1), 0, 2e-4);
        // Either start: the base's (the seams differ, so the volumes by 0.12)
        Assert.Equal(start == 45 ? 3796.6605 : 3796.7768, result.Value.Part.Volume, 1e-3);
    }

    public static TheoryData<double, double, bool> CutSides => new() { { 0, 0.05, true }, { 0.05, 0.5, true }, { 0.2, 0.2, true }, { 0.05, 0.05, false } };

    [Theory]
    [MemberData(nameof(CutSides))]
    public void ASideDrawnInTwoLinesIsStillOneSide(double firstCut, double secondCut, bool joined)
    {
        // Review 4 of SW1, S7: 80 × 20 to 40 × 40, the right side of either or both drawn as two lines, cut short of its end.
        // The degree test measures the feature (the whole side), not the piece by the corner (0.05 long, which turns under a
        // degree), so the joins are as uncut, and the loft is the slab's exact volume. Both cut 0.05: joined so, the bands
        // between the two cuts' points are too thin (0.03 mm) for the crossing proof to tell apart, and the loft is refused
        // as unproved; it is built again paired as before 0.12 (decision 91001), so nothing the base builds is refused,
        // at arc length's volume (49094.983660, Simpson's on the outlines from the reported seam), and warned.
        Wire Cut(double w, double d, double z, double cut)
        {
            if (cut == 0)
                return RoundedRectangle(w, d, 5, z);
            var (hx, hy) = (w / 2, d / 2);
            Edge Arc(double cx, double cy, double from) =>
                Part(cx, cy, from, from + Math.PI / 2);
            Edge Part(double cx, double cy, double from, double to) =>
                ShapeFactory.Arc(new Circle3D(new Frame3D(P(cx, cy, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5), Angle.FromRadians(from), Angle.FromRadians(to)).Value;
            return ShapeFactory.FromEdges([
                ShapeFactory.Line(P(hx, -hy + 5, z), P(hx, hy - 5 - cut, z)).Value, ShapeFactory.Line(P(hx, hy - 5 - cut, z), P(hx, hy - 5, z)).Value,
                .. (joined ? new[] { Arc(hx - 5, hy - 5, 0) } : new[] { Part(hx - 5, hy - 5, 0, Math.PI / 4), Part(hx - 5, hy - 5, Math.PI / 4, Math.PI / 2) }),
                ShapeFactory.Line(P(hx - 5, hy, z), P(-hx + 5, hy, z)).Value, Arc(-hx + 5, hy - 5, Math.PI / 2),
                ShapeFactory.Line(P(-hx, hy - 5, z), P(-hx, -hy + 5, z)).Value, Arc(-hx + 5, -hy + 5, Math.PI),
                ShapeFactory.Line(P(-hx + 5, -hy, z), P(hx - 5, -hy, z)).Value, Arc(hx - 5, -hy + 5, 1.5 * Math.PI)]).Value;
        }
        var result = Loft([Cut(80, 20, 0, firstCut), Cut(40, 40, 30, secondCut)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.Solids().Single().IsValid);
        if (joined)
        {
            Assert.Equal(8, result.Value.Report.Connectors.Count(c => c.Section == 0));
            Assert.Equal(Slab(80, 20, 5, 40, 40, 5, 30), result.Value.Part.Volume, 1e-6);
            Assert.DoesNotContain(result.Diagnostics, d => d.Values.Any(v => v.Name == "fell-back"));
        }
        else
        {
            var seam = Assert.Single(result.Value.Report.Connectors, c => c.Section == 0);
            // Its top right corner is drawn as two arcs split at 45°, as review 5's probe drew it, and then the loft is review 5's
            // independent arc-length volume to 1e-6. Drawn as one arc, the base and this branch alike give 49094.983471, 1.9e-4
            // under it. The coarser sum here agrees to 1e-4.
            Assert.Equal(ArcLengthVolume(Outline(80, 20, 5), Outline(40, 40, 5), seam, 30), result.Value.Part.Volume, 1e-3);
            Assert.Equal(49094.983660, result.Value.Part.Volume, 1e-6); // review 5's own Simpson
            // And says so (review 5 of SW1, S9): one warning, fallen back, naming the refusal
            var warning = Assert.Single(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate && d.Values.Any(v => v.Name == "fell-back"));
            Assert.Equal(1, warning.Values.Single(v => v.Name == "fell-back").Value);
            Assert.Contains(ModelingDiagnostics.LoftNotProved.Value, warning.Message);
        }
    }

    [Fact]
    public void AShortButRealLineBetweenArcsIsAJoin()
    {
        // A slot of radius 10 with sides 1 long to one of radius 6 with sides 1 long: each side turns 0.1 rad (5.7°) from its
        // ends' arcs, so its ends are smooth joins and are joined, sides to sides (planes) and ends to ends (half cones).
        // The volume is the frustum's of the ends' circles plus the prism between the 1 × 20 and 1 × 12 strips
        Wire Slot(double r, double z)
        {
            Circle3D Circle(double cx) => new(new Frame3D(P(cx, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r);
            return ShapeFactory.FromEdges([
                ShapeFactory.Arc(Circle(0.5), Angle.FromRadians(-Math.PI / 2), Angle.FromRadians(Math.PI / 2)).Value,
                ShapeFactory.Line(P(0.5, r, z), P(-0.5, r, z)).Value,
                ShapeFactory.Arc(Circle(-0.5), Angle.FromRadians(Math.PI / 2), Angle.FromRadians(1.5 * Math.PI)).Value,
                ShapeFactory.Line(P(-0.5, -r, z), P(0.5, -r, z)).Value]).Value;
        }
        var result = Loft([Slot(10, 0), Slot(6, 10)], Straight);
        Assert.True(result.IsSuccess, result.Error?.Message);
        var solid = result.Value.Part.Solids().Single();
        Assert.True(solid.IsValid);
        Assert.Equal(4, result.Value.Report.Connectors.Count(c => c.Section == 0));
        Assert.Equal(2, Kinds(solid.Faces())[GeometryKind.Cone]);
        Assert.Equal(Frustum(10, 6, 10) + 1 * (20 + 12) / 2.0 * 10, solid.Volume, 1e-6);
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

    [Fact]
    public void CrossingConnectorsAfterAPointNameTheSectionsGiven()
    {
        // Review 1 of SW1, S1: the connectors' refusals counted among the sections with edges, so after a point first they
        // named the section before. Squares at 0 and 10 after a point: their pair is sections 2 and 3, the value 1
        Wire Square(double z) => ShapeFactory.Polygon([P(10, -10, z), P(10, 10, z), P(-10, 10, z), P(-10, -10, z)], closed: true).Value;
        var crossed = Loft([ShapeFactory.VertexAt(P(0, 0, -10)), Square(0), Square(10)], Straight with
        {
            Connectors = [new LoftConnector(1, new SectionPoint.Vertex(1), new SectionPoint.Vertex(1)), new LoftConnector(1, new SectionPoint.Vertex(2), new SectionPoint.Vertex(1))],
        });
        Assert.Equal(ModelingDiagnostics.LoftConnectorsCross, crossed.Error!.Code);
        Assert.Equal(1, crossed.Error!.Values.Single(v => v.Name == "section").Value);
        Assert.Contains("sections 2 and 3", crossed.Error.Message);
    }
}
