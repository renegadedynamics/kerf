// A loft's closed loop without corners as one face round, with a seam (decision 3511), and through coaxial circles the
// exact cylinder, cone or surface of revolution (decision 3512). Each loft is compared with itself made as decision 2712
// cut it (LoftSplit: the joins turned off): the same volume, valid, and every point of the split faces on the joined one;
// the exact surfaces against closed forms.
using Kerf.Construction;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftOneFaceTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Frame3D Level(double z, double x = 0, double turn = 0) =>
        new(P(x, 0, z), new Direction3D(0, 0, 1), new Direction3D(Math.Cos(turn * Math.PI / 180), Math.Sin(turn * Math.PI / 180), 0));

    private static Wire Circle(double r, double z, double x = 0, double turn = 0) =>
        ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Level(z, x, turn), r)).Value]).Value;

    private static Wire Ellipse(double a, double b, double z, double turn = 0, double x = 0) =>
        ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Level(z, x, turn), a, b))).Value]).Value;

    private static Face Holed(Wire outer, params Wire[] holes) => ShapeFactory.FromWires(outer, holes, fix: true).Value;

    // A circle 30 from the Z axis, square to a ring round it at the angle given
    private static Wire RingCircle(double degrees, double r)
    {
        var t = degrees * Math.PI / 180;
        return ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(new Frame3D(P(30 * Math.Cos(t), 30 * Math.Sin(t), 0), new Direction3D(-Math.Sin(t), Math.Cos(t), 0), new Direction3D(0, 0, 1)), r)).Value]).Value;
    }

    // A circle drawn as two half arcs
    private static Wire TwoArcs(double r, double z)
    {
        var circle = new Circle3D(Level(z), r);
        return ShapeFactory.FromEdges([ShapeFactory.Arc(circle, Angle.FromRadians(0), Angle.FromRadians(Math.PI)).Value,
                                       ShapeFactory.Arc(circle, Angle.FromRadians(Math.PI), Angle.FromRadians(2 * Math.PI)).Value]).Value;
    }

    // A closed spline through six points
    private static Wire Blob(double z) =>
        ShapeFactory.FromEdgesInAnyOrder([SplineBuilder.Build([P(10, 0, z), P(5, 8, z), P(-6, 7, z), P(-9, -2, z), P(-3, -8, z), P(6, -6, z)], periodic: true)]).Value;

    // A rounded rectangle, eight edges joined tangent (decision 3376's smooth joins)
    private static Wire RoundedRectangle(double w, double d, double r, double z)
    {
        var (hx, hy) = (w / 2, d / 2);
        Edge Arc(double cx, double cy, double from) =>
            ShapeFactory.Arc(new Circle3D(new Frame3D(P(cx, cy, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r),
                             Angle.FromRadians(from), Angle.FromRadians(from + Math.PI / 2)).Value;
        return ShapeFactory.FromEdges([
            ShapeFactory.Line(P(hx, -hy + r, z), P(hx, hy - r, z)).Value, Arc(hx - r, hy - r, 0),
            ShapeFactory.Line(P(hx - r, hy, z), P(-hx + r, hy, z)).Value, Arc(-hx + r, hy - r, Math.PI / 2),
            ShapeFactory.Line(P(-hx, hy - r, z), P(-hx, -hy + r, z)).Value, Arc(-hx + r, -hy + r, Math.PI),
            ShapeFactory.Line(P(-hx + r, -hy, z), P(hx - r, -hy, z)).Value, Arc(hx - r, -hy + r, 1.5 * Math.PI),
        ]).Value;
    }

    private static Wire Square(double s, double z) =>
        ShapeFactory.Polygon([P(s / 2, s / 2, z), P(-s / 2, s / 2, z), P(-s / 2, -s / 2, z), P(s / 2, -s / 2, z)], closed: true).Value;

    // With joined B-spline faces on (decision 3513 holds them back by default until the kernel's shell opens every one)
    private static T On<T>(Func<T> make)
    {
        var (was, revolution) = (ControlledLoft.BSplineJoinsOn.Value, ControlledLoft.RevolutionOn.Value);
        (ControlledLoft.BSplineJoinsOn.Value, ControlledLoft.RevolutionOn.Value) = (true, true);
        try
        {
            return make();
        }
        finally
        {
            (ControlledLoft.BSplineJoinsOn.Value, ControlledLoft.RevolutionOn.Value) = (was, revolution);
        }
    }

    private static LoftedPart Made(IEnumerable<Shape> sections, ModelLoftOptions? options = null)
    {
        var result = On(() => Loft(sections, options ?? new ModelLoftOptions()));
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Part.IsValid);
        return result.Value;
    }

    private static Solid SolidOf(LoftedPart made) => made.Part.Solids().Single();

    public static TheoryData<string> JoinedCases => ["ellipse to circle", "offset circles", "twisted, drawing order", "tip",
        "ring", "circle in two arcs", "far from the origin", "far, 1e6", "far, 1e7", "a thousandth", "a hundred-thousandth", "square ends", "noovershoot ellipses"];

    // Loops without corners whose faces cut meet at an angle between sections (the pairing joins the sections' curves at
    // paces whose ratio changes along the loft), or whose columns are rational and of several spans: they stay split
    public static TheoryData<string> CreasedCases => ["ellipses turned", "holes of ellipses", "spline", "arc length throughout"];

    private static readonly string[] Revolved = ["two circles", "circle to a smaller", "circles, straight", "circles, smooth",
        "circles, noovershoot", "holes", "holes, straight", "square ends, circles"];

    public static TheoryData<string> RevolvedCases => [.. Revolved];

    private static (Func<Shape[]> Sections, ModelLoftOptions Options) Case(string name) => name switch
    {
        "ellipse to circle" => (() => [Ellipse(12, 4, 0), Circle(8, 20)], new()),
        "ellipses turned" => (() => [Ellipse(12, 4, 0), Ellipse(12, 4, 15, 30), Ellipse(12, 4, 30, 60)], new()),
        "offset circles" => (() => [Circle(10, 0), Circle(6, 20, 5)], new()),
        "twisted, drawing order" => (() => [Circle(10, 0), Circle(10, 20, 0, 60)], new() { Interpolation = LoftInterpolation.Straight, CornerPairing = CornerPairing.DrawingOrder }),
        "tip" => (() => [Circle(10, 0), ShapeFactory.VertexAt(P(0, 0, 15))], new()),
        "holes of ellipses" => (() => [Holed(Ellipse(20, 12, 0), Ellipse(5, 3, 0)), Holed(Ellipse(15, 12, 25, 30), Ellipse(4, 3, 25, 30))], new()),
        "ring" => (() => [RingCircle(0, 5), RingCircle(90, 4), RingCircle(180, 6), RingCircle(270, 4.5)], new() { Closed = true }),
        "circle in two arcs" => (() => [TwoArcs(10, 0), Ellipse(8, 5, 20)], new()),
        "far from the origin" => (() => [Circle(10, 0, 1e4), Circle(6, 20, 1e4 + 5)], new()),
        "far, 1e6" => (() => [Ellipse(12, 4, 0, 0, 1e6), Circle(8, 20, 1e6 + 3)], new()),
        // given the old default, 1e-7: the rule's numeric floor gives 1.11e-7 this far out, at which the faces' closure
        // isn't integrated to the 1e-11 the comparison asks (A_loft_1e7_from_the_origin_takes_the_numeric_floor…)
        "far, 1e7" => (() => [Ellipse(12, 4, 0, 0, 1e7), Circle(8, 20, 1e7 + 3)], new() { Tolerance = 1e-7 }),
        "a hundred-thousandth" => (() => [Ellipse(12e-5, 4e-5, 0), Circle(8e-5, 20e-5)], new()),
        "a thousandth" => (() => [Ellipse(12e-3, 4e-3, 0), Circle(8e-3, 20e-3)], new()),
        "square ends" => (() => [Ellipse(12, 4, 0), Circle(8, 20), Ellipse(9, 6, 35)], new() { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() }),
        "noovershoot ellipses" => (() => [Ellipse(12, 4, 0), Ellipse(14, 6, 10), Ellipse(14, 6, 20), Ellipse(10, 4, 30)], new() { Interpolation = LoftInterpolation.NoOvershoot }),
        "arc length throughout" => (() => [Ellipse(12, 4, 0), Ellipse(12, 4, 20, 90)], new() { Pairing = LoftPairing.ArcLengthThroughout }),
        "spline" => (() => [Blob(0), Circle(6, 20)], new()),
        "two circles" => (() => [Circle(10, 0), Circle(10, 20)], new()),
        "circle to a smaller" => (() => [Circle(10, 0), Circle(6, 20)], new()),
        "circles, straight" => (() => [Circle(10, 0), Circle(6, 20), Circle(8, 30)], new() { Interpolation = LoftInterpolation.Straight }),
        "circles, smooth" => (() => [Circle(10, 0), Circle(6, 20), Circle(8, 30)], new()),
        "circles, noovershoot" => (() => [Circle(10, 0), Circle(14, 10), Circle(14, 20), Circle(10, 30)], new() { Interpolation = LoftInterpolation.NoOvershoot }),
        "holes" => (() => [Holed(Circle(20, 0), Circle(5, 0)), Holed(Circle(15, 25), Circle(4, 25))], new()),
        "holes, straight" => (() => [Holed(Circle(20, 0), Circle(5, 0)), Holed(Circle(15, 25), Circle(4, 25))], new() { Interpolation = LoftInterpolation.Straight }),
        "square ends, circles" => (() => [Circle(10, 0), Circle(6, 20)], new() { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() }),
        _ => throw new ArgumentException(name),
    };

    private static double Diagonal(Solid solid)
    {
        var box = Kerf.Measurement.MeasureOperations.Bounds(solid, optimal: false).Value;
        return box.Minimum.DistanceTo(box.Maximum);
    }

    // The largest distance, over a 9 × 9 grid of each split lateral face's parameters, from the split face to the joined
    // solid's lateral faces
    private static double Farthest(Solid split, Solid joined)
    {
        var sides = joined.Faces().Where(f => f.GeometryKind != GeometryKind.Plane).ToList();
        var worst = 0.0;
        foreach (var face in split.Faces())
        {
            if (face.GeometryKind == GeometryKind.Plane || !face.TryGetSurface(out var surface))
                continue;
            var (u, v) = face.UVBounds().Value;
            for (int i = 0; i <= 8; i++)
                for (int j = 0; j <= 8; j++)
                {
                    var p = surface.Evaluate(u.Minimum + u.Length * i / 8, v.Minimum + v.Length * j / 8);
                    worst = Math.Max(worst, sides.Min(f => f.DistanceTo(p)));
                }
        }
        return worst;
    }

    [Theory]
    [MemberData(nameof(JoinedCases))]
    [MemberData(nameof(RevolvedCases))]
    public void A_loop_without_corners_is_one_face_round_the_same_shape_as_its_faces_cut(string name)
    {
        var (sections, options) = Case(name);
        var told = new List<Exception>();
        ControlledLoft.JoinFellBack = told.Add;
        LoftedPart made;
        try
        {
            made = Made(sections(), options);
        }
        finally
        {
            ControlledLoft.JoinFellBack = null;
        }
        Assert.Empty(told);
        var split = LoftSplit.Made(() => Made(sections(), options));
        var revolved = Revolved.Contains(name);
        Assert.Equal(revolved ? LoftLateralFaces.Revolved : LoftLateralFaces.Joined, made.Report.LateralFaces);
        Assert.All(made.Report.Holes, h => Assert.Equal(made.Report.LateralFaces, h.LateralFaces));
        Assert.All(made.Report.Holes, h => Assert.Equal(1, h.LateralFaceCount));
        Assert.Equal(LoftLateralFaces.Split, split.Report.LateralFaces);
        Assert.Equal(1, made.Report.LateralFaceCount);
        Assert.True(split.Report.LateralFaceCount >= 2);
        var (a, b) = (SolidOf(made), SolidOf(split));
        // The same shape: its volume and area, and every point of the faces cut on the face round (the exact surfaces
        // within their tolerance, 1e-8 mm)
        var size = Math.Max(1e-3, Diagonal(b));
        // (integrated to 1e-11, finer than the default 1e-6, which reads the two apart by up to 3e-9 of the volume)
        var fine = new MassOptions { Tolerance = 1e-11 };
        Assert.Equal(b.IntegrateVolume(fine).Value, a.IntegrateVolume(fine).Value, (revolved ? 1e-9 : 1e-10) * b.Volume);
        Assert.Equal(b.IntegrateArea(fine).Value, a.IntegrateArea(fine).Value, (revolved ? 1e-9 : 1e-10) * b.Area);
        Assert.InRange(Farthest(b, a), 0, (revolved ? 1e-8 : 0) + 1e-9 * size);
        // One face round each loop in each band, each section one edge round it, one seam edge a band
        var loops = 1 + made.Report.Holes.Length;
        var count = sections().Length;
        var bands = options.Closed ? 2 : options.Interpolation != LoftInterpolation.Smooth ? count - 1 : 1;
        var tipped = sections().Any(s => s.ShapeType == ShapeKind.Vertex);
        var caps = options.Closed ? 0 : tipped ? 1 : 2;
        Assert.Equal(loops * bands + caps, a.Faces().Count);
        var rows = options.Closed ? 2 : options.Interpolation != LoftInterpolation.Smooth ? count : 2;
        Assert.Equal(loops * (rows - (tipped ? 1 : 0)) + loops * bands, a.Edges().Count);
        // Its record kept where the split one's was: the sides are new
        Assert.Equal(split.Part.History is null, made.Part.History is null);
        if (made.Part.History is not null)
            Assert.Equal(loops * bands, made.Part.Faces(Select.New).Value.Count(f => f.GeometryKind != GeometryKind.Plane));
    }

    // The tolerance policy: 1e7 from the origin the loft's inner fits take the numeric floor, 50 ε of the largest coordinate
    // (1.11e-7, over the 1e-7 floor), and state it; the loft is the same as one given 1e-7, to 1e-9 of its volume and area.
    // (At the rule's 1.11e-7 its faces' closure across their edges' tolerances is integrated to 1.1e-7 mm³, too coarse for
    // the 1e-11 the theory above asks, so that case is given 1e-7.)
    [Fact]
    public void A_loft_1e7_from_the_origin_takes_the_numeric_floor_and_is_the_loft_given_1e_7()
    {
        var (sections, _) = Case("far, 1e7");
        var byRule = Made(sections());
        var given = Made(sections(), new ModelLoftOptions { Tolerance = 1e-7 });
        Assert.Equal(ToleranceTerm.NumericFloor, byRule.Report.AppliedTolerance.Term);
        Assert.InRange(byRule.Report.AppliedTolerance.Value, ToleranceRule.NumericFactor * 1e7, ToleranceRule.NumericFactor * (1e7 + 100));
        Assert.Equal(new AppliedTolerance(1e-7, ToleranceTerm.Given), given.Report.AppliedTolerance);
        Assert.Equal(1, byRule.Report.LateralFaceCount);
        var (a, b) = (SolidOf(byRule), SolidOf(given));
        var fine = new MassOptions { Tolerance = 1e-10 };
        Assert.Equal(b.IntegrateVolume(fine).Value, a.IntegrateVolume(fine).Value, 1e-9 * b.Volume);
        Assert.Equal(b.IntegrateArea(fine).Value, a.IntegrateArea(fine).Value, 1e-9 * b.Area);
    }

    [Fact]
    public void Two_circles_are_a_cylinder_or_a_cone_with_two_circle_edges_and_a_seam_line()
    {
        foreach (var (r1, r2) in new[] { (10.0, 10.0), (10.0, 6.0), (4.0, 9.0) })
            foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.Straight })
            {
                var made = Made([Circle(r1, 0), Circle(r2, 20)], new ModelLoftOptions { Interpolation = rule });
                var solid = SolidOf(made);
                Assert.Equal(LoftLateralFaces.Revolved, made.Report.LateralFaces);
                // π h/3 (R² + Rr + r²)
                Assert.Equal(Math.PI * 20 / 3 * (r1 * r1 + r1 * r2 + r2 * r2), solid.Volume, 1e-9 * solid.Volume);
                Assert.Equal(3, solid.Faces().Count);
                Assert.Equal(3, solid.Edges().Count);
                Assert.Equal(2, solid.Vertices().Count);
                var side = Assert.Single(solid.Faces(), f => f.GeometryKind != GeometryKind.Plane);
                Assert.Equal(r1 == r2 ? GeometryKind.Cylinder : GeometryKind.Cone, side.GeometryKind);
                Assert.Single(solid.Edges(), e => e.GeometryKind == GeometryKind.Line);
                var radii = solid.Edges().Where(e => e.GeometryKind == GeometryKind.Circle).Select(e => Math.Round(e.Radius!.Value, 9)).Order().ToArray();
                Assert.Equal(new[] { Math.Min(r1, r2), Math.Max(r1, r2) }, radii);
            }
    }

    [Fact]
    public void Twisted_circles_lie_on_no_cone_and_stay_a_joined_face_of_the_twisted_volume()
    {
        // A Straight loft of two circles of radius 10, 20 apart, joined from each one's own start, turned 60° (drawing
        // order): halfway each ruling is r cos 30° from the axis, so the volume is h/6 π r² (2 + 4 cos² 30°)
        var made = Made([Circle(10, 0), Circle(10, 20, 0, 60)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight, CornerPairing = CornerPairing.DrawingOrder });
        Assert.Equal(LoftLateralFaces.Joined, made.Report.LateralFaces);
        var cos = Math.Cos(Math.PI / 6);
        Assert.Equal(20.0 / 6 * Math.PI * 100 * (2 + 4 * cos * cos), SolidOf(made).Volume, 1e-9 * SolidOf(made).Volume);
    }

    [Theory]
    [InlineData("rounded rectangle")]
    [InlineData("square to circle")]
    [InlineData("connector")]
    public void Corners_smooth_joins_and_connectors_keep_their_edges(string name)
    {
        var (sections, options) = name switch
        {
            "rounded rectangle" => ((Shape[])[RoundedRectangle(20, 12, 3, 0), RoundedRectangle(16, 10, 2, 20)], new ModelLoftOptions()),
            "square to circle" => ([Square(16, 0), Circle(8, 20)], new ModelLoftOptions()),
            // (two: the first given is the seam's)
            _ => ([Circle(10, 0), Circle(6, 20)], new ModelLoftOptions { Connectors = [new LoftConnector(0, new SectionPoint.Near(P(0, 10, 0)), new SectionPoint.Near(P(0, 6, 20))),
                                                                                          new LoftConnector(0, new SectionPoint.Near(P(0, -10, 0)), new SectionPoint.Near(P(0, -6, 20)))] }),
        };
        var made = Made(sections, options);
        var split = LoftSplit.Made(() => Made(sections, options));
        Assert.Equal(LoftLateralFaces.Split, made.Report.LateralFaces);
        Assert.Equal(split.Report.LateralFaceCount, made.Report.LateralFaceCount);
        Assert.Equal(ControlledLoftTests.PolesHash(SolidOf(split)), ControlledLoftTests.PolesHash(SolidOf(made)));
    }

    [Fact]
    public void Every_pick_of_a_joined_loft_has_selectors_that_find_it_again()
    {
        var part = Made([Ellipse(12, 4, 0), Circle(8, 20)]).Part;
        var tried = 0;
        foreach (var shape in part.Faces().Select(f => (Shape)f).Concat(part.Edges().Select(e => (Shape)e)))
            foreach (var selector in Selector.For(part, [shape], 3, 3))
            {
                var picked = selector.Apply(part);
                Assert.True(picked.IsSuccess, selector.ToString());
                Assert.True(Assert.Single(picked.Value).IsSame(shape), selector.ToString());
                tried++;
            }
        Assert.True(tried >= 6, $"{tried} selectors");
    }

    [Theory]
    [InlineData("ellipse to circle")]
    [InlineData("circle to a smaller")]
    [InlineData("circles, smooth")]
    public void Fillets_cuts_and_offsets_across_the_seam_build_as_on_the_faces_cut(string name)
    {
        var (sections, options) = Case(name);
        var made = Made(sections(), options).Part;
        var split = LoftSplit.Made(() => Made(sections(), options)).Part;
        // The caps' rims filleted: each passes the seam's vertex on the joined face
        double Filleted(Part part)
        {
            var caps = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).ToList();
            var rims = part.Edges().Where(e => caps.Any(f => f.Edges().Any(x => x.IsSame(e)))).ToList();
            var result = Fillet(part, rims, 1);
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.True(result.Value.IsValid);
            return result.Value.Volume;
        }
        Assert.Equal(Filleted(split), Filleted(made), 1e-6 * made.Volume);
        // A box across the seam (the line from the first section's seam point) cut away
        var seamAt = Made(sections(), options).Report.Seams[0];
        double Cut(Part part)
        {
            var result = part - Placement.Translation(seamAt.X, seamAt.Y, seamAt.Z + 8) * new Box(4, 4, 6);
            Assert.True(result.IsValid);
            return result.Volume;
        }
        Assert.Equal(Cut(split), Cut(made), 1e-9 * made.Volume);
        // Offset outwards
        double Offset1(Part part)
        {
            var result = Offset((Shape)part, 0.5);
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.True(((Part)result.Value!).IsValid);
            return ((Part)result.Value!).Volume;
        }
        Assert.Equal(Offset1(split), Offset1(made), 1e-6 * made.Volume);
    }

    [Fact]
    public void A_surface_loft_of_circles_is_one_sheet_face()
    {
        Shape[] Sections() => [Circle(10, 0), Ellipse(9, 6, 15), Circle(7, 30)];
        var made = On(() => SurfaceLoft(Sections()));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(LoftLateralFaces.Joined, made.Value.Report.LateralFaces);
        Assert.Single(made.Value.Surface.Faces());
        var split = LoftSplit.Made(() => SurfaceLoft(Sections()));
        var fine = new MassOptions { Tolerance = 1e-11 };
        Assert.Equal(split.Value.Surface.Faces().Sum(f => f.IntegrateArea(fine).Value), made.Value.Surface.Faces().Single().IntegrateArea(fine).Value, 1e-10 * split.Value.Surface.Area);
    }

    [Fact]
    public void A_loft_carries_on_tangent_from_a_joined_face_as_from_the_faces_cut()
    {
        // The catalogue's "tangent to a loft's side": the next loft leaves the first's top tangent to its side, one face round
        // now, and meets it as it met the two faces
        List<Face> Side() => [.. Made([Ellipse(12, 5, 0), Circle(8, 20)]).Part.Faces()];
        Shape[] Sections() => [Circle(8, 20), Circle(6, 30), Circle(5, 40)];
        ModelLoftOptions Options(List<Face> side) => new() { Start = new SectionCondition.Tangent(side), End = new SectionCondition.Along(new Vector3D(0.2, 0, 1), 1.5) };
        var joined = Side();
        Assert.Equal(3, joined.Count);
        var made = Made(Sections(), Options(joined));
        var split = LoftSplit.Made(() => Made(Sections(), Options(Side())));
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
        var fine = new MassOptions { Tolerance = 1e-11 };
        Assert.Equal(SolidOf(split).IntegrateVolume(fine).Value, SolidOf(made).IntegrateVolume(fine).Value, 1e-9 * SolidOf(split).Volume);
    }

    // The largest angle, in radians, between the faces either side of a lateral edge of a split loft (not a cap's), at its
    // middle
    private static double Crease(Solid split)
    {
        var sides = split.Faces().Where(f => f.GeometryKind != GeometryKind.Plane).ToList();
        var worst = 0.0;
        foreach (var edge in split.Edges())
        {
            var on = sides.Where(f => f.Edges().Any(e => e.IsSame(edge))).ToList();
            if (on.Count != 2)
                continue;
            var p = edge.PositionAt(0.5);
            var (a, b) = (on[0].NormalAt(p), on[1].NormalAt(p));
            worst = Math.Max(worst, Math.Acos(Math.Clamp(a.Dot(b) / (a.Magnitude * b.Magnitude), -1, 1)));
        }
        return worst;
    }

    [Theory]
    [MemberData(nameof(CreasedCases))]
    public void A_loop_whose_faces_meet_at_an_angle_or_rational_and_uneven_stays_split(string name)
    {
        var (sections, options) = Case(name);
        var made = Made(sections(), options);
        var split = LoftSplit.Made(() => Made(sections(), options));
        Assert.Equal(LoftLateralFaces.Split, made.Report.LateralFaces);
        Assert.Equal(ControlledLoftTests.PolesHash(SolidOf(split)), ControlledLoftTests.PolesHash(SolidOf(made)));
        // The faces either side of a breakpoint meet at a crease, measured: a joined face would hold it inside
        Assert.InRange(Crease(SolidOf(made)), 1e-6, 0.1);
        // Said, with the faces it is left in (decision 3513)
        var said = Assert.Single(On(() => Loft(sections(), options)).Diagnostics, d => d.Code == ModelingDiagnostics.LoftFacesSplit && d.Values.Single(x => x.Name == "loop").Value == 0);
        Assert.Equal(Severity.Info, said.Severity);
        Assert.Equal(made.Report.LateralFaceCount, said.Values.Single(x => x.Name == "faces").Value);
    }

    [Theory]
    [MemberData(nameof(JoinedCases))]
    public void The_faces_cut_of_a_joined_loop_met_smoothly(string name)
    {
        var (sections, options) = Case(name);
        Assert.InRange(Crease(SolidOf(LoftSplit.Made(() => Made(sections(), options)))), 0, 1e-7);
    }

    // Review (F1): Hollow with an opening failed ("Intersecting wires") on some lofts joined into one B-spline face, where the
    // faces cut shell; so those stay split by default (decision 3513), and Hollow opens them as before. The exact faces
    // (Revolved) shell as the cut ones do
    [Theory]
    [InlineData("seven ellipses")]
    [InlineData("square ends")]
    [InlineData("circles, smooth")]
    [InlineData("circle to a smaller")]
    public void Hollow_with_an_opening_opens_a_loft_as_its_faces_cut(string name)
    {
        var (sections, options) = name == "seven ellipses"
            ? (() => [Ellipse(12, 4, 0), Ellipse(10, 6, 5), Ellipse(14, 3, 12), Ellipse(8, 8, 18), Ellipse(20, 5, 26), Ellipse(9, 7, 31), Ellipse(11, 2, 40)], new ModelLoftOptions())
            : Case(name);
        var made = Loft(sections(), options);
        Assert.True(made.IsSuccess, made.Error?.Message);
        // (by default only cylinders and cones are exact, decision 3514: the three smooth circles' surface of revolution is
        // held back, and the loop split)
        Assert.Equal(name == "circle to a smaller" ? LoftLateralFaces.Revolved : LoftLateralFaces.Split, made.Value.Report.LateralFaces);
        var split = LoftSplit.Made(() => Loft(sections(), options)).Value.Part;
        double Opened(Part p)
        {
            var result = Hollow(p, -0.3, new ModelOffsetOptions { Openings = [p.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!] });
            Assert.True(result.IsSuccess, result.Error?.Message);
            return result.Value.Volume;
        }
        Assert.Equal(Opened(split), Opened(made.Value.Part), 1e-6 * split.Volume);
    }

    // Decision 3728: a point of the wall nearest the opening's rim isn't measured, but where its foot fell on the rim to the
    // last digit it was taken as on the wall, and a right shell was refused: about one in 25 of these, the sections' sizes
    // changed by up to 1e-12 of themselves, and "seven ellipses" itself on Linux
    [Theory]
    [InlineData(23, 1e-15)]
    [InlineData(71, 1e-12)]
    [InlineData(77, 1e-12)]
    [InlineData(93, 1e-12)]
    public void Hollow_opens_a_loft_whatever_its_sizes_last_digits(int seed, double change)
    {
        var random = new Random(seed);
        double Nudged(double v) => v * (1 + change * (2 * random.NextDouble() - 1));
        var sections = new[] { (12.0, 4.0, 0.0), (10, 6, 5), (14, 3, 12), (8, 8, 18), (20, 5, 26), (9, 7, 31), (11, 2, 40) }.Select(s =>
        {
            double a = Nudged(s.Item1), b = Nudged(s.Item2);
            return Ellipse(Math.Max(a, b), Math.Min(a, b), Nudged(s.Item3));
        }).ToArray();
        var part = Loft(sections, new ModelLoftOptions()).Value.Part;
        var hollow = Hollow(part, -0.3, new ModelOffsetOptions { Openings = [part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!] });
        Assert.True(hollow.IsSuccess, hollow.Error?.Message);
        Assert.Equal(814.08875, hollow.Value.Volume, 1e-4);
    }

    // Decision 3514: by default a curved meridian's surface of revolution is held back (a Boolean on it cost up to three
    // times the split loft's), so such a loop is split; straight bands are cylinders and cones
    [Theory]
    [InlineData("circles, smooth", 3)]
    [InlineData("circles, noovershoot", 3)]
    [InlineData("circles, straight", 2)]
    [InlineData("two circles", 1)]
    public void By_default_only_cylinders_and_cones_are_made_exact(string name, int curvedOrBands)
    {
        var (sections, options) = Case(name);
        var made = Loft(sections(), options);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var solid = made.Value.Part.Solids().Single();
        var straight = name is "circles, straight" or "two circles";
        Assert.Equal(straight ? LoftLateralFaces.Revolved : LoftLateralFaces.Split, made.Value.Report.LateralFaces);
        Assert.DoesNotContain(solid.Faces(), f => f.GeometryKind == GeometryKind.Revolution);
        if (straight)
            Assert.Equal(curvedOrBands, solid.Faces().Count(f => f.GeometryKind is GeometryKind.Cone or GeometryKind.Cylinder));
    }
}
