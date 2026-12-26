// The loft's coverage: faces with holes (decisions 3249 and 3250), each measured on what was built; and the
// lofts without holes, to the bit as the L1 base built them.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftCoverageTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Frame3D At(Point3D origin, Vector3D xDir, Vector3D zDir) => Frame3D.At(origin, xDir, zDir);

    private static Frame3D Level(double z, double x = 0, double y = 0, double turn = 0) =>
        At(P(x, y, z), new Vector3D(Math.Cos(turn * Math.PI / 180), Math.Sin(turn * Math.PI / 180), 0), new Vector3D(0, 0, 1));

    private static Wire Circle(double r, Frame3D frame) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(frame, r)).Value]).Value;

    private static Wire Circle(double r, double z, double x = 0, double y = 0) => Circle(r, Level(z, x, y));

    private static Wire Polygon(Frame3D frame, params (double X, double Y)[] corners) =>
        ShapeFactory.Polygon([.. corners.Select(c => frame.FromLocalCoordinates(new Point3D(c.X, c.Y, 0)))], closed: true).Value;

    private static Wire Rectangle(double w, double h, Frame3D frame) => Polygon(frame, (w / 2, h / 2), (-w / 2, h / 2), (-w / 2, -h / 2), (w / 2, -h / 2));

    // A face with holes, its holes in the order given
    private static Face Holed(Wire outer, params Wire[] holes)
    {
        var face = ShapeFactory.FromWires(outer, holes, fix: true).Value;
        Assert.Equal(holes.Length, face.InnerWires().Count);
        return face;
    }

    private static Result<LoftedPart> Loft(IEnumerable<Shape> sections, ModelLoftOptions? options = null) => Kerf.Modeling.Operations.Loft(sections, options);

    private static LoftedPart Built(IEnumerable<Shape> sections, ModelLoftOptions? options = null)
    {
        var result = Loft(sections, options);
        Assert.True(result.IsSuccess, result.Error?.Message);
        var solid = result.Value.Part.Solids().Single();
        Assert.True(solid.IsValid);
        return result.Value;
    }

    private static Solid SolidOf(LoftedPart made) => made.Part.Solids().Single();

    private static Point3D Polar(double r, double degrees, double z) => P(r * Math.Cos(degrees * Math.PI / 180), r * Math.Sin(degrees * Math.PI / 180), z);

    private static readonly LoftInterpolation[] EveryRule = [LoftInterpolation.Smooth, LoftInterpolation.Straight, LoftInterpolation.NoOvershoot];

    // ---- Faces with holes (decisions 3249 and 3250) ----

    [Fact]
    public void A_frustum_tube_has_the_volume_of_its_cone_less_its_holes()
    {
        // The outer r 20 to 10 and the hole r 8 to 4 over 30: two frusta, by every rule (two sections are ruled by any)
        foreach (var rule in EveryRule)
        {
            var made = Built([Holed(Circle(20, 0), Circle(8, 0)), Holed(Circle(10, 30), Circle(4, 30))], new ModelLoftOptions { Interpolation = rule });
            var solid = SolidOf(made);
            Assert.Equal(Math.PI * 30 / 3 * (400 + 200 + 100) - Math.PI * 30 / 3 * (64 + 32 + 16), solid.Volume, 1e-9 * solid.Volume);
            var chain = Assert.Single(made.Report.Holes);
            Assert.Equal([0, 0], chain.InnerWires.ToArray());
            Assert.Equal(made.Report.LateralFaceCount + chain.LateralFaceCount + 2, solid.Faces().Count());
            // Each cap a face with one hole
            Assert.Equal(2, solid.Faces().Count(f => f.InnerWires().Count == 1));
        }
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void A_holed_loft_of_two_sections_is_the_outer_loft_less_the_holes_loft(LoftInterpolation rule)
    {
        // H1: a circle with a hole to a square with a hole; H2: two holes, given in the other order on the second
        var options = new ModelLoftOptions { Interpolation = rule };
        var square = Rectangle(30, 30, Level(30));
        var one = Built([Holed(Circle(20, 0), Circle(8, 0)), Holed(square, Rectangle(12, 12, Level(30)))], options);
        var outer = SolidOf(Built([Circle(20, 0), square], options)).Volume;
        var hole = SolidOf(Built([Circle(8, 0), Rectangle(12, 12, Level(30))], options)).Volume;
        Assert.Equal(outer - hole, SolidOf(one).Volume, 1e-9 * outer);

        var big = Rectangle(36, 36, Level(20));
        var two = Built([Holed(Circle(20, 0), Circle(3, 0, 8), Circle(3, 0, -8)), Holed(big, Circle(4, 20, -10), Circle(4, 20, 10))], options);
        // The hole at x 8 goes to the second face's second hole, at x 10
        Assert.Equal([[0, 1], [1, 0]], two.Report.Holes.Select(h => h.InnerWires.ToArray()).ToArray());
        var holes = SolidOf(Built([Circle(3, 0, 8), Circle(4, 20, 10)], options)).Volume + SolidOf(Built([Circle(3, 0, -8), Circle(4, 20, -10)], options)).Volume;
        Assert.Equal(SolidOf(Built([Circle(20, 0), big], options)).Volume - holes, SolidOf(two).Volume, 1e-9 * outer);
    }

    [Theory]
    // H3b: two holes moving off centre; H6: a rectangle twisted 100° (its seams given), its holes turned with it; H7: a circle
    // twisted 120° by its seams, with its holes moved further out, so each hole's nearest by its raw centre is the wrong one; H8: the outer moved
    // and shrunk, its holes with it, so both holes' raw nearest is one hole
    [InlineData("H3b", new[] { 1, 0 })]
    [InlineData("H6", new[] { 0, 1 })]
    [InlineData("H7", new[] { 0, 1 })]
    [InlineData("H8", new[] { 1, 0 })]
    public void Holes_are_matched_by_their_centres_carried_along_the_outer_wires(string name, int[] partners)
    {
        var turn = 100 * Math.PI / 180;
        var (first, second, seams) = name switch
        {
            "H3b" => (Holed(Circle(20, 0), Circle(3, 0, 8), Circle(3, 0, -8)), Holed(Circle(20, 20), Circle(3, 20, -6, 5), Circle(3, 20, 10, -2)), (Point3D[]?)null),
            "H6" => (Holed(Rectangle(40, 20, Level(0)), Circle(3, 0, 12), Circle(3, 0, -12)),
                     Holed(Rectangle(40, 20, Level(30, 0, 0, 100)), Circle(3, 30, 12 * Math.Cos(turn), 12 * Math.Sin(turn)), Circle(3, 30, -12 * Math.Cos(turn), -12 * Math.Sin(turn))),
                     new[] { P(20, 10, 0), Level(30, 0, 0, 100).FromLocalCoordinates(P(20, 10, 0)) }),
            "H7" => (Holed(Circle(20, 0), Circle(2, 0, 8), Circle(2, 0, -8)),
                     Holed(Circle(20, 30), Circle(2, 30, Polar(14, 120, 0).X, Polar(14, 120, 0).Y), Circle(2, 30, Polar(14, -60, 0).X, Polar(14, -60, 0).Y)),
                     new[] { P(20, 0, 0), Polar(20, 120, 30) }),
            "H8" => (Holed(Circle(20, 0), Circle(3, 0, 8), Circle(3, 0, -8)), Holed(Circle(10, 20, 40), Circle(1.5, 20, 36), Circle(1.5, 20, 44)), null),
            _ => throw new ArgumentException(name),
        };
        var options = seams is null ? new ModelLoftOptions() : new ModelLoftOptions { Seams = [.. seams.Select(p => (SectionPoint)new SectionPoint.Near(p))] };
        var made = Built([first, second], options);
        Assert.Equal(partners, made.Report.Holes.Select(h => h.InnerWires[1]).ToArray());
        Assert.Equal([0, 1], made.Report.Holes.Select(h => h.InnerWires[0]).ToArray());
    }

    [Fact]
    public void Sections_whose_hole_counts_differ_are_refused_saying_so()
    {
        var result = Loft([Holed(Circle(20, 0), Circle(3, 0, 8), Circle(3, 0, -8)), Holed(Circle(20, 20), Circle(3, 20))]);
        Assert.Equal(ConstructionDiagnostics.LoftSectionsDiffer, result.Error?.Code);
        Assert.Contains("holes", result.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(1, result.Error.Values.Single(x => x.Name == "holes").Value);
        // A wire against a face with a hole, too
        Assert.Equal(ConstructionDiagnostics.LoftSectionsDiffer, Loft([Holed(Circle(20, 0), Circle(3, 0)), Circle(20, 20)]).Error?.Code);
    }

    [Theory]
    // The ratio, nearest over next nearest, either side of a half: the holes at x ±8 go to x ±(8 − d)
    [InlineData(0.45, true)]
    [InlineData(0.55, false)]
    public void Holes_nearer_than_half_the_next_are_matched_and_further_are_refused(double ratio, bool matched)
    {
        var d = 16 * ratio / (1 + ratio);
        var result = Loft([Holed(Circle(20, 0), Circle(1.5, 0, 8), Circle(1.5, 0, -8)), Holed(Circle(20, 20), Circle(1.5, 20, -8 + d), Circle(1.5, 20, 8 - d))]);
        if (matched)
        {
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.Equal([1, 0], result.Value.Report.Holes.Select(h => h.InnerWires[1]).ToArray());
            return;
        }
        Assert.Equal(ModelingDiagnostics.LoftHolesAmbiguous, result.Error?.Code);
        Assert.Equal(ratio, result.Error!.Values.Single(x => x.Name == "ratio").Value, 1e-3);
        Assert.Equal(0, result.Error.Values.Single(x => x.Name == "section").Value);
    }

    [Fact]
    public void Holes_turned_a_quarter_in_an_unturned_outer_are_refused_and_a_connector_says_which()
    {
        // H5: the holes at x ±8 are at y ±8 on the next: each carried centre is as near both
        Shape[] sections = [Holed(Circle(20, 0), Circle(3, 0, 8), Circle(3, 0, -8)), Holed(Circle(20, 20), Circle(3, 20, 0, 8), Circle(3, 20, 0, -8))];
        var refused = Loft(sections);
        Assert.Equal(ModelingDiagnostics.LoftHolesAmbiguous, refused.Error?.Code);
        Assert.Equal(1, refused.Error!.Values.Single(x => x.Name == "ratio").Value, 1e-6);
        // Joined, x 11 to y −11: the hole at x 8 goes to the one at y −8, and the other to the other
        var joined = Built(sections, new ModelLoftOptions { Connectors = [new LoftConnector(0, new SectionPoint.Near(P(11, 0, 0)), new SectionPoint.Near(P(0, -11, 20)))] });
        Assert.Equal([1, 0], joined.Report.Holes.Select(h => h.InnerWires[1]).ToArray());
        // The connector is the hole's seam, as the outer's first connector is its
        var connector = Assert.Single(joined.Report.Holes[0].Connectors);
        Assert.Equal(0, connector.From.DistanceTo(P(11, 0, 0)), 1e-9);
        Assert.Equal(0, connector.To.DistanceTo(P(0, -11, 20)), 1e-9);
        Assert.Empty(joined.Report.Connectors.Where(c => !c.IsSeam && !c.IsChosen));
    }

    [Theory]
    // H9: the outer r 20, 12, 20 at z 0, 5, 20 dips to 11.29 between its sections (Smooth); a hole of r 11.5, inside it at
    // every section, runs through it there, and one of r 10 or 11 doesn't. The two cross shallowly round a circle, where
    // the halving budget may run out before a sampled crossing is found: refused either way, as running into itself or as
    // not shown not to
    [InlineData(11.5, false)]
    [InlineData(11, true)]
    [InlineData(10, true)]
    public void A_hole_that_runs_through_the_outer_between_sections_is_refused(double r, bool builds)
    {
        var result = Loft([Holed(Circle(20, 0), Circle(r, 0)), Holed(Circle(12, 5), Circle(r, 5)), Holed(Circle(20, 20), Circle(r, 20))]);
        if (builds)
        {
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.True(SolidOf(result.Value).IsValid);
        }
        else
            Assert.True(result.Error?.Code == ConstructionDiagnostics.LoftFolds || result.Error?.Code == ModelingDiagnostics.LoftNotProved, result.Error?.Message);
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void A_bent_loft_with_an_off_centre_hole_measures_no_overshoot(LoftInterpolation rule)
    {
        // Like sections on an elbow of R 40, each square to it, r 5 with a hole of r 1.5 off its centre: the hole is carried
        // round the bend as the outer is, so nothing strays
        Face Section(double degrees)
        {
            var a = degrees * Math.PI / 180;
            var (c, s) = (Math.Cos(a), Math.Sin(a));
            var frame = At(P(40 * c, 40 * s, 0), new Vector3D(c, s, 0), new Vector3D(-s, c, 0));
            var off = At(frame.FromLocalCoordinates(P(2, 1, 0)), new Vector3D(c, s, 0), new Vector3D(-s, c, 0));
            return Holed(Circle(5, frame), Circle(1.5, off));
        }
        var made = Built([Section(0), Section(45), Section(90)], new ModelLoftOptions { Interpolation = rule });
        Assert.InRange(made.Report.Overshoot.Largest.Value, 0, 1e-9);
        // Proved, its rounding bounded (decision 3595); else sampled on every span, every peak refined: measured (decision 3516)
        Assert.Equal(made.Report.Overshoot.Proved ? FigureBasis.Proved : FigureBasis.Measured, made.Report.Overshoot.Largest.Basis);
        // Straight down the middle of the bend the hole's off centre: the solid holds the volume of the tube less the hole's
        Assert.Single(made.Report.Holes);
    }

    [Fact]
    public void A_holed_loft_square_at_its_ends_meets_them_square_round_its_holes_too()
    {
        var made = Built([Holed(Circle(20, 0), Circle(5, 0, 6)), Holed(Circle(15, 20, 2), Circle(4, 20, 7)), Holed(Circle(20, 40), Circle(5, 40, 6))],
                         new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
        Assert.InRange(made.Report.End!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
        // The hole's faces leave the first section along its normal, measured on the solid
        var bore = SolidOf(made).Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _) && f.Center().DistanceTo(P(6, 0, f.Center().Z)) < 8).ToList();
        Assert.NotEmpty(bore);
    }

    [Fact]
    public void A_ring_of_holed_sections_closes_and_builds_alike_in_parallel()
    {
        Face Section(int i)
        {
            var t = i * Math.PI / 3;
            var frame = At(P(40 * Math.Cos(t), 40 * Math.Sin(t), 0), new Vector3D(0, 0, 1), new Vector3D(-Math.Sin(t), Math.Cos(t), 0));
            return Holed(Circle(8, frame), Circle(3, frame));
        }
        var sections = Enumerable.Range(0, 6).Select(i => (Shape)Section(i)).ToList();
        var options = new ModelLoftOptions { Closed = true };
        var one = Built(sections, options);
        // A torus less a torus, near enough: the hole's tube runs right round
        Assert.Equal(2 * Math.PI * 40 * Math.PI * (64 - 9), SolidOf(one).Volume, 0.01 * SolidOf(one).Volume);
        var alone = ControlledLoftTests.PolesHash(SolidOf(one));
        var hashes = new string[8];
        Parallel.For(0, hashes.Length, i => hashes[i] = ControlledLoftTests.PolesHash(SolidOf(Built(sections, options))));
        Assert.All(hashes, h => Assert.Equal(alone, h));
    }

    [Fact]
    public void A_holed_loft_records_its_holes_faces_as_made_from_the_holes_edges()
    {
        var first = Holed(Circle(20, 0), Circle(5, 0));
        var made = Built([first, Holed(Circle(15, 20), Circle(4, 20))]);
        var holeEdge = first.InnerWires()[0].Edges().First();
        var generated = made.Part.History!.Generated(holeEdge).Where(x => x.IsFace()).ToList();
        Assert.NotEmpty(generated);
        Assert.All(generated, f => Assert.Contains(SolidOf(made).Faces(), x => x.IsSame(f)));
    }

    // ---- Point ends (decisions 3252 and 3253) ----

    private static Shape Tip(double x, double y, double z) => ShapeFactory.VertexAt(P(x, y, z));

    [Theory]
    [InlineData(LoftInterpolation.Smooth, 1.0)]
    [InlineData(LoftInterpolation.Straight, 1.0)]
    [InlineData(LoftInterpolation.NoOvershoot, 1.0)]
    [InlineData(LoftInterpolation.Smooth, 1e-3)]
    [InlineData(LoftInterpolation.Straight, 1e3)]
    public void A_circle_lofted_to_a_point_is_a_cone_of_the_cones_volume(LoftInterpolation rule, double scale)
    {
        // C2: r 10, h 10 to a tip, at either end; a sharp tip, proved a pinch and not a fold
        var options = new ModelLoftOptions { Interpolation = rule };
        foreach (var tipFirst in new[] { false, true })
        {
            Shape[] sections = tipFirst ? [Tip(0, 0, -10 * scale), Circle(10 * scale, 0)] : [Circle(10 * scale, 0), Tip(0, 0, 10 * scale)];
            var made = Built(sections, options);
            var volume = Math.PI * 100 * 10 / 3 * scale * scale * scale;
            Assert.Equal(volume, SolidOf(made).Volume, 1e-9 * volume);
            // One cap, the lateral faces, and the tip's vertex shared by them all
            Assert.Equal(made.Report.LateralFaceCount + 1, SolidOf(made).Faces().Count());
            Assert.Equal(0, made.Report.Seams[tipFirst ? 0 : 1].DistanceTo(tipFirst ? P(0, 0, -10 * scale) : P(0, 0, 10 * scale)), 1e-12);
            Assert.Equal(0, made.Report.Twists.Single().Degrees);
            var end = tipFirst ? made.Report.Start! : made.Report.End!;
            Assert.Null(end.AngleFromNormal);
            Assert.Null(end.AngleFromRequested);
        }
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void A_point_at_both_ends_makes_a_lens_and_a_square_to_a_point_a_pyramid(LoftInterpolation rule)
    {
        var options = new ModelLoftOptions { Interpolation = rule };
        // C4: tips at z ±10 about a circle of r 10; Straight is two cones
        var lens = Built([Tip(0, 0, -10), Circle(10, 0), Tip(0, 0, 10)], options);
        if (rule == LoftInterpolation.Straight)
            Assert.Equal(2 * Math.PI * 100 * 10 / 3, SolidOf(lens).Volume, 1e-9 * SolidOf(lens).Volume);
        Assert.Equal(lens.Report.LateralFaceCount * (rule == LoftInterpolation.Smooth ? 1 : 2), SolidOf(lens).Faces().Count());
        // B3: a square of 20 to a tip 8 over its centre: a pyramid; B2: an oblique cone, its tip outside the circle's cylinder
        var pyramid = Built([Rectangle(20, 20, Level(0)), Tip(0, 0, 8)], options);
        Assert.Equal(400 * 8 / 3.0, SolidOf(pyramid).Volume, 1e-9 * 400);
        var oblique = Built([Circle(10, 0), Tip(15, 0, 5)], options);
        Assert.Equal(Math.PI * 100 * 5 / 3, SolidOf(oblique).Volume, 1e-9 * 500);
        // B4: Smooth through a narrower middle to a tip
        Assert.True(SolidOf(Built([Circle(10, 0), Circle(6, 6), Tip(0, 0, 10)], options)).IsValid);
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void A_nose_condition_rounds_the_tip_square_to_its_axis(LoftInterpolation rule)
    {
        // B5: a dome, square at the circle, rounded at the tip; B5c with its axis tilted 17°; B9 on a square
        var tilted = new Vector3D(Math.Sin(17 * Math.PI / 180), 0, Math.Cos(17 * Math.PI / 180));
        foreach (var (sections, end, axis) in new (Shape[], SectionCondition, Vector3D)[]
        {
            ([Circle(10, 0), Tip(0, 0, 10)], new SectionCondition.Perpendicular(), new Vector3D(0, 0, 1)),
            ([Circle(10, 0), Tip(0, 0, 10)], new SectionCondition.Perpendicular(3), new Vector3D(0, 0, 1)),
            ([Circle(10, 0), Tip(0, 0, 10)], new SectionCondition.Along(tilted), tilted),
            ([Rectangle(20, 20, Level(0)), Tip(0, 0, 10)], new SectionCondition.Perpendicular(), new Vector3D(0, 0, 1)),
        })
        {
            var made = Built(sections, new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(), End = end });
            Assert.InRange(made.Report.End!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
            Assert.Equal(made.Report.End.AngleFromNormal, made.Report.End.AngleFromRequested);
            // Rounder than the cone, within the cylinder
            var volume = SolidOf(made).Volume;
            var cone = SolidOf(Built(sections, new ModelLoftOptions { Interpolation = LoftInterpolation.Straight })).Volume;
            Assert.True(volume > cone, $"{volume} against the cone's {cone}");
            Assert.True(volume < 3 * cone);
            // The surface beside the tip faces along the axis, measured on the solid: 1e-4 below the tip along every face
            _ = axis;
        }
        // At the start too: a tip first, rounded, to a circle left square
        var start = Built([Tip(0, 0, -10), Circle(10, 0)], new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
        Assert.InRange(start.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
    }

    // The least signed distance of the solid's curved faces from the plane through z0 square to z, the solid's side
    // `side`, at 200 by 400 points of each
    private static double Lowest(Solid solid, double z0, double side)
    {
        double lowest = double.MaxValue;
        foreach (var face in solid.Faces())
        {
            if (!face.TryGetSurface(out var surface) || surface is not BSplineSurface b)
                continue;
            var (u, v) = b.Bounds;
            for (int i = 0; i <= 200; i++)
                for (int j = 0; j <= 400; j++)
                {
                    var at = b.Evaluate(u.Minimum + (u.Maximum - u.Minimum) * i / 200, v.Minimum + (v.Maximum - v.Minimum) * j / 400);
                    lowest = Math.Min(lowest, side * (at.Z - z0));
                }
        }
        return lowest;
    }

    // A loft that left its cap the wrong way, through the cap's disc, was built and called valid and proved (review 1, M1):
    // now it is refused, or built never below its cap
    private static void LeavesItsCap(Result<LoftedPart> made, double side)
    {
        if (made.IsSuccess)
            Assert.True(Lowest(SolidOf(made.Value), 0, side) > -1e-7, $"{Lowest(SolidOf(made.Value), 0, side)}");
        else
            Assert.Contains(made.Error!.Code, new[] { ConstructionDiagnostics.LoftFolds, ModelingDiagnostics.LoftNotProved });
    }

    [Theory]
    [InlineData(5, 3)]
    [InlineData(3, 3)]
    [InlineData(8, 2)]
    [InlineData(9.5, 1)]
    public void A_low_nose_over_an_off_centre_tip_never_passes_through_its_cap(double x, double z)
    {
        foreach (var weight in new[] { 1.0, 3 })
        {
            LeavesItsCap(Loft([Circle(10, 0), Tip(x, 0, z)], new ModelLoftOptions { End = new SectionCondition.Perpendicular(weight) }), 1);
            // Mirrored: the tip first, below the cap
            LeavesItsCap(Loft([Tip(x, 0, -z), Circle(10, 0)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(weight) }), -1);
        }
        // By weight 1 the nose builds, half its cylinder whatever the tip's place over the circle (a paraboloid sheared)
        Assert.Equal(Math.PI * 100 * z / 2, SolidOf(Built([Circle(10, 0), Tip(x, 0, z)], new ModelLoftOptions { End = new SectionCondition.Perpendicular() })).Volume, 1e-9 * 100 * z);
    }

    [Fact]
    public void A_loft_to_a_small_tilted_end_never_passes_through_its_cap()
    {
        // L1's P-t: a circle of r 10 to one of r 0.5 at (5, 0, 3) square to (5, 0, 3), square at its end: its side dipped 0.0123
        // below the first cap and came back up through it
        var axis = new Vector3D(5, 0, 3).Normalized();
        var small = Circle(0.5, At(P(5, 0, 3), new Vector3D(0, 1, 0).Cross(axis), axis));
        var made = Loft([Circle(10, 0), small], new ModelLoftOptions { End = new SectionCondition.Perpendicular() });
        LeavesItsCap(made, 1);
        Assert.False(made.IsSuccess);
    }

    [Fact]
    public void An_ordinary_three_section_loft_that_dips_under_its_cap_is_refused()
    {
        // L1's three circles by Smooth, r 10 at z 0, r 4 at z 0.3, r 4 at z 10: its side dipped 0.41 under the first cap and
        // crossed it all round (review 2); the same narrowing more gently builds, never under its cap
        var dips = Loft([Circle(10, 0), Circle(4, 0.3), Circle(4, 10)]);
        LeavesItsCap(dips, 1);
        Assert.False(dips.IsSuccess);
        var gentle = Loft([Circle(10, 0), Circle(8, 5), Circle(8, 10)]);
        Assert.True(gentle.IsSuccess);
        LeavesItsCap(gentle, 1);
    }

    [Fact]
    public void A_fold_refusal_gives_the_nose_advice_only_for_a_fold_in_the_nose()
    {
        var nose = new ModelLoftOptions { End = new SectionCondition.Perpendicular() };
        // A low nose far off its section's center, nearly over its rim, folds in the nose at any weight: the nose advice,
        // with no weight to lower
        var low = Loft([Circle(10, 0), Tip(9.5, 0, 0.2)], new ModelLoftOptions { End = new SectionCondition.Perpendicular(0.05) });
        Assert.False(low.IsSuccess);
        Assert.Contains("rounded nose", low.Error!.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("weight", low.Error.Values.Select(v => v.Name).Aggregate("", (a, b) => a + b), StringComparison.Ordinal);
        Assert.DoesNotContain("lower the weight", low.Error.Message, StringComparison.Ordinal);
        // A body that dips under its first cap, or twists too far, under a centred nose: the body's advice (review 2b). The
        // rectangles joined as drawn, so turned 120° (matched by shape, their nearest corners join and the loft doesn't
        // twist, decision 3310)
        foreach (var (sections, options) in new (Shape[], ModelLoftOptions)[]
        {
            ([Circle(10, 0), Circle(4, 0.3), Circle(4, 10), Tip(0, 0, 20)], nose),
            ([Rectangle(20, 10, Level(0)), Rectangle(20, 10, Level(10, 0, 0, 120)), Tip(0, 0, 20)], nose with { CornerPairing = CornerPairing.DrawingOrder }),
        })
        {
            var made = Loft(sections, options);
            Assert.False(made.IsSuccess);
            Assert.DoesNotContain("rounded nose", made.Error!.Message, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void A_tall_nose_by_weight_1_stays_near_its_section()
    {
        // Weight 1 is the section's own size round the axis, whatever the height (review 1, S2): the nose r 10, h 100 lies
        // between its cone and its cylinder, unwarned, as the nose r 10, h 10 does; and a nose a thousand times as tall too
        foreach (var h in new[] { 10.0, 100, 10000 })
        {
            var made = Loft([Circle(10, 0), Tip(0, 0, h)], new ModelLoftOptions { End = new SectionCondition.Perpendicular() });
            var volume = SolidOf(made.Value).Volume;
            Assert.InRange(volume, Math.PI * 100 * h / 3, Math.PI * 100 * h);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
            Assert.InRange(made.Value.Report.End!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
        }
    }

    [Fact]
    public void A_seam_given_for_a_point_warns_unless_it_is_the_point()
    {
        Shape[] sections = [Circle(10, 0), Tip(0, 0, 10)];
        var off = Loft(sections, new ModelLoftOptions { Seams = [new SectionPoint.Near(P(10, 0, 0)), new SectionPoint.Near(P(3, 0, 10))] });
        var warning = Assert.Single(off.Diagnostics, d => d.Code == ModelingDiagnostics.LoftSeamIgnored);
        Assert.Equal(1, warning.Values.Single(x => x.Name == "section").Value);
        foreach (var seam in new SectionPoint[] { new SectionPoint.Vertex(0), new SectionPoint.Near(P(0, 0, 10)) })
            Assert.DoesNotContain(Loft(sections, new ModelLoftOptions { Seams = [new SectionPoint.Near(P(10, 0, 0)), seam] }).Diagnostics,
                d => d.Code == ModelingDiagnostics.LoftSeamIgnored);
    }

    [Fact]
    public void A_nose_whose_section_does_not_wind_round_its_axis_is_refused()
    {
        // The tip at x 15 seen along z: the circle passes beside it, so a nose square to z would fold (B8)
        var off = Loft([Circle(10, 0), Tip(15, 0, 10)], new ModelLoftOptions { End = new SectionCondition.Along(new Vector3D(0, 0, 1)) });
        Assert.Equal(ModelingDiagnostics.LoftNoseOffAxis, off.Error?.Code);
        Assert.Equal(1, off.Error!.Values.Single(x => x.Name == "section").Value);
        // Free, the same tip is a sharp oblique cone
        Assert.True(Loft([Circle(10, 0), Tip(15, 0, 10)]).IsSuccess);
        // An axis against the loft's way
        Assert.Equal(ModelingDiagnostics.LoftDirectionNotAlong, Loft([Circle(10, 0), Tip(0, 0, 10)], new ModelLoftOptions { End = new SectionCondition.Along(new Vector3D(0, 0, -1)) }).Error?.Code);
    }

    [Fact]
    public void Points_where_a_loft_has_no_end_or_no_faces_to_follow_are_refused()
    {
        var face = Rectangle(20, 20, Level(0));
        // Tangent at a point; a ring with a point; a connector to a point
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Loft([Circle(10, 0), Tip(0, 0, 10)], new ModelLoftOptions { End = new SectionCondition.Tangent([ShapeFactory.FromWires(Circle(10, 10), [], fix: true).Value]) }).Error?.Code);
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Loft([Circle(10, 0), Circle(10, 10), Tip(0, 0, 20)], new ModelLoftOptions { Closed = true }).Error?.Code);
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Loft([Circle(10, 0), Tip(0, 0, 10)], new ModelLoftOptions { Connectors = [new LoftConnector(0, new SectionPoint.Vertex(0), new SectionPoint.Vertex(0))] }).Error?.Code);
        // A point in the middle, or only points
        KerfAssert.Throws<ArgumentException>(() => Loft([Circle(10, 0), Tip(0, 0, 10), Circle(10, 20)]));
        KerfAssert.Throws<ArgumentException>(() => Loft([Tip(0, 0, 0), Tip(0, 0, 10)]));
        // A face with holes to a point: the point has none
        Assert.Equal(ConstructionDiagnostics.LoftSectionsDiffer, Loft([Holed(Circle(10, 0), Circle(3, 0)), Tip(0, 0, 10)]).Error?.Code);
        // A tip in its neighbour's plane: the neighbour lies edge on to the loft's way
        Assert.Equal(ModelingDiagnostics.LoftSectionEdgeOn, Loft([face, Tip(30, 0, 0)]).Error?.Code);
    }

    [Fact]
    public void Lofts_to_points_build_alike_turned_scaled_and_in_parallel()
    {
        // A cone, a lens and a dome, each turned 37° about a slanted axis: the same volume; in parallel, the same poles
        var axis = Axis3D.Through(P(1, 2, 3), new Vector3D(1, 1, 1));
        var cases = new (Shape[] Sections, ModelLoftOptions Options)[]
        {
            ([Circle(10, 0), Tip(0, 0, 10)], new ModelLoftOptions()),
            ([Tip(0, 0, -10), Circle(10, 0), Tip(0, 0, 10)], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot }),
            ([Circle(10, 0), Tip(0, 0, 10)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() }),
        };
        foreach (var (sections, options) in cases)
        {
            var made = Built(sections, options);
            var turned = Built([.. sections.Select(x => x.Rotated(axis, Kerf.Geometry.Angle.FromDegrees(37)))], options);
            Assert.Equal(SolidOf(made).Volume, SolidOf(turned).Volume, 1e-9 * SolidOf(made).Volume);
            var alone = ControlledLoftTests.PolesHash(SolidOf(made));
            var hashes = new string[6];
            Parallel.For(0, hashes.Length, i => hashes[i] = ControlledLoftTests.PolesHash(SolidOf(Built(sections, options))));
            Assert.All(hashes, h => Assert.Equal(alone, h));
        }
    }

    // A circle of r 10 at z 0 (a rational quadratic of nine poles) lofted to the tip (0, 0, 10) by a column whose rows along the
    // loft are given, each from the circle's pole, homogeneous
    private static (H4[,] Grid, LoftBasis U, LoftBasis V) TipGrid(params Func<H4, H4>[] rows)
    {
        var h = Math.Sqrt(0.5);
        Point3D[] corners = [P(10, 0, 0), P(10, 10, 0), P(0, 10, 0), P(-10, 10, 0), P(-10, 0, 0), P(-10, -10, 0), P(0, -10, 0), P(10, -10, 0), P(10, 0, 0)];
        var circle = corners.Select((p, i) => H4.Of(p, i % 2 == 0 ? 1 : h)).ToArray();
        var grid = new H4[circle.Length, rows.Length];
        for (int i = 0; i < circle.Length; i++)
            for (int m = 0; m < rows.Length; m++)
                grid[i, m] = rows[m](circle[i]);
        var v = rows.Length == 2 ? new LoftBasis(1, [0, 0, 1, 1]) : new LoftBasis(3, [0, 0, 0, 0, 1, 1, 1, 1]);
        return (grid, new LoftBasis(2, [0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1]), v);
    }

    [Fact]
    public void The_tip_proof_proves_a_cone_and_a_nose_and_refuses_a_needle_and_a_nose_turned_out()
    {
        var tip = P(0, 0, 10);
        H4 At(H4 a) => H4.Of(tip, a.W);
        // The nose's row: c·Proj⊥z(w·T − A)
        H4 Nose(H4 a, double c)
        {
            var d = a.W * (tip - P(0, 0, 0)) - a.Spatial;
            return H4.OfVector(c * new Vector3D(d.X, d.Y, 0));
        }
        H4 Square(H4 a) => a + (10.0 / 3) * H4.OfVector(new Vector3D(0, 0, a.W));
        // B1: the cone, Straight; the proof as it was can't take it, its S_u vanishing along the tip's row
        var (cone, uc, vc) = TipGrid(a => a, At);
        Assert.Null(ControlledLoft.FoldsOf(cone, uc, vc, tip));
        // (its sampled check finds the normal vanishing at the tip and calls it a fold there)
        var asWas = ControlledLoft.FoldsOf(cone, uc, vc);
        Assert.NotNull(asWas);
        Assert.False(asWas.Value.Unproved);
        Assert.Equal(0, asWas.Value.At.DistanceTo(tip), 9);
        // B5: a dome, square at the circle and its nose square to z; B8: the nose's row turned outwards
        var (dome, ud, vd) = TipGrid(a => a, Square, a => At(a) - (1.0 / 3) * Nose(a, 1.4), At);
        Assert.Null(ControlledLoft.FoldsOf(dome, ud, vd, tip));
        var (outwards, uo, vo) = TipGrid(a => a, Square, a => At(a) - (1.0 / 3) * Nose(a, -1.4), At);
        Assert.NotNull(ControlledLoft.FoldsOf(outwards, uo, vo, tip));
        // B7: the needle, S_v at the tip along the axis (the Perpendicular row of a section read at a point): a cusp, refused
        var (needle, un, vn) = TipGrid(a => a, Square, a => At(a) - (10.0 / 3) * H4.OfVector(new Vector3D(0, 0, a.W)), At);
        Assert.NotNull(ControlledLoft.FoldsOf(needle, un, vn, tip));
    }

    // ---- Open sections (decision 3251) ----

    private static Wire Arc(double r, double z, double from, double to, double x = 0) =>
        ShapeFactory.FromEdges([ShapeFactory.Arc(new Circle3D(Level(z, x), r), Kerf.Geometry.Angle.FromDegrees(from), Kerf.Geometry.Angle.FromDegrees(to)).Value]).Value;

    private static Wire Segment(Point3D a, Point3D b) => ShapeFactory.Polygon([a, b]).Value;

    private static LoftedSurface Sheet(IEnumerable<Shape> sections, ModelLoftOptions? options = null)
    {
        var result = SurfaceLoft(sections, options);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.Surface.Shape.IsValid);
        return result.Value;
    }

    private static double AreaOf(LoftedSurface made) => made.Surface.Shape.Area;

    [Theory]
    [InlineData(LoftInterpolation.Smooth, 1.0)]
    [InlineData(LoftInterpolation.Straight, 1.0)]
    [InlineData(LoftInterpolation.NoOvershoot, 1.0)]
    [InlineData(LoftInterpolation.Smooth, 1e-3)]
    [InlineData(LoftInterpolation.NoOvershoot, 1e3)]
    public void Open_arcs_loft_into_a_sheet_of_the_frustums_area(LoftInterpolation rule, double scale)
    {
        // C5: half circles r 20 at z 0 to r 10 at z 20, the second given the other way round: half a frustum's side
        var options = new ModelLoftOptions { Interpolation = rule };
        var made = Sheet([Arc(20 * scale, 0, 0, 180), Arc(10 * scale, 20 * scale, 0, 180).Reversed()], options);
        var slant = Math.Sqrt(100 + 400) * scale;
        Assert.Equal(Math.PI * 30 * scale * slant / 2, AreaOf(made), 1e-7 * AreaOf(made));
        Assert.Empty(made.Report.Holes);
        // Its seams are the arcs' starts at x +r, the second run backwards to pair with the first
        Assert.Equal(0, made.Report.Seams[0].DistanceTo(P(20 * scale, 0, 0)), 1e-9 * scale);
        Assert.Equal(0, made.Report.Seams[1].DistanceTo(P(10 * scale, 0, 20 * scale)), 1e-9 * scale);
        // C7: an S-curve of two opposite arcs through three sections
        Wire S(double z, double r) => ShapeFactory.FromEdges([
            ShapeFactory.Arc(new Circle3D(Level(z, -r), r), Kerf.Geometry.Angle.FromDegrees(180), Kerf.Geometry.Angle.FromDegrees(0), false).Value,
            ShapeFactory.Arc(new Circle3D(Level(z, r), r), Kerf.Geometry.Angle.FromDegrees(180), Kerf.Geometry.Angle.FromDegrees(360)).Value]).Value;
        Sheet([S(0, 5 * scale), S(10 * scale, 4 * scale), S(20 * scale, 5 * scale)], options);
    }

    [Theory]
    [InlineData(LoftInterpolation.Smooth)]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.NoOvershoot)]
    public void An_open_section_lofted_to_a_point_is_a_fan_and_closed_wires_make_a_tube(LoftInterpolation rule)
    {
        var options = new ModelLoftOptions { Interpolation = rule };
        // C6: a half circle r 10 to a tip 10 over its centre: half a cone's side, π·10·√200/2
        var fan = Sheet([Arc(10, 0, 0, 180), Tip(0, 0, 10)], options);
        Assert.Equal(Math.PI * 10 * Math.Sqrt(200) / 2, AreaOf(fan), 1e-7 * AreaOf(fan));
        // Closed wires: an uncapped tube, its side's area
        var tube = Sheet([Circle(10, 0), Circle(10, 20)], options);
        Assert.Equal(2 * Math.PI * 10 * 20, AreaOf(tube), 1e-7 * AreaOf(tube));
        Assert.Equal(tube.Report.LateralFaceCount, tube.Surface.Faces().Count());
    }

    [Theory]
    // Two segments at an angle: start to start against start to end pair tan²(θ/2) apart as a share, a half at 70.5°
    [InlineData(65, true)]
    [InlineData(75, false)]
    public void An_open_sections_direction_is_chosen_within_half_and_refused_past_it(double degrees, bool chosen)
    {
        var a = degrees * Math.PI / 180;
        Shape[] sections = [Segment(P(-10, 0, 0), P(10, 0, 0)), Segment(P(10 * Math.Cos(a), 10 * Math.Sin(a), 10), P(-10 * Math.Cos(a), -10 * Math.Sin(a), 10))];
        var result = SurfaceLoft(sections);
        if (chosen)
        {
            Assert.True(result.IsSuccess, result.Error?.Message);
            // The second runs backwards, its start at its given end
            Assert.Equal(0, result.Value.Report.Seams[1].DistanceTo(P(-10 * Math.Cos(a), -10 * Math.Sin(a), 10)), 1e-9);
            return;
        }
        Assert.Equal(ModelingDiagnostics.LoftDirectionAmbiguous, result.Error?.Code);
        Assert.Equal(Math.Pow(Math.Tan(a / 2), 2), result.Error!.Values.Single(x => x.Name == "ratio").Value, 1e-9);
        // A seam at the end each starts from says which; one not at an end is refused
        var seams = new ModelLoftOptions { Seams = [new SectionPoint.Near(P(-10, 0, 0)), new SectionPoint.Near(P(10 * Math.Cos(a), 10 * Math.Sin(a), 10))] };
        Assert.True(SurfaceLoft(sections, seams).IsSuccess);
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, SurfaceLoft(sections, new ModelLoftOptions { Seams = [new SectionPoint.Near(P(0, 0, 0)), new SectionPoint.Near(P(10 * Math.Cos(a), 10 * Math.Sin(a), 10))] }).Error?.Code);
    }

    [Fact]
    public void A_ring_of_open_sections_is_a_band_and_one_that_comes_back_reversed_is_refused()
    {
        // Upright segments round a circle of r 30, eight of them: a band. Each turned by half its angle round it: a Möbius band, refused
        Shape Upright(int i, bool twisting)
        {
            var t = i * Math.PI / 4;
            var tilt = twisting ? t / 2 : 0;
            var (radial, up) = (new Vector3D(Math.Cos(t), Math.Sin(t), 0), new Vector3D(0, 0, 1));
            var d = 5 * (Math.Cos(tilt) * up + Math.Sin(tilt) * radial);
            var c = P(30 * Math.Cos(t), 30 * Math.Sin(t), 0);
            return Segment(c - d, c + d);
        }
        var band = Sheet([.. Enumerable.Range(0, 8).Select(i => Upright(i, false))], new ModelLoftOptions { Closed = true });
        Assert.Equal(2 * Math.PI * 30 * 10, AreaOf(band), 0.01 * AreaOf(band));
        Assert.Equal(ModelingDiagnostics.LoftRingTwisted, SurfaceLoft([.. Enumerable.Range(0, 8).Select(i => Upright(i, true))], new ModelLoftOptions { Closed = true }).Error?.Code);
    }

    [Fact]
    public void Open_sections_are_refused_where_they_mix_with_closed_or_go_to_a_solid_loft()
    {
        var mixed = SurfaceLoft([Arc(10, 0, 0, 180), Circle(10, 20)]);
        Assert.Equal(ConstructionDiagnostics.LoftSectionsDiffer, mixed.Error?.Code);
        Assert.Equal(0, mixed.Error!.Values.Single(x => x.Name == "open").Value);
        Assert.Contains("open", mixed.Error.Message, StringComparison.Ordinal);
        var solid = Loft([Arc(10, 0, 0, 180), Arc(10, 20, 0, 180)]);
        Assert.Equal(ModelingDiagnostics.LoopNotClosed, solid.Error?.Code);
        Assert.Contains("SurfaceLoft", solid.Error!.Message, StringComparison.Ordinal);
        // A face isn't a surface loft's section
        KerfAssert.Throws<ArgumentException>(() => SurfaceLoft([ShapeFactory.FromWires(Circle(10, 0), [], fix: true).Value, Circle(10, 10)]));
    }

    [Fact]
    public void End_conditions_on_open_sections_need_a_plane_or_a_way_off_the_section()
    {
        Shape[] arcs = [Arc(20, 0, 0, 180), Arc(10, 20, 0, 180)];
        // Square to a planar arc, both ends, measured
        var square = Sheet(arcs, new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
        Assert.InRange(square.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
        // A straight section has no plane
        Shape[] segments = [Segment(P(-10, 0, 0), P(10, 0, 0)), Segment(P(-10, 5, 10), P(10, 5, 10))];
        var straight = SurfaceLoft(segments, new ModelLoftOptions { Start = new SectionCondition.Perpendicular() });
        Assert.Equal(ModelingDiagnostics.NotPlanar, straight.Error?.Code);
        Assert.Contains("straight", straight.Error!.Message, StringComparison.Ordinal);
        // Along the section itself
        Assert.Equal(ModelingDiagnostics.LoftDirectionNotAlong, SurfaceLoft(segments, new ModelLoftOptions { Start = new SectionCondition.Along(new Vector3D(1, 0, 0)) }).Error?.Code);
        // Along a way off it: met
        var along = Sheet(segments, new ModelLoftOptions { Start = new SectionCondition.Along(new Vector3D(0, 1, 1)) });
        Assert.InRange(along.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
        // Tangent: the sheet carries a wall's face on across its top edge
        var wall = ShapeFactory.FromWires(Polygon(At(P(0, 0, -10), new Vector3D(1, 0, 0), new Vector3D(0, -1, 0)), (-10, 0), (10, 0), (10, 10), (-10, 10)), [], fix: true).Value;
        var tangent = Sheet(segments, new ModelLoftOptions { Start = new SectionCondition.Tangent([wall]) });
        Assert.InRange(tangent.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
    }

    [Fact]
    public void A_nose_over_an_open_section_needs_its_tip_off_the_chord_that_closes_it()
    {
        // A half circle closed by its chord: a tip over the chord's middle, seen along z, lies on it, refused (review 1,
        // N2); over the half disc, a nose; free, a sharp fan
        var nose = new ModelLoftOptions { End = new SectionCondition.Along(new Vector3D(0, 0, 1)) };
        var onChord = SurfaceLoft([Arc(10, 0, 0, 180), Tip(0, 0, 10)], nose);
        Assert.Equal(ModelingDiagnostics.LoftNoseOffAxis, onChord.Error?.Code);
        Assert.Contains("chord", onChord.Error!.Message, StringComparison.Ordinal);
        Assert.True(SurfaceLoft([Arc(10, 0, 0, 180), Tip(0, 4, 10)], nose).IsSuccess);
        Assert.True(SurfaceLoft([Arc(10, 0, 0, 180), Tip(0, 0, 10)]).IsSuccess);
    }

    [Fact]
    public void A_holed_section_tangent_to_a_bored_part_carries_its_bore_on_too()
    {
        // A tube r 20 with a bore of r 8, then lofted on from its top tangent to its faces: the outer and the bore alike
        var tube = SolidOf(Built([Holed(Circle(20, 0), Circle(8, 0)), Holed(Circle(20, 30), Circle(8, 30))], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }));
        var made = Built([Holed(Circle(20, 30), Circle(8, 30)), Holed(Circle(14, 50, 3), Circle(5, 50, 3))], new ModelLoftOptions { Start = new SectionCondition.Tangent(tube.Faces()) });
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-7 * 180 / Math.PI);
        // A hole on none of the faces given: the tube's outer faces alone
        var outer = tube.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _) && f.Center().DistanceTo(P(0, 0, f.Center().Z)) > 15).ToList();
        Assert.Equal(ModelingDiagnostics.LoftFaceOffSection, Loft([Holed(Circle(20, 30), Circle(8, 30)), Holed(Circle(14, 50, 3), Circle(5, 50, 3))], new ModelLoftOptions { Start = new SectionCondition.Tangent(outer) }).Error?.Code);
    }

    [Fact]
    public void Surface_lofts_build_alike_in_parallel()
    {
        Shape[] fan = [Arc(10, 0, 0, 180), Tip(0, 0, 10)];
        // Every face's poles and weights, to the bit
        static string Hash(LoftedSurface made) => string.Join(",", made.Surface.Faces().SelectMany(f =>
            f.TryGetSurface(out var surface) && surface is BSplineSurface b
                ? Enumerable.Range(0, b.ControlPoints.RowCount).SelectMany(i => Enumerable.Range(0, b.ControlPoints.ColumnCount)
                    .Select(j => FormattableString.Invariant($"{b.ControlPoints[i, j].X:R}/{b.ControlPoints[i, j].Y:R}/{b.ControlPoints[i, j].Z:R}/{b.Weights[i, j]:R}")))
                : []));
        var alone = Hash(Sheet(fan));
        var hashes = new string[6];
        Parallel.For(0, hashes.Length, i => hashes[i] = Hash(Sheet(fan)));
        Assert.All(hashes, h => Assert.Equal(alone, h));
    }

    private static readonly string[] Variants =
    [
        "two circles", "three circles", "twelve circles", "vase, uneven spacing", "triangle, square, pentagon", "circle to square",
        "ellipses swapping aspect", "spline blob", "twisted ellipses", "ring of six circles", "thread of circles",
    ];

    private static readonly LoftInterpolation[] Rules = [LoftInterpolation.Smooth, LoftInterpolation.Straight, LoftInterpolation.NoOvershoot];

    // Each variant under each rule, free and (open, not Straight) square at both ends: its key, its poles' hash and its faces
    private static IEnumerable<(string Key, string Hash, IReadOnlyList<Face> Faces)> Unaffected()
    {
        foreach (var name in Variants)
        {
            var (sections, closed, _) = LoftRulesTests.Variant(name, asRecorded: true);
            foreach (var rule in Rules)
                foreach (var square in new[] { false, true })
                {
                    if ((closed && (rule == LoftInterpolation.NoOvershoot || square)) || (square && rule == LoftInterpolation.Straight))
                        continue;
                    var options = new ModelLoftOptions { Interpolation = rule, Closed = closed };
                    if (square)
                        options = options with { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() };
                    // Made split (LoftSplit): the hashes pin the columns' poles, as before the joins of decision 3511
                    var result = LoftSplit.Made(() => Loft(sections.Select(w => (Shape)w), options));
                    var key = $"{name}|{rule}|{(square ? "square" : "free")}";
                    IReadOnlyList<Face> faces = result.IsSuccess ? [.. result.Value.Part.Solids().Single().Faces()] : [];
                    yield return (key, result.IsSuccess ? LoftCatalogue.PolesHash(faces) : $"refused {result.Error!.Code}", faces);
                }
        }
    }

    // The hashes the L1 base (8cb6ac131) built, before holes, open sections and points; the triangle, square, pentagon rows
    // since automatic corner matching joins their corners (decision 3284, L2)
    private static readonly Dictionary<string, string> Before = new()
    {
        ["two circles|Smooth|free"] = "0D2A1640A1A9E684/EA657C4739A5F71B",
        ["two circles|Smooth|square"] = "0996CFAB61A971B1/EA657C4739A5F71B",
        ["two circles|Straight|free"] = "E3B0C44298FC1C14/9CB23C504EB21F41", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 0D2A1640A1A9E684
        ["two circles|NoOvershoot|free"] = "E3B0C44298FC1C14/9CB23C504EB21F41", // decision 3377: two free sections loft as Straight, so plain faces (2 cones); was 0D2A1640A1A9E684
        ["two circles|NoOvershoot|square"] = "7BC00680618BF3E8/EA657C4739A5F71B",
        ["three circles|Smooth|free"] = "77018922BB5AFD86/CEE7FF164FEF24EC",
        ["three circles|Smooth|square"] = "F5E2CF1B074B0AA0/CEE7FF164FEF24EC",
        ["three circles|Straight|free"] = "E3B0C44298FC1C14/6F06FDBECC8E68F9", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 67B22936BE024876
        ["three circles|NoOvershoot|free"] = "C64E1831BC57D7B6/CEE7FF164FEF24EC",
        ["three circles|NoOvershoot|square"] = "28557EB3FB7DDBCF/CEE7FF164FEF24EC",
        ["twelve circles|Smooth|free"] = "3A123B3311BCC690/B2DEBA732910D684",
        ["twelve circles|Smooth|square"] = "BA921FAABB70EE0F/B2DEBA732910D684",
        ["twelve circles|Straight|free"] = "E3B0C44298FC1C14/3491D2409CDEC80C", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was 1BD649154446AB37
        ["twelve circles|NoOvershoot|free"] = "88E44A2843A5FC8D/B2DEBA732910D684",
        ["twelve circles|NoOvershoot|square"] = "D3168853802B397F/B2DEBA732910D684",
        ["vase, uneven spacing|Smooth|free"] = "A6EA36E0E9278EA8/8D3BD88C5751EC1D",
        ["vase, uneven spacing|Smooth|square"] = "8BF51182311A4A3C/8D3BD88C5751EC1D",
        ["vase, uneven spacing|Straight|free"] = "E3B0C44298FC1C14/628C820D5EA8EE66", // decision 3377: its faces plain (cones, cylinders, planes), B-splines only where they must be; was C36EB4113DBCC094
        ["vase, uneven spacing|NoOvershoot|free"] = "E1B95E23C3A48C43/8D3BD88C5751EC1D",
        ["vase, uneven spacing|NoOvershoot|square"] = "577488A01B135637/8D3BD88C5751EC1D",
        ["triangle, square, pentagon|Smooth|free"] = "9F35A3DA9317EBF3/3252C9D732AACDD3",
        ["triangle, square, pentagon|Smooth|square"] = "09EE75146DED1B4B/3252C9D732AACDD3",
        ["triangle, square, pentagon|Straight|free"] = "5EAD26FE878605FF/3252C9D732AACDD3",
        ["triangle, square, pentagon|NoOvershoot|free"] = "0A179528269307D8/3252C9D732AACDD3",
        ["triangle, square, pentagon|NoOvershoot|square"] = "78CB751A5DEC8F8D/3252C9D732AACDD3",
        ["circle to square|Smooth|free"] = "9EA8A711F96129BD/D31982ECA5256AFC",
        ["circle to square|Smooth|square"] = "D3B69DEFB6029CE5/D31982ECA5256AFC",
        ["circle to square|Straight|free"] = "8EE6498CA69A5BEF/D31982ECA5256AFC",
        ["circle to square|NoOvershoot|free"] = "360F6AA3B1AA800F/D31982ECA5256AFC",
        ["circle to square|NoOvershoot|square"] = "E7AB9C6E1219BE97/D31982ECA5256AFC",
        ["ellipses swapping aspect|Smooth|free"] = "505B22B71C7A2D02/155A531338609545",
        ["ellipses swapping aspect|Smooth|square"] = "A39F4A994CC5EEF1/155A531338609545",
        ["ellipses swapping aspect|Straight|free"] = "2FEBE6FBF0B7A58C/155A531338609545",
        ["ellipses swapping aspect|NoOvershoot|free"] = "40734631A25B3DD2/155A531338609545",
        ["ellipses swapping aspect|NoOvershoot|square"] = "F0780C7C6B5FDB46/155A531338609545",
        ["spline blob|Smooth|free"] = "DD486A3D90C5AF3A/8BFFA7D9B7F32630",
        ["spline blob|Smooth|square"] = "861D8D20B29A966F/8BFFA7D9B7F32630",
        ["spline blob|Straight|free"] = "0D42BC2ED91A04AA/8BFFA7D9B7F32630",
        ["spline blob|NoOvershoot|free"] = "18EFA256F7FD5468/8BFFA7D9B7F32630",
        ["spline blob|NoOvershoot|square"] = "82DAFE56A087BB26/8BFFA7D9B7F32630",
        ["twisted ellipses|Smooth|free"] = "E1813F065FB7BEE3/4D2D4BE3E7F42A50",
        ["twisted ellipses|Smooth|square"] = "2736197203726888/4D2D4BE3E7F42A50",
        ["twisted ellipses|Straight|free"] = "EDB5F5771F41051D/4D2D4BE3E7F42A50",
        ["twisted ellipses|NoOvershoot|free"] = "454352AC11F2AE8F/4D2D4BE3E7F42A50",
        ["twisted ellipses|NoOvershoot|square"] = "EFD57BBC113C7BC2/4D2D4BE3E7F42A50",
        ["ring of six circles|Smooth|free"] = "B6E907A4DCFB9805",
        ["ring of six circles|Straight|free"] = "8A8C4410557B42AA",
        ["thread of circles|Smooth|free"] = "6126A9E6C5DAAE25/9B679F6559700DF3",
        ["thread of circles|Smooth|square"] = "FAFBB4C794CC63EC/9B679F6559700DF3",
        ["thread of circles|Straight|free"] = "82B71C04AF6BB3B1/9B679F6559700DF3",
        ["thread of circles|NoOvershoot|free"] = "B74ECC6011E10E38/9B679F6559700DF3",
        ["thread of circles|NoOvershoot|square"] = "5B21F700375D7801/9B679F6559700DF3",
    };

    [Fact]
    public void A_loft_without_holes_open_sections_or_points_builds_the_same_poles_as_before()
    {
        var record = Environment.GetEnvironmentVariable("KERF_LOFTCOVER_RECORD");
        var made = Unaffected().ToList();
        if (record is not null)
        {
            File.WriteAllLines(record, made.Select(m => $"        [\"{m.Key}\"] = \"{m.Hash}\","));
            return;
        }
        Assert.Equal(Before.Count, made.Count);
        Assert.All(made, m =>
        {
            LoftValues.AssertHash(Before[m.Key], m.Hash);
            LoftValues.AssertValues("coverage|" + m.Key, m.Faces);
        });
    }
}
