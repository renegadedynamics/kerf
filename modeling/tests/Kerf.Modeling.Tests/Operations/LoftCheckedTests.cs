// A loft's result is checked (kernel decisions on branch fix/silent-wrongs): a closed loft of squares folded back on itself
// and was returned as valid with a third of its volume, and a loft from a section that isn't planar was returned invalid,
// without a word. Each now fails with its code; ordinary lofts are built as before.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftCheckedTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // A plane square to the circle of radius 30 about Z, at the given angle round it
    private static Frame3D RingPlane(double degrees)
    {
        var t = degrees * Math.PI / 180;
        return Frame3D.At(P(30 * Math.Cos(t), 30 * Math.Sin(t), 0), new Vector3D(0, 0, 1), new Vector3D(-Math.Sin(t), Math.Cos(t), 0));
    }

    private static List<Shape> Ring(Func<Frame3D, Wire> section, params double[] angles) =>
        [.. angles.Select(a => (Shape)section(RingPlane(a))), section(RingPlane(angles[0]))];

    private static Wire Square(double side, double z) =>
        global::Kerf.Construction.ShapeFactory.Polygon([P(side / 2, side / 2, z), P(-side / 2, side / 2, z), P(-side / 2, -side / 2, z), P(side / 2, -side / 2, z)], closed: true).Value;

    // A square 20 wide with two opposite corners raised 1 mm, at the height given
    private static Wire Warped(double z) => global::Kerf.Construction.ShapeFactory.Polygon([P(10, 10, z), P(-10, 10, z + 1), P(-10, -10, z), P(10, -10, z + 1)], closed: true).Value;

    // A section as the loft operation takes it, a face: the plane's, or where the wire doesn't lie in one plane, its fill. The
    // operation lofts the face's outer wire and says when an end section doesn't lie in one plane (modeling.not-planar), as
    // Solid.MakeLoft (deleted, decision 52003) did
    private static Face Section(Wire wire) =>
        global::Kerf.Construction.ShapeFactory.FromWire(wire).TryGetValue(out var face)
            ? face
            : global::Kerf.Construction.Surfaces.Fill([.. wire.Edges().Select(e => new global::Kerf.Construction.FillConstraint(e, Continuity.C0))],
                                                      global::Kerf.Construction.FillOptions.Default with { CheckResult = false }).Value.Shape;

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_closed_loft_of_three_squares_that_folds_fails(bool ruled)
    {
        // It came back valid at 4,294.75 mm³ where its sections hold about 13,258: straight segments alone hold 12,627
        var sections = Ring(p => global::Kerf.Construction.ShapeFactory.Polygon([p.FromLocalCoordinates(new Point3D(9.0 / 2.0, 9.0 / 2.0, 0)), p.FromLocalCoordinates(new Point3D(9.0 / 2.0, 9.0 / -2.0, 0)), p.FromLocalCoordinates(new Point3D(9.0 / -2.0, 9.0 / -2.0, 0)), p.FromLocalCoordinates(new Point3D(9.0 / -2.0, 9.0 / 2.0, 0))], closed: true).Value, 0, 120, 240);
        var failure = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled });
        Assert.Equal("construction.loft-folds", failure.Error!.Code.Value);
        Assert.Contains("folds back on itself", failure.Error.Message);
        // The folded loft is carried, to look at
        Assert.True(failure.TryGetInvalid(out _));
    }

    [Fact]
    public void A_closed_loft_of_four_squares_that_folds_fails()
    {
        // 8,323 where straight segments hold 13,746
        Assert.Equal("construction.loft-folds", global::Kerf.Construction.Sweeps.Loft([.. Ring(p => global::Kerf.Construction.ShapeFactory.Polygon([p.FromLocalCoordinates(new Point3D(9.0 / 2.0, 9.0 / 2.0, 0)), p.FromLocalCoordinates(new Point3D(9.0 / 2.0, 9.0 / -2.0, 0)), p.FromLocalCoordinates(new Point3D(9.0 / -2.0, 9.0 / -2.0, 0)), p.FromLocalCoordinates(new Point3D(9.0 / -2.0, 9.0 / 2.0, 0))], closed: true).Value, 0, 90, 180, 270)]).Error!.Code.Value);
    }

    [Fact]
    public void The_operation_says_the_loft_folds()
    {
        // The first face again at the end closes the ring
        List<Shape> faces = [.. new[] { 0.0, 120, 240 }.Select(a => (Shape)global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.Polygon([RingPlane(a).FromLocalCoordinates(new Point3D(9 / 2.0, 9 / 2.0, 0)), RingPlane(a).FromLocalCoordinates(new Point3D(9 / 2.0, 9 / -2.0, 0)), RingPlane(a).FromLocalCoordinates(new Point3D(9 / -2.0, 9 / -2.0, 0)), RingPlane(a).FromLocalCoordinates(new Point3D(9 / -2.0, 9 / 2.0, 0))], closed: true).Value).Value)];
        var made = Loft([.. faces, faces[0]]);
        Assert.True(made.IsFailure);
        Assert.Equal("construction.loft-folds", made.Error!.Code.Value);
    }

    // Five regular hexagons of radius 5 round the ring, each in its plane square to the circle
    private static Wire Hexagon(Frame3D plane) =>
        global::Kerf.Construction.ShapeFactory.Polygon([.. Enumerable.Range(0, 6).Select(k => plane.FromLocalCoordinates(P(5 * Math.Cos(k * Math.PI / 3), 5 * Math.Sin(k * Math.PI / 3), 0)))], closed: true).Value;

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_closed_loft_of_five_hexagons_that_crosses_itself_fails(bool ruled)
    {
        // Smooth it was valid at a volume of -2,670, ruled at 1,853, where straight segments hold about 12,243: inside out where
        // it crosses itself, and crossing itself without folding (decision 2866). Ruled, it was still valid on Windows, where the
        // crossing test's samples met only at their edges: the sections are matched mirror-wise (decision 2989)
        var failure = global::Kerf.Construction.Sweeps.Loft([.. Ring(Hexagon, 0, 72, 144, 216, 288)], new global::Kerf.Construction.LoftOptions { Ruled = ruled });
        Assert.Equal("construction.loft-folds", failure.Error!.Code.Value);
    }

    // A regular polygon of radius 5 with the given sides, its first corner turned by the given degrees from the plane's X
    private static Wire RegularPolygon(Frame3D plane, int sides, double degrees) =>
        global::Kerf.Construction.ShapeFactory.Polygon([.. Enumerable.Range(0, sides).Select(k => plane.FromLocalCoordinates(
            P(5 * Math.Cos(degrees * Math.PI / 180 + 2 * k * Math.PI / sides), 5 * Math.Sin(degrees * Math.PI / 180 + 2 * k * Math.PI / sides), 0)))], closed: true).Value;

    [Theory]
    [InlineData(6, 5, true, 0)]
    [InlineData(6, 5, false, 0)]
    [InlineData(6, 4, true, 0)]
    [InlineData(4, 5, true, 0)]
    [InlineData(4, 5, true, 15)]
    [InlineData(4, 3, false, 0)]
    [InlineData(3, 3, false, 15)]
    public void A_ring_whose_sections_are_matched_mirror_wise_fails_wherever_it_is_built(int sides, int count, bool ruled, double turned)
    {
        // The loft matches each section to the next one turned over (BRepFill_CompatibleWires' choice), so between them the
        // surface turns inside out and crosses itself: the hexagons ruled were valid at 1,853 on Windows, where the crossing
        // check's samples happened to touch only at their edges (decision 2989). The ring closes on its first wire itself.
        // Which check names the fold first may differ by platform (the sampled ones run first); the code may not
        List<Shape> sections = [.. Enumerable.Range(0, count).Select(k => (Shape)RegularPolygon(RingPlane(360.0 * k / count), sides, turned))];
        sections.Add(sections[0]);
        var failure = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled });
        Assert.Equal("construction.loft-folds", failure.Error!.Code.Value);
    }

    [Theory]
    [InlineData(4, true, false)]
    [InlineData(4, false, false)]
    [InlineData(3, true, false)]
    [InlineData(6, false, false)]
    [InlineData(4, true, true)]
    [InlineData(6, false, true)]
    public void Sections_in_one_plane_enclose_no_volume_whichever_way_they_are_matched(int sides, bool ruled, bool closed)
    {
        // Two sections half a ring apart lie in one plane (or a closed ring of two): the loft encloses nothing, and says so,
        // as before decision 2989's check of the sections' matching, which runs after the loft's other checks so that their
        // reason stands (review 1 of fix/windows-drift, S1)
        List<Shape> sections = [RegularPolygon(RingPlane(0), sides, 0), RegularPolygon(RingPlane(180), sides, 0)];
        if (closed)
        {
            sections.Add(sections[0]);
        }
        var failure = global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = ruled });
        Assert.Equal("construction.no-volume", failure.Error!.Code.Value);
        Assert.DoesNotContain("mirror-wise", failure.Error.Message);
    }

    [Theory]
    [InlineData(4, 4)]
    [InlineData(4, 8)]
    [InlineData(6, 6)]
    [InlineData(8, 8)]
    [InlineData(3, 6)]
    public void A_ring_whose_sections_are_matched_alike_is_built(int sides, int count)
    {
        List<Shape> sections = [.. Enumerable.Range(0, count).Select(k => (Shape)RegularPolygon(RingPlane(360.0 * k / count), sides, 0))];
        sections.Add(sections[0]);
        Assert.True(((Solid)global::Kerf.Construction.Sweeps.Loft([.. sections], new global::Kerf.Construction.LoftOptions { Ruled = true }).Value.Shape).IsValid);
    }

    [Fact]
    public void A_loft_that_folds_between_two_close_sections_fails()
    {
        // Circles of radius 5 at heights 0 and 20, then moved 12 across at 20.5 and 40: a fold within half a millimetre, finer
        // than an even grid's cells, which sampling each knot span finds
        static Wire At(double x, double z) => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.At(P(x, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 5)).Value]).Value;
        Assert.Equal("construction.loft-folds", global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[At(0, 0), At(0, 20), At(12, 20.5), At(12, 40)]).Select(shape => ((IShape)shape).AsShape())]).Error!.Code.Value);
    }

    [Theory]
    [InlineData(1e-7)]
    [InlineData(5e-7)]
    public void A_section_warped_by_less_than_its_tolerance_fails_as_not_planar(double lift)
    {
        // Planar to its edges' tolerance, so the cap was made, and invalid: it's the warp that did it
        var warped = global::Kerf.Construction.ShapeFactory.Polygon([P(10, 10, 0), P(-10, 10, lift), P(-10, -10, 0), P(10, -10, lift)], closed: true).Value;
        Assert.Equal("modeling.not-planar", Loft([Section(warped), Section(Square(16, 20))]).Error!.Code.Value);
    }

    [Theory]
    [InlineData(1.5e-6)]
    [InlineData(2e-6)]
    public void A_section_warped_within_the_lofts_cap_tolerance_isnt_refused_before_lofting(double lift)
    {
        // The loft caps an end that a plane holds within its pres3d, 1e-6, so the check before lofting allows that much
        // (decision 52009); what the loft makes of it is the loft's to say (the test above). Corners lifted alternately by
        // 1.5e-6 and 2e-6 lie 7.5e-7 and 1e-6 off the plane between: within 1e-6, and refused when the check allowed only
        // the edges' own tolerance (1e-7: the plane search found none from a lift of 1.5e-6, 1e-6 holds up to 2e-6, 3e-6 not)
        var warped = global::Kerf.Construction.ShapeFactory.Polygon([P(10, 10, 0), P(-10, 10, lift), P(-10, -10, 0), P(10, -10, lift)], closed: true).Value;
        var lofted = Loft([Section(warped), Section(Square(16, 20))]);
        Assert.DoesNotContain("can't be capped. ", lofted.Error?.Message ?? "", StringComparison.Ordinal);
    }

    [Fact]
    public void A_ruled_loft_of_four_or_more_circles_or_ellipses_is_built()
    {
        // Kernel decision 44002: these failed engine.no-such-object (the history's walk along the seams). Four circles of
        // radius 5 round the ring of 30: each piece a slanted cylinder over the chord of 30 * sqrt(2), its sections at 45
        // degrees to it, so pi * 25 * 30 * sqrt(2) * cos 45 = 750 pi a piece
        var ring = (Solid)global::Kerf.Construction.Sweeps.Loft([.. Ring(p => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(p, 5)).Value]).Value, 0, 90, 180, 270)], new global::Kerf.Construction.LoftOptions { Ruled = true }).Value.Shape;
        Assert.True(ring.IsValid);
        Assert.Equal(3000 * Math.PI, ring.Volume, 1e-6);
        List<Shape> arc = [.. new[] { 0.0, 60, 120, 180 }.Select(a => (Shape)global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(RingPlane(a), 5, 3))).Value]).Value)];
        var open = (Solid)global::Kerf.Construction.Sweeps.Loft([.. arc], new global::Kerf.Construction.LoftOptions { Ruled = true }).Value.Shape;
        Assert.True(open.IsValid);
        Assert.Equal(3672.944, open.Volume, 0.001); // the divergence theorem over its faces, integrated apart from Kerf
    }

    [Fact]
    public void A_closed_loft_of_circles_is_built()
    {
        // Three circles of radius 5 round the ring: between the 12,243 of straight segments and the 14,804 of a torus
        var loft = (Solid)global::Kerf.Construction.Sweeps.Loft([.. Ring(p => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(p, 5)).Value]).Value, 0, 120, 240)]).Value.Shape;
        Assert.True(loft.IsValid);
        Assert.Equal(12396.19, loft.Volume, 0.01);
    }

    [Fact]
    public void A_solid_loft_whose_first_section_isnt_planar_is_refused()
    {
        // A solid's ends are capped by planar faces (the owner's ruling, decision 52009): the warped section, given as its fill
        // face, is refused before lofting, named as the first
        var refused = Loft([Section(Warped(0)), Section(Square(16, 20))]);
        Assert.Equal("modeling.not-planar", refused.Error!.Code.Value);
        Assert.Contains("first section", refused.Error.Message, StringComparison.Ordinal);
        Assert.Single(refused.Error.Shapes);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_solid_loft_whose_last_section_isnt_planar_is_refused(bool ruled)
    {
        var refused = Loft([Section(Square(16, 0)), Section(Warped(20))], ruled);
        Assert.Equal("modeling.not-planar", refused.Error!.Code.Value);
        Assert.Contains("last section", refused.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_shell_from_a_section_that_isnt_planar_is_built()
    {
        // A shell has no caps to make
        var shell = (Shell)global::Kerf.Construction.Sweeps.Loft([Warped(0), Square(16, 20)], new global::Kerf.Construction.LoftOptions { MakeSolid = false }).Value.Shape;
        Assert.True(shell.IsValid);
    }

    [Fact]
    public void A_section_that_isnt_planar_between_two_that_are_is_lofted()
    {
        var loft = (Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[Square(16, 0), Warped(10), Square(16, 20)]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape;
        Assert.True(loft.IsValid);
        Assert.Equal(7000.13, loft.Volume, 0.01);
    }

    [Fact]
    public void A_ruled_loft_to_a_vertex_is_built()
    {
        // The cone's apex, where the derivatives vanish, isn't a fold
        var loft = (Solid)global::Kerf.Construction.Sweeps.Loft([global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(10), 6)).Value]).Value, global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(0, 0, 20))], new global::Kerf.Construction.LoftOptions { Ruled = true }).Value.Shape;
        Assert.True(loft.IsValid);
        Assert.Equal(2429.50, loft.Volume, 0.01);
    }

    [Theory]
    [InlineData("duct", 5721.74)]
    [InlineData("twisted rectangles", 6500.00)]
    [InlineData("three circles", 1457.70)]
    [InlineData("handle", 6436.37)]
    public void Ordinary_lofts_are_built_as_before(string name, double volume)
    {
        static Frame3D Arch(double degrees)
        {
            var t = degrees * Math.PI / 180;
            return Frame3D.At(P(40 * Math.Cos(t), 0, 40 * Math.Sin(t)), new Vector3D(0, 1, 0), new Vector3D(Math.Sin(t), 0, -Math.Cos(t)));
        }
        List<Shape> sections = name switch
        {
            "duct" => [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value, global::Kerf.Construction.ShapeFactory.Polygon([P(8, 8, 20), P(-8, 8, 20), P(-8, -8, 20), P(8, -8, 20)], closed: true).Value],
            "twisted rectangles" => [global::Kerf.Construction.ShapeFactory.Polygon([P(10, 5, 0), P(-10, 5, 0), P(-10, -5, 0), P(10, -5, 0)], closed: true).Value,
                                     global::Kerf.Construction.ShapeFactory.Polygon([P(-5, 10, 30), P(-5, -10, 30), P(5, -10, 30), P(5, 10, 30)], closed: true).Value],
            "three circles" => [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(10), 1)).Value]).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(20), 10)).Value]).Value],
            _ => [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Arch(180), 5)).Value]).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Arch(120), 4.5, 3))).Value]).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Arch(60), 4.5, 3))).Value]).Value, global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Arch(0), 5)).Value]).Value],
        };
        var loft = (Solid)global::Kerf.Construction.Sweeps.Loft([.. sections]).Value.Shape;
        Assert.True(loft.IsValid);
        Assert.Equal(volume, loft.Volume, 0.01);
    }

    // OCCT #1783 (kernel decision 2951): a loft whose last section is its first, the same object, through sections of
    // different edge counts (a slot of four edges, a circle of one) overflowed the stack and killed the process. It builds:
    // valid, closed on itself, its volume measured two ways
    [Fact]
    public void A_ring_loft_of_slots_and_a_circle_ending_on_its_first_section_builds()
    {
        Placement At(double x, double y, double z) => Placement.At(new Point3D(x, y, z));
        Sketch slot = new SlotCenterToCenter(10, 10);
        Sketch circle = new Circle(3);
        var sections = new List<IShape> { slot, At(50, 0, 15) * Placement.At(new Point3D(0, 0, 0), Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * circle, At(90, 0, 0) * slot, slot };

        var made = Loft(sections);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Part part = made.Value;
        Assert.True(part.IsValid);
        Assert.True(part.Volume > 0);
        Kerf.Topology.Shape shape = part.Shape;
        double meshed = Kerf.Meshing.Mesher.Mesh(shape, new Kerf.Meshing.MeshOptions { LinearDeflection = 0.02, AngularDeflection = Angle.FromRadians(0.1) }).Value
                                           .ToTriangleMesh()!.Measure(Kerf.Measurement.Dimension.Volume).Value.Mass;
        Assert.Equal(part.Volume, meshed, part.Volume * 3e-3);
    }
    // The face in a closed loop at height z, a clamped cubic B-spline with six interior knots, shifted by shift
    private static Sketch KnotLoop(double z, double shift)
    {
        double[] knots = [0, 0, 0, 0, .. Enumerable.Range(1, 6).Select(k => (k + shift) / 7.5), 1, 1, 1, 1];
        int count = knots.Length - 4;
        var poles = Enumerable.Range(0, count).Select(i =>
        {
            double a = 2 * Math.PI * i / (count - 1);
            double r = (10 + Math.Sin(z / 3)) * (1 + 0.15 * Math.Cos(2 * a));
            return P(r * Math.Cos(a), r * Math.Sin(a), z);
        }).ToList();
        poles[^1] = poles[0];
        return FillOutline([new BSpline(poles, knots, 3).Edge]).Value;
    }

    // Kernel decision 7901: sections whose knots differ loft into a surface with all of them, which Loft says, on its result
    [Fact]
    public void Loft_says_when_its_sections_knots_were_merged()
    {
        var merged = Loft(Enumerable.Range(0, 14).Select(s => KnotLoop(3 * s, 0.07 * (s + 1))));
        Assert.True(merged.IsSuccess, merged.Error?.Message);
        var warning = Assert.Single(merged.Diagnostics, d => d.Code.Value == "construction.loft-knots-merged");
        Assert.False(warning.IsError);

        var shared = Loft(Enumerable.Range(0, 14).Select(s => KnotLoop(3 * s, 0.07)));
        Assert.True(shared.IsSuccess, shared.Error?.Message);
        Assert.DoesNotContain(shared.Diagnostics, d => d.Code.Value == "construction.loft-knots-merged");
    }
}
