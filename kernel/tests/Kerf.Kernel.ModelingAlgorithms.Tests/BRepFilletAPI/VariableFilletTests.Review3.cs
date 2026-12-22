// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

// What the lane's third review found (22 Dec), and what the round's own attack on its fixes did
public partial class VariableFilletTests
{
    private static Shape Rod(Point3D at, Vector3D way, double radius, double height)
    {
        var direction = new Direction3D(way);
        return Solid.Cylinder(radius, height, new Frame3D(at, direction, Math.Abs(direction.X) < 0.5 ? Direction3D.UnitX : Direction3D.UnitY)).Value.Shape;
    }

    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape With(Shape part, string feature) => feature switch
    {
        // On the face that ends the edge at x = 40, or x = 0: inside what the round cuts out of that face, across the cut, clear of it
        "boss on the end face, in the cut" => part.Fuse(Rod(new(39, 0.6, 19.4), new(1, 0, 0), 0.3, 3)).Value.Shape,
        "boss on the end face, across the cut" => part.Fuse(Rod(new(39, 2, 18), new(1, 0, 0), 0.4, 3)).Value.Shape,
        "boss on the end face, clear" => part.Fuse(Rod(new(39, 10, 10), new(1, 0, 0), 0.4, 3)).Value.Shape,
        "block on the other end face, in the cut" => part.Fuse(Block(-2, 0.4, 19.2, 1, 0.8, 19.6)).Value.Shape,
        "lug on the end face" => part.Fuse(Block(39, 1, 18, 43, 2, 19)).Value.Shape,
        "cone on the end face" => part.Fuse(Solid.Cone(0.3, 0.1, 2, new Frame3D(new Point3D(40, 0.6, 19.4), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape).Value.Shape,
        "dimple in the end face, in the cut" => part.Cut(Rod(new(39.5, 1, 19), new(1, 0, 0), 0.3, 3)).Value.Shape,
        "hole from the end face, in the cut" => part.Cut(Rod(new(20, 1, 19), new(1, 0, 0), 0.3, 23)).Value.Shape,
        "dimple in the end face, clear" => part.Cut(Rod(new(39, 10, 10), new(1, 0, 0), 0.4, 3)).Value.Shape,
        "void in what is taken" => part.Cut(Solid.Sphere(0.3, new Frame3D(new Point3D(20, 0.6, 19.4), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape,
        "void deep in the part" => part.Cut(Solid.Sphere(1, new Frame3D(new Point3D(20, 15, 10), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape,
        "boss on the back, far away" => part.Fuse(Rod(new(20, 29, 10), new(0, 1, 0), 0.5, 3)).Value.Shape,
        "step at the end with a boss on it" => part.Fuse(Block(39, 0, 0, 50, 30, 12)).Value.Shape.Fuse(Cylinder(0.4, 8.5, 42, 1, 11)).Value.Shape,
        _ => throw new ArgumentException(feature),
    };

    private static EdgeFillet Asked(Shape part, string how)
    {
        Edge edge = EdgeAt(part, new Point3D(15, 0, 20), new Vector3D(1, 0, 0));
        return how switch
        {
            "two radii" => new EdgeFillet(edge, 3, 6),
            "linear" => EdgeFillet.Along(edge, RadiusLaw.Linear(3, 6)),
            "nearly constant" => EdgeFillet.Along(edge, RadiusLaw.Linear(4, 4.001)),
            "smooth" => EdgeFillet.Along(edge, RadiusLaw.Smooth(3, 6)),
            _ => new EdgeFillet(edge, 4),
        };
    }

    // The blocker (H1): a boss or a lug on the face that ENDS the chain, in what the round cuts out of that face or across the cut,
    // was deleted without a word, the result the round of the plain box, valid, its figure 2.9e-13. Round 2's rule looked only at
    // the faces beside the edges. A round takes away only what lies in its own region (decision 81116): refused, by name
    [Theory]
    [InlineData("boss on the end face, in the cut", "two radii")]
    [InlineData("boss on the end face, in the cut", "linear")]
    [InlineData("boss on the end face, in the cut", "nearly constant")]
    [InlineData("boss on the end face, in the cut", "smooth")]
    [InlineData("boss on the end face, in the cut", "constant")]
    [InlineData("boss on the end face, across the cut", "two radii")]
    [InlineData("boss on the end face, across the cut", "linear")]
    [InlineData("block on the other end face, in the cut", "two radii")]
    [InlineData("block on the other end face, in the cut", "linear")]
    [InlineData("block on the other end face, in the cut", "nearly constant")]
    [InlineData("lug on the end face", "two radii")]
    [InlineData("lug on the end face", "linear")]
    [InlineData("cone on the end face", "two radii")]
    [InlineData("cone on the end face", "nearly constant")]
    public void What_stands_on_the_face_at_a_chains_end_is_never_taken_away(string feature, string how)
    {
        Shape part = With(Box(40, 30, 20), feature);
        Result<ShapeWithHistory<Shape>> made = part.Fillet([Asked(part, how)]);
        output.WriteLine(made.IsSuccess ? $"built, volume {Volume(made.Value.Shape):R}" : $"{made.Error!.Code}: {made.Error.Message}");
        Assert.True(made.IsFailure, "built");
        Assert.Equal(FilletDiagnostics.OffRound, made.Error!.Code);
        if (how != "constant")
        {
            // Said as what it is, and not as a hole or a pocket
            Assert.Contains("stands", made.Error.Message);
            Assert.DoesNotContain("pocket", made.Error.Message);
        }
    }

    // The other side of the rule: what the base built right is built still, to the same volume. A feature clear of the round is left
    // as it is; a dimple, a hole's mouth or a void that lies wholly in what the round takes goes with it; nothing far away matters
    [Theory]
    [InlineData("boss on the end face, clear", "two radii", false)]
    [InlineData("boss on the end face, clear", "linear", false)]
    [InlineData("boss on the end face, clear", "constant", false)]
    [InlineData("boss on the end face, across the cut", "constant", false)]
    [InlineData("dimple in the end face, in the cut", "two radii", true)]
    [InlineData("dimple in the end face, in the cut", "linear", true)]
    [InlineData("hole from the end face, in the cut", "two radii", false)]
    [InlineData("hole from the end face, in the cut", "smooth", false)]
    [InlineData("dimple in the end face, clear", "two radii", false)]
    [InlineData("dimple in the end face, clear", "constant", false)]
    [InlineData("void deep in the part", "linear", false)]
    [InlineData("void in what is taken", "constant", true)]
    [InlineData("boss on the back, far away", "two radii", false)]
    [InlineData("boss on the back, far away", "linear", false)]
    [InlineData("step at the end with a boss on it", "two radii", false)]
    [InlineData("step at the end with a boss on it", "constant", false)]
    public void What_the_round_may_take_and_what_stands_clear_are_built_as_before(string feature, string how, bool gone)
    {
        Shape box = Box(40, 30, 20), part = With(box, feature);
        Shape round = Built(box, Asked(box, how)).Shape;
        // The right answer is the plain round with the feature made on it the same way
        double want = gone ? Volume(round) : Volume(With(round, feature));
        Shape made = Built(part, Asked(part, how)).Shape;
        output.WriteLine($"{feature}, {how}: volume {Volume(made):R}, the plain round with the feature {want:R}");
        Assert.True(made.Validate().IsValid);
        Assert.Equal(want, Volume(made), 2e-6);
    }

    private static Shape RoundedBend(out Func<Shape, Edge> pick)
    {
        Shape box = Box(20, 15, 10);
        pick = static s => EdgeAt(s, new Point3D(7.5, 15, 10), new Vector3D(1, 0, 0));
        return box.Fillet([EdgeAt(box, new Point3D(20, 15, 5), new Vector3D(0, 0, 1))], 5).Value.Shape;
    }

    private static Shape OnTheBend(Shape part, string feature)
    {
        double c = Math.Sqrt(0.5);
        return feature switch
        {
            "boss on the end face x=0" => part.Fuse(Rod(new(1, 14.4, 9.4), new(-1, 0, 0), 0.2, 3)).Value.Shape,
            "boss on the end face y=0" => part.Fuse(Rod(new(19.4, 1, 9.4), new(0, -1, 0), 0.2, 3)).Value.Shape,
            "boss on the top of the far leg" => part.Fuse(Cylinder(0.3, 2, 19.2, 5, 9)).Value.Shape,
            "boss on the wall of the far leg" => part.Fuse(Rod(new(19, 5, 9.2), new(1, 0, 0), 0.3, 2)).Value.Shape,
            "boss on the round wall under the bend" => part.Fuse(Rod(new(15 + 4 * c, 10 + 4 * c, 9.2), new(c, c, 0), 0.3, 2)).Value.Shape,
            "boss on the top inside the bend" => part.Fuse(Cylinder(0.2, 2, 15 + 4.3 * c, 10 + 4.3 * c, 9)).Value.Shape,
            "boss on the end face, clear" => part.Fuse(Rod(new(1, 7, 4), new(-1, 0, 0), 0.3, 3)).Value.Shape,
            "boss on the top, clear" => part.Fuse(Cylinder(0.5, 2, 8, 8, 9)).Value.Shape,
            "dimple in the top of the far leg" => part.Cut(Cylinder(0.15, 2, 19.5, 5, 9.75)).Value.Shape,
            "dimple in the end face y=0" => part.Cut(Rod(new(19.6, -1, 9.6), new(0, 1, 0), 0.12, 1.3)).Value.Shape,
            "dimple in the top inside the bend" => part.Cut(Cylinder(0.1, 2, 15 + 4.6 * c, 10 + 4.6 * c, 9.8)).Value.Shape,
            _ => throw new ArgumentException(feature),
        };
    }

    // A chain of tangent edges round a bend, picked by its first edge: the faces of its other edges and the faces that end it are
    // the round's bounds as much as the picked edge's. A CONSTANT radius lost the same boss on the chain's end face (on the base and
    // on 0.13 too: decision 81107 said a constant refused such parts, which was true of one straight edge only), and two radii and
    // a law lost a boss anywhere along the far leg
    [Theory]
    [InlineData("boss on the end face x=0", 3.0, 3.0)]
    [InlineData("boss on the end face x=0", 3.0, 4.0)]
    [InlineData("boss on the end face y=0", 3.0, 3.0)]
    [InlineData("boss on the end face y=0", 3.0, 4.0)]
    [InlineData("boss on the top of the far leg", 3.0, 3.0)]
    [InlineData("boss on the top of the far leg", 3.0, 2.0)]
    [InlineData("boss on the wall of the far leg", 3.0, 3.0)]
    [InlineData("boss on the wall of the far leg", 3.0, 4.0)]
    [InlineData("boss on the round wall under the bend", 3.0, 3.0)]
    [InlineData("boss on the round wall under the bend", 3.0, 2.0)]
    [InlineData("boss on the top inside the bend", 3.0, 3.0)]
    [InlineData("boss on the top inside the bend", 3.0, 4.0)]
    public void Along_a_chain_round_a_bend_nothing_that_stands_in_the_rounds_way_is_taken(string feature, double from, double to)
    {
        Shape part = OnTheBend(RoundedBend(out Func<Shape, Edge> pick), feature);
        Result<ShapeWithHistory<Shape>> made = part.Fillet([from == to ? new EdgeFillet(pick(part), from) : new EdgeFillet(pick(part), from, to)]);
        output.WriteLine(made.IsSuccess ? $"built, volume {Volume(made.Value.Shape):R}" : $"{made.Error!.Code}: {made.Error.Message}");
        Assert.True(made.IsFailure, "built");
        Assert.Contains(made.Error!.Code, new[] { FilletDiagnostics.OffRound, FilletDiagnostics.TooLarge });
    }

    [Theory]
    [InlineData("boss on the end face, clear", 3.0, 3.0, false)]
    [InlineData("boss on the end face, clear", 3.0, 4.0, false)]
    [InlineData("boss on the top, clear", 3.0, 3.0, false)]
    [InlineData("boss on the top, clear", 3.0, 2.0, false)]
    [InlineData("dimple in the top of the far leg", 3.0, 3.0, true)]
    [InlineData("dimple in the top of the far leg", 3.0, 4.0, true)]
    [InlineData("dimple in the end face y=0", 3.0, 3.0, true)]
    [InlineData("dimple in the top inside the bend", 3.0, 3.0, true)]
    [InlineData("dimple in the top inside the bend", 3.0, 4.0, true)]
    public void Along_a_chain_round_a_bend_what_the_round_may_take_is_built_as_before(string feature, double from, double to, bool gone)
    {
        Shape plain = RoundedBend(out Func<Shape, Edge> pick), part = OnTheBend(plain, feature);
        EdgeFillet Spec(Shape s) => from == to ? new EdgeFillet(pick(s), from) : new EdgeFillet(pick(s), from, to);
        Shape round = Built(plain, Spec(plain)).Shape;
        double want = gone ? Volume(round) : Volume(OnTheBend(round, feature));
        Shape made = Built(part, Spec(part)).Shape;
        output.WriteLine($"{feature}, {from} to {to}: volume {Volume(made):R}, the plain round with the feature {want:R}");
        Assert.True(made.Validate().IsValid);
        Assert.Equal(want, Volume(made), 2e-6);
    }

    // Round an inner corner: an L whose inner upright is rounded, the chain along its top going round that corner. A boss in the
    // corner, on the round wall under the chain, or on a face that ends the chain was lost by a constant and by two radii alike
    [Theory]
    [InlineData("top in the corner", false)]
    [InlineData("top in the corner", true)]
    [InlineData("round wall", false)]
    [InlineData("round wall", true)]
    [InlineData("end face", false)]
    [InlineData("end face", true)]
    [InlineData("wall", false)]
    [InlineData("wall", true)]
    public void Round_an_inner_corner_nothing_that_stands_in_the_rounds_way_is_taken(string where, bool twoRadii)
    {
        Shape el = Prism([(0, 0), (30, 0), (30, 10), (10, 10), (10, 30), (0, 30)], 10);
        Shape plain = el.Fillet([EdgeAt(el, new Point3D(10, 10, 5), new Vector3D(0, 0, 1))], 4).Value.Shape;
        double c = Math.Sqrt(0.5);
        Shape boss = where switch
        {
            "top in the corner" => Cylinder(0.3, 2, 14 - 4.8 * c, 14 - 4.8 * c, 9),
            "round wall" => Rod(new(14 - 4.5 * c, 14 - 4.5 * c, 9.2), new(c, c, 0), 0.3, 2),
            "end face" => Rod(new(29, 9.5, 9.5), new(1, 0, 0), 0.2, 3),
            _ => Rod(new(20, 9, 9.2), new(0, 1, 0), 0.3, 2),
        };
        Shape part = plain.Fuse(boss).Value.Shape;
        Edge edge = EdgeAt(part, new Point3D(20, 10, 10), new Vector3D(1, 0, 0));
        Result<ShapeWithHistory<Shape>> made = part.Fillet([twoRadii ? new EdgeFillet(edge, 2, 3) : new EdgeFillet(edge, 2)]);
        output.WriteLine(made.IsSuccess ? $"built, volume {Volume(made.Value.Shape):R}" : $"{made.Error!.Code}: {made.Error.Message}");
        Assert.True(made.IsFailure, "built");
        Assert.Contains(made.Error!.Code, new[] { FilletDiagnostics.OffRound, FilletDiagnostics.TooLarge });
        // And a dimple in the corner that the round takes whole goes with it
        Shape dimpled = plain.Cut(Cylinder(0.1, 2, 14 - 4.4 * c, 14 - 4.4 * c, 9.8)).Value.Shape;
        EdgeFillet Spec(Shape s) => twoRadii ? new EdgeFillet(EdgeAt(s, new Point3D(20, 10, 10), new Vector3D(1, 0, 0)), 2, 3) : new EdgeFillet(EdgeAt(s, new Point3D(20, 10, 10), new Vector3D(1, 0, 0)), 2);
        Assert.Equal(Volume(Built(plain, Spec(plain)).Shape), Volume(Built(dimpled, Spec(dimpled)).Shape), 2e-6);
    }

    // Found by the round's own attack, on the base too: a dimple in the end face a fifth of whose wall is inside a constant round
    // and the rest in what the round takes. Its vertices and a 5 x 5 grid were all in what is taken, so the result that deleted it,
    // filling the dimple in, was let through: 0.0067 of material that was never there, and 0.27 for a hole 20 deep. Now the round
    // cut in its place, the dimple's part in the round kept
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_dimple_part_in_the_round_at_an_edges_end_is_not_filled_in(bool deep)
    {
        Shape box = Box(40, 30, 20);
        Shape tool = deep ? Rod(new(20, 1, 19), new(1, 0, 0), 0.3, 23) : Rod(new(39.5, 1, 19), new(1, 0, 0), 0.3, 3);
        Shape part = box.Cut(tool).Value.Shape;
        static EdgeFillet Four(Shape s) => new(EdgeAt(s, new Point3D(15, 0, 20), new Vector3D(1, 0, 0)), 4);
        double want = Volume(Built(box, Four(box)).Shape.Cut(tool).Value.Shape);
        Result<ShapeWithHistory<Shape>> made = part.Fillet([Four(part)]);
        output.WriteLine(made.IsSuccess ? $"built, volume {Volume(made.Value.Shape):R}; right {want:R}" : $"{made.Error!.Code}: {made.Error.Message}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(want, Volume(made.Value.Shape), 2e-6);
    }

    private static Shape Crossed(double post, double bar, bool foot, bool half)
    {
        Shape rod = Solid.Cylinder(bar, post + 4, new Frame3D(new Point3D(-post - 8, 0, 15), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape;
        Shape upright = Solid.Cylinder(post, 30).Value.Shape;
        Shape whole = foot ? upright.Fuse(rod).Value.Shape : upright.Cut(rod).Value.Shape;
        return half ? whole.Cut(Block(-60, -60, -1, 60, 0.3, 31)).Value.Shape : whole;
    }

    private static Edge Crossing(Shape part, double post) => part.AllEdges().First(e => new EdgeCurveAdaptor(e) is var c
        && c.GetType() is not (CurveKind.Circle or CurveKind.Line) && c.Value((c.FirstParameter() + c.LastParameter()) / 2).X < -0.8 * post);

    // The regression (H2): two radii on an edge that is where two surfaces cross, a spline of degree 8 with knots, built on the
    // base in 18 cases of 18 and were refused in 14 here, the round's face a fit of 58 to 218 spans with needles of 1e-8 beside the
    // edge's knots, 0.001 to 0.03 off. The cause was the parameter at a length along the edge, which stood still across each knot
    // (decision 81117). Each now builds, on its balls, its face with no span under a thousandth of its length
    [Theory]
    [InlineData(10, 3, true, 0.5, 0.8)]
    [InlineData(10, 3, true, 0.5, 1.5)]
    [InlineData(10, 3, true, 0.2, 0.25)]
    [InlineData(10, 3, false, 0.5, 0.8)]
    [InlineData(10, 3, false, 0.5, 1.5)]
    [InlineData(10, 3, false, 0.2, 0.25)]
    [InlineData(20, 5, true, 0.5, 0.8)]
    [InlineData(20, 5, true, 0.5, 1.5)]
    [InlineData(20, 5, true, 0.2, 0.25)]
    [InlineData(20, 5, false, 0.5, 0.8)]
    [InlineData(20, 5, false, 0.5, 1.5)]
    [InlineData(20, 5, false, 0.2, 0.25)]
    [InlineData(10, 1, true, 0.5, 0.8)]
    [InlineData(10, 1, true, 0.5, 1.5)]
    [InlineData(10, 1, true, 0.2, 0.25)]
    [InlineData(10, 1, false, 0.5, 0.8)]
    [InlineData(10, 1, false, 0.5, 1.5)]
    [InlineData(10, 1, false, 0.2, 0.25)]
    public void Two_radii_on_an_edge_where_two_surfaces_cross(double post, double bar, bool foot, double from, double to)
    {
        Shape part = Crossed(post, bar, foot, half: true);
        Edge edge = Crossing(part, post);
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(part, new EdgeFillet(edge, from, to));
        Assert.True(made.Validate().IsValid);
        double deviation = Value(Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        foreach (Face face in result.Value.History.Generated(edge).Where(static s => s.Type == ShapeKind.Face).Select(static s => (Face)s))
        {
            var surface = new FaceSurfaceAdaptor(face);
            int spans = surface.NbVIntervals(Continuity.CN);
            var knots = new Kerf.Engine.NCollection_Array1<double>(1, spans + 1);
            surface.VIntervals(knots, Continuity.CN);
            double shortest = Enumerable.Range(1, spans).Min(i => knots[i + 1] - knots[i]), length = surface.LastVParameter() - surface.FirstVParameter();
            output.WriteLine($"post {post}, {(foot ? "foot" : "mouth")} {bar}, {from} to {to}: within {deviation:G3} of its balls; {spans} spans, the shortest {shortest / length:G3} of the face's length");
            Assert.InRange(spans, 1, 40);
            Assert.InRange(shortest, 1e-3 * length, length);
        }
        Assert.InRange(deviation, 0, 1e-5);
        // And the amount it takes off or adds is between those of its two radii
        double low = Math.Abs(Volume(Built(part, new EdgeFillet(edge, Math.Min(from, to))).Shape) - Volume(part));
        double high = Math.Abs(Volume(Built(part, new EdgeFillet(edge, Math.Max(from, to))).Shape) - Volume(part));
        Assert.InRange(Math.Abs(Volume(made) - Volume(part)), low, high);
    }

    // The same edges whole, closed loops, under a cubic law that closes: 1 of the review's 20 built, where a constant built in all
    [Theory]
    [InlineData(10, 3, true, 0.45, 0.9)]
    [InlineData(10, 3, false, 0.45, 0.495)]
    [InlineData(10, 1, true, 0.15, 0.3)]
    [InlineData(10, 1, false, 0.15, 0.165)]
    [InlineData(20, 10, true, 1.5, 3)]
    [InlineData(20, 10, false, 1.5, 1.65)]
    [InlineData(50, 5, false, 0.75, 1.5)]
    public void A_law_round_a_closed_edge_where_two_surfaces_cross(double post, double bar, bool foot, double low, double high)
    {
        Shape part = Crossed(post, bar, foot, half: false);
        Edge edge = Crossing(part, post);
        RadiusLaw law = RadiusLaw.Spline(3, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], [low, low, high, low, low]);
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(part, EdgeFillet.Along(edge, law));
        double deviation = Value(Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        output.WriteLine($"post {post}, {(foot ? "foot" : "mouth")} {bar}, {low} to {high} and back: within {deviation:G3} of its balls");
        Assert.True(made.Validate().IsValid);
        Assert.InRange(deviation, 0, 1e-5);
    }

    // The cause itself: the parameter at a length along such an edge runs on across its knots at the curve's own speed. The
    // engine's AbscissaPoint gave the knot itself for every length within 1e-7 of the knot's own
    [Fact]
    public void The_parameter_at_a_length_runs_on_across_a_knot()
    {
        Shape part = Crossed(10, 3, foot: true, half: true);
        var curve = new EdgeCurveAdaptor(Crossing(part, 10));
        var lengths = new RollingChain.Lengths(curve);
        double a = curve.FirstParameter(), b = curve.LastParameter();
        double[] knots = [.. curve.BSpline().Knots.Where(k => k > a + 1e-9 && k < b - 1e-9)];
        Assert.NotEmpty(knots);
        // Its whole length is the curve's, by the engine's own measure
        Assert.Equal(Kerf.Engine.Measurement.AbscissaPoint.Length(curve, a, b), lengths.Whole, 1e-9);
        foreach (double knot in knots)
        {
            double share = Kerf.Engine.Measurement.AbscissaPoint.Length(curve, a, knot) / lengths.Whole;
            curve.D1(knot, out _, out Vector3D speed);
            double at = lengths.Parameter(share);
            Assert.Equal(knot, at, 1e-9);
            foreach (double step in (ReadOnlySpan<double>)[1e-11, 1e-9, 1e-7, 1e-5])
            {
                // Either side of the knot the parameter moves by the length over the speed, to a millionth of itself and rounding
                double before = lengths.Parameter(share - step / lengths.Whole), after = lengths.Parameter(share + step / lengths.Whole);
                double moved = step / speed.Magnitude;
                output.WriteLine($"knot {knot:R}, {step:G1} either side: the parameter moves {at - before:G6} and {after - at:G6}, the length over the speed {moved:G6}");
                Assert.InRange(at - before, moved * (1 - 1e-4) - 1e-15, moved * (1 + 1e-4) + 1e-15);
                Assert.InRange(after - at, moved * (1 - 1e-4) - 1e-15, moved * (1 + 1e-4) + 1e-15);
            }
        }
        // And it is its own inverse all along
        for (int i = 1; i < 200; i++)
        {
            double t = lengths.Parameter(i / 200.0);
            Assert.Equal(i / 200.0 * lengths.Whole, Kerf.Engine.Measurement.AbscissaPoint.Length(curve, a, t), 1e-9);
        }
    }

    // M1: the scale said to fit didn't build beside a round wall (38 of the review's 38, each refused as crossing itself), where
    // it did beside a straight one. What is said to fit is now built before it is said (decision 81118)
    [Theory]
    [InlineData(true, 20, 4, 1, 3.9, 7.1)]
    [InlineData(true, 12, 5, 1.5, 3, 8)]
    [InlineData(true, 30, 3.5, 0.6, 6, 4)]
    [InlineData(false, 20, 5, 1, 3.9, 7.1)]
    [InlineData(false, 20, 7, 3, 3.9, 7.1)]
    [InlineData(false, 16.836, 5.96272, 1, 6.20365, 5.34278)]
    public void The_scale_said_to_fit_builds_beside_a_round_wall(bool boss, double x, double y, double r, double from, double to)
    {
        Shape box = Box(40, 30, 20), tool = Cylinder(r, 6, x, y, 17);
        Shape part = boss ? box.Fuse(tool).Value.Shape : box.Cut(tool).Value.Shape;
        Edge edge = EdgeAt(part, new Point3D(15, 0, 20), new Vector3D(1, 0, 0));
        RadiusLaw law = RadiusLaw.Linear(from, to);
        Diagnostic refused = Refused(part, FilletDiagnostics.TooLarge, EdgeFillet.Along(edge, law));
        double scale = Value(refused, "scale"), limit = Value(refused, DiagnosticValue.Limit), room = Value(refused, "room"), radius = Value(refused, "radius");
        output.WriteLine($"{refused.Message}");
        // Within a thousandth of what the room allows, and no more than it
        Assert.InRange(scale, 0.999 * room / radius, room / radius);
        Assert.Equal(limit, scale * Math.Max(from, to), 2e-9);
        (Shape made, _) = Built(part, EdgeFillet.Along(edge, RadiusLaw.Linear(from * scale, to * scale)));
        Assert.True(made.Validate().IsValid);
        // The feature is as it was: a boss whole, a hole not filled
        Assert.Equal(Volume(Built(box, EdgeFillet.Along(EdgeAt(box, new Point3D(15, 0, 20), new Vector3D(1, 0, 0)), RadiusLaw.Linear(from * scale, to * scale))).Shape)
                     + (boss ? 1 : -1) * Volume(boss ? tool.Cut(box).Value.Shape : tool.Intersect(box).Value.Shape), Volume(made), 1e-5);
    }

    // The balls along a chain of lines and arcs round the top of a prism about the z axis, from the chain's edges in order and
    // nothing of the kernel's rounds: the ball at a length along it touches the top and the wall below the point there. Past an
    // open chain's ends the path runs straight on at the end's radius (for laws level there)
    private static (Func<double, (Point3D Centre, double Radius)> Ball, (Edge Edge, double From, double To)[] Links, Func<Point3D, double[]> About)
        AlongTheTop(Shape shape, Edge first, RadiusLaw law, bool closed)
    {
        static (EdgeCurveAdaptor Curve, double From, double To) Run(Edge e)
        {
            var c = new EdgeCurveAdaptor(e);
            return e.Orientation == Orientation.Forward ? (c, c.FirstParameter(), c.LastParameter()) : (c, c.LastParameter(), c.FirstParameter());
        }
        List<Edge> top = [.. shape.AllEdges().Where(static e => Run(e) is var r && r.Curve.Value(r.From).Z > 9.999 && r.Curve.Value(r.To).Z > 9.999)];
        var runs = new List<(Edge Edge, EdgeCurveAdaptor Curve, double From, double To, double Start, double Length)>();
        Edge next = first;
        double total = 0;
        while (true)
        {
            (EdgeCurveAdaptor curve, double from, double to) = Run(next);
            curve.D1(from, out _, out Vector3D speed);
            double length = speed.Magnitude * Math.Abs(to - from);
            runs.Add((next, curve, from, to, total, length));
            total += length;
            top.RemoveAll(e => e.IsSame(next));
            Point3D end = curve.Value(to);
            int after = top.FindIndex(e => Run(e) is var r && (r.Curve.Value(r.From).DistanceTo(end) < 1e-7 || r.Curve.Value(r.To).DistanceTo(end) < 1e-7));
            if (after < 0)
            {
                break;
            }
            Edge found = top[after];
            next = Run(found) is var f && f.Curve.Value(f.From).DistanceTo(end) < 1e-7 ? found : (Edge)((Shape)found).Reversed();
        }
        (Point3D At, Vector3D Way) Path(double w)
        {
            if (closed)
            {
                w -= Math.Floor(w / total) * total;
            }
            var run = runs[0];
            foreach (var r in runs)
            {
                if (w >= r.Start)
                {
                    run = r;
                }
            }
            double along = Math.Clamp(w - run.Start, 0, run.Length);
            run.Curve.D1(run.From + (run.To - run.From) * along / run.Length, out Point3D at, out Vector3D way);
            way = way * (Math.Sign(run.To - run.From) / way.Magnitude);
            return (at.Translated(way * (w - run.Start - along)), way);
        }
        (Point3D, double) Ball(double w)
        {
            (Point3D at, Vector3D way) = Path(w);
            double r = closed ? law.RadiusAt(w / total - Math.Floor(w / total))!.Value : law.RadiusAt(Math.Clamp(w / total, 0, 1))!.Value;
            var into = new Vector3D(-way.Y, way.X, 0);
            if (into.X * at.X + into.Y * at.Y > 0)
            {
                into = into * -1;
            }
            return (at.Translated(into * r).Translated(new Vector3D(0, 0, -r)), r);
        }
        // The lengths along the chain nearest a point: the nearest on each of the two edges nearest it (a round's faces aren't
        // told apart by edge, and where an open chain's ends meet a point is near both)
        double[] About(Point3D p)
        {
            var nearest = new List<(double Distance, double At)>();
            foreach (var run in runs)
            {
                double best = double.PositiveInfinity, at = run.Start;
                for (int i = 0; i <= 64; i++)
                {
                    double w = run.Start + run.Length * i / 64, d = Path(w).At.DistanceTo(p);
                    if (d < best)
                    {
                        (best, at) = (d, w);
                    }
                }
                nearest.Add((best, at));
            }
            return [.. nearest.OrderBy(static n => n.Distance).Take(2).Select(static n => n.At)];
        }
        return (Ball, [.. runs.Select(static r => (r.Edge, r.Start, r.Start + r.Length))], About);
    }

    // The figure stated along a chain of many bends is a bound too. (Review 3: on the open chain of 31 edges the reviewer's own
    // balls, a table of 3000 along the chain, found 3.74e-6 where 3.28e-6 was stated, 1.14 times.) Each face of the round read on
    // a grid of 40 by 40 against balls worked out here from the chain's lines and arcs
    [Theory]
    [InlineData(16, true)]
    [InlineData(6, true)]
    [InlineData(12, false)]
    public void The_figure_stated_along_a_chain_is_what_a_closer_look_finds(int sides, bool open)
    {
        (Shape shape, Edge first, double length) = Polygon(sides, open);
        RadiusLaw law = open ? RadiusLaw.Smooth(0.5, 2.5) : RadiusLaw.Spline(3, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], [1, 1, 2, 1, 1]);
        (Shape _, Result<ShapeWithHistory<Shape>> result) = Built(shape, EdgeFillet.Along(first, law));
        double stated = Value(Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        var (ball, links, about) = AlongTheTop(shape, first, law, !open);
        Assert.Equal(open ? 2 * sides - 1 : 2 * sides, links.Length);
        Assert.Equal(length, links[^1].To, 1e-3);
        double found = 0;
        Point3D where = default;
        var faces = new HashSet<Shape>(ShapeComparer.Same);
        foreach (Shape made in links.SelectMany(l => result.Value.History.Generated(l.Edge)).Where(static s => s.Type == ShapeKind.Face))
        {
            if (!faces.Add(made))
            {
                continue;
            }
            Face face = (Face)made;
            var surface = new FaceSurfaceAdaptor(face);
            Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            for (int i = 0; i <= 40; i++)
            {
                for (int j = 0; j <= 40; j++)
                {
                    var uv = new Point2D(u1 + (u2 - u1) * i / 40, v1 + (v2 - v1) * j / 40);
                    if (new Kerf.Engine.Classification.FaceClassifier(face, uv, 1e-9).State() is Containment.In or Containment.On)
                    {
                        Point3D p = surface.Value(uv.X, uv.Y);
                        double off = about(p).Min(w => Apart(ball, w, p));
                        if (off > found)
                        {
                            (found, where) = (off, p);
                        }
                    }
                }
            }
        }
        Assert.NotEmpty(faces);
        output.WriteLine($"{(open ? "open" : "closed")} chain of {links.Length} edges: stated {stated:G4}, a closer look finds {found:G4} ({found / stated:F3} of it) at ({where.X:G5}, {where.Y:G5}, {where.Z:G5})");
        Assert.True(found <= 1.005 * stated, $"stated {stated:G4}, but {found:G4} is there");
    }

    // One of two instances of a part in a compound, far away. (Review 3: a law on it was refused as off its round, 0.02 to 1.2,
    // from 1e6 away, though the part alone was built: the instances are compounds in a compound, which the copy made near the
    // origin without placements (decision 81110) didn't pair, so that the copy was made as before, under its placement.) Built as
    // the part alone is, with the same figure
    [Theory]
    [InlineData(1e6)]
    [InlineData(1e7)]
    public void One_of_two_instances_far_away_is_rounded_as_the_part_alone(double far)
    {
        Shape box = Box(40, 30, 20).Fuse(Cylinder(3, 4, 30, 20, 20)).Value.Shape;
        RadiusLaw law = RadiusLaw.Smooth(2, 5);
        var on = new Point3D(20, 0, 20);
        (Shape here, Result<ShapeWithHistory<Shape>> said) = Built(box, EdgeFillet.Along(EdgeAt(box, on), law));
        double figure = Value(Assert.Single(said.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        Transform3D turn = Transform3D.Rotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(1, 2, 3)), 0.7), move = Transform3D.Translation(new Vector3D(far, -2 * far, 3 * far));
        Shape there = box.Moved(turn).Moved(move);
        Shape two = Compound.Create([there, there.Moved(Transform3D.Translation(new Vector3D(100, 0, 0)))]);
        Point3D at = on.Transformed(turn).Transformed(move);
        Vector3D way = new(at, on.Translated(new Vector3D(1, 0, 0)).Transformed(turn).Transformed(move));
        Edge edge = two.AllEdges().First(e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Line
            && c.Value((c.FirstParameter() + c.LastParameter()) / 2).DistanceTo(at) < 1e-6 * far);
        var curve = new EdgeCurveAdaptor(edge);
        if (new Vector3D(curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter())).Dot(way) * (edge.Orientation == Orientation.Forward ? 1 : -1) < 0)
        {
            edge = (Edge)((Shape)edge).Reversed();
        }
        (Shape rounded, Result<ShapeWithHistory<Shape>> result) = Built(two, EdgeFillet.Along(edge, law));
        double stated = Value(Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        output.WriteLine($"{far:G}: volume {Volume(rounded):R} against {Volume(here) + Volume(box):R}; stated {stated:G3} against {figure:G3}");
        Assert.Equal(Volume(here) + Volume(box), Volume(rounded), 1e-4);
        Assert.InRange(stated, 0, Math.Max(2 * figure, 1e-9));
    }
}
