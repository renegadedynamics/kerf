// Fillets by a radius law and a radius for each edge (lane VRF): the kernel's, on Kerf.Modeling's objects, with their assurance.
// The volumes are closed forms (a cone's between two planes, integrated in one angle), checked against SolidCore's cases in the
// kernel's VariableFilletTests

using Kerf.Fillets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

public class VariableFilletTests
{
    // 40 by 30 by 20, its top front edge along x at y = -15, z = 10
    private static Box Block() => new(40, 30, 20);

    private static Edge Front(Part part) => part.Edges().Single(e => e.Center().IsNear(new Point3D(0, -15, 10), 1e-6));

    // SolidCore's case 77: 2 at x = 0 to 5 at x = 40
    private const double Straight = 23888.613525715446, ToNothing = 23954.36853310061;

    [Fact]
    public void A_radius_from_one_to_another_and_to_nothing()
    {
        var block = Block();
        var edge = Front(block);
        // From the edge's own start: the narrow end is at its PositionAt(0)
        var made = Fillet(block, [edge], RadiusLaw.Linear(2, 5)).Value;
        Assert.Equal(Straight, made.Volume, 1e-3);
        var start = edge.PositionAt(0);
        Assert.Contains(made.Vertices(), v => Math.Abs((v.Center() - start).Magnitude - 2) < 5e-2);
        Assert.Equal(ToNothing, block.Fillet([edge], RadiusLaw.Linear(4, 0)).Volume, 1e-3);
        Assert.Equal(made.Volume, block.Fillet([new EdgeFillet(edge, 2, 5)]).Volume, 1e-9);
        Assert.Equal(24000 - (1 - Math.PI / 4) * 8 * 40, block.Fillet([edge], RadiusLaw.ChordWidth(4)).Volume, 1e-6);
    }

    [Fact]
    public void Its_assurance_is_measured_against_the_rolling_ball()
    {
        var block = Block();
        var made = Fillet(block, [Front(block)], RadiusLaw.Linear(2, 5)).Value;
        Assert.Equal(AssuranceClass.Measured, made.Assurance.Class);
        var figure = Assert.Single(made.Assurance.Faces);
        Assert.Equal(FigureReference.RollingBall, figure.Against);
        Assert.Equal(FigureBasis.Measured, figure.Deviation.Basis);
        Assert.InRange(figure.Deviation.Value, 0, 1e-6);
        Assert.Contains(made.Faces(), f => f.IsSame(figure.Face));
        Assert.Contains(made.Assurance.Checks, c => c.Code == FilletDiagnostics.OffRound.Value);
        // Verify audits its edges and leaves the figure standing
        Assert.True(made.Verify().Value.Class <= AssuranceClass.Measured);

        // Under a requirement it is returned, where a fillet of one radius, which states nothing yet, isn't
        using (AssuranceOptions.Use(new AssuranceOptions { Require = AssuranceClass.Measured }))
        {
            Assert.True(Fillet(block, [Front(block)], RadiusLaw.Smooth(2, 5)).IsSuccess);
            // One radius given edge by edge is the plain fillet, and is held back as it is (decision 81114)
            Assert.False(Fillet(block, [new EdgeFillet(Front(block), 2)]).IsSuccess);
            Assert.False(Fillet(block, [Front(block)], 2).IsSuccess);
            Assert.True(Fillet(block, [new EdgeFillet(Front(block), 2, 5)]).IsSuccess);
        }
    }

    [Fact]
    public void A_radius_for_each_edge()
    {
        var block = Block();
        var front = Front(block);
        var back = block.Edges().Single(e => e.Center().IsNear(new Point3D(0, 15, 10), 1e-6));
        var made = Fillet(block, [new EdgeFillet(front, 2), new EdgeFillet(back, 5)]).Value;
        Assert.Equal(24000 - (1 - Math.PI / 4) * (4 + 25) * 40, made.Volume, 1e-6);
        Assert.Equal(2, made.Assurance.Faces.Length);
        Assert.All(made.Assurance.Faces, f => Assert.InRange(f.Deviation.Value, 0, 1e-11));
        // One of each kind in one call
        var mixed = block.Fillet([new EdgeFillet(front, 2), EdgeFillet.Along(back, RadiusLaw.Linear(5, 0))]);
        Assert.InRange(mixed.Volume, 24000 - (1 - Math.PI / 4) * (4 + 25) * 40, 24000 - (1 - Math.PI / 4) * 4 * 40);
    }

    [Fact]
    public void What_does_not_fit_says_where_and_what_does()
    {
        var block = Block();
        var failed = Fillet(block, [Front(block)], RadiusLaw.Linear(2, 25));
        Assert.True(failed.IsFailure);
        Assert.Equal(ModelingDiagnostics.FilletFailed, failed.Error!.Code);
        Assert.Contains("at position 1 along its chain", failed.Error.Message, StringComparison.Ordinal);
        var tooLarge = failed.Diagnostics.First(d => d.Code == FilletDiagnostics.TooLarge);
        Assert.True(tooLarge.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(20, limit, 1e-6);

        var tapered = Fillet(block, [Front(block)], RadiusLaw.TaperToFit(25)).Value;
        Assert.Contains(tapered.Warnings, d => d.Code == FilletDiagnostics.TaperedToFit);
        Assert.Equal(24000 - (1 - Math.PI / 4) * 18 * 18 * 40, tapered.Volume, 1e-6);
    }

    [Fact]
    public void Misuse_throws()
    {
        var block = Block();
        var edge = Front(block);
        Assert.ThrowsAny<ArgumentNullException>(() => Fillet(block, [edge], (RadiusLaw)null!));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Fillet(block, Array.Empty<Edge>(), RadiusLaw.Linear(1, 2)));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Fillet(block, Array.Empty<EdgeFillet>()));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Fillet(block, [new EdgeFillet(edge, 0)]));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Fillet(block, [new EdgeFillet(edge, 1, -1)]));
        Assert.ThrowsAny<ArgumentException>(() => Fillet(new Rectangle(3, 3), [edge], RadiusLaw.Linear(1, 2)));
        var foreign = Fillet(block, [Front(new Box(40, 30, 20))], RadiusLaw.Linear(1, 2));
        Assert.Equal(ModelingDiagnostics.ForeignSelection, foreign.Error!.Code);
        // A law takes no radius beside it (review 2: an end radius set by `with` took the law's place, a radius was ignored)
        var along = EdgeFillet.Along(edge, RadiusLaw.Linear(2, 3));
        Assert.ThrowsAny<ArgumentException>(() => Fillet(block, [along with { EndRadius = 5 }]));
        Assert.ThrowsAny<ArgumentException>(() => Fillet(block, [along with { Radius = 7 }]));
        Assert.ThrowsAny<ArgumentException>(() => block.Fillet([along with { Radius = 7 }]));
        Assert.Equal(Fillet(block, [along]).Value.Volume, Fillet(block, [along with { Edge = edge }]).Value.Volume, 1e-12);
    }

    // The same part is stated the same way whichever overload made it (review 2: edges each given the one constant radius were
    // Measured, and the same edges with that radius Unverified). What is measured goes with what is asked: a law, an end radius,
    // or radii that differ
    [Fact]
    public void One_radius_for_every_edge_is_the_plain_fillet()
    {
        var block = Block();
        var front = Front(block);
        var back = block.Edges().Single(e => e.Center().IsNear(new Point3D(0, 15, 10), 1e-6));
        var plain = Fillet(block, [front, back], 2).Value;
        var each = Fillet(block, [new EdgeFillet(front, 2), new EdgeFillet(back, 2)]).Value;
        Assert.Equal(plain.Volume, each.Volume, 1e-12);
        Assert.Equal(plain.Assurance.Class, each.Assurance.Class);
        Assert.Equal(plain.Assurance.Faces.Length, each.Assurance.Faces.Length);
        Assert.Equal(plain.Assurance.Class, block.Fillet([new EdgeFillet(front, 2)]).Assurance.Class);
        Assert.Equal(AssuranceClass.Measured, Fillet(block, [new EdgeFillet(front, 2), new EdgeFillet(back, 3)]).Value.Assurance.Class);
        Assert.Equal(AssuranceClass.Measured, Fillet(block, [new EdgeFillet(front, 2, 3)]).Value.Assurance.Class);
        Assert.Equal(AssuranceClass.Measured, Fillet(block, [front], RadiusLaw.Linear(2, 3)).Value.Assurance.Class);
        // Every law is measured, one that comes to a single radius too
        Assert.Equal(AssuranceClass.Measured, Fillet(block, [front], RadiusLaw.TaperToFit(2)).Value.Assurance.Class);
    }

    // ---- tags and records (NAM's rules), as through a fillet of one radius ----

    public static TheoryData<string> Laws => ["one radius", "linear", "to nothing", "smooth", "spline", "taper", "width"];

    private static Result<Part> Rounded(Part part, Edge edge, string law) => law switch
    {
        "one radius" => Fillet(part, [edge], 2),
        "linear" => Fillet(part, [new EdgeFillet(edge, 1, 3)]),
        "to nothing" => Fillet(part, [edge], RadiusLaw.Linear(3, 0)),
        "smooth" => Fillet(part, [edge], RadiusLaw.Smooth(1, 3)),
        "spline" => Fillet(part, [edge], RadiusLaw.Spline(3, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], [1, 2, 3, 2, 1])),
        "taper" => Fillet(part, [edge], RadiusLaw.TaperToFit(2)),
        _ => Fillet(part, [edge], RadiusLaw.ChordWidth(3)),
    };

    [Theory]
    [MemberData(nameof(Laws))]
    public void Tags_go_through_it_as_through_one_radius(string law)
    {
        Part block = Block();
        var front = Front(block);
        block = block.WithTag("front-edge", front).WithTag("top", block.Faces().MaxBy(f => f.Center().Z)!).WithTag("wall", block.Faces().MinBy(f => f.Center().Y)!)
            .WithTag("back-edge", block.Edges().Single(e => e.Center().IsNear(new Point3D(0, 15, 10), 1e-6)));
        var made = Rounded(block, Front(block), law).Value;
        Assert.DoesNotContain(made.WarningHistory.All(), w => w.Code == ModelingDiagnostics.TagLost || w.Code == ModelingDiagnostics.TagUnknown);
        // The round has its edge's tag, the faces beside it and the edge left alone their own
        var round = Assert.Single(made.Faces().Tagged("front-edge"));
        Assert.Equal(new Point3D(0, -15, 10).X, round.Center().X, 8.0);
        Assert.True(round.Center().Y < -11 && round.Center().Z > 6, $"{round.Center()}");
        Assert.Equal(10, made.TaggedFace("top").Value.Center().Z, 9);
        Assert.Equal(-15, made.TaggedFace("wall").Value.Center().Y, 9);
        Assert.True(made.TaggedEdge("back-edge").Value.Center().IsNear(new Point3D(0, 15, 10), 1e-6));
    }

    [Theory]
    [MemberData(nameof(Laws))]
    public void Along_a_chain_each_edges_tag_goes_to_its_own_round(string law)
    {
        Part block = Block();
        Part bent = Fillet(block, [block.Edges().Single(e => e.Center().IsNear(new Point3D(-20, -15, 0), 1e-6))], 5).Value;
        static Edge At(Part p, double x, double y) => p.Edges().Where(e => Math.Abs(e.Center().Z - 10) < 1e-6).MinBy(e => (e.Center() - new Point3D(x, y, 10)).Magnitude)!;
        Edge line = At(bent, 2.5, -15), arc = At(bent, -18.5, -13.5), side = At(bent, -20, 2.5);
        bent = bent.WithTag("line", line).WithTag("arc", arc).WithTag("side", side);
        // One edge picked: the chain's other two are rounded with it
        var made = Rounded(bent, At(bent, 2.5, -15), law).Value;
        // The small faces at the joints of a round of varying radius are one or the other edge's beside them
        foreach ((string tag, Func<Point3D, bool> by) in new (string, Func<Point3D, bool>)[]
            { ("line", static c => c.X > -16 && c.Y < -11), ("arc", static c => c.X < -14 && c.Y < -9), ("side", static c => c.X < -16 && c.Y > -11) })
        {
            var faces = made.Faces().Tagged(tag);
            Assert.NotEmpty(faces);
            Assert.All(faces, f => Assert.True(by(f.Center()) && f.Center().Z > 6, $"{tag} at {f.Center()}"));
        }
        Assert.DoesNotContain(made.WarningHistory.All(), w => w.Code == ModelingDiagnostics.TagLost || w.Code == ModelingDiagnostics.TagUnknown);
        // Every face of the part was there before, or is said to come from something that was
        var now = made.Faces();
        Assert.All(new[] { line, arc, side }, e => Assert.NotEmpty(made.History!.Generated(e)));
        Assert.All(bent.Faces(), f => Assert.True(now.Any(n => n.IsSame(f)) || made.History!.Modified(f).Any(), $"{f.Center()}"));
    }

    [Theory]
    [MemberData(nameof(Laws))]
    public void A_hole_its_round_reaches_keeps_its_tag(string law)
    {
        Part drilled = (Part)Block() - Placement.Translation(0, -13, 0) * new Cylinder(0.8, 60);
        drilled = drilled.WithTag("bore", drilled.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder));
        var made = Rounded(drilled, Front(drilled), law);
        // What gives way to a hole has room, so the taper has none here: narrowed, as beside any end of the face
        Assert.True(made.IsSuccess, made.Error?.Message);
        var bore = Assert.Single(made.Value.Faces().Tagged("bore"));
        Assert.Equal(-13, bore.Center().Y, 0.05);
        Assert.Equal(GeometryKind.Cylinder, bore.GeometryKind);
    }

    // The guide's section 5 (modeling/docs/guide.md): its own lines, in its order, on its box
    [Fact]
    public void The_guides_example()
    {
        Part box = new Box(30, 30, 10);
        var topEdges = box.Edges().GroupBy(Axis3D.ZAxis).Last();       // the four edges at the top

        Edge front = box.Edges().GroupBy(Axis3D.ZAxis).Last()[0];
        Part each = Fillet(box, [new EdgeFillet(topEdges[0], 1), new EdgeFillet(topEdges[1], 2)]).Value;
        Part straight = Fillet(box, [front], RadiusLaw.Linear(1, 3)).Value;            // from 1 to 3
        Part closing = Fillet(box, [front], RadiusLaw.Linear(3, 0)).Value;             // to nothing at the corner
        Part level = Fillet(box, [front], RadiusLaw.Smooth(1, 3)).Value;               // level at both ends, steepest in the middle
        Part shaped = Fillet(box, [front], RadiusLaw.Spline(2, [0, 0, 0, 1, 1, 1], [1, 4, 1])).Value;
        Part tapered = Fillet(box, [front], RadiusLaw.TaperToFit(2)).Value;            // 2, less only where 2 doesn't fit
        Part wide = Fillet(box, [front], RadiusLaw.ChordWidth(2)).Value;               // 2 across from face to face

        // What each law takes off a square edge 30 long: (1 - pi/4) r^2 along it, a cone's a little less for its slope
        double Taken(Part part) => (9000 - part.Volume) / ((1 - Math.PI / 4) * 30);
        Assert.All(new[] { each, straight, closing, level, shaped, tapered, wide }, p => Assert.True(p.IsValid));
        Assert.Equal(13.0 / 3, Taken(straight), 0.05);
        Assert.Equal(3, Taken(closing), 0.05);
        Assert.Equal(4, Taken(tapered), 1e-6);
        Assert.Equal(2, Taken(wide), 1e-6);
        Assert.InRange(Taken(level), 4.3, 4.6);
        Assert.Equal(4.2, Taken(shaped), 0.05); // the mean square of 1 + 6t(1 - t)
        Assert.InRange(Taken(each), 4.5, 5);
    }
}
