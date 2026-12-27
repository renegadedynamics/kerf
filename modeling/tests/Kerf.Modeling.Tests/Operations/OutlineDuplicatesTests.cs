// Lane SW3, lead A (decision 3649): FillOutline([circle, the same circle]) made a disc of twice the area, valid and silent. PRF's decision
// 3562 fixed it; these pin its neighbours, each against its closed form, through FillOutline and FindRegions both: the
// same circle reversed, a circle in two or three arcs with the whole circle, a square given twice (as edges, reversed,
// as wires), a side split in two with the whole square, and two squares that only overlap (left out, never summed)
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class OutlineDuplicatesTests
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    // From one angle to the other: CenterArc takes the start and how far it sweeps
    private static CenterArc Arc(double a0, double a1) =>
        new(new Point3D(0, 0, 0), 10, Angle.FromDegrees(a0), Angle.FromDegrees(a1 - a0));

    private static List<IShape> Square(bool reversed = false, double x0 = 0)
    {
        var points = new List<Point3D> { P(x0, 0), P(x0 + 10, 0), P(x0 + 10, 10), P(x0, 10) };
        if (reversed)
            points.Reverse();
        return [.. new Polyline(points, close: true).Edges().Select(e => (IShape)e)];
    }

    private static IShape[] All(params object[] items) =>
        [.. items.SelectMany(x => x is IEnumerable<IShape> list ? list : [(IShape)x])];

    // One face of the area given, edges as given, valid, and nothing said: through FillOutline and FindRegions
    private static void IsOne(IShape[] given, double area, int edges, int? edgesOfRegions = null)
    {
        foreach (var (name, made) in new[] { ("FillOutline", FillOutline(given)), ("FindRegions", FindRegions(given)) })
        {
            Assert.True(made.IsSuccess, $"{name}: {(made.IsFailure ? made.Error!.Message : null)}");
            Assert.Empty(made.Diagnostics);
            Assert.Single(made.Value.Faces());
            Assert.Equal(area, made.Value.Area, 9);
            Assert.Equal(name == "FindRegions" ? edgesOfRegions ?? edges : edges, made.Value.Edges().Count);
            Assert.True(made.Value.IsValid, name);
        }
    }

    public static TheoryData<string> Circles => ["circle twice", "circle and reversed", "halves and circle", "circle and halves",
        "halves seamed at 90 and circle", "halves twice", "thirds and halves"];

    [Theory]
    [MemberData(nameof(Circles))]
    public void A_circle_given_more_than_once_is_one_disc(string which)
    {
        IShape[] given = which switch
        {
            "circle twice" => All(Arc(0, 360), Arc(0, 360)),
            "circle and reversed" => All(Arc(0, 360), Arc(360, 0)),
            "halves and circle" => All(Arc(0, 180), Arc(180, 360), Arc(0, 360)),
            "circle and halves" => All(Arc(0, 360), Arc(0, 180), Arc(180, 360)),
            "halves seamed at 90 and circle" => All(Arc(90, 270), Arc(270, 450), Arc(0, 360)),
            "halves twice" => All(Arc(0, 180), Arc(180, 360), Arc(0, 180), Arc(180, 360)),
            _ => All(Arc(0, 120), Arc(120, 240), Arc(240, 360), Arc(0, 180), Arc(180, 360)),
        };
        // Arcs given twice between the same two ends, or that cross one another's ends, aren't one loop: FillOutline says so
        // and names FindRegions, which makes the disc. (Until 0.14.0 an end was given here as a sweep, so all were whole circles)
        if (which is "halves twice" or "thirds and halves")
        {
            var refused = FillOutline(given);
            Assert.True(refused.IsFailure);
            Assert.Contains("FindRegions", refused.Error!.Message);
            var regions = FindRegions(given);
            Assert.True(regions.IsSuccess, regions.IsFailure ? regions.Error!.Message : null);
            Assert.Single(regions.Value.Faces());
            Assert.Equal(Math.PI * 100, regions.Value.Area, 9);
            Assert.True(regions.Value.IsValid);
            return;
        }
        // Here FillOutline's loop is the two halves, and FindRegions' the whole circle
        IsOne(given, Math.PI * 100, which == "halves seamed at 90 and circle" ? 2 : 1, 1);
    }

    [Fact]
    public void A_square_given_twice_is_one_square()
    {
        IsOne(All(Square(), Square()), 100, 4);
        IsOne(All(Square(), Square(reversed: true)), 100, 4);
        var wire = new Polyline([P(0, 0), P(10, 0), P(10, 10), P(0, 10)], close: true);
        IsOne(All(wire, wire), 100, 4);
        IsOne(All(Square(), ShapeFactory.Line(P(0, 0), P(5, 0)).Value, ShapeFactory.Line(P(5, 0), P(10, 0)).Value), 100, 4);
    }

    [Fact]
    public void Two_squares_that_overlap_are_never_summed()
    {
        // FillOutline makes one face from one loop: the second square is left out, loudly. FindRegions makes the three
        // regions, 50 + 50 + 50, the union's 150, not 200
        IShape[] given = All(Square(), Square(x0: 5));
        var outline = FillOutline(given);
        Assert.True(outline.IsFailure);
        Assert.Equal(ModelingDiagnostics.CurvesLeftOut, outline.Error!.Code);
        var regions = FindRegions(given);
        Assert.True(regions.IsSuccess, regions.IsFailure ? regions.Error!.Message : null);
        Assert.Equal(3, regions.Value.Faces().Count);
        Assert.Equal(150, regions.Value.Area, 9);
    }
}
