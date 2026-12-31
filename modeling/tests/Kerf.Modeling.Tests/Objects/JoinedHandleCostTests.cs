// The cost of placing the points a Boolean's check aims its lines at (kernel decision 95451), counted, not timed.
using Kerf.Engine.Classification;
using Kerf.Fillets;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using static Kerf.Modeling.Operations;

public class JoinedHandleCostTests(ITestOutputHelper output)
{
    private const double Wall = 3;

    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    // build123d's tea cup without its base: a wall revolved from splines, shelled, every edge rounded
    private static Part Cup()
    {
        var side = new Spline([new SplinePoint(P(30, 10)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0.5, 0))], Weight = 1.75 },
            new SplinePoint(P(69, 105)) { Tangents = [new SplineTangent.Along(new Vector3D(0.7, 1, 0))], Weight = 1 }]);
        Point3D low = side.PositionAt(0), high = side.PositionAt(1);
        Curve outline = new Curve().Add([side, new Polyline(low, low + new Vector3D(10, -10, 0), P(0, 0), P(0, high.Y), high)]).Value;
        Part cup = Revolve(Frame3D.XZ * FillOutline(outline).Value, Axis3D.ZAxis).Value;
        cup = Offset(cup, -Wall, new ModelOffsetOptions { Openings = [.. cup.Faces().Where(GeometryKind.Plane)] }).Value;
        return Fillet(cup, cup.Edges(), Wall * 0.49).Value;
    }

    private static Shape Handle(Part cup)
    {
        Point3D low = cup.FindIntersectionPoints(Axis3D.Through(P(0, 0, 35), new Vector3D(1, 0, 0)))[^1].Point;
        Point3D high = cup.FindIntersectionPoints(Axis3D.Through(P(0, 0, 80), new Vector3D(1, 0, 0)))[^1].Point;
        var path = new Spline([new SplinePoint(low - new Vector3D(Wall / 2, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0, 1.25))], Weight = 1.1124956214262396 },
            low + new Vector3D(35, 0, 30), low + new Vector3D(40, 0, 60),
            new SplinePoint(high - new Vector3D(Wall / 2, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(-0.2, 0, -1))], Weight = 1.8533078669142808 }]);
        return Sweep(path.PlacementAt(0) * new Rectangle(Wall, 8), path).Value.Shape;
    }

    // The cup's wall is offset, a face nothing proves, so each point the check places takes a second line (decision 78002). It
    // was aimed at points looked for in the cup's narrow round faces; now it goes in a fixed direction (198102), which asks few in either order
    private static (Part Joined, int Asked) Join(Part cup, Shape handle, bool edgesFirst)
    {
        SplineHull.s_keptAway = SplineHull.s_extremaAsked = 0;
        SolidExplorer.s_edgesFirst = edgesFirst;
        try
        {
            Part joined = cup + handle;
            return (joined, SplineHull.s_keptAway + SplineHull.s_extremaAsked);
        }
        finally
        {
            SolidExplorer.s_edgesFirst = false;
        }
    }

    [Fact]
    public void Joining_a_handle_to_a_cup_asks_few_questions_of_spline_edges_and_gives_the_same()
    {
        Part cup = Cup();
        Shape handle = Handle(cup);
        var (before, many) = Join(cup, handle, edgesFirst: true);
        var (now, few) = Join(cup, handle, edgesFirst: false);
        output.WriteLine($"{many} questions of spline edges in OCCT's order, {few} now; volume {now.Volume:R}");
        Assert.Equal(before.Volume, now.Volume);
        Assert.Equal(before.Area, now.Area);
        Assert.Equal((before.Faces().Count, before.Edges().Count), (now.Faces().Count, now.Edges().Count));
        // Measured: 345 in both, and 32,562 and 1,152 before 198102. What the order saves is counted in the kernel's PointInTheFaceTests
        Assert.True(few < 1000, $"{few} questions");
        Assert.True(many < 1000, $"{many} questions in OCCT's order");
    }
}
