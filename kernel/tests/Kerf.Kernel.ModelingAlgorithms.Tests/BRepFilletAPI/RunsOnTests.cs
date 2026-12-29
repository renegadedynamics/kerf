// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>A blend that runs on over a sharp join into edges nobody asked for says so (decision 95006), and changes nothing.</summary>
public class RunsOnTests
{
    // A plate 10 thick whose front runs from x = 0 to 20 and on, turned by some degrees at x = 20 and again at 40, to x = 60
    private static Shape Plate(double first, double second, double x = 0)
    {
        double a = Math.Tan(first * Math.PI / 180), b = Math.Tan((first + second) * Math.PI / 180);
        Point3D[] outline = [new(x, 0, 0), new(x + 20, 0, 0), new(x + 40, 20 * a, 0), new(x + 60, 20 * a + 20 * b, 0), new(x + 60, 40, 0), new(x, 40, 0)];
        return Face.FromWire(Wire.Polygon(outline, closed: true).Value).Value.Extrude(new Vector3D(0, 0, 10)).Value.Shape;
    }

    // The top front edges, from the left
    private static Edge[] Front(Shape plate) => [.. plate.AllEdges().Where(e => e.AllVertices().All(v => v.Point.Z > 9.9 && v.Point.Y < 15))
        .OrderBy(static e => e.AllVertices().Average(static v => v.Point.X)).Where(e => e.AllVertices().Max(v => v.Point.X) - e.AllVertices().Min(v => v.Point.X) > 1)];

    private static Diagnostic[] Said(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : $"{made.Error!.Code}: {made.Error.Message}");
        return [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.RunsOn)];
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_blend_that_runs_on_over_a_join_of_3_degrees_names_the_edge_and_the_angle(bool chamfer)
    {
        Shape plate = Plate(3, 20);
        Edge[] front = Front(plate);
        Assert.Equal(3, front.Length);
        Diagnostic said = Assert.Single(Said(chamfer ? plate.Chamfer([front[0]], 1) : plate.Fillet([front[0]], 1)));
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.StartsWith($"The {(chamfer ? "chamfer" : "fillet")} runs on over a join of 3 degrees at (20, 0, 10) into an edge that wasn't asked for, at (30, ", said.Message);
        Assert.True(Assert.Single(said.Shapes).IsSame(front[1]));

        // Not where both are asked for, nor from the other side of the 20 degrees
        Assert.Empty(Said(chamfer ? plate.Chamfer([front[0], front[1]], 1) : plate.Fillet([front[0], front[1]], 1)));
        Assert.Empty(Said(chamfer ? plate.Chamfer([front[2]], 1) : plate.Fillet([front[2]], 1)));
    }

    [Fact]
    public void Two_joins_are_said_as_one_or_two_and_an_edge_between_two_asked_for_is_said()
    {
        Shape plate = Plate(3, 2);
        Edge[] front = Front(plate);
        Diagnostic both = Assert.Single(Said(plate.Fillet([front[0]], 1)));
        Assert.Contains("join of 3 degrees", both.Message);
        Assert.Contains("into 2 edges that weren't asked for", both.Message);
        Assert.Equal(["2", "3"], Said(plate.Fillet([front[1]], 1)).Select(static d => d.Message.Split("join of ")[1].Split(' ')[0]).Order());
        Assert.True(Assert.Single(Assert.Single(Said(plate.Fillet([front[0], front[2]], 1))).Shapes).IsSame(front[1]));
    }

    [Theory]
    [InlineData(0.5, false)]
    [InlineData(0.6, true)]
    public void A_join_is_sharp_from_a_hundredth_of_a_radian(double degrees, bool said)
    {
        Shape plate = Plate(degrees, 20);
        Assert.Equal(said ? 1 : 0, Said(plate.Fillet([Front(plate)[0]], 1)).Length);
    }

    [Fact]
    public void A_chain_of_lines_and_arcs_that_meet_smoothly_says_nothing_and_a_plate_far_away_says_what_one_near_does()
    {
        Shape box = Solid.Box(new Point3D(0, 0, 0), new Point3D(30, 20, 10)).Value.Shape;
        Shape round = box.Fillet(box.AllEdges().Where(static e => e.AllVertices().Select(static v => v.Point).ToArray() is [var a, var b] && Math.Abs(a.Z - b.Z) > 1), 4).Value.Shape;
        Edge top = round.AllEdges().First(static e => e.AllVertices().All(static v => v.Point.Z > 9.9));
        Assert.Empty(Said(round.Fillet([top], 1)));
        Assert.Empty(Said(round.Chamfer([top], 1)));

        Shape far = Plate(3, 20, 1e7);
        Assert.Contains("join of 3 degrees", Assert.Single(Said(far.Fillet([Front(far)[0]], 1))).Message);
    }

    [Fact]
    public void Without_checks_nothing_is_said()
    {
        Shape plate = Plate(3, 20);
        Assert.Empty(Said(plate.Fillet([Front(plate)[0]], 1, new FilletOptions { CheckResult = false })));
    }
}
