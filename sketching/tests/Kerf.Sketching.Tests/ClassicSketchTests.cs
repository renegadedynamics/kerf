using Kerf.Modeling;
using static Kerf.Modeling.Operations;
using static Kerf.Sketching.Tests.TestSupport;

namespace Kerf.Sketching.Tests;

/// <summary>Swarf's classic sketches (its requirements, "How Swarf will judge it"), solved, against hand-worked geometry and as faces.</summary>
public class ClassicSketchTests
{
    private static double Area(SketchSolution solution, params string[] leaveOut) =>
        MakeFace(solution.Edges().Where(e => !leaveOut.Contains(e.Id)).Select(e => (Shape)e.Edge)).Value.Area;

    [Fact]
    public void The_rectangle_solves_to_the_exact_rectangle_and_makes_a_face_of_800_mm2()
    {
        var solution = Solved(ClassicSketches.RectangleSketch());
        At(solution, "bottom.start", 0, 0, 1e-12);
        At(solution, "bottom.end", 40, 0, 1e-12);
        At(solution, "right.end", 40, 20, 1e-12);
        At(solution, "top.end", 0, 20, 1e-12);
        At(solution, "left.end", 0, 0, 1e-12);
        Assert.Equal(["bottom", "right", "top", "left"], solution.Edges().Select(e => e.Id));
        Near(800, Area(solution), 1e-9);
    }

    [Fact]
    public void The_rectangle_on_another_plane_has_its_edges_on_that_plane()
    {
        Frame3D plane = Frame3D.At(new Point3D(1, 2, 3), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0));
        var solution = Solved(ClassicSketches.RectangleSketch(plane));
        var corner = solution.GlobalPoint("right.end");   // (40, 20) in the plane: origin + 40·y + 20·(x × y… the plane's y)
        Assert.True(plane.Contains(corner));
        Near(800, Area(solution), 1e-9);
        var local = plane.ToLocalCoordinates(corner);
        Near(40, local.X, 1e-9);
        Near(20, local.Y, 1e-9);
    }

    [Fact]
    public void The_slot_solves_to_two_lines_and_two_tangent_arcs()
    {
        var solution = Solved(ClassicSketches.SlotSketch());
        At(solution, "left.center", 0, 0);
        At(solution, "right.center", 40, 0);
        At(solution, "bottom.start", 0, -5);
        At(solution, "bottom.end", 40, -5);
        At(solution, "right.start", 40, -5);
        At(solution, "right.end", 40, 5);
        At(solution, "top.start", 40, 5);
        At(solution, "top.end", 0, 5);
        At(solution, "left.start", 0, 5);
        At(solution, "left.end", 0, -5);
        Near(180, ((SketchArc)solution.Entity("right")).SweepAngle.Degrees, 1e-9);
        Near(180, ((SketchArc)solution.Entity("left")).SweepAngle.Degrees, 1e-9);
        Near(40 * 10 + Math.PI * 25, Area(solution), 1e-6);
    }

    [Fact]
    public void The_L_bracket_solves_to_its_profile()
    {
        var solution = Solved(ClassicSketches.LBracket());
        (string Point, double X, double Y)[] corners =
            [("l1.start", 0, 0), ("l2.start", 50, 0), ("l3.start", 50, 10), ("l4.start", 10, 10), ("l5.start", 10, 40), ("l6.start", 0, 40)];
        foreach (var (point, x, y) in corners)
            At(solution, point, x, y);
        Near(50 * 10 + 10 * 30, Area(solution), 1e-9);
    }

    [Fact]
    public void The_hexagon_solves_from_one_radius_and_equal_sides()
    {
        var solution = Solved(ClassicSketches.Hexagon());
        double h = 10 * Math.Sqrt(3) / 2;
        (double X, double Y)[] expected = [(-5, -h), (5, -h), (10, 0), (5, h), (-5, h), (-10, 0)];
        for (int i = 0; i < 6; i++)
            At(solution, $"s{i}.start", expected[i].X, expected[i].Y);
        Near(1.5 * Math.Sqrt(3) * 100, Area(solution, "rim"), 1e-9);
    }

    [Fact]
    public void The_rounded_rectangle_solves_with_its_fillets()
    {
        var solution = Solved(ClassicSketches.RoundedRectangle());
        At(solution, "bl.center", 5, 5);
        At(solution, "br.center", 55, 5);
        At(solution, "tr.center", 55, 35);
        At(solution, "tl.center", 5, 35);
        At(solution, "bottom.start", 5, 0);
        At(solution, "bottom.end", 55, 0);
        At(solution, "right.start", 60, 5);
        At(solution, "right.end", 60, 35);
        At(solution, "top.start", 55, 40);
        At(solution, "top.end", 5, 40);
        At(solution, "left.start", 0, 35);
        At(solution, "left.end", 0, 5);
        foreach (string arc in new[] { "bl", "br", "tr", "tl" })
            Near(90, ((SketchArc)solution.Entity(arc)).SweepAngle.Degrees, 1e-9);
        Near(60 * 40 - (4 - Math.PI) * 25, Area(solution), 1e-6);
    }

    [Fact]
    public void A_solution_s_regions_are_one_face_for_each_closed_loop()
    {
        var solution = Solved(ClassicSketches.SlotSketch());
        var regions = MakeRegions(solution.Edges().Select(e => (Shape)e.Edge)).Value;
        Assert.Single(regions.Faces());
        Near(40 * 10 + Math.PI * 25, regions.Area, 1e-6);
    }
}
