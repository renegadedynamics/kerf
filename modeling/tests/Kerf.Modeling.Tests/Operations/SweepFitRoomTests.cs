using Kerf.Construction;
using Kerf.Meshing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

/// <summary>
/// Sweeps whose fit needs more spans than the hundred OCCT gives it (kernel decision 83001): GitHub issues 181 (a finer
/// tolerance gave a worse surface), and 189 and 191, the Booleans and meshes of such a sweep. A section square to its path
/// with its middle on it sweeps its area times the path's length, however the path bends.
/// </summary>
public class SweepFitRoomTests
{
    private const double Radius = 1.2;

    // A closed curve in space, wavy enough that no hundred spans follow it finely
    private static Point3D Ring(double t)
    {
        double a = 2 * Math.PI * t;
        return new((60 + 9 * Math.Cos(2 * a)) * Math.Cos(a), (45 + 7 * Math.Cos(3 * a)) * Math.Sin(a), 12 * Math.Cos(a + 0.4) + 6 * Math.Sin(2 * a));
    }

    private static Edge Path(int points, bool closed = true) =>
        new Spline(Enumerable.Range(0, points).Select(i => Ring(closed ? i / (double)points : 0.05 + 0.8 * i / (points - 1))), closed).Edges()[0];

    private static Placement At(Edge path, double t) => new Curve(ShapeFactory.FromEdges([path]).Value).PlacementAt(t);

    private static Swept<Part> Rail(Edge path, double? tolerance, out Diagnostic[] warnings, Sketch? section = null)
    {
        var made = Sweep([At(path, 0) * (section ?? new Circle(Radius))], [path], new ModelSweepOptions { Tolerance = tolerance });
        Assert.True(made.IsSuccess, made.Error?.Message);
        warnings = [.. made.Diagnostics.Where(d => d.Severity != Severity.Info)];
        return new Swept<Part>((Part)made.Value.Shape, made.Value.Report);
    }

    private static double Meshed(Part part, double deflection)
    {
        var mesh = part.Shape.Mesh(new MeshOptions { LinearDeflection = deflection }).Value;
        var at = mesh.ToPointArray();
        return mesh.ToPointTriangleArray().Sum(t =>
        {
            Vector3D a = at[t.A] - Point3D.Origin, b = at[t.B] - Point3D.Origin, c = at[t.C] - Point3D.Origin;
            return a.Dot(b.Cross(c)) / 6;
        });
    }

    [Theory]
    [InlineData(48, true)]
    [InlineData(80, true)]
    [InlineData(130, true)]
    [InlineData(60, false)]
    public void A_finer_tolerance_is_never_worse(int points, bool closed)
    {
        Edge path = Path(points, closed);
        double want = Math.PI * Radius * Radius * path.Length;
        foreach (double? tolerance in new double?[] { 1e-4, null, 1e-6 })
        {
            var rail = Rail(path, tolerance, out var warnings);
            double applied = rail.Report.AppliedTolerance.Value;
            Assert.Empty(warnings);
            Assert.Equal(want, rail.Shape.Volume, 1e-7 * want);
            // Its skin 1.2 from the path, and its edges on its skin
            Face skin = Assert.Single(rail.Shape.Faces(), f => f.GeometryKind != GeometryKind.Plane);
            for (int i = 0; i < 300; i++)
                Assert.Equal(Radius, path.DistanceTo(skin.PositionAt((i + 0.5) / 300, i % 7 / 7.0)), applied);
            foreach (Edge edge in rail.Shape.Edges())
                Assert.True(edge.Tolerance <= Math.Max(2 * applied, 1e-6), $"an edge up to {edge.Tolerance:G3} off at {applied:G3}");
        }
    }

    [Fact]
    public void A_square_rail_is_right_at_every_tolerance()
    {
        Edge path = Path(64);
        foreach (double? tolerance in new double?[] { 1e-4, null, 1e-6 })
        {
            var rail = Rail(path, tolerance, out var warnings, new Rectangle(2, 2));
            Assert.Empty(warnings);
            Assert.Equal(4 * path.Length, rail.Shape.Volume, 1e-6 * 4 * path.Length);
        }
    }

    [Fact]
    public void A_tolerance_no_fit_can_reach_is_said_with_the_deviation_reached()
    {
        Edge path = Path(8, closed: false);
        var rail = Rail(path, 1e-15, out var warnings);
        var said = Assert.Single(warnings, d => d.Code == GeometryDiagnostics.ConversionInexact);
        Assert.True(said.TryGetValue("largest", out double largest));
        // The rounding of a path some 70 across, and as good as any looser tolerance gives
        Assert.InRange(largest, 1e-15, 1e-11);
        Assert.Equal(Math.PI * Radius * Radius * path.Length, rail.Shape.Volume, 1e-9 * rail.Shape.Volume);
    }

    // Issue 191's own rail: through 48 points 6 inside a closed spline through 12
    private static Edge ReportedPath()
    {
        Edge middle = new Spline(Enumerable.Range(0, 12).Select(i =>
        {
            double a = 2 * Math.PI * i / 12;
            return new Point3D((80 + 14 * Math.Cos(2 * a)) * Math.Cos(a), (55 + 10 * Math.Cos(3 * a)) * Math.Sin(a), 34 + 16 * Math.Cos(a + 0.4) + 7 * Math.Sin(2 * a));
        }), true).Edges()[0];
        return new Spline(Enumerable.Range(0, 48).Select(i =>
        {
            Point3D on = middle.PositionAt(i / 48.0);
            var along = middle.TangentAt(i / 48.0);
            double by = 6 / Math.Sqrt(along.X * along.X + along.Y * along.Y);
            return new Point3D(on.X - along.Y * by, on.Y + along.X * by, on.Z);
        }), true).Edges()[0];
    }

    [Theory]
    [InlineData(48)]
    [InlineData(80)]
    [InlineData(130)]
    public void Its_offset_closes_as_tightly_at_every_tolerance(int points)
    {
        // Its seam ran out of the 30 segments an edge on an offset surface had, and was made 0.023 loose at the default
        // tolerance and at 1e-6, a warning said, where at 1e-4 it was 1e-4 (decision 83003)
        Edge path = Path(points);
        Part rail = Rail(path, null, out _).Shape;
        double want = Math.PI * 1.5 * 1.5 * path.Length;
        foreach (double? tolerance in new double?[] { 1e-4, null, 1e-6 })
        {
            var wider = Offset(rail, 0.3, new ModelOffsetOptions { Tolerance = tolerance });
            Assert.DoesNotContain(wider.Diagnostics, d => d.Severity != Severity.Info);
            Assert.Equal(want, wider.Value.Volume, 1e-7 * want);
            double loosest = wider.Value.Edges().Max(e => e.Tolerance);
            Assert.True(loosest <= Math.Max(tolerance ?? 0, 2e-5), $"{loosest:G3} at {tolerance?.ToString() ?? "the default"}");
        }
    }

    [Fact]
    public void A_thickened_faces_edges_within_their_tolerance_keep_few_poles()
    {
        // A degree 3 wavy face with 24 double knots, so C1: its offset's edges, cut at the knots, need 9 poles to a span. Cut
        // in halves that miss the knots, they had 3,577
        const int Knots = 24, Along = 4 + 2 * Knots;
        var poles = new Point3D[Along * 4];
        for (int i = 0; i < Along; i++)
            for (int j = 0; j < 4; j++)
                poles[i * 4 + j] = new(60.0 * i / (Along - 1), 20.0 * j / 3, 0.32 * Math.Sin(12 * Math.PI * i / (Along - 1) + 0.6 * j));
        double[] knots = [.. Enumerable.Range(0, Knots + 2).Select(i => 60.0 * i / (Knots + 1))];
        int[] multiplicities = [.. Enumerable.Range(0, Knots + 2).Select(i => i is 0 or Knots + 1 ? 4 : 2)];
        var wavy = new BSplineSurface(new Grid<Point3D>(poles, Along, 4), knots, [0, 1], multiplicities, [4, 4], 3, 3);
        Face face = new Sketch([ShapeFactory.FromSurface(wavy, checkResult: true).Value]).Faces()[0];
        var thick = Thicken(face, 0.5);
        Assert.DoesNotContain(thick.Diagnostics, d => d.Severity != Severity.Info);
        foreach (Edge edge in thick.Value.Edges())
        {
            Assert.True(edge.Tolerance <= 2e-5, $"{edge.Tolerance:G3} loose");
            if (edge.TryGetCurve(out var curve, out _) && curve is BSplineCurve3D fitted)
                Assert.True(fitted.ControlPoints.Count <= 400, $"{fitted.ControlPoints.Count} poles");
        }
    }

    [Fact]
    public void Its_mesh_holds_what_it_does()
    {
        Edge path = ReportedPath();
        Part rail = Rail(path, null, out _).Shape;
        double want = Math.PI * Radius * Radius * path.Length;
        // A mesh within 0.01 of a round rail 1.2 loses at most 2 x 0.01 / 1.2 of it: it lost 7%
        Assert.InRange(Meshed(rail, 0.01), want * (1 - 2 * 0.01 / Radius), want);
    }

    [Theory]
    [InlineData(0.014)]
    [InlineData(0.569)]
    public void Its_booleans_with_a_tie_across_it_share_what_the_tie_does(double at)
    {
        Edge path = Path(48);
        Part rail = Rail(path, null, out _).Shape, tie = At(path, at) * new Box(6, 1.6, 2);
        // What a disc of 1.2 has within 0.8 of its middle, by 2 long; the bend of the path moves it by less than 1e-3
        double shared = 2 * 2 * (0.8 * Math.Sqrt(1.44 - 0.64) + 1.44 * Math.Asin(0.8 / 1.2));
        double whole = Math.PI * Radius * Radius * path.Length;
        Part common = rail.Intersect([(IShape)tie]).Value, joined = rail.Add([(IShape)tie]).Value;
        Part left = tie.Subtract([(IShape)rail]).Value, cut = rail.Subtract([(IShape)tie]).Value;
        Assert.Equal(shared, common.Volume, 5e-3);
        Assert.Equal(whole + 19.2 - shared, joined.Volume, 5e-3);
        Assert.Equal(whole - shared, cut.Volume, 5e-3);
        Assert.Equal(19.2 - shared, left.Volume, 5e-3);
        Assert.Equal(2, left.Solids().Count);
    }
}
