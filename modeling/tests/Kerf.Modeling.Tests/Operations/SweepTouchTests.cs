// A section that reaches the centre of a bend, and not past it, pinches the sweep to a point or a line on the bend's axis
// (a horn torus on an arc): a valid solid, which native OCCT's MakePipe builds and Kerf refused as modeling.sweep-too-tight
// (SolidCraft oracle case 50). It now builds, held to Pappus's theorems for its volume and area, its mesh closing on the same
// volume; a section past the centre by more than the tolerance is still refused (kernel decision 92701).
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepTouchTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private const double Rho = 10;

    // The bend: an arc of radius 10 about the Z axis in the XY plane, from (10, 0, 0) where its tangent is +Y; a full turn is
    // a closed circle
    private static IShape1D Bend(double degrees) => new CenterArc(Point3D.Origin, Rho, Angle.FromDegrees(0), Angle.FromDegrees(degrees));

    // The section's plane at the arc's start: local x along world +X (away from the centre, so the centre is at local x = −10),
    // its normal the tangent, +Y
    private static readonly Placement Start = Placement.FromFrame(new Frame3D(P(Rho, 0, 0), new Direction3D(new Vector3D(0, 1, 0)), new Direction3D(new Vector3D(1, 0, 0))));

    private static Sketch Polygon(params (double X, double Y)[] points) =>
        FillOutline([.. points.Select((p, i) => (IShape)new Line(P(p.X, p.Y), P(points[(i + 1) % points.Length].X, points[(i + 1) % points.Length].Y)))]).Value;

    // Each profile reaches local x = −10 + gap, its area, its centroid's local x, and its outline's edges as (length, the
    // local x of the edge's centroid): Pappus's theorems give the volume as the area times the centroid's path and the
    // swept area as each edge's length times its centroid's path
    internal static (Sketch Profile, double Area, double Cx, (double Length, double Cx)[] Edges) Profile(string name, double gap = 0) => name switch
    {
        // A disc of the bend's radius, centred on the path
        "circle" => (Placement.Translation(gap / 2, 0, 0) * new Circle(Rho - gap / 2), Math.PI * Sq(Rho - gap / 2), gap / 2,
                     [(2 * Math.PI * (Rho - gap / 2), gap / 2)]),
        // A rectangle 14 across and 6 high whose inner side lies along the bend's axis: it sweeps to a line
        "rectangle" => (Polygon((-Rho + gap, -3), (4, -3), (4, 3), (-Rho + gap, 3)), (14 - gap) * 6, (-Rho + gap + 4) / 2,
                        [(14 - gap, (-Rho + gap + 4) / 2), (6, 4), (14 - gap, (-Rho + gap + 4) / 2), (6, -Rho + gap)]),
        // A disc of radius 4 off the path, centred at local (−6, 2)
        "off-centre" => (Placement.Translation(-6 + gap, 2, 0) * new Circle(4), 16 * Math.PI, -6 + gap, [(8 * Math.PI, -6 + gap)]),
        // A square turned 45°, half-diagonal 3, its corner on the axis
        "diamond" => (Polygon((-Rho + gap, 0), (-Rho + gap + 3, -3), (-Rho + gap + 6, 0), (-Rho + gap + 3, 3)), 18, -Rho + gap + 3,
                      [.. Enumerable.Range(0, 4).Select(i => (3 * Math.Sqrt(2), i < 2 ? -Rho + gap + 1.5 : -Rho + gap + 4.5))]),
        _ => throw new ArgumentException(name),
    };

    private static double Sq(double x) => x * x;

    public static TheoryData<string, double> Touching()
    {
        var data = new TheoryData<string, double>();
        foreach (string profile in new[] { "circle", "off-centre", "diamond" })
            foreach (double degrees in new[] { 45.0, 90, 180, 270, 360 })
                data.Add(profile, degrees);
        // a full turn of the rectangle is a cylinder, its side on the axis inside it
        data.Add("rectangle", 360);
        return data;
    }

    // The volume enclosed by a mesh, by the divergence theorem
    private static double MeshVolume(ModelShape shape)
    {
        var (vertices, triangles) = shape.Tessellate(0.01).Value;
        double volume = 0;
        foreach (var (a, b, c) in triangles)
        {
            Vector3D pa = vertices[a] - Point3D.Origin, pb = vertices[b] - Point3D.Origin, pc = vertices[c] - Point3D.Origin;
            volume += pa.Dot(pb.Cross(pc)) / 6;
        }

        return volume;
    }

    // Held to Pappus, with its mesh's volume, and valid
    private static void HoldsPappus(Swept<Part> swept, string name, double degrees, double gap = 0)
    {
        var (_, area, cx, edges) = Profile(name, gap);
        double turn = degrees * Math.PI / 180;
        double volume = area * (Rho + cx) * turn;
        double surface = edges.Sum(e => e.Length * (Rho + e.Cx)) * turn + (degrees < 360 ? 2 * area : 0);
        var part = swept.Shape;
        Assert.True(part.IsValid, $"{name} {degrees}°");
        Assert.Equal(volume, part.Volume, volume * 1e-6);
        Assert.Equal(surface, part.Area, surface * 1e-6);
        Assert.Equal(volume, MeshVolume(part), volume * 2e-3);
    }

    // SolidCraft's oracle case 50: a disc of radius 5 up 20, round a quarter bend of radius 5 and 20 along +X. Native OCCT
    // builds it valid, its volume and area within 1e-6 of Pappus: π r² L and 2π r L + 2π r², L = 40 + 5π/2
    [Fact]
    public void The_oracle_s_sweep_reaching_the_bend_s_centre_builds()
    {
        double s = Math.Sqrt(0.5);
        var path = ConnectEdges(new List<IShape1D>
        {
            new Line(P(0, 0, 0), P(0, 0, 20)),
            new ThreePointArc(P(0, 0, 20), P(5 - 5 * s, 0, 20 + 5 * s), P(5, 0, 25)),
            new Line(P(5, 0, 25), P(25, 0, 25)),
        }).Value[0];
        var swept = Sweep(new Circle(5), (IShape1D)(ModelShape)path);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var part = swept.Value.Shape;
        double length = 40 + 2.5 * Math.PI;
        Assert.True(part.IsValid);
        Assert.Equal(5, part.Faces().Count);
        Assert.Equal(Math.PI * 25 * length, part.Volume, 1e-6 * Math.PI * 25 * length);
        Assert.Equal(2 * Math.PI * 5 * length + 50 * Math.PI, part.Area, 1e-6 * 1660);
        Assert.Equal(Math.PI * 25 * length, MeshVolume(part), 2e-3 * Math.PI * 25 * length);
        // the oracle's centre of mass: the bend's at (R² + r²/4)/R sinc(π/4) along its bisector from (5, 0, 20)
        var centre = part.Center(CenterOf.Mass)!.Value;
        Assert.Equal(6.43666, centre.X, 1e-4);
        Assert.Equal(0, centre.Y, 1e-9);
        Assert.Equal(18.5633, centre.Z, 1e-4);
        Assert.Equal(1, swept.Value.Report.TightestRatio);
        Assert.Equal(5, swept.Value.Report.TightestRadius, 1e-9);
    }

    [Theory]
    [MemberData(nameof(Touching))]
    public void A_section_reaching_the_bend_s_centre_builds(string name, double degrees)
    {
        var swept = Sweep(Start * Profile(name).Profile, Bend(degrees));
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(1, swept.Value.Report.TightestRatio);
        HoldsPappus(swept.Value, name, degrees);
    }

    // An open bend of the rectangle, whose inner side lies along the axis and sweeps to a line, isn't built: the swept
    // build fails on the side's surface of radius 0, loudly, as it does for a side a millionth off the axis (a cylinder of
    // radius 1e-6), and as it did before; it isn't refused as a fold
    [Theory]
    [InlineData(0.0)]
    [InlineData(1e-6)]
    public void A_rectangle_s_side_on_the_axis_of_an_open_bend_fails_loudly(double gap)
    {
        foreach (double degrees in new[] { 45.0, 90, 180, 270 })
        {
            var swept = Sweep(Start * Profile("rectangle", gap).Profile, Bend(degrees));
            Assert.True(swept.IsFailure, $"{degrees}°");
            Assert.NotEqual(ModelingDiagnostics.SweepTooTight, swept.Error!.Code);
        }
    }

    // A hair inside the centre builds as it did, its ratio under 1: a circle by a millionth of the radius, which the
    // support's polygons (within a millionth of the reach above it) had refused; the straight
    // sections, whose support is exact, at a thousandth (the rectangle at a millionth fails, as before: see above); the
    // diamond's corner within a hair of the axis, its path a circle shorter than the vertex's tolerance, which had failed as
    // engine.null-object reading the degenerate edge's missing curve
    [Theory]
    [InlineData("circle", 1e-5)]
    [InlineData("circle", 1e-6)]
    [InlineData("rectangle", 1e-3)]
    [InlineData("diamond", 1e-3)]
    [InlineData("diamond", 1e-5)]
    [InlineData("diamond", 1e-6)]
    [InlineData("diamond", 2e-7)]
    [InlineData("off-centre", 1e-6)]
    public void A_hair_inside_the_centre_builds(string name, double gap)
    {
        var swept = Sweep(Start * Profile(name, gap).Profile, Bend(90));
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Report.TightestRatio < 1);
        HoldsPappus(swept.Value, name, 90, gap);
    }

    // A hair past it folds the sweep through itself and is still refused, by more than the tolerance (1e-7)
    [Theory]
    [InlineData("circle", 3e-7, 90.0)]
    [InlineData("circle", 1e-6, 90.0)]
    [InlineData("circle", 1e-3, 90.0)]
    [InlineData("circle", 1e-6, 360.0)]
    [InlineData("rectangle", 1e-6, 90.0)]
    [InlineData("off-centre", 1e-6, 180.0)]
    [InlineData("diamond", 1e-6, 90.0)]
    public void A_hair_past_the_centre_is_refused(string name, double past, double degrees)
    {
        var swept = Sweep(Start * Profile(name, -past).Profile, Bend(degrees));
        Assert.Equal(ModelingDiagnostics.SweepTooTight, swept.Error?.Code);
        Assert.Contains("past the centre", swept.Error!.Message, StringComparison.Ordinal);
        Assert.True(swept.Error.TryGetValue("extent", out double extent));
        Assert.True(extent > Rho + 1e-7, $"{extent}");
    }

    // Under an up direction the frame's turning isn't known, so a touch can't be proved and is refused, as unproved
    [Fact]
    public void A_touch_under_an_up_direction_is_refused_as_unproved()
    {
        var swept = Sweep(Start * Profile("circle").Profile, Bend(90), new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        Assert.Equal(ModelingDiagnostics.SweepTooTight, swept.Error?.Code);
        Assert.Contains("couldn't be proved", swept.Error!.Message, StringComparison.Ordinal);
    }

    // Within the tolerance (1e-7) of the centre, either side, is at it: the torus's tube wider than its radius by 5e-8 is a
    // horn torus to the tolerance; the diamond's corner past the axis by the tolerance itself (sweep-too-tight before
    // decision 92701, then engine.null-object in the build), and its corner 1e-8 and 1e-7 inside it (engine.null-object)
    [Theory]
    [InlineData("circle", -5e-8)]
    [InlineData("circle", 5e-8)]
    [InlineData("diamond", -5e-8)]
    [InlineData("diamond", -1e-7)]
    [InlineData("diamond", 1e-8)]
    [InlineData("diamond", 1e-7)]
    public void Within_the_tolerance_of_the_centre_is_at_it(string name, double gap)
    {
        var swept = Sweep(Start * Profile(name, gap).Profile, Bend(90));
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.Equal(1, swept.Value.Report.TightestRatio);
        HoldsPappus(swept.Value, name, 90, gap);
    }

    // Review 2: a closed turn of the diamond whose corner is within a hair of the axis: the corner's path, collapsed to its
    // vertex, is a circle about the axis on the next face, and the vertex's tolerance now holds the whole of it (1.1 times
    // its diameter), not only its ends, which lie on the vertex. Cutting away the half beyond the plane x = 0 must give half
    // the volume or fail loudly: at 1e-6 the Boolean fails, saying the edges it lost (it threw "Intersecting wires" with the
    // vertex's tolerance at 1e-7); at 1e-5 and 1e-4, where the corner's path isn't collapsed, it gives half. Fitted to 1e-5
    // (decision 93201) the micro-edge rule (BuildEdge, judged at the edge's tolerance, the fit) no longer collapses it: the path is
    // a real circle edge (radius 1e-5, length 6.3e-5), and the vertex lies on it and on both cones (measured: 2e-21 and 0
    // off), so its 1e-7 is honest; fitted to 1e-4 that path was collapsed and its vertex held 2.2e-5
    [Theory]
    [InlineData(1e-6, 1e-7)]   // fitted by the sweep rule (part term, 3.6e-6 here; decision 97805) the path is no longer collapsed: 2.2e-6 at 1e-5
    [InlineData(1e-5, 1e-7)]
    [InlineData(1e-4, 1e-7)]
    public void A_closed_turn_of_a_corner_a_hair_from_the_axis_holds_its_path_and_cuts_in_half_or_says_not(double gap, double tolerance)
    {
        var swept = Sweep(Start * Profile("diamond", gap).Profile, Bend(360));
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var part = swept.Value.Shape;
        Assert.True(part.IsValid);
        double volume = 18 * (3 + gap) * 2 * Math.PI;
        Assert.Equal(volume, part.Volume, volume * 1e-9);
        Assert.Equal(tolerance, ((Kerf.Topology.Shape)part).AllVertices().Max(v => v.Tolerance), tolerance * 1e-3);
        var half = part.Subtract(new Box(100, 100, 100, Placement.Translation(50, 0, 0)));
        if (gap >= 1e-5)
        {
            Assert.True(half.IsSuccess, half.Error?.Message);
        }

        if (half.IsSuccess)
        {
            Assert.True(half.Value.IsValid);
            Assert.Equal(volume / 2, half.Value.Volume, volume * 1e-9);
        }
        else
        {
            Assert.NotNull(half.Error!.Code.Value);
        }
    }

    // Under a rail the frame's turning isn't known and the whole reach R stands for the reach towards the centre: a section
    // of lines whose whole reach is the radius (the diamond: its corner on the axis, its far corner 4 out, 3 up or down) is
    // proved by κ·R within the tolerance of 1, and builds, its volume within the rail frame's own fit (2.6e-6 of it)
    [Theory]
    [InlineData(0.0)]
    [InlineData(-5e-8)]
    public void A_touch_under_a_rail_whose_whole_reach_is_the_radius_builds(double gap)
    {
        var rail = new CenterArc(P(0, 0, 5), Rho, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var swept = Sweep(Start * Profile("diamond", gap).Profile, Bend(90), new ModelSweepOptions { Frame = ModelSweepFrame.Rail(rail) });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        double expected = 18 * (3 + gap) * Math.PI / 2;
        Assert.Equal(expected, swept.Value.Shape.Volume, expected * 1e-5);
    }
}
