using Xunit.Abstractions;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// A chamfer by a distance and an angle is at that angle from its reference face whatever angle the faces meet at (OPS-A,
/// decision 3104). Before, the angle was turned into a second distance, the distance times its tangent (build123d's way),
/// which is that angle only where the faces meet at 90°: on a 60° edge, 30° asked gave 35.26°.
/// </summary>
public class ChamferAngleTests
{
    // An equilateral prism, 20 a side and 10 high: its upright edges are where faces meet at 60°
    private static Part Prism() =>
        Extrude(new Polygon(new Point3D(0, 0, 0), new Point3D(20, 0, 0), new Point3D(10, 10 * Math.Sqrt(3), 0)), 10).Value;

    private static Edge Upright(Part prism) =>
        prism.Edges().Single(e => e.Center().X < 1e-6 && e.Center().Y < 1e-6 && Math.Abs(e.Center().Z - 5) < 1e-6);

    // The side on y = 0 (the reference face)
    private static Face Floor(Part prism) => prism.Faces().Single(f => Math.Abs(f.Center().Y) < 1e-9 && Math.Abs(f.Center().Z - 5) < 1e-6);

    // The angle between two faces' planes, 0° to 90°
    private static double PlanesAngle(Face a, Face b)
    {
        double degrees = a.NormalAt().AngleTo(b.NormalAt()).Degrees;
        return Math.Min(degrees, 180 - degrees);
    }

    [Theory]
    [InlineData(30.0)]
    [InlineData(45.0)]
    [InlineData(50.0)]
    public void A_chamfer_by_an_angle_on_a_60_degree_edge_is_at_that_angle_from_its_reference_face(double degrees)
    {
        Part prism = Prism();
        Face floor = Floor(prism);
        Part made = Chamfer(prism, [Upright(prism)], 2, Angle.FromDegrees(degrees), floor).Value;

        // The chamfer's face is the new one: its plane is the asked angle from the floor's
        Face cut = made.Faces().Single(f => prism.Faces().All(o => PlanesAngle(o, f) > 1e-6));
        Assert.Equal(degrees, PlanesAngle(floor, cut), 9);

        // The triangle it takes, 2 along the floor, its other side by the sine rule: 2 sin a / sin (60° + a)
        double a = degrees * Math.PI / 180, other = 2 * Math.Sin(a) / Math.Sin(Math.PI / 3 + a);
        double removed = 10 * 0.5 * 2 * other * Math.Sin(Math.PI / 3);
        Assert.Equal(prism.Volume - removed, made.Volume, 1e-6 * made.Volume);
    }

    // Where the faces meet at 90°, the tangent's second distance and OCCT's AddDA make the same chamfer: the angle given now
    // goes to AddDA, and a right-angled edge's result is the one before, bit for bit (the same volume and the same vertices)
    [Theory]
    [InlineData(10.0)]
    [InlineData(30.0)]
    [InlineData(45.0)]
    [InlineData(60.0)]
    [InlineData(80.0)]
    public void On_a_right_angled_edge_the_angle_gives_exactly_what_the_tangent_gave(double degrees)
    {
        foreach (Part part in new Part[] { new Box(10, 10, 10), new Cylinder(5, 10) })
            RightAngled(part, degrees);
    }

    private void RightAngled(Part box, double degrees)
    {
        var top = box.Faces().OrderBy(Axis3D.ZAxis)[^1];
        var edges = top.Edges();
        // The second distance as the modelling layer made it before OPS-A
        Shape before = box.ChamferedOrThrow(1, 1 * Math.Tan(Angle.FromDegrees(degrees).Degrees * Constants.DegToRad), null, edges, top);
        Part now = Chamfer(box, edges, 1, Angle.FromDegrees(degrees), top).Value;
        Assert.Equal(before.Volume, now.Volume);
        var points = before.Vertices().Select(v => v.Center()).ToList();
        Assert.Equal(points.Count, now.Vertices().Count);
        double largest = now.Vertices().Max(v => points.Min(p => p.DistanceTo(v.Center())));
        Assert.Equal(0, largest);
        Output?.WriteLine(string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"{box.GetType().Name} {degrees}°: volume {before.Volume:R} before, {now.Volume:R} now, difference {now.Volume - before.Volume:G3}; largest vertex move {largest:G3}"));
    }

    // OPS-A review, B1: OCCT's AddDA failed on the equilateral prism's upright at 30° from its first face, where the chamfer's
    // face is square to the other face, at some lengths (3, 4.5, 5 and 6) and not at others. The same chamfer is built then by
    // its two distances, the second by the sine rule, so every length builds, at the angle asked
    [Theory]
    [InlineData(2.0)]
    [InlineData(3.0)]
    [InlineData(3.5)]
    [InlineData(4.0)]
    [InlineData(4.5)]
    [InlineData(5.0)]
    [InlineData(6.0)]
    [InlineData(8.0)]
    public void A_chamfer_square_to_the_other_face_builds_at_every_length_at_the_angle_asked(double distance)
    {
        Part prism = Prism();
        Edge upright = prism.Edges().Where(e => Math.Abs(e.Center().Z - 5) < 1e-6).First();
        Face reference = prism.Faces().First(f => f.Edges().Any(e => e.IsSame(upright)));
        var byAngle = prism.Shape.Chamfer([EdgeChamfer.DistanceAngle(upright, distance, Angle.FromDegrees(30), reference)]);
        Output?.WriteLine($"d = {distance}: OCCT's AddDA alone {(byAngle.IsSuccess ? "built" : "failed, " + byAngle.Error!.Code)}");

        Part made = Chamfer(prism, [upright], distance, Angle.FromDegrees(30), reference).Value;
        Face cut = made.Faces().Single(f => prism.Faces().All(o => PlanesAngle(o, f) > 1e-6));
        Assert.Equal(30, PlanesAngle(reference, cut), 9);
        // The triangle taken: the distance on the reference face, and half of it on the other (sin 30° / sin 90°)
        double removed = 10 * 0.5 * distance * (distance / 2) * Math.Sin(Math.PI / 3);
        Assert.Equal(prism.Volume - removed, made.Volume, 1e-9 * made.Volume);
    }

    // OPS-A review, S1: with the faces at 120°, a chamfer at 60° or more from one never meets the other, at any length: refused
    // before anything is built, as no solution, saying the largest angle that fits, where it said to try a smaller length
    [Theory]
    [InlineData(60.0)]
    [InlineData(75.0)]
    public void An_angle_that_with_the_faces_opening_reaches_180_degrees_is_no_solution(double degrees)
    {
        Part hexagon = Extrude(new RegularPolygon(10, 6), 5).Value;
        Edge upright = hexagon.Edges().Where(e => Math.Abs(e.Center().Z - 2.5) < 1e-6).First();
        var made = Chamfer(hexagon, [upright], 1, Angle.FromDegrees(degrees));
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.NoSolution, made.Error!.Code);
        Assert.Contains("its faces meet at 120°", made.Error.Message);
        Assert.Contains("less than 60°", made.Error.Message);
        Assert.Throws<ModelingException>(() => hexagon.Chamfer([upright], 1, Angle.FromDegrees(degrees)));

        // Under it, the chamfer is built at the angle asked
        Part built = Chamfer(hexagon, [upright], 1, Angle.FromDegrees(45)).Value;
        Assert.True(built.Volume < hexagon.Volume);
    }

    // OPS-A re-review, Rn2: just under the angle that fits, the chamfer's other side is longer than the face: the failure
    // gives the length and angle asked, and that side, where it named only the side as "a length"
    [Fact]
    public void A_chamfer_whose_other_side_runs_past_a_faces_end_is_built()
    {
        Part hexagon = Extrude(new RegularPolygon(10, 6), 5).Value;
        Edge upright = hexagon.Edges().Where(e => Math.Abs(e.Center().Z - 2.5) < 1e-6).First();
        // Its other side, 1 sin 59° / sin 1° = 49.114, runs past the 10 wide face's end onto the next, which turns away: built as if
        // the face went on (Kerf decision 3183), the hexagon less the side of the chamfer's line by the edge, 1258.79924825 by a
        // polygon clipped apart from Kerf
        Assert.Contains(Chamfer(hexagon, [upright], 1, Angle.FromDegrees(59)).Diagnostics, static d => d.IsError && d.Code == Kerf.Fillets.FilletDiagnostics.TooLarge); // but where it's asked to go on (89624)
        var made = Chamfer(hexagon, [upright], 1, Angle.FromDegrees(59), options: new Kerf.Fillets.ChamferOptions { NarrowFaces = Kerf.Fillets.NarrowFaceChamfer.Continue });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, d => d.Code == Kerf.Fillets.FilletDiagnostics.PastFaceEnd);
        Assert.Equal(1258.7992482520244, made.Value.Volume, 1e-6);
        Assert.True(made.Value.IsValid);
    }

    // Lane FF review 4, B1: a fin 40 x 2 x 10 whose far top edge is rounded 1, its near top edge chamfered at 45° from the top.
    // Where the length runs off the top onto the round, the angle is measured from the top's plane (Kerf decision 3604, the
    // owner's ruling; it was refused, 3200): the contact at the chord length on the round, the face through it at 45° down to the
    // wall. Worked by hand on the section: at 1.5 the contact (1.4943, 9.8693 from the fin's foot), the wall reached 1.625 down,
    // the piece taken the quadrilateral and the round's segment; ChFi3d alone measured from the round (+25.7 mm³ at 1.5), and the
    // retry by two distances built the chord chamfer at 42.5°
    [Theory]
    [InlineData(1.1, 767.0026032355852)]
    [InlineData(1.5, 739.7826738439716)]
    public void A_chamfer_by_an_angle_running_off_its_face_onto_a_tangent_round_is_measured_from_its_face(double length, double volume)
    {
        (Part fin, Edge near, Face top) = RoundedFin();
        var made = Chamfer(fin, [near], length, Angle.FromDegrees(45), top);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume, made.Value.Volume, 1e-5);
        Assert.True(made.Value.IsValid);
    }

    // On the top, it's built at the angle asked: 0.9 at 45° takes 0.9 x 0.9 / 2 along the 40
    [Fact]
    public void A_chamfer_by_an_angle_within_its_face_beside_a_tangent_round_is_built()
    {
        (Part fin, Edge near, Face top) = RoundedFin();
        Part built = Chamfer(fin, [near], 0.9, Angle.FromDegrees(45), top).Value;
        Assert.Equal(fin.Volume - 40 * 0.9 * 0.9 / 2, built.Volume, 4);
    }

    private static (Part Fin, Edge Near, Face Top) RoundedFin()
    {
        Part box = new Box(40, 2, 10);
        Edge far = box.Edges().Single(e => Math.Abs(e.Center().Y - 1) < 1e-9 && Math.Abs(e.Center().Z - 5) < 1e-9);
        Part fin = Fillet(box, [far], 1).Value;
        Edge near = fin.Edges().Single(e => Math.Abs(e.Center().Y + 1) < 1e-9 && Math.Abs(e.Center().Z - 5) < 1e-9);
        Face top = fin.Faces().Single(f => Math.Abs(f.Center().Z - 5) < 1e-9 && f.NormalAt().Z > 0.999);
        return (fin, near, top);
    }

    private readonly ITestOutputHelper? Output;

    public ChamferAngleTests(ITestOutputHelper output) => Output = output;
}
