using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>Fillets along the root of a twisted lofted blade on a drum, whose strips meet at corners that hardly turn (kernel decision 4080).</summary>
public class FilletLoftRootTests
{
    private static Placement Turned(double x, double y, double z) => Placement.Rotation(Angle.FromDegrees(x), Angle.FromDegrees(y), Angle.FromDegrees(z));

    // An ellipse square to X at x = r, turned by `turn` less `twist` over the blade's length; its half axes from `wide` and `thick`
    private static Sketch Oval(double r, double turn, double twist, double wide, double wider, double thick)
    {
        double t = (r - 9) / 55;
        return (Sketch)(Placement.Translation(r, 0, 0) * Turned(0, 90, 0) * Turned(0, 0, turn - twist * t) * new Ellipse(wide + wider * t, thick - 0.7 * t));
    }

    private static Part Lofted(double[] at, double turn, double twist, double wide, double wider, double thick) =>
        Loft(at.Select(r => Oval(r, turn, twist, wide, wider, thick)).ToArray()).Value.Part;

    // The edges of the whole that lie on both parts
    private static Edge[] Root(Part whole, Part host, Part body) =>
        [.. whole.Edges().Where(e => new[] { 0.1, 0.37, 0.5, 0.81 }.All(u => On(host, e.PositionAt(u)) && On(body, e.PositionAt(u))))];

    private static bool On(Part part, Point3D p) => part.Faces().Any(f => f.DistanceTo(p) < 1e-4);

    private static (Part Part, Edge[] Root) Blade()
    {
        Part part = (Part)new Cylinder(14, 16) + Lofted([9, 22, 36, 50, 64], 138, 30, 8, 11, 1.5);
        Edge[] root = [.. part.Edges().Where(static e => Enumerable.Range(0, 5).All(i => e.PositionAt(i / 4.0) is var p && Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 14) < 1e-3 && Math.Abs(p.Z) < 7.95)
                                                         && Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) < e.Length - 1e-6)];
        Assert.Equal(8, root.Length);
        return (part, root);
    }

    // The volumes are 0.13.1's, whose rounds were held to a ball at rest on the drum and the blade: on it to 0.001 of the radius but for a patch of 0.006 mm2
    [Theory]
    [InlineData(0.2, 0.283846)]
    [InlineData(0.5, 1.767973)]
    [InlineData(1.0, 7.033887)]
    public void The_whole_root_of_a_twisted_blade_is_rounded(double radius, double added)
    {
        (Part part, Edge[] root) = Blade();
        Result<Part> rounded = Fillet(part, root, radius);
        Part made = rounded.Value;
        Assert.True(made.IsValid);
        Assert.Equal(added, made.Volume - part.Volume, 2e-5 * radius);
        // One corner of three edges is filled where its mitre wasn't found, and says so; it's off the ball by about 0.0001 of the radius
        Diagnostic patched = Assert.Single(rounded.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
        Assert.True(patched.TryGetValue("off", out double off));
        Assert.InRange(off, 0, 0.001 * radius);
    }

    [Fact]
    public void The_largest_round_of_a_twisted_blades_root_is_found()
    {
        (Part part, Edge[] root) = Blade();
        // Linux finds 1.364, less than the most that fits; for 0.15.0
        Assert.InRange(part.FindMaximumFilletRadius(root).Value, OperatingSystem.IsWindows() ? 1.45 : 1.36, 1.6);
    }

    [Fact]
    public void A_corner_that_isnt_closed_says_where_and_why()
    {
        Part host = (Part)new Cone(16, 12, 20), blade = Lofted([9, 25, 45, 64], 60, 45, 5, 6, 2), part = (Part)(host + blade);
        Result<Part> made = Fillet(part, Root(part, host, blade), 0.2);
        Assert.StartsWith("The fillet couldn't be built at the corner at (14.0196, 4.35019, -3.39486), where 2 edges that are rounded meet: ", made.Error!.Message);
        Assert.DoesNotContain("error: )", made.Error.Message);
    }

    // Two lofts end to end, joined at x = 13.2 inside a slab whose face is at 15: 0.13.1 refused it too, as it isn't right
    [Fact]
    public void A_patch_in_a_mitres_place_that_cant_be_held_to_the_ball_is_refused_with_its_reason()
    {
        Part host = (Part)(Placement.Translation(13, 0, 0) * new Box(4, 40, 40));
        Part blade = (Part)(Lofted([9, 13.2], 138, 30, 5, 11, 1.5) + Lofted([13.2, 30, 64], 138, 30, 5, 11, 1.5)), part = (Part)(host + blade);
        Result<Part> made = Fillet(part, Root(part, host, blade), 0.5);
        Assert.Contains("is wrong where two of them meet at a corner, at (15, 4.52874, 4.16027): the two rounds' meeting wasn't found", made.Error!.Message);
    }

    // The part can't be put together round this patch, where the engine throws: the message was "the operation failed"
    [Fact]
    public void A_corner_whose_patch_the_part_cant_be_joined_to_says_where()
    {
        Part host = (Part)new Cylinder(14, 30), blade = Lofted([9, 25, 45, 64], 150, 60, 4, 4, 2.5), part = (Part)(host + blade);
        Result<Part> made = Fillet(part, Root(part, host, blade), 0.2);
        Assert.Contains("is wrong where two of them meet at a corner, at (", made.Error!.Message);
        Assert.Contains("the two rounds' meeting wasn't found", made.Error.Message);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Message.Contains("the operation failed", StringComparison.Ordinal));
    }

    // A face of this one narrows to a point where the kernel puts a vertex in: what was said of the corner was lost with that
    [Fact]
    public void A_patch_in_a_mitres_place_is_said_where_a_face_is_split_too()
    {
        Part host = Extrude((Sketch)(Placement.Translation(0, 0, -25) * (Sketch)FillOutline(new Polyline(new Point3D(4, -30, 0), new Point3D(14 - 4.490215314780462, -30, 0),
            new Point3D(14, -0.8927013370640117, 0), new Point3D(14 - 0.9187325168953894, 30, 0), new Point3D(4, 30, 0), new Point3D(4, -30, 0))).Value), 50).Value;
        Sketch Section(double x)
        {
            double t = (x - 9) / 55, lean = 0.008299965950800098 * (x - 9);
            return (Sketch)(Placement.Translation(x, 0, 0) * Turned(0, 90, 0) * Placement.Translation(lean, lean * 0.5, 0) * Turned(0, 0, 150.69505600756736 + 48.576562101289895 * t)
                            * new Ellipse(3.960664281137597 + 4.808956424151061 * t, 2.724992421048224 * (1 - 0.4 * t)));
        }
        Part blade = Loft(new double[] { 9, 36, 64 }.Select(Section).ToArray()).Value.Part, whole = (Part)(host + blade);
        int[] root = [.. Root(whole, host, blade).Select(e => whole.Edges().ToList().FindIndex(o => o.IsSame(e)))];
        Part part = (Part)(Placement.Translation(207.97697720489327, 30, 7) * Turned(288.3840147817433, 320.27192689491056, 201.5247100039966) * whole.Scaled(0.1));
        Result<Part> made = Fillet(part, root.Select(i => part.Edges().ElementAt(i)), 0.02);
        Assert.True(made.Value.IsValid);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
    }

    // A post 16 by 10, or a hole, lofted straight through or onto a slab 8 thick or a drum of radius 20 that leans
    private static (Part Part, Edge[] Root) Leaning(string host, double x, double y, bool hole)
    {
        bool slab = host == "slab";
        Part on = slab ? (Part)(Turned(x, y, 0) * new Box(60, 60, 8)) : (Part)(Turned(90 + x, y, 0) * new Cylinder(20, 60));
        double from = hole ? -10 : slab ? 0 : 12, to = hole ? 30 : from + 40;
        Part body = Loft(new[] { from, to }.Select(static z => (Sketch)(Placement.Translation(0, 0, z) * new Rectangle(16, 10))).ToArray()).Value.Part;
        Part part = (Part)(hole ? on - body : on + body);
        Edge[] root = [.. Root(part, on, body).Where(static e => e.PositionAt(0.5).Z > 0)];
        Assert.Equal(4, root.Length);
        return (part, root);
    }

    // Each corner is a patch that a ball rolling about the post's upright edge would leave elsewhere, by 0.02 to 0.06 of the radius (decision
    // 4082): built as 0.13.1 built it, and said. `off` is the most, by points of every patch
    [Theory]
    [InlineData("slab", 0, 15, false, 0.25, 0.7620789, 0.055)]
    [InlineData("slab", 0, 15, false, 1.0, 12.45184, 0.055)]
    [InlineData("drum", 15, 20, false, 1.0, 9.2756, 0.034)]
    [InlineData("drum", 15, 20, false, 2.0, 36.89397, 0.041)]
    [InlineData("slab", 0, 15, true, 1.0, -12.46088, 0.055)]
    public void A_corner_up_to_a_tenth_of_the_radius_off_is_built_and_said(string host, double x, double y, bool hole, double radius, double changes, double off)
    {
        (Part part, Edge[] root) = Leaning(host, x, y, hole);
        Result<Part> made = Fillet(part, root, radius);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(changes, made.Value.Volume - part.Volume, 1e-4 * radius * radius);
        Diagnostic[] said = [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.CornerPatched)];
        Assert.NotEmpty(said);
        Assert.All(said, static d => Assert.Contains("where 3 edges meet and 2 of them are rounded, isn't held to the radius: it is filled with a smooth patch, which is about ", d.Message));
        double most = said.Max(d => d.TryGetValue("off", out double o) ? o : double.NaN);
        Assert.InRange(most / radius, 0.9 * off, 1.1 * off);
    }

    // By the ball's normals the patch is 0.13 of the radius off, and as much at any radius
    [Theory]
    [InlineData(0.25)]
    [InlineData(2.0)]
    public void A_corner_more_than_a_tenth_of_the_radius_off_is_refused_without_advising_a_smaller_one(double radius)
    {
        (Part part, Edge[] root) = Leaning("slab", 15, 20, false);
        Result<Part> made = Fillet(part, root, radius);
        Assert.Contains("(0.13 of the radius) off what a ball rolling along the edges leaves", made.Error!.Message);
        Assert.Contains("A smaller radius helps only where the faces there curve", made.Error.Message);
        Assert.DoesNotContain("try a smaller radius", made.Error.Message, StringComparison.OrdinalIgnoreCase);
    }

    // A post or a hole lofted through a slab that leans, some with a groove, a rod, a ball or a block beside it: a corner filled with a patch was said to be
    // that and to be mitred too, the one with a figure and the other with none
    [Theory]
    [InlineData(158)]
    [InlineData(1335)]
    [InlineData(1345)]
    public void A_corner_filled_with_a_patch_is_said_once(int seed)
    {
        static Sketch Section((double X, double Y)[] at, double scale, double x, double y, double z) => (Sketch)(Placement.Translation(x, y, z)
            * (Sketch)FillOutline(new Polyline([.. at.Append(at[0]).Select(p => new Point3D(p.X * scale, p.Y * scale, 0))])).Value);
        (double tiltX, double tiltY, double radius) = seed switch
        {
            158 => (-0.9864322631556668, -14.890022656363445, 2.0485637608561533),
            1335 => (-5.61249675024883, 4.824494657490632, 2.117262578062279),
            _ => (1.306248355333807, 7.357545182741038, 0.3004687025985896),
        };
        Placement lean = Turned(tiltX, tiltY, 0);
        Part slab = (Part)(lean * new Box(90, 90, 12)), body, part;
        if (seed == 158)
        {
            (double, double)[] at = [(-8.62383262935273, -4.277398537507932), (8.62383262935273, -4.277398537507932), (2.9910725159529, 4.277398537507932)];
            const double x = -8.555444161666298, y = -2.564172731975174;
            body = Loft([Section(at, 1, 0, 0, -30), Section(at, 1, x / 2, y / 2, 0), Section(at, 1, x, y, 30)]).Value.Part;
            part = (Part)(slab - body);
        }
        else if (seed == 1335)
        {
            (double, double)[] at = [(-10.215186704516032, -7.56250998403994), (10.215186704516032, -7.56250998403994), (10.215186704516032, 7.56250998403994), (-10.215186704516032, 7.56250998403994)];
            body = Loft([Section(at, 1, 0, 0, 0), Section(at, 0.6412487096578109, 0, 2.9934297748810756, 40)]).Value.Part;
            const double deep = 2.0801583691873393, thick = 1.0247164722647129, along = 1.9766005754734393;
            const double groove = 10.215186704516032 + 4.1192448537886355 + deep, rod = 10.215186704516032 + 2.3708815342145417;
            part = (Part)(slab + body - (Part)(lean * Placement.Translation(0, 0, 6) * Turned(0, 0, 137.97822428773074) * Placement.Translation(0, groove, 0) * new Box(100, 2 * deep, 4.457327426577605)));
            part = (Part)(part + (Part)(lean * Placement.Translation(rod * Math.Cos(along), rod * Math.Sin(along), 0) * new Cylinder(thick, 40)));
        }
        else
        {
            (double, double)[] at = [(-8.47424663718522, -6.810471848496456), (8.47424663718522, -6.810471848496456), (-0.6800402652844975, 6.810471848496456)];
            body = Loft([Section(at, 1, 0, 0, -30), Section(at, 1, 0, 0.3869554728208833, 30)]).Value.Part;
            const double ball = 8.47424663718522 + 3.4559741465169815, block = 8.47424663718522 + 2.5881773010306883, one = 5.168421116046804, other = 3.9774488673999207, wide = 2.022873853809607;
            part = (Part)(slab - body + (Part)(lean * Placement.Translation(ball * Math.Cos(one), ball * Math.Sin(one), 6) * new Sphere(1.1359022390730225)));
            part = (Part)(part + (Part)(lean * Placement.Translation(block * Math.Cos(other), block * Math.Sin(other), 6) * Turned(0, 0, 74.20525879329315) * new Box(2 * wide, 2 * wide, 4.787305838329394)));
        }
        Vector3D up = new(Point3D.Origin, (lean * Placement.Translation(0, 0, 1)).Origin);
        Edge[] root = [.. Root(part, slab, body).Where(e => new[] { 0.1, 0.5, 0.81 }.All(u => Math.Abs(new Vector3D(Point3D.Origin, e.PositionAt(u)).Dot(up) - 6) < 1e-5))];
        Result<Part> made = Fillet(part, root, radius);
        Assert.True(made.Value.IsValid);
        Diagnostic[] said = [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.CornerPatched)];
        Assert.True(said.Length >= 3);
        Assert.Equal(said.Length, said.Select(static d => d.Shapes[0].As<Vertex>().Point).Distinct().Count());
        Assert.All(said, static d => Assert.True(d.Message.Contains("the patch can fold slightly", StringComparison.Ordinal) != d.Message.Contains("are mitred there", StringComparison.Ordinal)));
    }

    // The corner past a tenth is the reason, not one of those that would have been kept
    [Fact]
    public void The_reason_is_the_corner_that_is_too_far_off()
    {
        (Part part, Edge[] root) = Leaning("drum", 0, 15, true);
        Assert.Contains("(0.14 of the radius) off", Fillet(part, root, 0.5).Error!.Message);
    }

    [Fact]
    public void An_extruded_posts_root_keeps_its_exact_corners()
    {
        Part part = (Part)(new Box(60, 60, 8) + Extrude(new Rectangle(16, 10), 40).Value);
        Edge[] root = [.. part.Edges().Where(static e => Math.Abs(e.PositionAt(0.5).Z - 4) < 1e-9 && Math.Abs(e.PositionAt(0.5).X) < 9 && Math.Abs(e.PositionAt(0.5).Y) < 6)];
        Assert.Equal(4, root.Length);
        Result<Part> made = Fillet(part, root, 1);
        // The section along the edges, and turned about the corners a quarter each: its centroid is 0.2234 from the wall
        const double section = 1 - Math.PI / 4;
        Assert.Equal(52 * section + 2 * Math.PI * (5.0 / 6 - Math.PI / 4), made.Value.Volume - part.Volume, 1e-6);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
    }

    // A round's end that nothing closed, though nothing said so: the message was "the operation failed", of a program error (decision 4083)
    [Fact]
    public void A_round_whose_end_nothing_closes_says_where()
    {
        const double wide = 6.3062911354034625, thick = 2.373179707291154, turn = 91.68824241109576, twist = -54.71482889480648, lean = 0.04275878825819063;
        Sketch Section(double x) => (Sketch)(Placement.Translation(x, 0, 0) * Turned(0, 90, 0) * Placement.Translation(lean * (x - 9), lean * (x - 9) * 0.5, 0) * Turned(0, 0, turn - twist * (x - 9) / 55)
            * (Sketch)FillOutline(new Spline([new Point3D(wide, 0, 0), new Point3D(wide * 0.3, thick, 0), new Point3D(-wide, thick * 0.2, 0), new Point3D(-wide * 0.2, -thick * 0.7, 0)], periodic: true)).Value);
        Part host = (Part)(Placement.Translation(11, 0, 0) * new Box(6, 44, 44)), body = Loft(new double[] { 9, 22, 36, 50, 64 }.Select(Section).ToArray()).Value.Part, part = (Part)(host + body);
        Result<Part> made = Fillet(part, Root(part, host, body), 3);
        Assert.Contains("The fillet couldn't be built at the corner at (14, 6.1963, 0.887498), where 2 edges that are rounded meet", made.Error!.Message);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code.Value.StartsWith("engine.", StringComparison.Ordinal));
    }
}
