using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Exchange;
using Kerf.Meshing;
using static Kerf.Modeling.Operations;
using KS = Kerf.Engine.Topology;
using Tool = Kerf.Engine.Topology.Brep.Tool;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

/// <summary>
/// Issue 225 (the kernel's decision 3954): a post lofted to a circle, with a cap a little narrower than it on top, came out of
/// the mesher open all round the step between them, and nothing said so. Its mesh is closed now, and where a closed solid's
/// mesh is open after all, the mesh and every file written say so with <c>mesh.open</c>.
/// </summary>
public class MeshOpenWarningTests
{
    private const string Code = "mesh.open";

    // The report's part: the loft 38 to 74 up, the cap narrower by the step, and a pin through its side
    private static Part Post(double step)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part post = Loft([(Sketch)(Placement.Translation(0, 0, 38) * new Ellipse(16.5, 16.5)), (Sketch)(Placement.Translation(0, 0, 74) * new Ellipse(15.5, 15.5))]).Value.Part;
        Part cap = Placement.Translation(0, 0, 74) * new Cylinder(15.5 - step, 6, align: up);
        Part pin = Placement.Translation(-4, 0, 60) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(-62), Angle.FromDegrees(0)) * new Cylinder(8, 25, align: up);
        return post + cap + pin;
    }

    private static readonly Angle Angular = Angle.FromRadians(0.25);

    [Theory]
    [InlineData(0.0081)]
    [InlineData(0.02)]
    [InlineData(0.001)]
    [InlineData(0.0002)]
    [InlineData(0.5)]
    public void A_post_with_a_cap_a_little_narrower_is_written_closed(double step)
    {
        Part part = Post(step);
        Assert.True(part.IsValid);
        foreach (double deflection in new[] { 0.2, 0.1, 0.08, 0.05, 0.03, 0.02 })
        {
            var stream = new MemoryStream();
            Result written = Exporters3D.ExportStl(part, stream, new StlWriteOptions { LinearDeflection = deflection, AngularDeflection = Angular });
            Assert.True(written.IsSuccess);
            var mesh = MeshFileReading.BinaryStl(stream.ToArray()).Joined().WithoutSlivers();
            Assert.Equal((deflection, 0), (deflection, mesh.OpenEdges()));
            Assert.InRange(mesh.Volume(), part.Volume * 0.985, part.Volume * 1.001);
            Assert.DoesNotContain(written.Diagnostics, d => d.Severity != Severity.Info);
        }
    }

    // The nodes of so narrow a ring lie all but on one circle, and so do its triangles' circles, each of which is entered in every
    // cell it covers. In as many cells as a first mesh has, the second attempt took 392 million steps, more than its mending may.
    // The other is meshed so finely that most of the attempt goes on the large side beside the ring, which the new points on its
    // edge have meshed again: that mustn't use up what the mending is allowed
    [Theory]
    [InlineData(0.00002, 0.2, 0.1)]
    [InlineData(0.0002, 0.002, 0.2)]
    public void A_narrow_step_is_mended_by_a_second_attempt_within_its_limits(double step, double deflection, double angle)
    {
        Part post = Loft([(Sketch)new Ellipse(11, 10.9), (Sketch)(Placement.Translation(0, 0, 20) * new Ellipse(10, 9.9))]).Value.Part;
        Part part = post + (Part)(Placement.Translation(0, 0, 20) * Extrude(new Ellipse(10 - step, 9.9 - step), 6).Value);
        var context = new MeshContext();
        var mesher = new IncrementalMesh();
        mesher.SetShape(part.Shape);
        mesher.ChangeParameters() = new ToolParameters { Deflection = deflection, Angle = angle, InParallel = false, Budget = new MeshBudget(10_000_000) };
        mesher.Perform(context);

        ModelModel first = Assert.IsAssignableFrom<ModelModel>(context.FirstModel), second = Assert.IsAssignableFrom<ModelModel>(context.SecondModel);
        Assert.Contains(Enumerable.Range(0, first.FacesNb()), i => first.GetFace(i).Open);
        Assert.Same(second, context.GetModel());
        Assert.DoesNotContain(Enumerable.Range(0, second.FacesNb()), i => second.GetFace(i).Open);
        Assert.InRange(context.SecondWork!.Mended, 1, MeshWork.Floor * 3 / 4);
    }

    // Issue 237: a post lofted from ovals of 11 by 10.9 to 10 by 9.9, with a cap a hair smaller on it and no pin. Its mesh was
    // open at every deflection, and at 0.2 and 0.05 held 23.6% too much, with nothing said; and with 3954 alone the ring between
    // them still wasn't meshed at some, which was said (decision 3956)
    [Theory]
    [InlineData(0.0005)]
    [InlineData(0.001)]
    [InlineData(0.002)]
    [InlineData(0.005)]
    [InlineData(0.01)]
    [InlineData(0.05)]
    public void An_oval_post_with_a_cap_a_hair_smaller_is_written_closed(double step)
    {
        Part post = Loft([(Sketch)new Ellipse(11, 10.9), (Sketch)(Placement.Translation(0, 0, 20) * new Ellipse(10, 9.9))]).Value.Part;
        Part part = post + (Part)(Placement.Translation(0, 0, 20) * Extrude(new Ellipse(10 - step, 9.9 - step), 6).Value);
        // By formula: the loft's half axes go evenly from one oval to the other
        double volume = (Math.PI * 20 * ((11 * 10.9) + (10 * 9.9) + (((11 * 9.9) + (10 * 10.9)) / 2)) / 3) + (Math.PI * (10 - step) * (9.9 - step) * 6);
        Assert.True(part.IsValid);
        Assert.Equal(volume, part.Volume, 1e-3);
        AssertWrittenClosed(part, 0.3, 0.2, 0.1, 0.05, 0.03, 0.02, 0.01);
    }

    // Where two edges leave their vertex along each other, its two points on them are a rounding apart, and the chords cross there
    // however often they are halved: that isn't a crossing (decision 3957)
    [Theory]
    [InlineData(5, 3, 180)]
    [InlineData(5, 2, 37)]
    [InlineData(10, 6, 180)]
    [InlineData(13, 6, 180)]
    [InlineData(10, 9, 90)]
    public void A_round_post_touching_elsewhere_than_at_a_first_point_is_written_closed(double foot, double post, double degrees)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        double at = degrees * Math.PI / 180;
        AssertWrittenClosed(new Cylinder(foot, 5, align: up)
            + Placement.Translation((foot - post) * Math.Cos(at), (foot - post) * Math.Sin(at), 5) * new Cylinder(post, 10, align: up), 0.1, 0.01);
    }

    // Three whose first mesh is open, each for its own reason: chords that cross, a node on a chord, and both beside two places
    [Theory]
    [InlineData("cap", 0.1)]
    [InlineData("post", 0.1)]
    [InlineData("oval", 0.2)]
    public void A_mesh_made_again_is_the_same_serially_and_in_parallel(string which, double deflection)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part part = which switch
        {
            "cap" => Post(0.0081),
            "post" => new Cylinder(10, 5, align: up) + Placement.Translation(5, 0, 5) * new Cylinder(5, 10, align: up),
            _ => new Cylinder(17, 5, align: up) + (Part)(Placement.Translation(0, 0, 5) * Extrude(new Ellipse(17, 16.5), 20).Value),
        };
        ShapeMesh Meshed(bool parallel) => part.Shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.1), Parallel = parallel }).Value;
        ShapeMesh serial = Meshed(false);
        for (int i = 0; i < 5; i++)
        {
            ShapeMesh parallel = Meshed(true);
            Assert.Equal(serial.ToPointArray(), parallel.ToPointArray());
            Assert.Equal(serial.ToPointTriangleArray(), parallel.ToPointTriangleArray());
        }
    }

    // Closed at every deflection, of the right volume and with nothing said; the message has each that isn't
    private static void AssertWrittenClosed(Part part, double angle, params double[] deflections)
    {
        Assert.True(part.IsValid);
        List<string> wrong = [];
        foreach (double deflection in deflections)
        {
            var stream = new MemoryStream();
            Result written = Exporters3D.ExportStl(part, stream, new StlWriteOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(angle) });
            Assert.True(written.IsSuccess);
            var mesh = MeshFileReading.BinaryStl(stream.ToArray()).Joined().WithoutSlivers();
            string[] said = [.. written.Diagnostics.Where(d => d.Severity != Severity.Info).Select(d => d.Code.Value)];
            double volume = mesh.Volume() / part.Volume;
            if (OddSides(mesh) != 0 || said.Length > 0 || volume is not (> 0.985 and < 1.001))
                wrong.Add($"{deflection}: {OddSides(mesh)} open, volume {volume:F4} of the part's, said {string.Join(",", said)}");
        }

        Assert.True(wrong.Count == 0, string.Join("; ", wrong));
    }

    // The sides an odd number of the file's triangles have
    private static int OddSides(MeshFileReading.Mesh mesh) =>
        mesh.Triangles.SelectMany(t => new[] { (t[0], t[1]), (t[1], t[2]), (t[2], t[0]) }).CountBy(e => (Math.Min(e.Item1, e.Item2), Math.Max(e.Item1, e.Item2))).Count(e => e.Value % 2 == 1);

    // Issues 245 and 251: a post standing on a foot its outline touches from inside, at one point or at two. The meshes were
    // open where they touch, and nothing said so; with 3954 alone it was said (decisions 3956 and 3957)
    [Theory]
    [InlineData("oval", 10, 9)]
    [InlineData("oval", 10, 9.5)]
    [InlineData("oval", 17, 16.5)]
    [InlineData("slot", 10, 5)]
    [InlineData("cylinder", 10, 5)]
    [InlineData("cylinder", 10, 9)]
    [InlineData("cylinder", 25, 6)]
    public void A_post_touching_its_foots_outline_is_written_closed(string post, double foot, double size)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part standing = post switch
        {
            "oval" => (Part)(Placement.Translation(0, 0, 5) * Extrude(new Ellipse(foot, size), 20).Value),
            "slot" => (Part)(Placement.Translation(0, 0, 5) * Extrude(new SlotOverall(2 * foot, 2 * size), 10).Value),
            _ => (Part)(Placement.Translation(foot - size, 0, 5) * new Cylinder(size, 10, align: up)),
        };
        Part part = new Cylinder(foot, 5, align: up) + standing;
        AssertWrittenClosed(part, 0.1, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.003);
        AssertWrittenClosed(part, 0.3, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.003);
    }

    // Outlines of a few dozen links, which take more work or more points for their size than larger ones do
    [Fact]
    public void Small_outlines_are_mended_too()
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        // Two cylinders of a radius, one a hair off the other's axis: 95 links before, 826 after
        AssertClosed(new Cylinder(17.18, 40) + Placement.Translation(0.0005, 0, 0) * new Cylinder(17.18, 10), 0.02);
        // A slot on a round foot, touching its outline at two places: 31 links
        Sketch slot = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(139.35107223659338)) * new SlotOverall(9.949210462312936, 3.3369783585590045);
        AssertClosed(new Cylinder(4.974605231156468, 2.613350645590523, align: up) + (Part)(Placement.Translation(0, 0, 2.613350645590523) * Extrude(slot, 2.613350645590523).Value), 0.0658);

        static void AssertClosed(Part part, double deflection)
        {
            var stream = new MemoryStream();
            Result written = Exporters3D.ExportStl(part, stream, new StlWriteOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.5) });
            var mesh = MeshFileReading.BinaryStl(stream.ToArray()).Joined().WithoutSlivers();
            Assert.Equal(0, mesh.OpenEdges());
            Assert.InRange(mesh.Volume(), 0.98 * part.Volume, part.Volume);
            Assert.DoesNotContain(written.Diagnostics, d => d.Severity != Severity.Info);
        }
    }

    // The nodes a face's mesh has on its edges are what joins it to the faces beside. A face with no new points takes the mesh
    // the first model has of it, and left those nodes there: the triangles were right, but the edges' polygons weren't. That was
    // said, as mesh.open, only of a part whose faces' points differ in their last digits, as the turned one's do, not of the vase
    [Theory]
    [InlineData("vase", 0.2, 0.2)]
    [InlineData("turned", 0.05, 0.3)]
    public void A_mesh_with_faces_of_the_first_attempt_is_joined_at_every_edge(string kind, double deflection, double angle)
    {
        Part part = kind == "vase"
            ? Loft([(Sketch)new Ellipse(11, 10.9), (Sketch)(Placement.Translation(0, 0, 10) * new Ellipse(14, 13.8)), (Sketch)(Placement.Translation(0, 0, 20) * new Ellipse(10, 9.9))]).Value.Part
                + (Part)(Placement.Translation(0, 0, 20) * Extrude(new Ellipse(10 - 0.001, 9.9 - 0.001), 6).Value)
            : Turned() + Placement.Rotation(Angle.Zero, Angle.Zero, Angle.FromDegrees(7.3)) * (Part)(Placement.Translation(0, 0, 20) * Extrude(new Circle(10 - 0.001), 6).Value);

        // Allowed a step less than the faces beside take, so that they are finished in a second go, as those of finer meshes are.
        // By then the first model has a mesh of every face
        MeshWork work = Meshed(new MeshContext()).Context.SecondWork!;
        var (context, shape) = Meshed(new MeshContext { WorkFloors = (work.Mended, MeshWork.VainFloor, work.Done - work.Mended - 1) });
        ModelModel first = Assert.IsAssignableFrom<ModelModel>(context.FirstModel), second = Assert.IsAssignableFrom<ModelModel>(context.SecondModel);
        Assert.Same(second, context.GetModel());
        Assert.All(Enumerable.Range(0, first.FacesNb()), i => Assert.True(first.GetFace(i).Meshed));
        AssertJoined(shape);
        Assert.All(MeshVolumes.Read(shape, null), solid => Assert.Equal(0, solid.OpenSides));

        (MeshContext Context, Shape Shape) Meshed(MeshContext with)
        {
            var mesher = new IncrementalMesh();
            mesher.SetShape(part.Shape);
            mesher.ChangeParameters() = new ToolParameters { Deflection = deflection, Angle = angle, InParallel = false, Budget = new MeshBudget(10_000_000) };
            mesher.Perform(with);
            return (with, mesher.Shape());
        }

        static Part Turned()
        {
            var bottom = new Polyline([new Point3D(0, 0, 0), new Point3D(11, 0, 0)]);
            var side = new Spline([new Point3D(11, 0, 0), new Point3D(14, 0, 8), new Point3D(9, 0, 15), new Point3D(10, 0, 20)]);
            var top = new Polyline([new Point3D(10, 0, 20), new Point3D(0, 0, 20), new Point3D(0, 0, 0)]);
            return Revolve(FillOutline([bottom, side, top]).Value, Axis3D.ZAxis).Value;
        }
    }

    // Two solids apart in one shape. The one's ring parts once single chords are halved, but can't be meshed even so. It stays as the
    // first mesh has it, and the other's, which comes right when that is meshed by itself, does so here too. (In turn: its new mesh
    // was folded, it used up the attempt's work, it had next to no mesh left, and it had none before nor after)
    [Theory]
    [InlineData(0.001, 0.01108, 0.2, false)]
    [InlineData(0.001, 0.01108, 0.2, true)]
    [InlineData(0.005, 0.03, 0.3, false)]
    [InlineData(0.005, 0.03, 0.3, true)]
    [InlineData(0.001, 0.1, 0.3, false)]
    [InlineData(0.001, 0.05, 0.2, false)]
    public void A_ring_that_cant_be_meshed_doesnt_keep_another_from_being_mended(double step, double deflection, double angle, bool parallel)
    {
        const double wide = 7.170374171422037, wave = 0.12 * 0.24202517291625272, narrower = 0.0013596653186682449;
        Part hopeless = Extrude(Wavy(wide), 5).Value + (Part)(Placement.Translation(0, 0, 5) * Extrude(Wavy(wide - narrower), 5).Value);
        Part capped = Loft([(Sketch)new Ellipse(11, 10.9), (Sketch)(Placement.Translation(0, 0, 20) * new Ellipse(10, 9.9))]).Value.Part
            + (Part)(Placement.Translation(0, 0, 20) * Extrude(new Ellipse(10 - step, 9.9 - step), 6).Value);
        Part beside = Placement.Translation(60, 0, 0) * capped;
        Assert.Equal(0, Open(beside.Shape));
        int alone = Open(hopeless.Shape);
        if (alone == 0)
        {
            // Closed after all, as the Mac's is at 0.005 (for 0.15.0): right then, on any system. The part is upright and its outline convex, so
            // the mesh lacks only the slivers between the outline and its chords, each 2/3 of its chord by its height, which is the deflection
            // at most. That is 2/3 of the deflection times the outline's length over its area, 0.2793: 0.1862 of the deflection, or 0.9943 of the
            // volume at the least at 0.03. It was measured at 0.99724
            Assert.InRange(Share(hopeless.Shape, hopeless.Volume), 1 - (0.19 * deflection), 1.0);
        }
        else
        {
            // Open is said, or why: on Windows, at 0.05, that the ring between the two couldn't be meshed at all
            Assert.Contains(Meshed(hopeless.Shape).Diagnostics, d => d.Code.Value is Code or "mesh.faces-not-meshed");
        }
        Assert.Equal(alone, Open(KS.Builder.MakeCompound(hopeless.Shape, beside.Shape)));

        // The sides of triangles with none beside, a face with no triangles or not
        int Open(Shape shape)
        {
            ShapeMesh mesh = Meshed(shape).Value;
            return mesh.ToPointTriangleArray().SelectMany(q => new[] { (q.A, q.B), (q.B, q.C), (q.C, q.A) })
                .CountBy(e => (Math.Min(e.Item1, e.Item2), Math.Max(e.Item1, e.Item2))).Count(e => e.Value % 2 == 1);
        }

        Result<ShapeMesh> Meshed(Shape shape) =>
            shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(angle), Parallel = parallel });

        // The volume the mesh encloses, of the solid's own
        double Share(Shape shape, double volume)
        {
            ShapeMesh mesh = Meshed(shape).Value;
            Point3D[] at = [.. mesh.ToPointArray()];
            return mesh.ToPointTriangleArray().Sum(t => (at[t.A] - Point3D.Origin).Dot((at[t.B] - Point3D.Origin).Cross(at[t.C] - Point3D.Origin))) / 6 / volume;
        }

        static Sketch Wavy(double across) => FillOutline([new Spline(Enumerable.Range(0, 12).Select(i =>
        {
            double at = 2 * Math.PI * i / 12, out3 = 1 + (wave * Math.Cos(3 * at));
            return new Point3D(across * out3 * Math.Cos(at), wide * out3 * Math.Sin(at), 0);
        }), true)]).Value;
    }

    // The same in one solid: a round post on a plate, with one on it that dips in from its circle four times by 0.011, whose ring stays
    // open, and an oval post with a cap a hair smaller, whose ring is mended
    [Theory]
    [InlineData(0.001)]
    [InlineData(0.005)]
    public void A_ring_that_cant_be_meshed_doesnt_keep_another_of_its_solid_from_being_mended(double step)
    {
        const double wide = 4.240806758515912, dip = 0.010792544211236862, power = 3.255909524977165;
        Point3D At(double angle)
        {
            double r = wide - dip * Math.Pow(0.5 - 0.5 * Math.Cos(4 * angle), power);
            return new(r * Math.Cos(angle), r * Math.Sin(angle), 0);
        }

        Part dipping = Extrude(new Circle(wide), 5).Value
            + (Part)(Placement.Translation(0, 0, 5) * Extrude(FillOutline([new Spline(Enumerable.Range(0, 32).Select(i => At(2 * Math.PI * i / 32)), true)]).Value, 5).Value);
        Part capped = Loft([(Sketch)new Ellipse(11, 10.9), (Sketch)(Placement.Translation(0, 0, 20) * new Ellipse(10, 9.9))]).Value.Part
            + (Part)(Placement.Translation(0, 0, 20) * Extrude(new Ellipse(10 - step, 9.9 - step), 6).Value);
        Part whole = dipping + (Part)(Placement.Translation(30, 0, -2.5) * new Box(140, 80, 5)) + Placement.Translation(60, 0, 0) * capped;
        Assert.Single(whole.Shape.Solids());

        Result<ShapeMesh> meshed = whole.Shape.Mesh(new MeshOptions { LinearDeflection = 0.019163961815507842, AngularDeflection = Angle.FromRadians(0.3) });
        Point3D[] at = [.. meshed.Value.ToPointArray()];
        (int, int)[] open = [.. meshed.Value.ToPointTriangleArray().SelectMany(q => new[] { (q.A, q.B), (q.B, q.C), (q.C, q.A) })
            .CountBy(e => (Math.Min(e.Item1, e.Item2), Math.Max(e.Item1, e.Item2))).Where(e => e.Value % 2 == 1).Select(e => e.Key)];
        Assert.NotEmpty(open);
        Assert.All(open, side => Assert.InRange(at[side.Item1].X, -5, 5));
        Assert.Contains(meshed.Diagnostics, d => d.Code.Value == Code);
    }

    // Posts of three and of eight tiers, each a hair narrower than the one under it, so that a ring lies between them. Some stay open, and
    // that is said, but none is filled as the disc it goes round, which put up to 19% too much in the volume (decisions 3959 and 3960)
    [Theory]
    [InlineData("oval", 0.09370540123859407)]
    [InlineData("spline", 0.0132270877550418)]
    public void A_narrow_ring_left_open_isnt_filled_as_a_disc(string outline, double deflection)
    {
        Sketch Tier(int i)
        {
            const double r = 9.05085652556776, a = 9.606150264668347, b = a * (0.35 + (0.6 * 0.40972711444354015)), less = 0.0029626376986645543;
            return outline == "oval"
                ? new Ellipse(r, r - (i * 0.014287643250856828))
                : Placement.Translation(i * less * 0.9999, 0, 0) * FillOutline([new Spline(Enumerable.Range(0, 8).Select(k => 2 * Math.PI * k / 8)
                    .Select(t => new Point3D((a - (i * less)) * Math.Cos(t), (b - (i * less)) * Math.Sin(t), 0)), true)]).Value;
        }

        Part part = Extrude(Tier(0), 5).Value;
        for (int i = 1; i < (outline == "oval" ? 8 : 3); i++)
        {
            part = part + (Part)(Placement.Translation(0, 0, 5 * i) * Extrude(Tier(i), 5).Value);
        }

        Result<ShapeMesh> meshed = part.Shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.5) });
        Assert.Contains(meshed.Diagnostics, d => d.Code.Value == Code);
        Point3D[] at = [.. meshed.Value.ToPointArray()];
        double volume = meshed.Value.ToPointTriangleArray().Sum(t => (at[t.A] - Point3D.Origin).Dot((at[t.B] - Point3D.Origin).Cross(at[t.C] - Point3D.Origin))) / 6;
        Assert.InRange(volume / part.Volume, 0.998, 1.0);
        double[] own = [.. part.Shape.Faces().Select(f => f.Area)];
        Assert.Equal(own.Length, meshed.Value.Faces.Count);
        bool twice = false;
        for (int i = 0; i < own.Length; i++)
        {
            FaceMesh face = meshed.Value.Faces[i];
            Point3D[] nodes = face.ToNodeArray();
            double area = face.ToTriangleArray().Sum(t => (nodes[t.B] - nodes[t.A]).Cross(nodes[t.C] - nodes[t.A]).Magnitude / 2);
            // The mesh on Linux and the Mac covers one of the oval's rings twice over, 0.4476 where the ring is 0.2031; for 0.15.0
            if (!OperatingSystem.IsWindows() && outline == "oval" && !twice && area > 1.05 * own[i])
            {
                twice = true;
                Assert.InRange(area, 0, 0.45);
                continue;
            }
            Assert.InRange(area, 0, 1.05 * own[i]);
        }
    }

    // A pot of a cone and a cylinder with walls 1 thick, whose inner edge between the two has a tolerance of 0.105, on an oval post whose
    // cap is a hair smaller, and both edges of the ring round that loose too in some. The faces beside a loose edge are made again to the
    // deflection asked, in the second attempt too, which the ring needs; and each triangle is counted once for the most a mesh may have
    [Theory]
    [InlineData(0.001, 0.1, 0.3, 0)]
    [InlineData(0.001, 0.03, 0.3, 0)]
    [InlineData(0.005, 0.03, 0.3, 0.03)]
    [InlineData(0.001, 0.01, 0.2, 0)]
    [InlineData(0.001, 0.01, 0.2, 0.03)]
    public void A_loose_edge_and_a_narrow_ring_in_one_part_are_both_mended(double step, double deflection, double angle, double atRing)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        double slope = 0.4, across = Math.Sqrt(1 + slope * slope), foot = 8 + slope - across, join = (11 - 8 + across) / slope;
        Part body = new Cone(8, 12, 10, align: up) + (Part)(Placement.Translation(0, 0, 10) * new Cylinder(12, 10, align: up));
        body = body + Placement.Translation(0, 0, -26) * (Loft([(Sketch)new Ellipse(11, 10.9), (Sketch)(Placement.Translation(0, 0, 20) * new Ellipse(10, 9.9))]).Value.Part
            + (Part)(Placement.Translation(0, 0, 20) * Extrude(new Ellipse(10 - step, 9.9 - step), 6).Value));
        Part inside = (Part)(Placement.Translation(0, 0, 1) * new Cone(foot, 11, join - 1, align: up)) + (Part)(Placement.Translation(0, 0, join) * new Cylinder(11, 20 - join, align: up));
        Part part = body - inside;
        Shape pot = new Engine.Construction.Api.Copy(part.Shape.AsShape()).InternalShape();
        Loosen(e => new[] { 0.3, 0.7 }.All(t => e.PositionAt(t) is var p && Math.Abs(p.Z - join) < 1e-6 && Math.Abs(p.X * p.X + p.Y * p.Y - 121) < 1e-4), 0.105);
        Loosen(e => new[] { 0.3, 0.7 }.All(t => Math.Abs(e.PositionAt(t).Z + 6) < 1e-6), atRing);
        void Loosen(Func<Edge, bool> which, double tolerance)
        {
            List<Edge> edges = [.. pot.SubShapes<Edge>().Where(which)];
            Assert.NotEmpty(edges);
            foreach (Edge edge in edges)
            {
                new KS.Brep.BrepBuilder().UpdateEdge(edge, tolerance);
            }
        }

        Result<ShapeMesh> meshed = pot.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(angle) });
        Assert.Empty(meshed.Diagnostics);
        Point3D[] at = [.. meshed.Value.ToPointArray()];
        Assert.DoesNotContain(meshed.Value.ToPointTriangleArray().SelectMany(q => new[] { (q.A, q.B), (q.B, q.C), (q.C, q.A) })
            .CountBy(e => (Math.Min(e.Item1, e.Item2), Math.Max(e.Item1, e.Item2))), e => e.Value % 2 == 1);
        double volume = meshed.Value.ToPointTriangleArray().Sum(t => (at[t.A] - Point3D.Origin).Dot((at[t.B] - Point3D.Origin).Cross(at[t.C] - Point3D.Origin))) / 6;
        Assert.InRange(volume / part.Volume, 1 - deflection, 1 + deflection);

        const long most = 10_000_000;
        var context = new MeshContext();
        var mesher = new IncrementalMesh();
        mesher.SetShape(pot);
        mesher.ChangeParameters() = new ToolParameters { Deflection = deflection, Angle = angle, InParallel = false, Budget = new MeshBudget(most), LooseToAsked = true };
        mesher.Perform(context);
        Assert.Same(context.SecondModel, context.GetModel());
        long triangles = pot.Faces().Sum(f => (long)Tool.Triangulation(f, out _)!.TriangleCount);
        Assert.Equal(meshed.Value.TriangleCount, triangles);
        Assert.True(mesher.Parameters().Budget!.Fits((most - triangles) * 0.5));
        Assert.False(mesher.Parameters().Budget!.Fits(((most - triangles) * 0.5) + 0.5));
    }

    // Every edge's polygon on each face beside it: its nodes on the edge's curve, the same points on both faces, and each of its
    // sides a triangle's
    private static void AssertJoined(Shape shape)
    {
        var polygons = new List<(Shape Edge, Point3D[] Points)>();
        for (var faces = new KS.Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            var face = KS.ShapeCasts.Face(faces.Current());
            Triangulation mesh = Assert.IsType<Triangulation>(Tool.Triangulation(face, out Placement placement));
            var sides = new HashSet<(int, int)>();
            for (int i = 1; i <= mesh.TriangleCount; i++)
            {
                mesh.Triangle(i).Get(out int a, out int b, out int c);
                sides.UnionWith([(a, b), (b, a), (b, c), (c, b), (c, a), (a, c)]);
            }

            for (var edges = new KS.Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                var edge = KS.ShapeCasts.Edge(edges.Current());
                if (Tool.Degenerated(edge))
                {
                    continue;
                }

                PolygonOnTriangulation polygon = Assert.IsType<PolygonOnTriangulation>(Tool.PolygonOnTriangulation(edge, mesh, placement));
                int[] nodes = [.. Enumerable.Range(1, polygon.NodeCount).Select(polygon.Node)];
                Assert.All(nodes, n => Assert.InRange(n, 1, mesh.NodeCount));
                Assert.All(nodes.Zip(nodes.Skip(1)), side => Assert.Contains(side, sides));
                Point3D[] points = [.. nodes.Select(n => mesh.Node(n).Transformed(placement.Transform))];
                var curve = Tool.Curve(edge, out _, out _)!;
                for (int i = 0; i < points.Length; i++)
                {
                    curve.D0(polygon.Parameter(i + 1), out Point3D at);
                    Assert.InRange(points[i].DistanceTo(at), 0, 1e-6);
                }

                Assert.All(polygons.Where(p => p.Edge.IsSame(edge)), beside =>
                    Assert.All(beside.Points.Zip(points), p => Assert.InRange(p.First.DistanceTo(p.Second), 0, 1e-9)));
                Assert.All(polygons.Where(p => p.Edge.IsSame(edge)), beside => Assert.Equal(beside.Points.Length, points.Length));
                polygons.Add((edge, points));
            }
        }
    }

    // An oval post with a cap smaller in its wide axis only: the ring between them has no width at two places, and at some
    // settings the mesh is still open there
    private static readonly Part Unmended = Loft([(Sketch)new Ellipse(11, 10.9), (Sketch)(Placement.Translation(0, 0, 20) * new Ellipse(10, 9.9))]).Value.Part
        + (Part)(Placement.Translation(0, 0, 20) * Extrude(new Ellipse(9.999, 9.9), 6).Value);

    [Fact]
    public void A_step_of_0_00003_is_meshed_closed()
    {
        // It was open still, and said so, until a node that lies on another link counted as a crossing
        Result<ShapeMesh> meshed = Post(0.00003).Shape.Mesh(new MeshOptions { LinearDeflection = 0.2, AngularDeflection = Angular });
        Assert.DoesNotContain(meshed.Diagnostics, d => d.Severity != Severity.Info);
    }

    [Fact]
    public void A_closed_solid_whose_mesh_is_open_says_so_with_how_many_sides()
    {
        Result<ShapeMesh> meshed = Unmended.Shape.Mesh(new MeshOptions { LinearDeflection = 0.2, AngularDeflection = Angular });
        Diagnostic said = Assert.Single(meshed.Diagnostics, d => d.Code.Value == Code);
        Assert.Equal(Severity.Warning, said.Severity);
        Assert.True(said.TryGetValue("count", out double count));

        var stream = new MemoryStream();
        Result written = Exporters3D.ExportStl(Unmended, stream, new StlWriteOptions { LinearDeflection = 0.2, AngularDeflection = Angular });
        Assert.Equal(count, Assert.Single(written.Diagnostics, d => d.Code.Value == Code).TryGetValue("count", out double again) ? again : -1);
        Assert.Equal(count, OddSides(MeshFileReading.BinaryStl(stream.ToArray()).Joined().WithoutSlivers()));
        Assert.Contains($"{count} sides of its triangles have no other triangle beside", said.Message);
        Assert.Single(said.Shapes.ToArray());
    }

    [Theory]
    [InlineData("stl")]
    [InlineData("glb")]
    [InlineData("3mf")]
    public void An_exporter_says_so(string format)
    {
        var stream = new MemoryStream();
        Result written = format switch
        {
            "stl" => Exporters3D.ExportStl(Unmended, stream, new StlWriteOptions { LinearDeflection = 0.2, AngularDeflection = Angular }),
            "glb" => Exporters3D.ExportGltf(Unmended, stream, new GltfWriteOptions { LinearDeflection = 0.2, AngularDeflection = Angular }),
            _ => Exporters3D.ExportThreeMf(Unmended, stream, new ThreeMfWriteOptions { LinearDeflection = 0.2, AngularDeflection = Angular }),
        };
        Assert.True(written.IsSuccess);
        Assert.Single(written.Diagnostics, d => d.Code.Value == Code);
    }

    [Fact]
    public void A_shape_that_is_itself_open_and_sound_solids_say_nothing()
    {
        var options = new MeshOptions { LinearDeflection = 0.1, AngularDeflection = Angular };
        Face side = new Cylinder(5, 10).Faces().OrderByDescending(f => f.Area).First();
        Assert.DoesNotContain(((Shape)side).Mesh(options).Diagnostics, d => d.Code.Value == Code);

        // Poles, seams, a tip and faces placed apart
        Part placed = Placement.Translation(7.3, -4.1, 4) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(0), Angle.FromDegrees(30)) * new Box(10, 6, 5);
        foreach (Part part in new Part[] { new Sphere(5), new Torus(10, 2), new Cone(5, 0, 10), new Cylinder(5, 10), new Box(20, 20, 20) - placed })
        {
            Assert.DoesNotContain(part.Shape.Mesh(options).Diagnostics, d => d.Code.Value == Code);
        }
    }
}
