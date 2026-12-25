using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>GitHub issue 150: a boss flush with a block through a tube's wall (decision 79203).</summary>
public class SwarfIssues2Issue150Tests
{
    private static readonly Alignment Up = new(Align.Center, Align.Center, Align.Minimum);

    [Fact]
    public void The_reported_part_is_whole_in_both_orders()
    {
        Part tube = (Part)new Cylinder(21, 20, align: Up) - new Cylinder(19, 40);
        Part block = Placement.Translation(0, -6, 12) * new Box(12, 26, 11);
        Part boss = Placement.Translation(0, 0, 11) * Placement.Rotation(Angle.FromDegrees(90), Angle.Zero, Angle.Zero) * Placement.Translation(0, 0, 14) * new Cylinder(6, 11, align: Up);
        Part first = tube + boss + block, second = tube + block + boss;
        Whole("boss first", first);
        Whole("block first", second);
        Assert.Equal(second.Volume, first.Volume, 1e-3);
        // The line the boss touches the block's side along is an internal edge of that side, joined to its outline at a vertex
        foreach (Part part in new[] { first, second })
            Assert.Equal(2, InternalEdges(part));
    }

    [Fact]
    public void Flush_bosses_of_many_sizes_mesh_whole()
    {
        var random = new Random(150);
        for (int i = 0; i < 45; i++)
        {
            double ro = random.Next(15, 60), ri = ro - random.Next(1, 5), rs = Math.Round(ro * (0.15 + 0.25 * random.NextDouble()), 1);
            double zs = rs + random.Next(2, 9), h = zs + rs + 6, reach = ro + 5, depth = ri * (0.15 + 0.3 * random.NextDouble());
            Part pipe = (Part)new Cylinder(ro, h, align: Up) - new Cylinder(ri, 4 * h);
            Part boss = Placement.Translation(0, 0, zs) * Placement.Rotation(Angle.FromDegrees(90), Angle.Zero, Angle.Zero) * Placement.Translation(0, 0, ri - depth) * new Cylinder(rs, reach - ri + depth, align: Up);
            Part slab = Placement.Translation(0, -ri / 3, zs + (random.Next(2) == 0 ? 1 : 0.37)) * new Box(2 * rs, ri * 1.35, 2 * rs - 1);
            var turn = random.Next(2) == 0 ? Placement.Identity : Placement.Translation(random.Next(-50, 50), 3, 7) * Placement.Rotation(Angle.FromDegrees(random.Next(360)), Angle.FromDegrees(random.Next(360)), Angle.Zero);
            // The lost faces were all in this order: 4 of the 45
            Whole($"{i}: {ro}/{ri}/{rs}", turn * pipe + turn * boss + turn * slab);
        }
    }

    [Fact]
    public void A_thin_tube_whose_flush_face_had_a_hole_in_its_mesh_meshes_whole()
    {
        // Of the parts this makes the 24th lost the face before, and the 32nd had four sides open without a word
        var random = new Random(1);
        random.NextDouble();
        for (int i = 1; i <= 32; i++)
        {
            double ro = random.Next(12, 70), t = 1 + 4 * random.NextDouble(), ri = ro - t, r = Math.Round(ro * (0.12 + 0.3 * random.NextDouble()), 2), h = 2 * r + 8;
            Part tube = (Part)new Cylinder(ro, h, align: Up) - new Cylinder(ri, 4 * h);
            Part block = Placement.Translation(0, -ro * 0.28, h / 2 + random.NextDouble()) * new Box(2 * r, ro * 1.2, 2 * r - 1);
            Part boss = Placement.Translation(0, 0, h / 2) * Placement.Rotation(Angle.FromDegrees(90), Angle.Zero, Angle.Zero) * Placement.Translation(0, 0, ri * 0.7) * new Cylinder(r, ro * 1.25 - ri * 0.7, align: Up);
            if (i is 24 or 32)
                Whole($"{i}: {ro}/{t}/{r}", tube + boss + block, 0.01);
        }
    }

    [Fact]
    public void A_mesh_open_about_internal_edges_is_said_to_be()
    {
        // Three lines from one corner of a loft's face, each ending within the corner's tolerance of it but not at one point
        Shape loft = Kerf.Modeling.Operations.Loft([new Rectangle(8, 6), new Circle(3).Located(Placement.Translation(1, 0, 9))]).Value.Part.Shape.Solids()[0];
        int whole = 0, said = 0;
        for (int seed = 0; seed < 60; seed++)
        {
            Shape made = WithLines(loft, new Random(seed), gap: seed % 3 * 0.4);
            var mesh = made.Mesh(new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.3) });
            if (mesh.IsSuccess && OpenSides(mesh.Value) == 0)
            {
                whole++;
                continue;
            }

            said++;
            Assert.True(!mesh.IsSuccess || mesh.Diagnostics.Any(d => d.Code.Value == "mesh.faces-not-meshed"), $"{seed}: {(mesh.IsSuccess ? OpenSides(mesh.Value) : -1)} open sides, unsaid");
        }

        Assert.True(whole >= 44, $"{whole} whole, {said} said not to be");
    }

    [Fact]
    public void A_hole_that_joining_does_not_mend_keeps_the_first_mesh()
    {
        // Five lines from a corner of a loft's face, open by 14 sides: a second go, with a deflection the first had changed, was
        // 9.7% out for the first's 0.04% (review 2)
        Shape loft = Kerf.Modeling.Operations.Loft([new Rectangle(8, 6), new Circle(2).Located(Placement.Translation(1, 0, 4)), new Rectangle(5, 7).Located(Placement.Translation(0, 0, 9))]).Value.Part.Shape.Solids()[0];
        Face face = loft.Faces().Single(f => Kerf.Engine.Topology.Brep.Tool.Surface(f) is BSplineSurface s
            && s.Value(0.22927670508123776, 0.5681461235359991).DistanceTo(new Point3D(2.8234677055879143, 0.3016444479628499, 4.94538197187656)) < 1e-6);
        Vertex corner = face.Vertices().First(v => Kerf.Engine.Topology.Brep.Tool.Pnt(v).DistanceTo(new Point3D(2.5, 2.571361574942401, 9)) < 1e-6);
        Shape made = WithLines(loft, face, corner, oneWire: false,
            (new(0.9999999933813885, 0.9999999962914407), new(0.22927670508123776, 0.5681461235359991)),
            (new(0.9999999980248573, 0.999999995789821), new(0.6705573257387416, 0.2977658729524193)),
            (new(0.9999999919918068, 0.9999999968540081), new(0.4514625921153754, 0.7845089160765097)),
            (new(0.99999999611693, 0.9999999959307598), new(0.3969002366051545, 0.3679851877354017)),
            (new(0.9999999959077354, 0.9999999959512752), new(0.37387178939481813, 0.3805334952569257)));
        var mesh = made.Mesh(Fine);
        Assert.True(mesh.IsSuccess);
        Assert.True(OpenSides(mesh.Value) == 0 || mesh.Diagnostics.Any(d => d.Code.Value == "mesh.faces-not-meshed"));
        Assert.True(Math.Abs(Volume(mesh.Value) - loft.Volume) < 1e-3 * loft.Volume, $"{Volume(mesh.Value)} of {loft.Volume}");
    }

    [Fact]
    public void A_mesh_that_closes_by_leaving_the_surface_is_not_taken()
    {
        // Three lines on a torus from one vertex, each from its own point within the vertex's tolerance: the second go closed
        // the hole with 76% of the volume gone (review 2)
        Shape torus = new Torus(8, 3).Shape;
        foreach (bool oneWire in new[] { false, true })
        {
            Vertex hub = new();
            new Kerf.Engine.Topology.Brep.BrepBuilder().MakeVertex(ref hub, new Point3D(2.2717746142042397, -8.70931995037239, 2.8281674827305356), 1e-3);
            Shape made = WithLines(torus, torus.Faces()[0], hub, oneWire,
                (new(4.967601766328295, 1.2307357349816157), new(3.4364360250935526, 4.410805241476719)),
                (new(4.967492639494758, 1.2307257609859612), new(4.4063760638844895, 1.517166405810164)),
                (new(4.967602501286805, 1.2307236086088058), new(3.5695490899221323, 1.5572509299832993)));
            var mesh = made.Mesh(Fine);
            Assert.True(mesh.IsSuccess);
            Assert.Equal(0, OpenSides(mesh.Value));
            Assert.True(Math.Abs(Volume(mesh.Value) - torus.Volume) < 0.01 * torus.Volume, $"{Volume(mesh.Value)} of {torus.Volume}");
        }
    }

    [Fact]
    public void A_line_inside_a_face_does_not_silence_the_warning_of_a_mesh_short_of_volume()
    {
        // A thin bar at a coarse deflection loses more than 5% of its volume and warns; with one line inside its end the warning was missing
        Shape bar = new Cylinder(0.5, 60).Shape;
        var coarse = new MeshOptions { LinearDeflection = 3, AngularDeflection = Angle.FromRadians(3) };
        Face end = bar.Faces().First(f => Kerf.Engine.Topology.Brep.Tool.Surface(f) is PlaneSurface);
        Vertex hub = new();
        new Kerf.Engine.Topology.Brep.BrepBuilder().MakeVertex(ref hub, Kerf.Engine.Topology.Brep.Tool.Surface(end)!.Value(0, 0), 1e-7);
        Shape lined = WithLines(bar, end, hub, oneWire: false, (new(0, 0), new(0.2, 0.1)));
        foreach (Shape shape in new[] { bar, lined })
        {
            var mesh = shape.Mesh(coarse);
            Assert.True(mesh.IsSuccess);
            Assert.True(Volume(mesh.Value) < 0.95 * bar.Volume, $"{Volume(mesh.Value)} of {bar.Volume}");
            Assert.Contains(mesh.Diagnostics, d => d.Code.Value == "mesh.volume-short");
        }
    }

    private static readonly MeshOptions Fine = new() { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.3) };

    // The solid with internal edges on one of its faces, straight in the face's parameters, all from one vertex
    private static Shape WithLines(Shape solid, Face face, Vertex from, bool oneWire, params (Point2D From, Point2D To)[] lines)
    {
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        var surface = Kerf.Engine.Topology.Brep.Tool.Surface(face)!;
        Shape forward = ((Shape)face).Oriented(Orientation.Forward), made = forward.EmptyCopied();
        foreach (Shape wire in forward.TShape()!._shapes)
            builder.Add(made, wire.MovedAsPlacement(forward.Placement));
        var wires = new List<Wire>();
        foreach (var (start, end) in lines)
        {
            Vertex far = new();
            builder.MakeVertex(ref far, surface.Value(end.X, end.Y), 1e-7);
            Edge line = new();
            builder.MakeEdge(ref line);
            builder.UpdateEdge(line, new LineCurve2D(start, new Direction2D(end.X - start.X, end.Y - start.Y)), face, 1e-7);
            builder.Add(line, ((Shape)from).Oriented(Orientation.Forward));
            builder.Add(line, ((Shape)far).Oriented(Orientation.Reversed));
            builder.Range(line, 0, start.DistanceTo(end));
            Assert.True(Kerf.Engine.Construction.Library.BrepLibrary.BuildCurves3d((Shape)line));
            if (!oneWire || wires.Count == 0)
            {
                Wire alone = new();
                builder.MakeWire(ref alone);
                wires.Add(alone);
            }

            builder.Add(wires[^1], ((Shape)line).Oriented(Orientation.Internal));
        }

        foreach (Wire wire in wires)
            builder.Add(made, wire);
        return Solid.Create([Shell.Create(solid.Faces().Select(f => ((Shape)f).IsSame(face) ? (Face)made.Oriented(((Shape)face).Orientation) : f))]);
    }

    // The solid with three internal edges on one of its faces, straight in the face's parameters, from a vertex of its outline
    private static Shape WithLines(Shape solid, Random random, double gap)
    {
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        var faces = solid.Faces().Where(f => Kerf.Engine.Topology.Brep.Tool.Surface(f) is BSplineSurface).ToList();
        Face face = faces[random.Next(faces.Count)];
        var surface = Kerf.Engine.Topology.Brep.Tool.Surface(face)!;
        Shape forward = ((Shape)face).Oriented(Orientation.Forward);
        Edge side = forward.Wires()[0].Edges()[random.Next(forward.Wires()[0].Edges().Count)];
        var curve = Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(side, face, out double first, out _)!;
        Kerf.Engine.Topology.Exploration.Vertices((Edge)((Shape)side).Oriented(Orientation.Forward), out Vertex corner, out _);
        Point2D at = curve.Value(first);
        Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        Shape made = forward.EmptyCopied();
        foreach (Shape wire in forward.TShape()!._shapes)
            builder.Add(made, wire);
        for (int i = 0; i < 3; i++)
        {
            var end = new Point2D(u0 + (u1 - u0) * (0.2 + 0.6 * random.NextDouble()), v0 + (v1 - v0) * (0.2 + 0.6 * random.NextDouble()));
            double length = at.DistanceTo(end), start = gap * corner.Tolerance / surface.Value(at.X, at.Y).DistanceTo(surface.Value(end.X, end.Y)) * length;
            Vertex far = new();
            builder.MakeVertex(ref far, surface.Value(end.X, end.Y), 1e-7);
            Edge line = new();
            builder.MakeEdge(ref line);
            builder.UpdateEdge(line, new LineCurve2D(at, new Direction2D(end.X - at.X, end.Y - at.Y)), face, 1e-7);
            builder.Add(line, ((Shape)corner).Oriented(Orientation.Forward));
            builder.Add(line, ((Shape)far).Oriented(Orientation.Reversed));
            builder.Range(line, start, length);
            Assert.True(Kerf.Engine.Construction.Library.BrepLibrary.BuildCurves3d((Shape)line));
            Wire alone = new();
            builder.MakeWire(ref alone);
            builder.Add(alone, ((Shape)line).Oriented(Orientation.Internal));
            builder.Add(made, alone);
        }

        return Solid.Create([Shell.Create(solid.Faces().Select(f => ((Shape)f).IsSame(face) ? (Face)made.Oriented(((Shape)face).Orientation) : f))]);
    }

    private static int InternalEdges(Part part)
    {
        int count = 0;
        foreach (Face face in part.Faces())
        {
            var outline = face.Edges().Where(e => ((Shape)e).Orientation != Orientation.Internal).SelectMany(e => e.Vertices()).ToList();
            foreach (Edge edge in face.Edges().Where(e => ((Shape)e).Orientation == Orientation.Internal))
            {
                count++;
                Assert.Single(edge.Vertices(), v => outline.Any(o => ((Shape)o).IsSame(v)));
            }
        }

        return count;
    }

    private static void Whole(string name, Part part, double within = 4e-3)
    {
        Assert.True(part.IsValid, name);
        var mesh = part.Shape.Mesh(new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.3) });
        Assert.True(mesh.IsSuccess && mesh.Diagnostics.IsEmpty, $"{name}: {string.Join("; ", mesh.Diagnostics)}");
        double volume = Volume(mesh.Value);
        Assert.True(Math.Abs(volume - part.Volume) < within * part.Volume, $"{name}: mesh {volume}, volume {part.Volume}");
        Assert.Equal(0, OpenSides(mesh.Value));
    }

    private static double Volume(ShapeMesh mesh)
    {
        var points = mesh.ToPointArray();
        return mesh.ToPointTriangleArray().Sum(t =>
        {
            var (a, b, c) = (points[t.A], points[t.B], points[t.C]);
            return (a.X * (b.Y * c.Z - b.Z * c.Y) - a.Y * (b.X * c.Z - b.Z * c.X) + a.Z * (b.X * c.Y - b.Y * c.X)) / 6;
        });
    }

    private static int OpenSides(ShapeMesh mesh)
    {
        var sides = new Dictionary<(int, int), int>();
        foreach (var t in mesh.ToPointTriangleArray())
        {
            foreach (var (p, q) in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
                sides[p < q ? (p, q) : (q, p)] = sides.GetValueOrDefault(p < q ? (p, q) : (q, p)) + 1;
        }

        return sides.Values.Count(n => n != 2);
    }
}
