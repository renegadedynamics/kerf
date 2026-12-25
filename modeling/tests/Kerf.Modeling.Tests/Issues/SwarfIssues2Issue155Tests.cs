using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;
using BrepFile = Kerf.Exchange.Brep;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>GitHub issue 155: BREP data that mirrors inside a solid (decision 79201).</summary>
public class SwarfIssues2Issue155Tests
{
    private static readonly Placement[] Mirrors =
    [
        Placement.FromTransform(Transform3D.FromValues(-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0)),
        Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(1, 2, 3), new Direction3D(1, 0.4, -0.3)))),
        Placement.FromTransform(Transform3D.Mirror(new Point3D(4, -1, 2))),
    ];

    private static readonly Placement Turn = Placement.Translation(3, -7, 11) * Placement.FromTransform(Transform3D.Mirror(new Axis3D(new Point3D(1, 0, 2), new Direction3D(0.2, 1, 0.7))));

    // Lopsided shapes with planes, seams, poles, tips, tori and free-form faces, and a void in one
    private static IEnumerable<(string Name, Shape Shape)> Sources()
    {
        yield return ("box", new Box(10, 20, 30).Shape);
        yield return ("cylinder", new Cylinder(3, 10).Shape);
        var block = new Box(20, 16, 12) - new Cylinder(3, 40).Located(Placement.Translation(3, 2, 0)) + new Cone(5, 0, 8).Located(Placement.Translation(-4, -2, 10));
        yield return ("block", block.Solids()[0]);
        yield return ("void", (new Box(20, 16, 12) - new Sphere(3).Located(Placement.Translation(4, 1, 1)) - new Torus(3, 1).Located(Placement.Translation(-5, 0, 0))).Solids()[0]);
        yield return ("left-handed", Kerf.Construction.ShapeTransforms.Transformed(new Cone(5, 3, 8).Shape, Transform3D.Mirror(new Point3D(1, 1, 1))).Value.Shape.Solids()[0]);
        yield return ("lofted", Kerf.Modeling.Operations.Loft([new Rectangle(8, 6), new Circle(3).Located(Placement.Translation(1, 0, 9))]).Value.Part.Shape.Solids()[0]);
    }

    // The solid with its faces, its shells and itself placed as told, in a compound placed so too; null is as it is
    private static Shape Placed(Shape solid, Func<int, Placement?> face, Func<int, Placement?> shell, Placement? own, Placement? group)
    {
        int f = 0, s = 0;
        Shape made = Solid.Create(solid.Shells().Select(old => (Shell)At(
            Shell.Create(old.Faces().Select(x => (Face)At(x, face(f++)))), shell(s++))));
        return At(Compound.Create([At(made, own)]), group);
    }

    private static Shape At(Shape shape, Placement? at) => at is { } p ? shape.MovedAsPlacement(p) : shape;

    private static Result<Shape> Read(Shape shape)
    {
        var data = new MemoryStream();
        Assert.True(BrepFile.Write(shape, data, new() { WithNormals = true }).IsSuccess);
        return BrepFile.Read(new MemoryStream(data.ToArray()));
    }

    // As good as the source moved by the whole of the placements: its size, its place, its mesh, its topology, and nothing left mirrored
    private static void Sound(string name, Shape source, Transform3D whole, Shape read)
    {
        var was = source.Measure(Dimension.Volume).Value;
        var now = read.Measure(Dimension.Volume).Value;
        Assert.True(read.IsValid, name);
        Assert.True(Math.Abs(now.Mass - was.Mass) < 1e-6 * was.Mass, $"{name}: {now.Mass} of {was.Mass}");
        Assert.True(now.CenterOfMass.DistanceTo(was.CenterOfMass.Transformed(whole)) < 1e-6, name);
        Assert.Equal(source.Measure(Dimension.Area).Value.Mass, read.Measure(Dimension.Area).Value.Mass, 1e-5);
        Assert.Equal((source.Faces().Count, source.Edges().Count, source.Vertices().Count), (read.Faces().Count, read.Edges().Count, read.Vertices().Count));
        Assert.True(Math.Abs(SwarfIssues2Issue110Tests.MeshVolume(read) - SwarfIssues2Issue110Tests.MeshVolume(source)) < 2e-3 * was.Mass, $"{name}: mesh {SwarfIssues2Issue110Tests.MeshVolume(read)}");
        foreach (var part in read.Faces().Select(f => (Shape)f).Concat(read.Edges().Select(e => (Shape)e)).Concat(read.Shells().Select(s => (Shape)s)).Concat(read.Solids().Select(s => (Shape)s)))
            Assert.False(part.Placement.Transform.IsNegative, name);
    }

    [Fact]
    public void A_mirror_at_any_level_reads_as_the_solid_it_places()
    {
        foreach (var (name, source) in Sources())
        {
            for (int levels = 1; levels < 16; levels++)
            {
                Placement? On(int level) => (levels & (1 << level)) != 0 ? Mirrors[(level + levels) % 3] : null;
                Transform3D whole = new[] { On(3), On(2), On(1), On(0) }.Aggregate(Placement.Identity, (a, p) => p is { } q ? a * q : a).Transform;
                var read = Read(Placed(source, _ => On(0), _ => On(1), On(2), On(3)));
                Assert.True(read.IsSuccess && read.Diagnostics.IsEmpty, $"{name} {levels}: {string.Join("; ", read.Diagnostics)}");
                Sound($"{name} {levels}", source, whole, read.Value);
            }
        }
    }

    [Fact]
    public void Mirrors_nested_with_turns_between_and_solids_that_share_read_right()
    {
        var random = new Random(155);
        var sources = Sources().ToList();
        for (int i = 0; i < 40; i++)
        {
            var (name, source) = sources[random.Next(sources.Count)];
            Placement? Any() => random.Next(4) switch { 0 => null, 1 => Turn, _ => Mirrors[random.Next(3)] };
            // Two or three compounds deep, turns among the mirrors
            var chain = Enumerable.Range(0, 6).Select(_ => Any()).ToList();
            Shape made = Placed(source, _ => chain[0], _ => chain[1], chain[2], chain[3]);
            made = At(Compound.Create([At(Compound.Create([made]), chain[4])]), chain[5]);
            Transform3D whole = Enumerable.Reverse(chain).Aggregate(Placement.Identity, (a, p) => p is { } q ? a * q : a).Transform;
            var read = Read(made);
            Assert.True(read.IsSuccess && read.Diagnostics.IsEmpty, $"{i}: {string.Join("; ", read.Diagnostics)}");
            Sound($"{i} {name}", source, whole, read.Value);
        }

        // One solid at two places, one mirrored inside: two solids, each right
        Shape box = new Box(10, 20, 30).Shape;
        Shape inner = Solid.Create([(Shell)At(box.Shells()[0], Mirrors[0])]);
        var two = Read(Compound.Create([inner, inner.Moved(Placement.Translation(50, 0, 0)), At(inner, Mirrors[1]), box])).Value;
        Assert.Equal(4, two.Solids().Count);
        Assert.All(two.Solids(), s => Assert.Equal(6000, ((Shape)s).Volume, 1e-6));
        // Reversed, it is held the right way round, and is read so; a solid with no mirror in it stays as it was
        Assert.Equal(6000, Read(inner.Reversed()).Value.Volume, 1e-6);
        // and one only its own mirror was allowed for is read inside out, as Moved leaves it, and said to be
        Shape allowed = At(box, Mirrors[1]).Reversed();
        foreach (Shape shape in new[] { allowed, Compound.Create([allowed, box]), At(Compound.Create([box.Reversed()]), Mirrors[1]), Compound.Create([allowed, inner]) })
        {
            var read = Read(shape);
            Assert.Equal(-6000, ((Shape)read.Value.Solids()[0]).Volume, 1e-6);
            Assert.Equal(["exchange.mirror-inside"], read.Diagnostics.Select(d => d.Code.Value));
            Assert.Contains("reverse it", read.Diagnostics[0].Message, StringComparison.Ordinal);
        }

        // Rightly reversed, or not mirrored, nothing is said
        foreach (Shape shape in new[] { box.Reversed(), At(box, Mirrors[1]), At(At(box, Mirrors[1]).Reversed(), null).MovedAsPlacement(Mirrors[0]) })
            Assert.Empty(Read(shape).Diagnostics);
        // In one compound both ways, and in it reversed: only the solid with no mirror in it is turned
        var both = Compound.Create([inner, inner.Reversed().Moved(Placement.Translation(50, 0, 0)), box]);
        Assert.All(Read(both).Value.Solids(), s => Assert.Equal(6000, ((Shape)s).Volume, 1e-6));
        Assert.Equal([6000, 6000, -6000], Read(both.Reversed()).Value.Solids().Select(s => Math.Round(((Shape)s).Volume, 6)));
    }

    [Fact]
    public void Some_faces_mirrored_take_their_side_from_their_neighbours()
    {
        // A box whose far end is its near end mirrored: the edges they share with the sides are the same edges
        var mirror = Mirrors[0];
        Shape box = new Box(10, 20, 30).Shape;
        Face end = box.Faces().Single(f => f.Center().X > 4.9), far = box.Faces().Single(f => f.Center().X < -4.9);
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        var swap = far.Vertices().ToDictionary(v => (Shape)v, v => ((Shape)end.Vertices().Single(w => w.Center().Transformed(mirror.Transform).DistanceTo(v.Center()) < 1e-9)).MovedAsPlacement(mirror), Kerf.Engine.Topology.ShapeHasher.Instance);
        foreach (bool agree in new[] { true, false })
        {
            Shape image = ((Shape)end).MovedAsPlacement(mirror);
            // As the edges run, the mirrored end is reversed; written the way Moved gives it, it isn't. Both mean the same box
            image = agree ? image.Reversed() : image;
            var sides = box.Faces().Where(f => !((Shape)f).IsSame(end) && !((Shape)f).IsSame(far)).Select(f => Rebuilt(f, far, image)).ToList();
            var shell = Shell.Create([end, (Face)image, .. sides]);
            var read = Read(Solid.Create([shell]));
            Assert.True(read.IsSuccess && read.Diagnostics.IsEmpty, string.Join("; ", read.Diagnostics));
            Assert.Equal(6000, read.Value.Volume, 1e-6);
            Assert.Equal(6000, SwarfIssues2Issue110Tests.MeshVolume(read.Value), 1e-6);
            Assert.Equal(12, read.Value.Edges().Count);
            Assert.True(read.Value.IsValid, $"{agree}: {string.Join("; ", read.Value.Validate().Problems)}");
        }

        // The side with its edge on the far end replaced by the image's edge there
        Face Rebuilt(Face side, Face old, Shape image)
        {
            var surface = Kerf.Engine.Topology.Brep.Tool.Surface(side)!;
            Face made = new();
            builder.MakeFace(ref made, surface, side.Tolerance);
            Wire wire = new();
            builder.MakeWire(ref wire);
            foreach (Edge edge in side.Oriented(Orientation.Forward).Wires()[0].Edges())
            {
                if (end.Edges().Any(e => ((Shape)e).IsSame(edge)))
                {
                    builder.Add(wire, edge);
                    continue;
                }

                Edge on = old.Edges().FirstOrDefault(e => ((Shape)e).IsSame(edge));
                if (((Shape)on).IsDefault)
                {
                    // A long edge between the ends, from an end vertex to its image
                    var ends = ((Edge)((Shape)edge).Oriented(Orientation.Forward)).Vertices().Select(v => swap.TryGetValue(v, out var w) ? w.Oriented(((Shape)v).Orientation) : v).ToList();
                    Kerf.Engine.Topology.Brep.Tool.Range(edge, out double first, out double last);
                    Edge line = _long.TryGetValue(edge, out var known) ? known : Long(edge, ends, first, last);
                    builder.Add(wire, ((Shape)line).Oriented(((Shape)edge).Orientation));
                    continue;
                }

                Edge twin = image.Edges().Single(e => e.PositionAt(0.5).DistanceTo(edge.PositionAt(0.5)) < 1e-9);
                bool same = Start(twin).DistanceTo(Start(edge)) < 1e-9;
                builder.Add(wire, same ? twin : ((Shape)twin).Reversed());
            }

            ((Shape)wire).Closed(true);
            builder.Add(made, wire);
            return (Face)((Shape)made).Oriented(((Shape)side).Orientation);
        }

        static Point3D Start(Edge edge) => Kerf.Engine.Topology.Exploration.FirstVertex(edge, true).Center();

        Edge Long(Edge edge, List<Shape> ends, double first, double last)
        {
            Edge made = new();
            builder.MakeEdge(ref made, Kerf.Engine.Topology.Brep.Tool.Curve(edge, out _, out _)!, edge.Tolerance);
            foreach (var v in ends)
                builder.Add(made, v);
            builder.Range(made, first, last);
            return _long[edge] = made;
        }
    }

    [Fact]
    public void A_mirror_under_the_deepest_compounds_reads_right()
    {
        Shape shape = Solid.Create([(Shell)At(new Box(10, 20, 30).Shape.Shells()[0], Mirrors[0])]);
        // Compounds nest 64 deep at most; every one here mirrors too, 60 in all
        for (int i = 0; i < 60; i++)
            shape = Compound.Create([At(shape, Mirrors[i % 3])]);
        var read = Read(shape);
        Assert.True(read.Diagnostics.IsEmpty);
        Assert.Equal(6000, read.Value.Volume, 1e-6);
    }

    private readonly Dictionary<Shape, Edge> _long = new(Kerf.Engine.Topology.ShapeHasher.Instance);

    [Fact]
    public void Solids_that_share_a_face_share_it_still()
    {
        var fuse = new Kerf.Engine.Booleans.BooleanBuilder();
        fuse.AddArgument(new Box(10, 20, 30).Shape);
        fuse.AddArgument(new Box(10, 20, 30).Located(Placement.Translation(10, 0, 0)).Shape);
        fuse.Perform();
        Shape pair = fuse.Shape();
        Assert.Equal((2, 11, 20), (pair.Solids().Count, pair.Faces().Count, pair.Edges().Count));
        foreach (bool composite in new[] { true, false })
        {
            // The mirror on the shell of one and on the faces of the other
            var solids = pair.Solids().Select((s, i) => Solid.Create(s.Shells().Select(q => i == 0
                ? (Shell)At(q, Mirrors[1])
                : Shell.Create(q.Faces().Select(f => (Face)At(f, Mirrors[1])))))).ToList();
            var read = Read(composite ? CompositeSolid.Create(solids) : Compound.Create(solids.Select(s => (Shape)s)));
            Assert.True(read.IsSuccess && read.Diagnostics.IsEmpty);
            Assert.Equal((2, 11, 20), (read.Value.Solids().Count, read.Value.Faces().Count, read.Value.Edges().Count));
            Assert.All(read.Value.Solids(), s => Assert.Equal(6000, ((Shape)s).Volume, 1e-6));
        }
    }

    [Fact]
    public void A_stored_mesh_goes_with_its_faces()
    {
        foreach (var (name, source) in Sources())
        {
            Shape meshed = source.MeshedCopy(0.05, 0.3, relative: false);
            double volume = StoredVolume(meshed);
            Assert.True(Math.Abs(volume - source.Volume) < 0.05 * source.Volume);
            Assert.Equal(volume, StoredVolume(meshed.Moved(Mirrors[0])), 1e-6 * volume);
            foreach (int levels in new[] { 1, 2, 3, 7, 10 })
            {
                Placement? On(int level) => (levels & (1 << level)) != 0 ? Mirrors[level % 3] : null;
                var read = Read(Placed(meshed, _ => On(0), _ => On(1), On(2), On(3)));
                Assert.Equal(volume, StoredVolume(read.Value), 1e-6 * volume);
                // Every edge's polygon is on its curve still
                foreach (Face face in read.Value.Faces())
                    foreach (Edge edge in face.Edges())
                    {
                        var mesh = Kerf.Engine.Topology.Brep.Tool.Triangulation(face, out var at)!;
                        var on = Kerf.Engine.Topology.Brep.Tool.PolygonOnTriangulation(edge, mesh, at);
                        Assert.NotNull(on);
                        Point3D node = mesh.Node(on.Node(1)).Transformed(at.Transform);
                        Assert.True(edge.Vertices().Min(v => v.Center().DistanceTo(node)) < 1e-6, name);
                    }
            }
        }
    }

    [Fact]
    public void The_normals_of_a_stored_mesh_face_as_its_triangles_do()
    {
        foreach (var (name, source) in Sources())
        {
            Shape meshed = source.MeshedCopy(0.05, 0.3, relative: false);
            foreach (Face face in meshed.Faces())
            {
                var mesh = Kerf.Engine.Topology.Brep.Tool.Triangulation(face, out _)!;
                typeof(Kerf.Engine.Foundation.Transient).GetField("_isFrozen", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)!.SetValue(mesh, false);
                Kerf.Engine.Construction.Library.ToolTriangulatedShape.ComputeNormals(face, mesh);
            }

            // At a tip or on a sliver a corner's normal may stand past square to its triangle: as many as before, and few
            int few = Against(meshed, out int all);
            Assert.True(few <= all / 100, $"{name}: {few} of {all}");
            foreach (var (way, shape) in new (string, Shape)[]
            {
                ("Moved", meshed.Moved(Mirrors[0])), ("Located", meshed.Located(Mirrors[1])), ("twice", meshed.Moved(Mirrors[0]).Moved(Mirrors[1])),
                ("read", Read(meshed).Value), ("read, root", Read(At(meshed, Mirrors[1])).Value),
                ("read, shell", Read(Placed(meshed, _ => null, _ => Mirrors[0], null, null)).Value),
                ("read, faces", Read(Placed(meshed, _ => Mirrors[2], _ => null, null, null)).Value),
                ("read, faces and shell", Read(Placed(meshed, _ => Mirrors[2], _ => Mirrors[1], null, null)).Value),
                ("read, all", Read(Placed(meshed, _ => Mirrors[2], _ => Mirrors[1], Mirrors[0], null)).Value),
            })
            {
                Assert.True(StoredVolume(shape) > 0, $"{name} {way}");
                Assert.True(Math.Abs(Against(shape, out int now) - few) <= all / 100 && now == all, $"{name} {way}: {Against(shape, out _)} of {now}");
            }
        }

        static int Against(Shape shape, out int all)
        {
            int against = all = 0;
            foreach (Face face in shape.Faces())
            {
                var mesh = Kerf.Engine.Topology.Brep.Tool.Triangulation(face, out _)!;
                Assert.True(mesh.HasNormals);
                for (int i = 1; i <= mesh.TriangleCount; i++, all++)
                {
                    mesh.Triangle(i).Get(out int a, out int b, out int c);
                    Vector3D turn = (mesh.Node(b) - mesh.Node(a)).Cross(mesh.Node(c) - mesh.Node(a));
                    Direction3D normal = mesh.Normal(a);
                    against += turn.X * normal.X + turn.Y * normal.Y + turn.Z * normal.Z < 0 ? 1 : 0;
                }
            }

            return against;
        }
    }

    [Fact]
    public void Solids_put_right_under_their_mirrors_read_right_too()
    {
        foreach (var (name, source) in Sources())
        {
            var shells = source.Shells().Select(s => (Shape)s).ToList();
            Shape Faces(int shell, Func<int, bool> reversed) => Shell.Create(((Shape)shells[shell]).Faces().Select((f, i) => (Face)(reversed(i) ? At(f, Mirrors[0]).Reversed() : At(f, Mirrors[0]))));
            var made = new List<(string Way, Shape Solid)>
            {
                // Each held the right way round: whoever wrote it had allowed for the mirror
                ("shells reversed", Solid.Create(shells.Select(s => (Shell)At(s, Mirrors[0]).Reversed()))),
                ("faces reversed", Solid.Create(shells.Select((_, i) => (Shell)Faces(i, _ => true)))),
                // And two mirrors that cancel, one of them allowed for
                ("faces reversed, shells not", Solid.Create(shells.Select((_, i) => (Shell)At(Faces(i, _ => true), Mirrors[1])))),
                // The faces unlike each other
                ("some faces reversed", Solid.Create(shells.Select((_, i) => (Shell)Faces(i, f => f % 2 == 0)))),
                // One shell of it mirrored in place by two that cancel
                ("one shell twice", Solid.Create(shells.Select((s, i) => i == 0 ? (Shell)At(Shell.Create(s.Faces().Select(f => (Face)At(f, Mirrors[1]).Reversed())), Mirrors[1]) : (Shell)s))),
            };
            var oriented = Solid.Create(shells.Select(s => (Shell)At(s, Mirrors[0])));
            Assert.True(Kerf.Engine.Construction.Library.BrepLibrary.OrientClosedSolid(ref oriented));
            Assert.Equal(source.Volume, ((Shape)oriented).Volume, 1e-6 * source.Volume);
            made.Add(("solid reversed", oriented));
            foreach (var (way, solid) in made)
            {
                foreach (Placement? on in new Placement?[] { null, Mirrors[2] })
                {
                    var read = Read(Compound.Create([At(solid, on)]));
                    Assert.True(read.IsSuccess && read.Diagnostics.IsEmpty, $"{name} {way}: {string.Join("; ", read.Diagnostics)}");
                    Transform3D whole = ((on ?? Placement.Identity) * (way is "one shell twice" ? Placement.Identity : way is "faces reversed, shells not" ? Mirrors[1] * Mirrors[0] : Mirrors[0])).Transform;
                    Sound($"{name} {way}", source, whole, read.Value);
                }
            }
        }
    }

    [Fact]
    public void A_shell_nothing_tells_the_side_of_is_left_and_said_and_every_other_mirror_goes()
    {
        Shape box = new Box(10, 20, 30).Shape;
        var faces = box.Shells()[0].Faces();
        Shape clear = Solid.Create([(Shell)At(box.Moved(Placement.Translation(100, 0, 0)).Shells()[0], Mirrors[0])]);
        foreach (var (way, unclear) in new (string, Shape)[]
        {
            ("a face from elsewhere", Solid.Create([Shell.Create(faces.Select((f, i) => i == 0 ? (Face)At(f, Mirrors[0]) : f))])),
            ("an open shell", Solid.Create([(Shell)At(Shell.Create(faces.Skip(1)), Mirrors[0])])),
        })
        {
            foreach (Placement? on in new Placement?[] { null, Mirrors[1] })
            {
                var read = Read(At(Compound.Create([unclear, clear]), on));
                Assert.Equal(["exchange.mirror-inside"], read.Diagnostics.Select(d => d.Code.Value));
                Assert.Equal(6000, ((Shape)read.Value.Solids()[1]).Volume, 1e-6);
                Assert.DoesNotContain(read.Value.Solids()[1].Faces(), f => ((Shape)f).Placement.Transform.IsNegative);
                // Where the data puts them
                foreach (var (was, now) in At(unclear, on).Faces().Zip(read.Value.Solids()[0].Faces()))
                    Assert.True(was.Center().DistanceTo(now.Center()) < 1e-9, way);
            }
        }
    }

    [Fact]
    public void Shells_not_closed_or_nested_deeper_than_a_void_are_left_and_said()
    {
        Shape big = new Box(40, 40, 40).Shape.Shells()[0], hole = ((Shape)new Box(20, 20, 20).Shape.Shells()[0]).Reversed(), lump = new Box(6, 6, 6).Shape.Shells()[0];
        // Six faces that share no edges, as data not sewn holds them
        Shape loose = Shell.Create(Enumerable.Range(0, 6).Select(i => new Box(40, 40, 40).Shape.Faces()[i]));
        Shape Allowed(Shape shell) => At(shell, Mirrors[0]).Reversed();
        foreach (var (way, solid) in new (string, Shape)[]
        {
            ("loose outside", Solid.Create([(Shell)loose, (Shell)Allowed(hole)])),
            ("outside missing a face", Solid.Create([Shell.Create(big.Faces().Skip(1)), (Shell)Allowed(hole)])),
            ("lump in the void", Solid.Create([(Shell)Allowed(big), (Shell)Allowed(hole), (Shell)Allowed(lump)])),
            ("lump in the void, mirrored", Solid.Create([(Shell)At(big, Mirrors[0]), (Shell)At(hole, Mirrors[0]), (Shell)At(lump, Mirrors[0])])),
        })
        {
            var read = Read(solid);
            Assert.True(read.Diagnostics.Select(d => d.Code.Value).SequenceEqual(["exchange.mirror-inside"]), way);
            Assert.Equal(Raw(solid), Raw(read.Value), 1e-6);
        }

        // Shells and faces within the material bound nothing, and need no side
        Shape within = lump.Oriented(Orientation.Internal), apart = lump.Moved(Placement.Translation(10, 0, 0)), sheet = Shell.Create(apart.Faces().Take(2).Select(f => (Face)((Shape)f).Oriented(Orientation.Internal)));
        Shape holding = Solid.Create([(Shell)big, (Shell)within, (Shell)sheet]);
        foreach (int levels in new[] { 1, 2, 3, 4, 6 })
        {
            Placement? On(int level) => (levels & (1 << level)) != 0 ? Mirrors[level] : null;
            var read = Read(Placed(holding, _ => On(0), _ => On(1), On(2), null));
            Assert.Empty(read.Diagnostics);
            Assert.Equal(64000, Raw(read.Value), 1e-6);
            Assert.Equal(holding.IsValid, read.Value.IsValid);
        }

        // Two lumps side by side, and two voids, are told
        Shape Beside(Shape shell, double x) => shell.MovedAsPlacement(Placement.Translation(x, 0, 0));
        foreach (var (volume, solid) in new (double, Shape)[]
        {
            (64216, Solid.Create([(Shell)Allowed(big), (Shell)Allowed(Beside(lump, 90))])),
            (63568, Solid.Create([(Shell)Allowed(big), (Shell)At(Beside(lump, 10), Mirrors[0]), (Shell)Allowed(Beside(lump, -10))])),
        })
        {
            var read = Read(solid);
            Assert.Empty(read.Diagnostics);
            Assert.Equal(volume, Raw(read.Value), 1e-6);
        }

        static double Raw(Shape shape) => Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeProperties(shape).Mass();
    }

    [Fact]
    public void A_solid_with_a_lump_beside_voids_is_checked_and_read()
    {
        // The check of a solid stopped at the second shell facing out, and then compared shells it hadn't looked at: a null
        // reference, from IsValid too (review 4)
        Shape Cube(double side, double x) => ((Shape)new Box(side, side, side).Shape.Moved(Placement.Translation(x, 0, 0))).Shells()[0];
        var shells = new[] { Cube(60, 0), Cube(10, 0).Reversed(), Cube(6, 15).Reversed(), Cube(5, 60) };
        int right = 0;
        foreach (int order in Enumerable.Range(0, 256))
        {
            int[] at = [order & 3, (order >> 2) & 3, (order >> 4) & 3, order >> 6];
            if (at.Distinct().Count() == 4)
            {
                Assert.False(((Shape)Solid.Create(at.Select(i => (Shell)shells[i]))).IsValid);
                foreach (int mirrored in new[] { 0, 1, 2, 3 })
                {
                    foreach (bool allowed in new[] { false, true })
                    {
                        Shape held = Solid.Create(at.Select(i => (Shell)(i != mirrored ? shells[i] : allowed ? At(shells[i], Mirrors[0]).Reversed() : At(shells[i], Mirrors[0]))));
                        var read = Read(held);
                        // The check takes a shell that faces in for a void wherever it is, unless one before it in the solid
                        // tells, so a few of these pass for valid as held: those are left so and said
                        bool left = !read.Diagnostics.IsEmpty;
                        Assert.True(!left || (read.Diagnostics.Single().Code.Value == "exchange.mirror-inside" && held.IsValid && !allowed), $"{string.Join(",", at)} {mirrored} {allowed}");
                        Assert.Equal(left ? Raw(held) : 216000 - 1000 - 216 + 125, Raw(read.Value), 1e-6);
                        right += left ? 0 : 1;
                    }
                }
            }
        }

        // Of 192
        Assert.True(right >= 160, $"{right}");

        static double Raw(Shape shape) => Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeProperties(shape).Mass();
    }

    [Fact]
    public void A_check_that_fails_leaves_the_solid_as_held_and_says_so()
    {
        Shape big = new Box(40, 40, 40).Shape.Shells()[0], hole = ((Shape)new Box(20, 20, 20).Shape.Shells()[0]).Reversed();
        Shape held = Solid.Create([(Shell)big, (Shell)At(hole, Mirrors[0])]);
        static double Raw(Shape shape) => Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeProperties(shape).Mass();
        static double Volume(Shape shape) => Raw(shape.Type == ShapeKind.Shell ? Solid.Create([(Shell)shape]) : shape);
        static T Fails<T>() => throw new NullReferenceException();
        Assert.Equal(72000, Raw(held), 1e-6);
        Assert.Equal(56000, Raw(MirroredPlacements.SettledInside(held, Volume, (_, _) => true, _ => true, out bool unclear)), 1e-6);
        Assert.False(unclear);
        int asked = 0;
        foreach (var (what, volume, within, valid) in new (string, Func<Shape, double>, Func<Shape, Shape, bool?>, Func<Shape, bool>)[]
        {
            ("volume", _ => Fails<double>(), (_, _) => true, _ => true),
            ("within", Volume, (_, _) => Fails<bool?>(), _ => true),
            ("valid, turned", Volume, (_, _) => true, _ => Fails<bool>()),
            ("valid, held", Volume, (_, _) => true, _ => asked++ > 0 && Fails<bool>()),
        })
        {
            Assert.True(Math.Abs(Raw(MirroredPlacements.SettledInside(held, volume, within, valid, out unclear)) - 72000) < 1e-6, what);
            Assert.True(unclear, what);
        }

        Assert.Equal(2, asked);
        Assert.Throws<OperationCanceledException>(() => MirroredPlacements.SettledInside(held, Volume, (_, _) => true, _ => throw new OperationCanceledException(), out _));
    }

    [Fact]
    public void Voids_near_a_wall_whose_boxes_poke_out_are_voids()
    {
        // The box of a shell is wider than the shell: a torus's reached 20.606 where the torus stops at 19.7 (review 3)
        var turn = Placement.Rotation(Angle.FromDegrees(33), Angle.FromDegrees(-41), Angle.FromDegrees(17));
        var voids = new (string Name, Shape Shape)[]
        {
            ("torus", new Torus(8, 3).Shape), ("turned torus", new Torus(8, 3).Shape.Moved(turn)),
            ("ellipsoid", Kerf.Construction.ShapeTransforms.Transformed(new Sphere(4).Shape, GeneralTransform3D.FromMatrix4x4([1, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0.6, 0, 0, 0, 0, 1])).Value.Shape.Solids()[0]),
            ("cone", new Cone(6, 0, 9).Shape), ("turned cone", new Cone(6, 1, 9).Shape.Moved(turn)), ("cylinder", new Cylinder(4, 9).Shape.Moved(turn)),
            ("loft", Kerf.Modeling.Operations.Loft([new Rectangle(8, 6), new Circle(3).Located(Placement.Translation(1, 0, 9))]).Value.Part.Shape.Solids()[0].Moved(turn)),
        };
        voids = [.. voids, ("turned ellipsoid", voids[2].Shape.Moved(turn))];
        Shape big = new Box(40, 40, 40).Shape.Shells()[0];
        int poke = 0;
        foreach (var (name, body) in voids)
        {
            var points = Kerf.Meshing.Mesher.Mesh(body, new Kerf.Meshing.MeshOptions { LinearDeflection = 0.005 }).Value.ToPointArray();
            foreach (var (x, y, z) in new[] { (1, 0, 0), (0, 1, 0), (1, 1, 1) })
            {
                // Up to 0.1 from the walls
                double To(int on, double most) => on * (19.9 - most);
                Shape near = body.Moved(Placement.Translation(To(x, points.Max(p => p.X)), To(y, points.Max(p => p.Y)), To(z, points.Max(p => p.Z))));
                Shape hole = near.Shells()[0].Reversed();
                Kerf.Engine.Geometry.Bounds.Box box = new();
                Kerf.Engine.Measurement.Bounds.Add(hole, ref box, false);
                box.Get(out _, out _, out _, out double wide, out double deep, out _);
                poke += wide > 20 || deep > 20 ? 1 : 0;
                Shape plain = Solid.Create([(Shell)big, (Shell)hole]);
                Assert.True(plain.IsValid, name);
                Shape Mirrored(Shape shell, bool allowed) => allowed ? At(shell, Mirrors[1]).Reversed() : At(shell, Mirrors[1]);
                foreach (bool allowed in new[] { true, false })
                {
                    foreach (var (way, held) in new (string, Shape)[]
                    {
                        ("both", Solid.Create([(Shell)Mirrored(big, allowed), (Shell)Mirrored(hole, allowed)])),
                        ("faces", Placed(plain, _ => Mirrors[1], _ => null, null, null).Solids()[0]),
                        ("both, last first", Solid.Create([(Shell)Mirrored(hole, allowed), (Shell)Mirrored(big, allowed)])),
                    })
                    {
                        var read = Read(held);
                        Assert.True(read.Diagnostics.IsEmpty && read.Value.IsValid, $"{name} {x}{y}{z} {allowed} {way}: {string.Join("; ", read.Diagnostics)}");
                        Assert.True(Math.Abs(read.Value.Volume - plain.Volume) < 1e-6 * plain.Volume, $"{name} {x}{y}{z} {allowed} {way}: {read.Value.Volume} of {plain.Volume}");
                    }
                }
            }
        }

        // Its box reaching into another's makes no void of a lump: a ball in a ring's hole
        Shape ring = new Torus(8, 3).Shape.Shells()[0], ball = new Sphere(2).Shape.Shells()[0];
        var lumps = Read(Solid.Create([(Shell)At(ring, Mirrors[1]).Reversed(), (Shell)At(ball, Mirrors[1]).Reversed()]));
        Assert.True(lumps.Diagnostics.IsEmpty);
        Assert.Equal(new Torus(8, 3).Volume + new Sphere(2).Volume, lumps.Value.Volume, 1e-3);
        Assert.True(poke > 0);
    }

    [Fact]
    public void A_mirror_inside_a_scaled_root_reads_right()
    {
        foreach (var (name, source) in Sources())
        {
            foreach (double scale in new[] { 2.0, -2.0 })
            {
                // Kerf makes no scaled placement, but data may hold one: its table's entry is written over
                var root = Placement.FromTransform(Transform3D.FromValues(Math.Sign(scale), 0, 0, 5.125, 0, 1, 0, 0, 0, 0, 1, 0));
                foreach (int levels in new[] { 1, 2, 3, 4, 6, 7 })
                {
                    Placement? On(int level) => (levels & (1 << level)) != 0 ? Mirrors[level] : null;
                    var data = new MemoryStream();
                    Assert.True(BrepFile.Write(Placed(source, _ => On(0), _ => On(1), On(2), root), data).IsSuccess);
                    string text = System.Text.Encoding.ASCII.GetString(data.ToArray());
                    string made = System.Text.RegularExpressions.Regex.Replace(text, @"-?1\s+-?0\s+-?0\s+5\.125\s+-?0\s+1\s+-?0\s+-?0\s+-?0\s+-?0\s+1\s+-?0", $"{scale} 0 0 5.125\n0 2 0 0\n0 0 2 0");
                    Assert.NotEqual(text, made);
                    var read = BrepFile.Read(new MemoryStream(System.Text.Encoding.ASCII.GetBytes(made)));
                    Assert.Equal(["exchange.root-scaled"], read.Diagnostics.Select(d => d.Code.Value));
                    Assert.True(read.Value.IsValid, $"{name} {scale} {levels}");
                    Assert.True(Math.Abs(read.Value.Volume - 8 * source.Volume) < 1e-5 * 8 * source.Volume, $"{name} {scale} {levels}: {read.Value.Volume}");
                }
            }
        }
    }

    [Fact]
    public void Meshed_faces_in_no_solid_keep_their_meshes_facing_as_they_did()
    {
        Shape box = new Box(10, 20, 30).Shape.MeshedCopy(0.05, 0.3, relative: false);
        Shape faces = Compound.Create(box.Faces().Select(f => At(f, Mirrors[0])));
        Shape inner = Solid.Create([(Shell)At(new Box(1, 1, 1).Shape.MeshedCopy(0.05, 0.3, relative: false).Shells()[0], Mirrors[0])]);
        foreach (var (way, shape) in new (string, Shape)[]
        {
            ("Moved", Compound.Create(box.Faces().Select(f => ((Shape)f).Moved(Mirrors[0])))),
            ("Located", Compound.Create(box.Faces().Select(f => ((Shape)f).Located(Mirrors[0])))),
            ("read", Read(faces).Value),
            ("read, beside a mirror inside", Compound.Create(Read(Compound.Create([faces, inner])).Value.Faces().Take(6).Select(f => (Shape)f))),
            ("read, under two", Compound.Create(Read(Compound.Create([At(faces, Mirrors[1]), inner])).Value.Faces().Take(6).Select(f => (Shape)f))),
            ("read, the faces of a solid too", Compound.Create(Read(Compound.Create([faces, inner, Solid.Create([(Shell)At(box.Shells()[0], Mirrors[0])])])).Value.Faces().Take(6).Select(f => (Shape)f))),
        })
        {
            Assert.True(Math.Abs(StoredVolume(shape) - 6000) < 1e-6, $"{way}: {StoredVolume(shape)}");
            foreach (Face face in shape.Faces())
                foreach (Edge edge in face.Edges())
                    Assert.True(Kerf.Engine.Topology.Brep.Tool.PolygonOnTriangulation(edge, Kerf.Engine.Topology.Brep.Tool.Triangulation(face, out var at)!, at) is not null, way);
        }
    }

    // Six times what the meshes stored on the faces enclose, over six
    private static double StoredVolume(Shape shape)
    {
        double sum = 0;
        foreach (Face face in shape.Faces())
        {
            var mesh = Kerf.Engine.Topology.Brep.Tool.Triangulation(face, out var at)!;
            int side = ((Shape)face).Orientation == Orientation.Reversed ? -1 : 1;
            for (int i = 1; i <= mesh.TriangleCount; i++)
            {
                mesh.Triangle(i).Get(out int n1, out int n2, out int n3);
                Vector3D At(int n) => mesh.Node(n).Transformed(at.Transform) - new Point3D(0, 0, 0);
                sum += side * At(n1).Dot(At(n2).Cross(At(n3))) / 6;
            }
        }

        return sum;
    }

    [Fact]
    public void Step_carries_what_was_read()
    {
        foreach (var (name, source) in Sources())
        {
            var read = Read(Placed(source, _ => Mirrors[1], _ => null, Mirrors[2], Mirrors[0])).Value;
            var stream = new MemoryStream();
            Assert.True(Kerf.Exchange.Step.Write(Kerf.Exchange.ModelNode.Part(read), stream).IsSuccess, name);
            Assert.Equal(source.Volume, Importers.ImportStep(new MemoryStream(stream.ToArray())).Value.Volume, 1e-5 * source.Volume);
        }
    }
}
