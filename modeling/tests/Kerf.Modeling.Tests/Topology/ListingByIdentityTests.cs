using System.Globalization;
using System.Reflection;
using TShape = Kerf.Engine.Topology.TShape;
using Ops = Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// A shape's sub-shapes are listed once each by identity (<c>IsSame</c>), never by hash, and nothing a model is made of
/// follows the hashes the kernel draws at random (decision 2790). A TShape's hash is 31 random bits, so two different
/// sub-shapes share one about once in 2³¹ pairs: Kerf listed them as one, and an edge went missing from <c>Edges()</c>
/// (an imported plate listed 18 of its 19). Chance can't be made to happen in a test, so these make hashes collide by hand.
/// </summary>
/// <remarks>
/// The tests that change how hashes are drawn run alone: the kernel draws them for every TShape in the process, and a
/// test running beside one would have its hashes drawn the same way (which is harmless, but slow where every hash is one).
/// </remarks>
[Collection(HashDrawing.Name)]
public sealed class ListingByIdentityTests
{
    // Gives the second shape's TShape the first's hash, as two drawn at random can be. Found by name, so that if the field
    // goes this fails and says so rather than testing nothing.
    private static void SameHash(Shape first, Shape second)
    {
        var data = typeof(Shape).GetField("_tShape", BindingFlags.Instance | BindingFlags.NonPublic)
                   ?? throw new InvalidOperationException("Shape._tShape is gone: find how a shape's hash is drawn now.");
        object a = data.GetValue(first)!, b = data.GetValue(second)!;
        var hash = typeof(TShape).GetField("_hash", BindingFlags.Instance | BindingFlags.NonPublic)
                   ?? throw new InvalidOperationException("TShape._hash is gone: find how a shape's hash is drawn now.");
        hash.SetValue(b, hash.GetValue(a));
        Assert.Equal(first.GetHashCode(), second.GetHashCode());
        Assert.False(first.IsSame(second));
    }

    [Fact]
    public void Two_edges_with_one_hash_are_both_listed()
    {
        var box = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape;
        var edges = ((Shape)box).AllEdges();
        SameHash(edges[0], edges[1]);

        Assert.Equal(12, box.Edges().Count);
        Assert.Equal(12, box.SubShapesOfType(ShapeKind.Edge).Count);
        // In the order exploration first reaches them, as before
        Assert.Equal(edges.Select(e => e.AsShape()), box.Edges().Select(e => (Shape)e), ShapeComparer.Same);
        // And so a fillet of them all rounds both
        var rounded = Ops.Fillet(box, box.Edges(), 1).Value;
        Assert.Equal(26, rounded.Faces().Count);
    }

    [Fact]
    public void Two_faces_and_two_vertices_with_one_hash_are_both_listed()
    {
        var box = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape;
        var faces = ((Shape)box).AllFaces();
        var vertices = ((Shape)box).AllVertices();
        SameHash(faces[0], faces[1]);
        SameHash(vertices[0], vertices[5]);

        Assert.Equal(6, box.Faces().Count);
        Assert.Equal(8, box.Vertices().Count);
        Assert.Equal(12, box.Edges().Count);
        Assert.Equal(6, box.SubShapesOfType(ShapeKind.Face).Count);
    }

    [Fact]
    public void Two_solids_with_one_hash_are_both_listed()
    {
        var a = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        var b = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape;
        SameHash(a, b);
        var both = Compound.Create(((IEnumerable<Solid>)[a, b]).Select(shape => ((IShape)shape).AsShape()));
        Assert.Equal(2, both.Solids().Count);
        Assert.Equal(12, both.Faces().Count);
    }

    [Fact]
    public void A_sub_shape_reached_twice_is_listed_once_where_first_reached_in_the_orientation_last_reached()
    {
        // The rule the listing kept from build123d: orientations of one sub-shape count once
        var e = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var f = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 1, 0), new Point3D(1, 1, 0)).Value;
        var reversed = ((Shape)e).Reversed();
        var listed = Compound.Create([e, f, reversed]).SubShapesOfType(ShapeKind.Edge);
        Assert.Equal(2, listed.Count);
        Assert.True(listed[0].IsSame(e));
        Assert.Equal(reversed.Orientation, listed[0].Orientation);
        Assert.True(listed[1].IsSame(f));
    }

    [Fact]
    public void One_sub_shape_at_two_places_is_listed_twice()
    {
        // IsSame is the same TShape at the same location: a copy moved is another sub-shape
        var e = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var moved = e.Moved(Placement.Translation(new Vector3D(0, 5, 0)));
        Assert.Equal(2, Compound.Create(((IEnumerable<Edge>)[e, moved]).Select(shape => ((IShape)shape).AsShape())).Edges().Count);
    }

    [Fact]
    public void A_compound_of_150000_edges_lists_them_all()
    {
        // 150,000 hashes drawn at random hold about five pairs that collide: offline.10 listed 149,995 or so
        var compound = Compound.Create(Enumerable.Range(0, 150_000).Select(i => (Shape)global::Kerf.Construction.ShapeFactory.Line(new(i, 0, 0), new(i, 1, 0)).Value));
        Assert.Equal(150_000, compound.Edges().Count);
        Assert.Equal(150_000, ((Shape)compound).AllEdges().Length);
    }

    [Fact]
    public void Where_every_hash_is_one_every_listing_is_whole()
    {
        // The worst case: each TShape the same hash, so the hash tells no two apart
        using var _ = HashDrawing.Use(() => 7);
        var box = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape;
        Assert.Equal(7, HashOfTShape(box));
        Assert.Equal(8, box.Vertices().Count);
        Assert.Equal(12, box.Edges().Count);
        Assert.Equal(6, box.Faces().Count);
        Assert.Single(box.Solids());
        Assert.Equal(12, ((Shape)box).AllEdges().Length);
        var rounded = Ops.Fillet(box, box.Edges(), 1).Value;
        Assert.Equal(26, rounded.Faces().Count);
    }

    private static int HashOfTShape(Shape shape) =>
        (int)typeof(TShape).GetField("_hash", BindingFlags.Instance | BindingFlags.NonPublic)!
            .GetValue(typeof(Shape).GetField("_tShape", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(shape))!;

    // ---- nothing follows the hash ----

    // Representative models: a Boolean, a fillet, a shell and a pattern, and the four together
    private static IEnumerable<(string Name, Func<Part> Make)> Models()
    {
        yield return ("Boolean", () => new Box(20, 10, 4) - new Cylinder(2, 10));
        yield return ("fillet", () =>
        {
            Part holed = new Box(20, 10, 6) - new Cylinder(2, 10);
            return Ops.Fillet(holed, holed.Edges(), 0.5).Value;
        });
        yield return ("shell", () =>
        {
            Part box = new Box(20, 10, 6);
            var top = box.Faces().OrderBy(f => f.Center().Z).Last();
            return Ops.Hollow(box, -1, new ModelOffsetOptions { Openings = [top] }).Value;
        });
        yield return ("pattern", () =>
        {
            Part hole = new Cylinder(1.5, 10);
            return new Box(40, 30, 3) - (IEnumerable<ModelShape>)(new GridPlacements(10, 8, 3, 3) * hole);
        });
    }

    // Everything about a model's listings that a caller could read, in order: each sub-shape's kind, orientation and
    // place, for its faces, edges and vertices
    private static string Signature(Part part)
    {
        static string P(Point3D p) => string.Create(CultureInfo.InvariantCulture, $"({p.X:R},{p.Y:R},{p.Z:R})");
        var lines = new List<string>();
        foreach (var f in part.Faces())
            lines.Add(string.Create(CultureInfo.InvariantCulture, $"F {f.GeometryKind} {((Shape)f).Orientation} {f.Area:R} {P(f.Bounds().Value.Center)}"));
        foreach (var e in part.Edges())
            lines.Add(string.Create(CultureInfo.InvariantCulture, $"E {e.GeometryKind} {((Shape)e).Orientation} {e.Length:R} {P(e.Bounds().Value.Center)}"));
        foreach (var v in part.Vertices())
            lines.Add($"V {P(v.Center())}");
        return string.Join("\n", lines);
    }

    public static TheoryData<string> ModelNames() => [.. Models().Select(m => m.Name)];

    [Theory]
    [MemberData(nameof(ModelNames))]
    public void A_model_comes_out_the_same_whatever_hashes_are_drawn(string name)
    {
        var make = Models().Single(m => m.Name == name).Make;
        var drawn = make();
        string expected = Signature(drawn);

        // Drawn at random again, from two seeds, in the order of creation, in the reverse order, and all one
        var ways = new (string Way, Func<Func<int>> Draw)[]
        {
            ("random", () => null!),
            ("seed 1", () => Seeded(1)),
            ("seed 2", () => Seeded(2)),
            ("ascending", () => Counting(1)),
            ("descending", () => Counting(-1)),
            ("all one", () => () => 7),
        };
        foreach (var (way, draw) in ways)
        {
            Func<int>? d = draw();
            using var _ = d is null ? default : HashDrawing.Use(d);
            Assert.True(expected == Signature(make()), $"The {name} model changed with hashes drawn {way}.");
        }

        static Func<int> Seeded(int seed)
        {
            var random = new Random(seed);
            return () =>
            {
                lock (random)
                    return random.Next();
            };
        }

        static Func<int> Counting(int step)
        {
            int next = step > 0 ? 0 : int.MaxValue;
            return () => Interlocked.Add(ref next, step) & int.MaxValue;
        }
    }
}

/// <summary>
/// Changes how the kernel draws TShapes' hashes for as long as it's held. The tests that use it run alone, in this
/// collection, as the kernel draws hashes for the whole process.
/// </summary>
[CollectionDefinition(Name, DisableParallelization = true)]
public sealed class HashDrawing
{
    public const string Name = "Hash drawing";

    public static Scope Use(Func<int> draw)
    {
        Assert.Null(Volatile.Read(ref TShape.s_drawHashForTests));
        Volatile.Write(ref TShape.s_drawHashForTests, draw);
        return new Scope(true);
    }

    public readonly struct Scope(bool held) : IDisposable
    {
        public void Dispose()
        {
            if (held)
                Volatile.Write(ref TShape.s_drawHashForTests, null);
        }
    }
}
