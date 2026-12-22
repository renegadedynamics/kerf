// Ported from build123d tests/test_direct_api/test_shape_placement.py.
// Omitted:
// - shallow_copy, deep_copy, pickle, copies_keep_the_colour, copies_follow_the_original: copy.copy, copy.deepcopy
//   and pickle have no counterpart (shapes are immutable; Located/Moved are the copies).
// - move: tests that Python's in-place move returns self and changes the shape; Moved is covered by Moved.
// - relocated_copies_stand_outside_the_assembly: reads .parent; children hold no parent link.
// - relocated_copies_get_their_own_joints: joints aren't ported yet.
// - relocated_assembly_keeps_its_tree: ported without the .parent and identity (assertIsNot) checks, and without the
//   copy.copy case.
// A child's global location is read as the assembly's location times the child's, as there is no parent link.
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class ShapePlacementTests
{
    // Where every shape under test is built, and where it is sent
    static readonly global::Kerf.Topology.Placement Placed = global::Kerf.Topology.Placement.At(new Point3D(10, 20, 30), Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(90));
    static readonly global::Kerf.Topology.Placement Elsewhere = global::Kerf.Topology.Placement.At(new Point3D(-5, 1, 2), Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0));

    static Assembly MakeAssembly(global::Kerf.Topology.Placement location) =>
        new Assembly([CompoundObjects.Box(1, 1, 1), global::Kerf.Topology.Placement.Translation(4, 0, 0) * CompoundObjects.Box(1, 1, 1)]).Located(location);

    // Each kind builds a fresh shape at the given location, so a shape made at one location can be compared with the
    // same shape relocated to another
    static readonly (string Name, Func<global::Kerf.Topology.Placement, Shape> Make)[] Kinds =
    [
        ("vertex", loc => global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 2, 3)).Moved(loc)),
        ("vertex of a moved wire", loc =>
            global::Kerf.Construction.ShapeFactory.Polygon([.. new Point3D[] { new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0) }], closed: false).Value.Moved(loc).Vertices()[1]),
        ("edge", loc => global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value.Moved(loc)),
        ("edge of a moved face", loc => global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.Moved(loc).Edges()[0]),
        ("wire", loc => global::Kerf.Construction.ShapeFactory.Polygon([.. new Point3D[] { new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0) }], closed: true).Value.Moved(loc)),
        ("face", loc => global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-2 * 0.5, 2 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value.Moved(loc)),
        ("face with a hole", loc => global::Kerf.Construction.ShapeFactory.WithHoles(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value.Reversed()]).Value.Moved(loc)),
        ("shell", loc => global::Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape.Shells()[0].Moved(loc)),
        ("solid", loc => global::Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape.Moved(loc)),
        ("labelled solid", loc => global::Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape.Moved(loc).WithLabel("brick")),
        ("compound", loc => Compound.Create(((IEnumerable<Solid>)[global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape, global::Kerf.Construction.Primitives.Sphere(0.5).Value.Shape.Moved(global::Kerf.Topology.Placement.Translation(3, 0, 0))]).Select(shape => ((IShape)shape).AsShape())).Moved(loc)),
        ("assembly", loc => MakeAssembly(loc)),
        ("part", loc => loc * CompoundObjects.Box(1, 2, 3)),
        ("sketch", loc => loc * CompoundObjects.Rectangle(1, 2)),
        ("curve", loc => loc * global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value),
    ];

    static double R4(double value) => Math.Round(value, 4) + 0.0;   // + 0.0 turns -0 into 0

    static string Rounded(Point3D v) => $"({R4(v.X)}, {R4(v.Y)}, {R4(v.Z)})";

    static IReadOnlyList<Shape> ChildrenOf(Shape shape) => shape.IsCompound() ? shape.ChildShapes() : [];

    /// <summary>Everything about where a shape is: location, extent, vertices, children.</summary>
    sealed record Placement(global::Kerf.Topology.Placement Location, string Min, string Max, string Vertices, string Children);

    static Placement PlacementOf(Shape shape)
    {
        var bbox = shape.Bounds().Value;
        var vertices = shape.Vertices()
            .Select(v => (R4(v.X), R4(v.Y), R4(v.Z))).Order().Select(t => t.ToString());
        var children = ChildrenOf(shape).Select(c => Rounded((Check.LocationOf(shape) * Check.LocationOf(c)).Origin));
        return new Placement(Check.LocationOf(shape), Rounded(bbox.Minimum), Rounded(bbox.Maximum),
                             string.Join(" ", vertices), string.Join(" ", children));
    }

    static void AssertPlacedLike(Shape shape, Shape reference, string kind) =>
        Assert.True(PlacementOf(shape) == PlacementOf(reference),
                    $"{kind}: {PlacementOf(shape)} != {PlacementOf(reference)}");

    /// <summary>The copy holds the original's geometry; an assembly's children do.</summary>
    static void AssertSharesGeometry(Shape shape, Shape original)
    {
        var originalChildren = ChildrenOf(original);
        if (originalChildren.Count > 0)
            foreach (var (child, source) in ChildrenOf(shape).Zip(originalChildren))
                Assert.True(child.SharesGeometryWith(source));
        else
            Assert.True(shape.SharesGeometryWith(original));
    }

    /// <summary>Every kind reports the location it was built at.</summary>
    [Fact]
    public void KindsArePlaced()
    {
        foreach (var (name, make) in Kinds)
        {
            Assert.True(Check.LocationOf(make(Placed)) == Placed, name);
            Assert.True(PlacementOf(make(Placed)) != PlacementOf(make(Elsewhere)), name);
        }
    }

    /// <summary>Located replaces the location on a copy that shares the geometry.</summary>
    [Fact]
    public void Located()
    {
        foreach (var (name, make) in Kinds)
        {
            var original = make(Placed);
            var before = PlacementOf(original);
            var relocated = original.Located(Elsewhere);
            Assert.True(Check.LocationOf(relocated) == Elsewhere, name);
            AssertPlacedLike(relocated, make(Elsewhere), name);
            AssertSharesGeometry(relocated, original);
            Assert.Equal(before, PlacementOf(original));
        }
    }

    /// <summary>Moved composes the location on a copy that shares the geometry.</summary>
    [Fact]
    public void Moved()
    {
        foreach (var (name, make) in Kinds)
        {
            var original = make(Placed);
            var before = PlacementOf(original);
            var moved = original.Moved(Elsewhere);
            Assert.True(Check.LocationOf(moved) == Elsewhere * Placed, name);
            AssertPlacedLike(moved, make(Elsewhere * Placed), name);
            AssertSharesGeometry(moved, original);
            Assert.Equal(before, PlacementOf(original));
        }
    }

    /// <summary>Sharing the geometry keeps a relocated copy's place in its topology.</summary>
    [Fact]
    public void RelocatedCopiesKeepTheirProvenance()
    {
        var cross = (CompoundObjects.Rectangle(8, 2) + CompoundObjects.Rectangle(2, 8)).SingleFace();
        var solid = (Solid)global::Kerf.Construction.Sweeps.Extrude(cross, new Vector3D(0, 0, 2)).Value.Shape;   // extrude(cross, 2)
        foreach (var (name, relocated) in new[] { ("located", solid.Located(Elsewhere)), ("moved", solid.Moved(Elsewhere)) })
        {
            var interior = relocated.Edges().Where(Convexity.Concave);
            Assert.True(interior.Count == 4, name);
        }
    }

    /// <summary>Location * shape is moved.</summary>
    [Fact]
    public void PlacementOperator()
    {
        foreach (var (name, make) in Kinds)
        {
            var original = make(Placed);
            var before = PlacementOf(original);
            AssertPlacedLike(Elsewhere * original, make(Elsewhere * Placed), name);
            Assert.Equal(before, PlacementOf(original));
        }
    }

    /// <summary>A copy of an assembly has its own children, sharing the originals' geometry.</summary>
    [Fact]
    public void RelocatedAssemblyKeepsItsTree()
    {
        var original = MakeAssembly(Placed);
        foreach (var (name, relocated) in new[] { ("located", original.Located(Elsewhere)), ("moved", original.Moved(Elsewhere)) })
        {
            Assert.True(relocated.Children.Count == 2, name);
            foreach (var (child, source) in relocated.Children.Zip(original.Children))
            {
                Assert.True(child.Shape.SharesGeometryWith(source.Shape), name);
                Assert.True(child.Placement == source.Placement, name);
            }
            // the copy's compound was rebuilt from its children at its location
            Assert.Equal(Rounded(MakeAssembly(Check.LocationOf(relocated)).Bounds().Value.Maximum), Rounded(relocated.Bounds().Value.Maximum));
        }
    }
}
