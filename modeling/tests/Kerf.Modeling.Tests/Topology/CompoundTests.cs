// Ported from build123d tests/test_direct_api/test_compound.py.
// Omitted:
// - TestCompound.make_text: Objects/TextTests.Make_text_along_an_arc, as Text; triad: make_triad isn't ported yet.
// - TestCompound.remove: Compound._remove is private and has no counterpart.
// - TestCompound.repr: the simple case compares a repr with a memory address; only the assembly's label and child
//   count are checked, against the port's ToString.
// - TestCompound.constructor: a TypeError for an unknown keyword, which the compiler rules out.
// - TestCompound.unwrap_of_a_custom_object_keeps_its_topology_class: needs BasePartObject subclasses, BuildPart and insert.
// - TestDoChildrenIntersect.child_parts_of_a_part: sets a Solid's parent; children hold no parent link.
// - TestCompoundTreeValidation: _pre_attach and _pre_attach_children belong to the parent-link tree.
// - TestCompoundTreeLocation: ported with WithAssemblyChildren in place of setting .parent and .children; the marker's
//   global location is the assembly's location times its own, as there is no parent link to read it through.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

internal static class CompoundObjects
{
    /// <summary>build123d's Box(l, w, h): a Part of a box centred on the origin.</summary>
    public static Part Box(double l, double w, double h) =>
        new([Solid.MakeBox(l, w, h).Moved(Placement.At(new Point3D(-l / 2, -w / 2, -h / 2)))]);

    /// <summary>build123d's Cylinder(r, h): a Part of a cylinder centred on the origin, or standing on it (<paramref name="onBase"/>).</summary>
    public static Part Cylinder(double r, double h, bool onBase = false) =>
        new([onBase ? Solid.MakeCylinder(r, h) : Solid.MakeCylinder(r, h).Moved(Placement.At(new Point3D(0, 0, -h / 2)))]);

    /// <summary>build123d's Sphere(r): a Part of a sphere centred on the origin.</summary>
    public static Part Sphere(double r) => new([Solid.MakeSphere(r)]);

    /// <summary>build123d's Rectangle(w, h): a Sketch of a rectangle centred on the origin.</summary>
    public static Sketch Rectangle(double w, double h) => new([Face.MakeRect(w, h)]);

    /// <summary>build123d's Circle(r): a Sketch of a disc.</summary>
    public static Sketch Circle(double r) => new([Face.Make(Wire.MakeCircle(r))]);

    /// <summary>GridLocations(10, 10, 2, 2) * Circle(1) added to an empty Sketch.</summary>
    public static Shape GridOfCircles()
    {
        Placement[] grid = [Placement.Translation(-5, -5), Placement.Translation(-5, 5), Placement.Translation(5, -5), Placement.Translation(5, 5)];
        return new Sketch() + grid.Select(l => (Shape)(l * Circle(1)));
    }
}

public class CompoundTests
{
    [Fact]
    public void Fuse()
    {
        var box1 = Solid.MakeBox(1, 1, 1);
        var box2 = Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(1, 0, 0)));
        var combined = Compound.Make([box1]).Fuse(new Shape[] { box2 }, coincidentFaces: true);
        Assert.True(combined.IsValid);
        Check.AlmostEqual(2, combined.Volume, 5);
        var fuzzy = Compound.Make([box1]).Fuse(new Shape[] { box2 }, tolerance: 1e-6);
        Assert.True(fuzzy.IsValid);
        Check.AlmostEqual(2, fuzzy.Volume, 5);
    }

    [Fact]
    public void Repr()
    {
        var assembly = new Assembly([Solid.MakeBox(1, 1, 1)], label: "test");
        Assert.EndsWith("label(test), #children(1)", assembly.ToString());
    }

    [Fact]
    public void Center()
    {
        var testCompound = Compound.Make(
        [
            Solid.MakeBox(2, 2, 2).Located(Placement.At(new Point3D(-1, -1, -1))),
            Solid.MakeBox(1, 1, 1).Located(Placement.At(new Point3D(8.5, -0.5, -0.5))),
        ]);
        Check.AlmostEqual(new Point3D(1, 0, 0), testCompound.Center(CenterOf.Mass)!.Value, 5);
        Check.AlmostEqual(new Point3D(4.25, 0, 0), testCompound.Center(CenterOf.BoundingBox)!.Value, 5);
        Assert.Null(testCompound.Center(CenterOf.Geometry));
    }

    [Fact]
    public void Volume()
    {
        var e = Edge.MakeLine(new Point3D(0, 0, 0), new Point3D(1, 1, 0));
        Check.AlmostEqual(0, e.Volume, 5);

        var f = Face.MakeRect(1, 1);
        Check.AlmostEqual(0, f.Volume, 5);

        var b = Solid.MakeBox(1, 1, 1);
        Check.AlmostEqual(1, b.Volume, 5);

        var bb = CompoundObjects.Box(1, 1, 1);
        Check.AlmostEqual(1, bb.Volume, 5);

        var c = new Assembly([e, f, b, bb, b.Translated(new Vector3D(0, 5, 0))]);
        Check.AlmostEqual(3, c.Volume, 5);
        // N.B. b and bb overlap but still add to Compound volume
    }

    // The operator cleans a second time: at this offset the clean makes a shell that isn't connected, where BoolOp had left it out
    [Fact]
    public void Common_operator_keeps_a_good_result_a_clean_would_spoil()
    {
        Part cylinder = new Cylinder(5, 10);
        Part tool = Placement.At(new Point3D(-3e-7, 0, 0)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(90)) * new Cylinder(5, 20));
        Shape common = cylinder & tool;
        Assert.True(common.IsValid);
        Assert.Equal(16.0 / 3 * 125, common.Volume, 0.5);
    }

    [Fact]
    public void Volume_counts_solids_at_any_depth()
    {
        Shape box = Solid.MakeBox(1, 2, 3);
        Check.AlmostEqual(6, box.Volume, 9);
        Shape nested = box;
        for (int depth = 1; depth <= 64; depth++)
        {
            nested = Compound.Create([nested]);
            if (depth is 1 or 2 or 3 or 64)
                Check.AlmostEqual(6, nested.Volume, 9);
        }

        Shape mixed = Compound.Create([Compound.Create([Compound.Create([box, box.Translated(new Vector3D(5, 0, 0))])]), box.Translated(new Vector3D(0, 5, 0))]);
        Check.AlmostEqual(18, mixed.Volume, 9);
    }

    [Fact]
    public void Len()
    {
        Assert.Equal(0, default(Compound).Count);
        var skt = Check.Is<Compound>(CompoundObjects.GridOfCircles());
        Assert.Equal(4, skt.Count);
    }

    [Fact]
    public void Iteration()
    {
        var skt = Check.Is<Compound>(CompoundObjects.GridOfCircles());
        var children = skt.ChildShapes().ToList();
        for (int i = 0; i < children.Count; i++)
            for (int j = i + 1; j < children.Count; j++)
                Assert.True((children[i].Position - children[j].Position).Magnitude >= 10);
    }

    [Fact]
    public void Unwrap()
    {
        var skt = CompoundObjects.GridOfCircles();
        var skt2 = new Assembly([skt]);
        Assert.Equal(1, skt2.Count);
        var skt3 = Check.Is<Compound>(skt2.Unwrap(fully: false));
        Assert.Equal(4, skt3.Count);

        var comp1 = Check.Is<Compound>(default(Compound).Unwrap());
        Assert.Equal(0, comp1.Count);
        var comp2 = new Assembly([Face.MakeRect(1, 1)]);
        var comp3 = new Assembly([comp2]);
        Assert.Equal(1, comp3.Count);
        Check.Is<Compound>(comp3.Children[0]);
        var comp4 = comp3.Unwrap(fully: true);
        Check.Is<Face>(comp4);
    }

    [Fact]
    public void GetTopLevelShapes()
    {
        // PolarLocations(15, 20): 20 locations round a circle of radius 15, each turned to face outwards
        var locations = Enumerable.Range(0, 20).Select(i =>
        {
            var angle = i * 360.0 / 20;
            var (x, y) = TopologyUtils.Polar(15, angle);
            return Placement.At(new Point3D(x, y, 0), Angle.FromDegrees((new Vector3D(0, 0, angle)).X), Angle.FromDegrees((new Vector3D(0, 0, angle)).Y), Angle.FromDegrees((new Vector3D(0, 0, angle)).Z));
        });
        var baseShapes = new Assembly(locations.Select(l => (ModelShape)(l * CompoundObjects.Box(4, 4, 4))));
        var fls = baseShapes.TopLevelShapes();
        Assert.IsType<ShapeList<Shape>>(fls);
        Assert.Equal(20, fls.Count);
        Assert.All(fls, s => Check.Is<Solid>(s));

        var b1 = CompoundObjects.Box(1, 1, 1).SingleSolid();
        Assert.True(b1.TopLevelShapes()[0] == b1);
    }
}

/// <summary>Compound's operators, which Part/Sketch/Curve inherit.</summary>
public class CompoundAlgebraTests
{
    [Fact]
    public void AddNoneReturnsSelf()
    {
        var part = new Part(Solid.MakeBox(1, 1, 1));
        Check.Same(part, part + Array.Empty<Shape>());
        Assert.Throws<ArgumentNullException>(() => part + (ModelShape)null!);
    }

    /// <summary>Compound holds the 1D branch; Curve inherits Mixin1D.__add__ instead.</summary>
    [Fact]
    public void Adding1dContentThatFusesToOneEdge()
    {
        var collinear = Compound.Make([Edge.MakeLine(new Point3D(0, 0, 0), new Point3D(1, 0, 0))]);
        var result = collinear + Edge.MakeLine(new Point3D(1, 0, 0), new Point3D(2, 0, 0));

        Check.Is<Compound>(result);
        Assert.Single(result.Edges());
        Check.AlmostEqual(2, result.Edges()[0].Length, 5);
    }

    [Fact]
    public void Adding1dContentThatStaysApart()
    {
        var separate = Compound.Make([Edge.MakeLine(new Point3D(0, 0, 0), new Point3D(1, 0, 0))]);
        var result = separate + Edge.MakeLine(new Point3D(5, 5, 0), new Point3D(6, 5, 0));
        Assert.Equal(2, result.Edges().Count);
    }

    [Fact]
    public void IntersectionWithNoOverlapIsEmpty()
    {
        var left = Compound.Make([Solid.MakeBox(1, 1, 1)]);
        var right = Compound.Make([Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(10, 0, 0)))]);
        var result = left & right;

        Check.Is<Compound>(result);
        Assert.True(result.IsEmpty);
    }
}

public class CompoundAccessorsTests
{
    [Fact]
    public void CompoundAndCompounds()
    {
        var wrapped = Compound.Make([Solid.MakeBox(1, 1, 1)]);
        Assert.Single(wrapped.Compounds());
        Check.Is<Compound>(wrapped.SingleCompound());
    }

    /// <summary>A Part can wrap a bare Solid rather than a TopoDS_Compound.</summary>
    [Fact]
    public void NoCompoundsWhenNotWrappingOne()
    {
        var part = new Part(Solid.MakeBox(1, 1, 1));
        Assert.Empty(part.Compounds());
        var error = Assert.Throws<InvalidOperationException>(() => part.SingleCompound());
        Assert.Contains("found 0", error.Message);
    }
}

public class DoChildrenIntersectTests
{
    [Fact]
    public void OverlappingChildren()
    {
        var overlapping = new Assembly(
            [Solid.MakeBox(1, 1, 1), Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(0.5, 0, 0)))], label: "asm");
        var (intersects, _, volume) = overlapping.FindIntersectingChildren();
        Assert.True(intersects);
        Assert.True(volume > 0);
    }

    [Fact]
    public void ChildrenThatStayApart()
    {
        var apart = new Assembly(
            [Solid.MakeBox(1, 1, 1), Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(5, 0, 0)))], label: "asm");
        Assert.False(apart.FindIntersectingChildren().Intersect);
    }

    /// <summary>Three children: the first pair is clear, the second is not.</summary>
    [Fact]
    public void OnlyOnePairOfSeveralOverlaps()
    {
        var assembly = new Assembly(
        [
            Solid.MakeBox(1, 1, 1),
            Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(5, 0, 0))),
            Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(5.5, 0, 0))),
        ], label: "asm");
        var (intersects, pair, _) = assembly.FindIntersectingChildren();
        Assert.True(intersects);
        Assert.False(pair.A == assembly || pair.B == assembly);
    }

    /// <summary>
    /// The parent's own geometry contains its children, so including it always reports an intersection - between
    /// parent and child.
    /// </summary>
    [Fact]
    public void IncludingTheParent()
    {
        var assembly = new Assembly(
            [Solid.MakeBox(1, 1, 1), Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(5, 0, 0)))], label: "asm");
        Assert.False(assembly.FindIntersectingChildren().Intersect);

        var (intersects, pair, _) = assembly.FindIntersectingChildren(includeParent: true);
        Assert.True(intersects);
        Assert.True(pair.A == assembly || pair.B == assembly);
    }

    /// <summary>A sub-assembly contains its own parts, which is not a collision.</summary>
    [Fact]
    public void NestedSubAssembliesThatStayApart()
    {
        var assembly = new Assembly(
        [
            new Assembly([Solid.MakeBox(1, 1, 1)], label: "a"),
            new Assembly([Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(5, 0, 0)))], label: "b"),
        ], label: "asm");
        Assert.False(assembly.FindIntersectingChildren().Intersect);
    }

    /// <summary>Parts are compared where their sub-assemblies place them.</summary>
    [Fact]
    public void NestedPartsThatOverlapAfterPlacement()
    {
        var partA = Solid.MakeBox(1, 1, 1);
        var partB = Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(5, 0, 0)));
        var subAssembly = new Assembly([partB], label: "b").Located(Placement.At(new Point3D(-4.5, 0, 0)));
        var assembly = new Assembly([new Assembly([partA], label: "a"), subAssembly], label: "asm");

        var (intersects, pair, volume) = assembly.FindIntersectingChildren();
        Assert.True(intersects);
        Assert.True((pair.A == partA && pair.B == partB) || (pair.A == partB && pair.B == partA));
        Check.AlmostEqual(0.5, volume, 5);
    }

    /// <summary>Parts that only overlap in their local frames do not collide.</summary>
    [Fact]
    public void NestedPartsApartAfterPlacement()
    {
        var subAssembly = new Assembly([Solid.MakeBox(1, 1, 1, Frame3D.At(new Point3D(0.5, 0, 0)))], label: "b")
            .Located(Placement.At(new Point3D(5, 0, 0)));
        var assembly = new Assembly(
            [new Assembly([Solid.MakeBox(1, 1, 1)], label: "a"), subAssembly], label: "asm");
        Assert.False(assembly.FindIntersectingChildren().Intersect);
    }
}

/// <summary>@ and % were covered; ^ was not.</summary>
public class CurveOperatorsTests
{
    // BuildLine with Polyline((0, 0), (5, 0), (5, 5)): the builder's line is a Curve of the two edges
    readonly Curve _curve = new([Edge.MakeLine(new Point3D(0, 0, 0), new Point3D(5, 0, 0)), Edge.MakeLine(new Point3D(5, 0, 0), new Point3D(5, 5, 0))]);

    [Fact]
    public void LocationOperator()
    {
        Placement location = _curve.PlacementAt(0.5);
        Assert.IsAssignableFrom<Placement>(location);
        Check.AlmostEqual(new Point3D(5, 0, 0), location.Origin, 5);
    }

    [Fact]
    public void MatchesPositionAndTangent()
    {
        Check.AlmostEqual(_curve.PositionAt(0.5), (_curve.PlacementAt(0.5)).Origin, 5);
        Check.AlmostEqual(_curve.TangentAt(0.5), Axis3D.Through((_curve.PlacementAt(0.5)).Frame.Origin, (_curve.PlacementAt(0.5)).Frame.ZDirection).Direction, 5);
    }
}

/// <summary>Changing the children of an assembly leaves the assembly where it is.</summary>
public class CompoundTreeLocationTests
{
    static readonly Placement Placed = Placement.At(new Point3D(10, 0, 0), Angle.FromDegrees((new Vector3D(0, 0, 90)).X), Angle.FromDegrees((new Vector3D(0, 0, 90)).Y), Angle.FromDegrees((new Vector3D(0, 0, 90)).Z));

    /// <summary>An assembly at x=10 turned by 90°, with a marker child at x=4 in it.</summary>
    static (Assembly Assembly, Part Marker) MovedAssembly()
    {
        var marker = Placement.Translation(4, 0, 0) * CompoundObjects.Box(1, 1, 1);
        var assembly = new Assembly([CompoundObjects.Box(1, 1, 1), marker]).Located(Placed);
        return (assembly, marker);
    }

    static void AssertInPlace(Assembly assembly, Part marker)
    {
        Assert.Equal(Placed, Check.LocationOf(assembly));
        Assert.Contains(assembly.Children, c => ReferenceEquals(c, marker));
        Check.AlmostEqual(new Point3D(10, 4, 0), (Check.LocationOf(assembly) * Check.LocationOf(marker)).Origin, 5);
        Check.AlmostEqual(4.5, assembly.Bounds().Maximum.Y, 5);
    }

    [Fact]
    public void AttachingAChild()
    {
        var (assembly, marker) = MovedAssembly();
        assembly = assembly.WithChildren([.. assembly.Children, CompoundObjects.Box(1, 1, 1)]);
        AssertInPlace(assembly, marker);
        Assert.Equal(3, assembly.Children.Count);
    }

    [Fact]
    public void DetachingAChild()
    {
        var (assembly, marker) = MovedAssembly();
        assembly = assembly.WithChildren(assembly.Children.Skip(1));
        AssertInPlace(assembly, marker);
    }

    [Fact]
    public void ReplacingTheChildren()
    {
        var (assembly, marker) = MovedAssembly();
        assembly = assembly.WithChildren([marker]);
        AssertInPlace(assembly, marker);
    }

    [Fact]
    public void MovingAChildToAnotherAssembly()
    {
        var (source, sourceMarker) = MovedAssembly();
        var (target, targetMarker) = MovedAssembly();
        var moving = source.Children[0];
        source = source.WithChildren(source.Children.Skip(1));
        target = target.WithChildren([.. target.Children, moving]);
        AssertInPlace(source, sourceMarker);
        AssertInPlace(target, targetMarker);
    }
}
