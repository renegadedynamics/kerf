// Ported from build123d tests/test_direct_api/test_assembly.py. The assembly is built with Compound.Assembly, its
// children placed by WithOrientation/WithPosition, in place of setting .parent.
// Changed:
// - attributes: ported without the .parent checks; children hold no parent link.
using System.Text.RegularExpressions;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class AssemblyTests
{
    static Assembly CreateTestAssembly()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.WithEulerAngles(Angle.FromDegrees(45), Angle.FromDegrees(45), Angle.FromDegrees(0)).WithLabel("box");
        var sphere = global::Kerf.Construction.Primitives.Sphere(1).Value.Shape.WithLabel("sphere").WithPosition(new Point3D(1, 2, 3));
        return new Assembly([box, sphere], label: "assembly");
    }

    /// <summary>Each line matches apart from the address, as Python's assertTopoEqual.</summary>
    static void AssertTopoEqual(string actualTopo, string[] expectedTopoLines)
    {
        var actualTopoLines = actualTopo.Split('\n', StringSplitOptions.RemoveEmptyEntries);
        Assert.Equal(expectedTopoLines.Length, actualTopoLines.Length);
        foreach (var (actualLine, expectedLine) in actualTopoLines.Zip(expectedTopoLines))
        {
            var parts = Regex.Split(expectedLine, "at 0x[0-9a-f]+,", RegexOptions.IgnoreCase);
            Assert.Equal(2, parts.Length);
            Assert.StartsWith(parts[0], actualLine);
            Assert.EndsWith(parts[1], actualLine);
        }
    }

    [Fact]
    public void ShowTopologyCompound()
    {
        var assembly = CreateTestAssembly();
        string[] expected =
        [
            "assembly   Assembly at 0x7fced0fd1b50, Placement((0, 0, 0), (0, 0, 0))",
            "├── box    Part     at 0x7fced102d3a0, Placement((0, 0, 0), (45, 45, 0))",
            "└── sphere Part     at 0x7fced0fd1f10, Placement((1, 2, 3), (0, 0, 0))",
        ];
        AssertTopoEqual(assembly.ShowTopology(ShapeKind.Solid), expected);
    }

    [Fact]
    public void ShowTopologyShapeLocation()
    {
        var assembly = CreateTestAssembly();
        string[] expected =
        [
            "Solid        at 0x7f3754501530, Position(1, 2, 3)",
            "└── Shell    at 0x7f3754501a70, Position(1, 2, 3)",
            "    └── Face at 0x7f3754501030, Position(1, 2, 3)",
        ];
        AssertTopoEqual(assembly.Children[1].ShowTopology(ShapeKind.Face, showCenter: false), expected);
    }

    [Fact]
    public void ShowTopologyShape()
    {
        var assembly = CreateTestAssembly();
        string[] expected =
        [
            "Solid        at 0x7f6279043ab0, Center(1, 2, 3)",
            "└── Shell    at 0x7f62790438f0, Center(1, 2, 3)",
            "    └── Face at 0x7f62790439f0, Center(1, 2, 3)",
        ];
        AssertTopoEqual(assembly.Children[1].ShowTopology(ShapeKind.Face), expected);
    }

    [Fact]
    public void Attributes()
    {
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.WithLabel("box");
        var sphere = global::Kerf.Construction.Primitives.Sphere(1).Value.Shape.WithLabel("sphere");
        var assembly = new Assembly([box, sphere], label: "assembly");

        Assert.Equal("box", box.Label);
        Assert.Equal(2, assembly.Children.Count);
        Check.Same(box, assembly.Children[0]);
        Check.Same(sphere, assembly.Children[1]);
    }

    [Fact]
    public void RemoveChild()
    {
        var assembly = CreateTestAssembly();
        Assert.Equal(2, assembly.Children.Count);
        assembly = assembly.WithChildren(assembly.Children.Skip(1));
        Assert.Single(assembly.Children);
    }

    [Fact]
    public void DoChildrenIntersect()
    {
        var (overlap, _, _) = CreateTestAssembly().FindIntersectingChildren();
        Assert.False(overlap);
        var box = global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape.WithEulerAngles(Angle.FromDegrees(45), Angle.FromDegrees(45), Angle.FromDegrees(0)).WithLabel("box");
        var sphere = global::Kerf.Construction.Primitives.Sphere(1).Value.Shape.WithLabel("sphere").WithPosition(new Point3D(0, 0, 0));
        var assembly = new Assembly([box, sphere], label: "assembly");
        (overlap, _, _) = assembly.FindIntersectingChildren();
        Assert.True(overlap);
    }

    // ---- a warning beside the answer (decision 84505, issue 159) ----

    // A hollowed spline prism, whose common with a cube standing apart in its box is made again with a warning
    private static Part Tub()
    {
        var side = new Spline(new Point3D(0, 0, 0), new Point3D(8, 7, 0), new Point3D(20, 6, 0), new Point3D(26, -4, 0));
        var prism = Operations.Extrude(Operations.FillOutline([side, new Line(new Point3D(26, -4, 0), new Point3D(0, 0, 0))]).Value, 15).Value;
        return Operations.Offset(prism, -1.2, new ModelOffsetOptions { Openings = [prism.Faces().Where(GeometryKind.Plane).OrderBy(f => f.Center().Z).Last()] }).Value;
    }

    private static Part At(double x, double y, double z, Box box) => Placement.Translation(x, y, z) * box;

    [Fact]
    public void APairWhoseCheckWarnsIsAnswered()
    {
        // It threw the warning's error, so nothing was said of any pair
        var (a, b) = (Tub(), At(2, 6.5, 7, new Box(1.5, 1.5, 1.5)));
        var common = a.Intersect([(IShape)b]);
        Assert.True(common.IsSuccess);
        Assert.NotEmpty(common.Diagnostics);
        var found = new Assembly([a, b]).FindIntersectingChildren();
        Assert.False(found.Intersect);
        Assert.Equal((null, null), found.Shapes);
        Assert.Equal(0, found.Volume);
        Assert.Equal(common.Diagnostics.Select(d => d.Code), found.Warnings.Select(d => d.Code));
        // One more part that overlaps is found, though the pair before it warned
        var third = new Assembly([a, b, b.Moved(Placement.Translation(new Vector3D(0.5, 0, 0)))]).FindIntersectingChildren();
        Assert.True(third.Intersect);
        Assert.Same(b, third.Shapes.A);
        // Each warning says which pair it is about
        Assert.NotEmpty(third.Warnings);
        Assert.All(third.Warnings, w => Assert.Matches("^Checking part 1 of 3 against part [23] of 3: ", w.Message));
        var labelled = new Assembly([new Box(1, 1, 1).Moved(Placement.Translation(new Vector3D(90, 0, 0))), a.WithLabel("tub"), b.WithLabel("cube")]);
        Assert.All(labelled.FindIntersectingChildren().Warnings, w => Assert.StartsWith("Checking part 2 of 3 ('tub') against part 3 of 3 ('cube'): ", w.Message));
        Assert.NotEmpty(labelled.FindIntersectingChildren().Warnings);
        // The parts of an assembly are its places still when it is checked too, before them
        Assert.Contains(new Assembly([a, b]).FindIntersectingChildren(includeParent: true, tolerance: 1e9).Warnings,
                        w => w.Message.StartsWith("Checking part 1 of 2 against part 2 of 2: ", StringComparison.Ordinal));
    }

    [Fact]
    public void TheAnswerIsStillTheTupleItWas()
    {
        var assembly = new Assembly([new Box(2, 2, 2), At(1, 0, 0, new Box(2, 2, 2))]);
        (bool Intersect, (ModelShape? A, ModelShape? B) Shapes, double Volume) stored = assembly.FindIntersectingChildren();
        Assert.True(stored.Item1);
        Assert.Same(assembly.Children[0], stored.Shapes.A);
        Check.AlmostEqual(4, stored.Item3, 9);
    }

    [Fact]
    public void APairThatOverlapsIsFoundAndNoWarningIsMadeUp()
    {
        var found = new Assembly([new Box(2, 2, 2), At(1, 0, 0, new Box(2, 2, 2))]).FindIntersectingChildren();
        Assert.True(found.Intersect);
        Check.AlmostEqual(4, found.Volume, 9);
        Assert.Empty(found.Warnings);
        Assert.Empty(new Assembly([new Box(1, 1, 1), At(3, 0, 0, new Box(1, 1, 1))]).FindIntersectingChildren().Warnings);
    }

    [Fact]
    public void InsideAnotherStepTheWarningIsStillHandedOn()
    {
        var assembly = new Assembly([Tub(), At(2, 6.5, 7, new Box(1.5, 1.5, 1.5))]);
        var log = WarningLog.Open();
        IntersectingChildren found;
        using (log)
            found = assembly.FindIntersectingChildren();
        Assert.NotEmpty(found.Warnings);
        Assert.Equal(found.Warnings.Select(d => d.Code), log.Raised.Select(d => d.Code));
    }
}
