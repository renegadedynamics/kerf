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
}
