// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Simplifying a solid keeps its volume (decisions 86901 to 86904): merging the faces of a drilled ring lost its seams or
/// turned it inside out, a success of volume -834.02 for 809.27.
/// </summary>
public class SimplifyVolumeTests
{
    private static readonly BooleanOptions AsMade = new() { CheckResult = false, Simplify = false, Parallel = false };

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    private static Shape Cylinder(double radius, double height, Point3D at, Direction3D along) =>
        Solid.Cylinder(radius, height, new Frame3D(at, along)).Value.Shape;

    private static void Same(Shape made, Shape simplified, string what)
    {
        double before = Volume(made), after = Volume(simplified);
        Assert.True(Math.Abs(after - before) <= 1e-5 * before, $"{what}: volume {before} became {after}");
        Assert.True(simplified.Validate().IsValid, $"{what}: not valid");
    }

    // The ring drilled clear of its seams, unchecked, as it was found
    [Fact]
    public void ADrilledRingKeepsItsSeams()
    {
        Shape ring = Solid.Torus(18.5, 1.5).Value.Shape;
        Shape drill = Solid.Cylinder(1.2, 10, new Frame3D(new Point3D(-18.5, 0, -5), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape made = BooleanOperations.Cut([ring], [drill], AsMade).Value.Shape;
        Assert.Equal(809.2702, Volume(made), 3);

        ShapeWithHistory<Shape> within = BooleanOperations.Cut([ring], [drill], AsMade with { Simplify = true }).Value;
        Same(made, within.Shape, "simplified in the Boolean");
        Shape after = made.Simplify(new SimplifyOptions { CheckResult = false }).Value.Shape;
        Same(made, after, "simplified after it");
        Assert.Equal(2, after.AllFaces().Length);
    }

    // Issue 234's oval bar and rings: right as made, their commons came back inside out once simplified
    [Theory]
    [InlineData(5.0, 7.5, -2.5, 11.0, 0.3, 1.0)]
    [InlineData(8.0, 4.5, 0.25, 1.0, 1.0, 1.0)]
    public void ACommonOfAnOvalBarAndARingKeepsItsVolume(double major, double x, double y, double z, double seamX, double seamY)
    {
        Edge oval = Edge.FromCurve(new EllipseCurve3D(new Ellipse3D(new Frame3D(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX), 15, 10))).Value;
        Shape bar = Face.FromWire(Wire.FromEdges([oval]).Value).Value.Extrude(new Vector3D(0, 0, 12)).Value.Shape;
        Shape ring = Solid.Torus(major, 1, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, new Direction3D(seamX, seamY, 0))).Value.Shape;
        Shape made = BooleanOperations.Intersect([bar], [ring], AsMade).Value.Shape;
        Shape simplified = BooleanOperations.Intersect([bar], [ring], AsMade with { Simplify = true }).Value.Shape;
        Same(made, simplified, $"ring {major} by 1");
    }

    private static readonly string[] Kinds = ["ring", "cylinder", "cone", "ball"];

    // Drilled, cut in two and joined again, or both, at any angle, some on their seams, some as splines: 480 of them
    public static TheoryData<string, int, bool> Batches()
    {
        var data = new TheoryData<string, int, bool>();
        foreach (string kind in Kinds)
        {
            for (int batch = 0; batch < 4; batch++)
            {
                data.Add(kind, batch, false);
            }
            data.Add(kind, 4, true);
        }
        return data;
    }

    [Theory]
    [MemberData(nameof(Batches))]
    public void DrilledCutAndJoinedSolidsKeepTheirVolume(string kind, int batch, bool asSpline)
    {
        int looked = 0;
        for (int i = 0; i < 24; i++)
        {
            int seed = 1000 * batch + i;
            var random = new Random(seed);
            Shape made = Made(kind, asSpline, i % 4, random);
            if (made.IsDefault || made.AllSolids().IsEmpty || !made.Validate().IsValid)
            {
                continue;
            }
            looked++;
            Result<ShapeWithHistory<Shape>> simplified = made.Simplify(new SimplifyOptions { CheckResult = false });
            Assert.True(simplified.IsSuccess, $"{kind} {seed}: {(simplified.IsFailure ? simplified.Error!.Message : "")}");
            Same(made, simplified.Value.Shape, $"{kind} {seed}{(asSpline ? " as splines" : "")}");
        }
        Assert.True(looked >= 20, $"only {looked} were made");
    }

    private static Shape Made(string kind, bool asSpline, int way, Random random)
    {
        double size = 1 + random.NextDouble(), length = 3 + 3 * random.NextDouble(), major = size * (1.5 + 4 * random.NextDouble());
        Shape solid = kind switch
        {
            "ring" => Solid.Torus(major, size).Value.Shape,
            "cylinder" => Solid.Cylinder(size, length).Value.Shape,
            "cone" => Solid.Cone(size, size * 0.4, length).Value.Shape,
            _ => Solid.Sphere(size).Value.Shape,
        };
        if (asSpline)
        {
            solid = solid.ConvertToBSpline().Value.Shape;
        }
        double turn = random.Next(4) == 0 ? 0 : 2 * Math.PI * random.NextDouble();
        double from = kind == "ring" ? major + size * (random.NextDouble() - 0.5) : size * 0.6 * random.NextDouble();
        double height = kind is "ring" or "ball" ? size * 0.5 * (random.NextDouble() - 0.5) : length * (0.3 + 0.4 * random.NextDouble());
        var at = new Point3D(from * Math.Cos(turn), from * Math.Sin(turn), height);
        Direction3D Any() => new(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);

        if (way != 1)
        {
            // cut in two and, but for one way, joined again
            var half = new Frame3D(at, random.Next(3) == 0 ? Direction3D.UnitZ : Any());
            Shape block = Solid.Box(60, 60, 60, half.WithOrigin(half.Origin - 30 * new Vector3D(half.XDirection) - 30 * new Vector3D(half.YDirection))).Value.Shape;
            Shape rest = BooleanOperations.Cut([solid], [block], AsMade).Value.Shape;
            solid = way == 3 ? rest
                : BooleanOperations.Fuse([rest], [BooleanOperations.Intersect([solid], [block], AsMade).Value.Shape], AsMade).Value.Shape;
        }
        if (way != 0)
        {
            Direction3D along = random.Next(3) == 0 ? Direction3D.UnitZ : Any();
            Shape drill = Cylinder(size * (0.1 + 0.3 * random.NextDouble()), 60, at - 30 * new Vector3D(along), along);
            solid = BooleanOperations.Cut([solid], [drill], AsMade).Value.Shape;
        }
        return solid;
    }

    // Whichever way it came to be so, a solid inside out is no success
    [Fact]
    public void ASolidInsideOutIsNotSimplified()
    {
        Shape ring = Solid.Torus(18.5, 1.5).Value.Shape;
        Result<ShapeWithHistory<Shape>> simplified = ring.Reversed().Simplify(new SimplifyOptions { CheckResult = false });
        Assert.True(simplified.IsFailure);
        Assert.Equal(HealingDiagnostics.SimplifyFailed, simplified.Error!.Code);
        Assert.True(ring.Simplify(new SimplifyOptions { CheckResult = false }).IsSuccess);
    }
}
