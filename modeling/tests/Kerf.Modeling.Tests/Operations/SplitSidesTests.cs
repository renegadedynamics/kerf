// A split's sides told cheaply (SplitSides, decision 82003, placeholder) agree with its half-space wherever they're told:
// every piece of every variant of the split's sweep, the cheap answer is the half-space's or none
using Kerf.Construction;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SplitSidesTests(ITestOutputHelper output)
{
    private static Face Rect(double w, double h, double z, double x = 0) => new Rectangle(w, h).Translated(new Vector3D(x, 0, z)).Faces()[0];

    private static Part Prism() => Extrude(new Rectangle(10, 6).Translated(new Vector3D(0, 0, 8)).Faces(), -17).Value;

    private static Face Arc() =>
        (Face)Sweeps.Extrude(new ThreePointArc(new Point3D(-20, -12, -5), new Point3D(0, -12, 5), new Point3D(20, -12, -5)).Edge, new Vector3D(0, 24, 0)).Value.Shape;

    private static Face Patch()
    {
        var poles = new Point3D[16];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                poles[i * 4 + j] = new Point3D(-20 + 40.0 * i / 3, -15 + 30.0 * j / 3, -6 + ((i is 1 or 2) && (j is 1 or 2) ? 4 : 0));
        return ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, 4, 4), [0, 1], [0, 1], [4, 4], [4, 4], 3, 3), null, null, null, true).Value;
    }

    private static Shell VShell()
    {
        static Plane3D Through(Point3D a, Point3D b, Point3D c)
        {
            var n = (b - a).Cross(c - a);
            return new Plane3D(a, new Direction3D(n.X, n.Y, n.Z));
        }
        Point3D[] p = [new(-20, -15, -5), new(0, -15, 0), new(0, 15, 0), new(-20, 15, -5), new(20, -15, -5), new(20, 15, -5)];
        return ShapeFactory.FromPolygons(p, [(Through(p[0], p[1], p[2]), new[] { 0, 1, 2, 3 }), (Through(p[1], p[4], p[5]), new[] { 1, 4, 5, 2 })]).Value;
    }

    private static Part HoledPlate()
    {
        Sketch plate = new Rectangle(100, 80);
        for (int i = 0; i < 5; i++)
            for (int j = 0; j < 4; j++)
                plate -= new Circle(2).Translated(new Vector3D(-40 + 20 * i, -30 + 20 * j, 0));
        return Extrude(plate.Faces(), 10).Value;
    }

    private static IEnumerable<(string Name, Part Object, Shape Splitter)> Variants()
    {
        Part block = new Box(40, 30, 16);
        yield return ("repro: a block's bottom face", Prism(), block.Faces().OrderBy(f => f.Center().Z).First());
        yield return ("a larger plane face", Prism(), Rect(40, 30, -8));
        yield return ("a plane face the prism's size", Prism(), Rect(10, 6, -8));
        yield return ("a plane face reversed", Prism(), Rect(40, 30, -8).WithComplementedOrientation());
        yield return ("a cylinder's arc across a box", new Box(20, 20, 20), Arc());
        yield return ("a cylinder's arc across the prism", new Box(10, 6, 17), Arc());
        yield return ("a B-spline patch", Prism(), Patch());
        yield return ("a B-spline patch reversed", Prism(), Patch().WithComplementedOrientation());
        var openBox = new Box(20, 20, 10, Placement.Translation(0, 0, -6)).Faces().Where(f => f.Center().Z < -0.5);
        yield return ("an open box of five faces", Prism(), Shell.Create(openBox));
        yield return ("a V of two planes", Prism(), VShell());
        var holed = Extrude(new Rectangle(20, 12) - new Circle(2).Translated(new Vector3D(-5, 0, 0)) - new Circle(2).Translated(new Vector3D(5, 0, 0)), 17).Value.Translated(new Vector3D(0, 0, -9));
        yield return ("a prism with two holes", holed, Rect(40, 30, -8));
        yield return ("a plate with 20 holes at mid-height", HoledPlate(), Rect(120, 100, 5));
        var rod = Placement.Translation(0, 0, 20) * Placement.Rotation(Axis3D.YAxis, Angle.FromDegrees(90)) * new Cylinder(8, 40);
        var boss = Extrude(new Rectangle(10, 10).Faces(), 40).Value;
        yield return ("up to a rod's side", boss, rod.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder));
        yield return ("up to a ball's underside", boss, (Placement.Translation(0, 0, 30) * new Sphere(15)).Faces()[0]);
        yield return ("up to a ball from inside", Extrude(new Rectangle(6, 6).Faces(), 30).Value, new Sphere(20).Faces()[0]);
        yield return ("a sphere's face in a box", new Box(20, 20, 20), new Sphere(4).Faces()[0]);
        // A tight arc, radius 0.6, whose half-space's reference point (a unit along the normal) is past its axis; and a
        // tilted plane
        var tight = (Face)Sweeps.Extrude(new ThreePointArc(new Point3D(-0.55, -2, -0.24), new Point3D(0, -2, 0.6), new Point3D(0.55, -2, -0.24)).Edge, new Vector3D(0, 4, 0)).Value.Shape;
        yield return ("a tight arc, radius 0.6", new Box(1, 1, 1), tight);
        yield return ("a tight arc reversed", new Box(1, 1, 1), tight.WithComplementedOrientation());
        yield return ("a tilted plane", new Box(10, 10, 10), Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(30)) * Rect(40, 40, 0));
        const double Radius = 50000;
        Part tool = Placement.At(new Point3D(-2e-6, 0, Radius)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(90)) * new Cylinder(Radius, 4 * Radius));
        yield return ("radius 50000, an equal cylinder's side 2e-6 short", new Cylinder(Radius, 2 * Radius), tool.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder));
    }

    [Fact]
    public void The_cheap_sides_are_the_half_spaces_wherever_they_are_told()
    {
        int told = 0, left = 0;
        bool reproTold = false;
        using var step = WarningLog.Open();
        foreach (var (name, obj, splitter) in Variants())
        {
            var pieces = TopoUtil.TopLevelShapes(TopoUtil.Downcast(TopoUtil.Boolean(BooleanKind.Split, [obj.Shape], [splitter]).Value.Shape));
            var sides = new SplitSides(splitter);
            var halfSpace = ShapeExtensions.SplitHalfSpace(splitter);
            int variantTold = 0;
            foreach (var piece in pieces)
            {
                bool before = ShapeExtensions.OnHalfSpace(piece, halfSpace);
                bool? cheap = sides.SideOf(piece);
                Assert.True(cheap is null || cheap == before, $"{name}: a piece of {piece.Volume:G6} is {(before ? "on top" : "beneath")} by the half-space and told otherwise");
                if (cheap is null)
                    left++;
                else
                    variantTold++;
            }
            told += variantTold;
            reproTold |= name.StartsWith("repro", StringComparison.Ordinal) && variantTold == pieces.Count;
            output.WriteLine($"{name}: {pieces.Count} pieces, {variantTold} told cheaply, {pieces.Count - variantTold} by the half-space (usable {sides.Usable})");
        }
        output.WriteLine($"in all {told} told cheaply, {left} by the half-space");
        Assert.True(reproTold);
    }
}
