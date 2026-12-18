// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Tests.Shared;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Lane EFU's review attacks on the engine's guard against a solid builder that drops faces (decision 94001): fuses that
/// keep internal or touching faces, voids, slivers, fuzzy values, many tools and compsolids, all right and none refused or
/// warned of, made unchecked and checked; and commons and cuts inside, disjoint and through a void.
/// </summary>

public class SolidBuilderLostFaceTests(ITestOutputHelper output)
{
    private static readonly BooleanOptions Unchecked = new() { CheckResult = false, Simplify = false };

    private static Shape Box(double x, double y, double z, double dx, double dy, double dz) => new MakeBox(new Point3D(x, y, z), dx, dy, dz).Shape();
    private static Shape Ball(double x, double y, double z, double r) => new MakeSphere(new Point3D(x, y, z), r).Shape();
    private static Shape Cyl(double x, double y, double z, double r, double h) =>
        Solid.Cylinder(r, h, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ)).Value.Shape;

    private static Shape ShellOf(in Shape s) => new Explorer(s, ShapeKind.Shell).Current();
    private static Shape Hollow(Shape outer, Shape inner) => Builder.MakeSolid([ShellOf(outer), ShellOf(inner).Reversed()]);

    private static double Vol(Shape s) => s.Children.Any() ? s.IntegrateVolume().Value : 0;

    private static readonly double Pi = Math.PI;

    public static TheoryData<string> FuseCases() => new(FuseShapes().Keys);

    private static Dictionary<string, (Shape[] A, Shape[] B, double V, BooleanOptions? O)> FuseShapes()
    {
        var d = new Dictionary<string, (Shape[] A, Shape[] B, double V, BooleanOptions? O)>();
        d["identical"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(0, 0, 0, 10, 10, 10)], 1000, null);
        d["touching-face"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(10, 0, 0, 10, 10, 10)], 2000, null);
        d["touching-face-partial"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(10, 2, 2, 5, 5, 5)], 1125, null);
        d["touching-edge"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(10, 10, 0, 10, 10, 10)], 2000, null);
        d["coplanar-overlap"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(5, 0, 0, 10, 10, 10)], 1500, null);
        d["inside-strict"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(2, 2, 2, 3, 3, 3)], 1000, null);
        d["inside-touching"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(0, 0, 0, 2, 2, 2)], 1000, null);
        d["glue-partial"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(10, 2, 2, 5, 5, 5)], 1125, new BooleanOptions { CoincidentFaces = CoincidentFaces.Partial });
        d["glue-full-identical"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(0, 0, 0, 10, 10, 10)], 1000, new BooleanOptions { CoincidentFaces = CoincidentFaces.Full });
        d["hollow-box-filled"] = ([Hollow(Box(0, 0, 0, 10, 10, 10), Box(2, 2, 2, 6, 6, 6))], [Box(2, 2, 2, 6, 6, 6)], 1000, null);
        d["hollow-box-crossed"] = ([Hollow(Box(0, 0, 0, 10, 10, 10), Box(2, 2, 2, 6, 6, 6))], [Box(5, 4, 4, 7, 2, 2)], 1000 - 216 + 12 + 8, null);
        d["hollow-box-ball-in-void"] = ([Hollow(Box(0, 0, 0, 10, 10, 10), Box(2, 2, 2, 6, 6, 6))], [Ball(5, 5, 5, 1)], 1000 - 216 + 4.0 / 3 * Pi, null);
        d["hollow-box-ball-touching-void"] = ([Hollow(Box(0, 0, 0, 10, 10, 10), Box(2, 2, 2, 6, 6, 6))], [Ball(5, 5, 5, 3)], 1000 - 216 + 4.0 / 3 * Pi * 27, null);
        d["hollow-sphere-filled"] = ([Hollow(Ball(0, 0, 0, 2), Ball(0, 0, 0, 1))], [Ball(0, 0, 0, 1)], 4.0 / 3 * Pi * 8, null);
        d["hollow-sphere-box-through"] = ([Hollow(Ball(0, 0, 0, 2), Ball(0, 0, 0, 1))], [Box(-3, -0.25, -0.25, 6, 0.5, 0.5)], double.NaN, null);
        // a sphere drilled by a cylinder through its poles (degenerate edges at the poles)
        d["sphere-cyl-poles"] = ([Ball(0, 0, 0, 2)], [Cyl(0, 0, -3, 0.5, 6)],
            4.0 / 3 * Pi * 8 + Pi * 0.25 * 6 - 4.0 / 3 * Pi * (8 - Math.Pow(4 - 0.25, 1.5)), null);
        // a tiny sliver face
        d["sliver-1e-5"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(1e-5, 0, 0, 10, 10, 10)], 1000 + 1e-3, null);
        d["sliver-1e-6"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(1e-6, 1e-6, 0, 10, 10, 10)], double.NaN, null);
        d["user-fuzzy-gap"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(10 + 1e-5, 0, 0, 10, 10, 10)], 2000.0001, new BooleanOptions { FuzzyTolerance = 1e-4 });
        d["user-fuzzy-overlap"] = ([Box(0, 0, 0, 10, 10, 10)], [Box(5, 5, 5, 10, 10, 10)], 2000 - 125, new BooleanOptions { FuzzyTolerance = 1e-3 });
        // faces with holes: a plate holed by four cylinders, fused with a box over one hole and a box filling another
        Shape plate = Box(0, 0, 0, 40, 40, 4);
        Shape holed = BooleanOperations.Cut([plate], [Cyl(10, 10, -1, 2, 6), Cyl(30, 10, -1, 2, 6), Cyl(10, 30, -1, 2, 6), Cyl(30, 30, -1, 2, 6)]).Value.Shape;
        double holedV = 6400 - 4 * Pi * 4 * 4;
        d["holed-plate-cap"] = ([holed], [Box(5, 5, 4, 10, 10, 2)], holedV + 200, null);
        d["holed-plate-plug"] = ([holed], [Cyl(30, 30, -1, 2, 6)], holedV + Pi * 4 * 4 + 2 * Pi * 4, null);
        d["holed-plate-pin-smaller"] = ([holed], [Cyl(30, 30, -1, 1, 6)], holedV + Pi * 6, null);
        // multi-solid arguments and many tools
        d["multi-args"] = ([Box(0, 0, 0, 10, 10, 10), Box(20, 0, 0, 10, 10, 10)], [Box(5, 0, 0, 20, 5, 5), Box(25, 5, 5, 10, 10, 10)],
            1000 + 1000 + 10 * 25 + 1000 - 125, null);
        Shape[] pins = [.. Enumerable.Range(0, 12).Select(i => Cyl(8 + 8 * (i % 4), 8 + 10 * (i / 4), -5, 3, 20))];
        d["many-tools"] = ([Box(0, 0, 0, 40, 40, 10)], pins, 16000 + 12 * Pi * 9 * 10, null);
        Shape[] chain = [.. Enumerable.Range(0, 8).Select(i => Box(i * 5, 0, 0, 10, 10, 10))];
        d["many-tools-chain"] = ([chain[0]], chain[1..], 4500, null);
        // compsolid argument (two boxes as one compsolid) and a crossing box
        d["compsolid"] = ([Builder.MakeCompSolid([Box(0, 0, 0, 10, 10, 10), Box(20, 0, 0, 10, 10, 10)])], [Box(5, 2, 2, 20, 4, 4)],
            2000 + 10 * 16, null);
        // cylinders touching (tangent) and crossing at one radius
        d["cyl-tangent"] = ([Cyl(0, 0, 0, 1, 5)], [Cyl(2, 0, 0, 1, 5)], 2 * Pi * 5, null);
        d["cross-cyl-same-r"] = ([Cyl(0, 0, -3, 1, 6)],
            [Solid.Cylinder(1, 6, new Frame3D(new Point3D(-3, 0, 0), Direction3D.UnitX)).Value.Shape], 2 * Pi * 6 - 16.0 / 3, null);
        return d;
    }

    [Theory]
    [MemberData(nameof(FuseCases))]
    public void Fuse_right_and_not_refused(string name)
    {
        (Shape[] a, Shape[] b, double v, BooleanOptions? o) = FuseShapes()[name];
        BooleanOptions unchecked_ = (o ?? new BooleanOptions()) with { CheckResult = false, Simplify = false };
        var raw = BooleanOperations.Fuse(a, b, unchecked_);
        output.WriteLine($"unchecked: {(raw.IsSuccess ? "ok " + Vol(raw.Value.Shape) : raw.Error?.Code.Value)} [{string.Join(",", raw.Diagnostics.Select(x => x.Code.Value))}]");
        var made = BooleanOperations.Fuse(a, b, o);
        output.WriteLine($"checked: {(made.IsSuccess ? "ok " + Vol(made.Value.Shape) : made.Error?.Code.Value)} [{string.Join(",", made.Diagnostics.Select(x => x.Code.Value))}]");
        Assert.True(raw.IsSuccess, raw.Error?.Code.Value + " " + raw.Error?.Message);
        Assert.True(made.IsSuccess, made.Error?.Code.Value + " " + made.Error?.Message);
        Assert.DoesNotContain(raw.Diagnostics, x => x.Code.Value == "boolean.solid-builder-unused-faces");
        if (!double.IsNaN(v))
        {
            Assert.Equal(v, Vol(made.Value.Shape), 1e-6 * v + 1e-6);
        }
    }

    [Fact]
    public void Common_and_cut_inside_and_disjoint()
    {
        Shape big = Box(0, 0, 0, 10, 10, 10), small = Box(2, 2, 2, 3, 3, 3), far = Box(20, 0, 0, 1, 1, 1);
        Shape hollowSphere = Hollow(Ball(0, 0, 0, 2), Ball(0, 0, 0, 1));
        var cases = new (string N, Func<BooleanOptions?, Result<ShapeWithHistory<Shape>>> F, double V)[]
        {
            ("common-disjoint", o => big.Intersect(far, o), 0),
            ("common-inside", o => big.Intersect(small, o), 27),
            ("cut-inside", o => big.Cut(small, o), 973),
            ("cut-disjoint", o => big.Cut(far, o), 1000),
            ("cut-all", o => small.Cut(big, o), 0),
            ("fuse-disjoint", o => big.Fuse(far, o), 1001),
            ("hollow-sphere-cut-box", o => hollowSphere.Cut(Box(-3, -0.5, -0.5, 6, 1, 1), o), double.NaN),
            ("hollow-sphere-common-void-ball", o => hollowSphere.Intersect(Ball(0, 0, 0, 0.5), o), 0),
        };
        var bad = new List<string>();
        foreach (var (n, f, v) in cases)
        {
            foreach (BooleanOptions? o in new[] { Unchecked, null })
            {
                var r = f(o);
                string got = r.IsSuccess ? Vol(r.Value.Shape).ToString("G9") : "FAIL " + r.Error?.Code.Value;
                output.WriteLine($"{n} {(o is null ? "checked" : "unchecked")}: {got}");
                if (!r.IsSuccess || (!double.IsNaN(v) && Math.Abs(Vol(r.Value.Shape) - v) > 1e-6 * Math.Max(1, v)))
                {
                    bad.Add(n);
                }
            }
        }
        Assert.Empty(bad);
    }
}
