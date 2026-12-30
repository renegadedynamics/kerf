// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>Kerf.Healing (docs/api/healing.md): checking, fixing, sewing, unifying, and the wire tools.</summary>
public class HealingTests
{
    [Fact]
    public void A_valid_shape_has_an_empty_report()
    {
        ValidationReport report = Fixtures.Box().Validate();
        Assert.True(report.IsValid);
        Assert.Empty(report.Problems);
        Assert.True(HealingOperations.Validate(Fixtures.Cylinder(), new ValidationOptions { Parallel = false, Exact = true }).IsValid);
    }

    [Fact]
    public void A_solid_of_an_open_shell_is_reported()
    {
        Solid box = Fixtures.Box();
        Shell open = Shell.Create(box.AllFaces().Take(5));
        ValidationReport report = Solid.Create([open]).Validate();
        Assert.False(report.IsValid);
        Assert.Contains(report.Problems, p => p.Code.Value == "check.not-closed");
        Assert.All(report.Problems, p => Assert.False(p.Shape.IsDefault));
        Assert.All(report.Problems, p => Assert.EndsWith(".", p.Message));
    }

    [Fact]
    public void Fixing_a_valid_shape_keeps_it()
    {
        Solid box = Fixtures.Box();
        Result<ShapeWithHistory<Shape>> fixedBox = box.Fix();
        Assert.True(fixedBox.IsSuccess);
        Assert.Equal(6000, fixedBox.Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.True(fixedBox.Value.Shape.Validate().IsValid);
        Assert.True(HealingOperations.Fix(box, new FixOptions { MaxTolerance = 1e-3, FixSolids = true }).IsSuccess);
    }

    [Fact]
    public void A_shape_left_invalid_by_fixing_fails_and_is_carried()
    {
        Shell open = Shell.Create(Fixtures.Box().AllFaces().Take(5));
        Result<ShapeWithHistory<Shape>> fixedSolid = Solid.Create([open]).Fix(new FixOptions { FixSolids = false, FixShells = false });
        Assert.True(fixedSolid.IsFailure);
        Assert.Equal(DiagnosticCode.InvalidResult, fixedSolid.Error!.Code);
        Assert.NotEmpty(fixedSolid.Error.Shapes);
        Assert.True(fixedSolid.TryGetInvalid(out ShapeWithHistory<Shape>? left));
        Assert.False(left.Shape.Validate().IsValid);
        Assert.True(Fixtures.Box().Fix().IsSuccess);
    }

    [Fact]
    public void Unifying_merges_the_faces_on_one_plane()
    {
        Shape fused = Fixtures.TwoBoxesFused();
        Assert.Equal(10, fused.AllFaces().Length);
        Result<ShapeWithHistory<Shape>> unified = fused.Simplify();
        Assert.True(unified.IsSuccess);
        Shape result = unified.Value;
        Assert.Equal(6, result.AllFaces().Length);
        Assert.Equal(2000, result.IntegrateVolume().Value, 1e-6);
        Assert.Contains(fused.AllFaces(), f => unified.Value.History.Modified(f).Count > 0);
        Assert.Equal(10, fused.AllFaces().Length);   // the input is unchanged
    }

    // A vertex kept stays a vertex where the faces either side are merged and its edges run on in one line; the rest is
    // simplified as without it (decision 3406)
    [Fact]
    public void A_kept_vertex_is_not_merged_away()
    {
        Shape fused = Fixtures.TwoBoxesFused();
        Shape plain = fused.Simplify().Value.Shape;
        Vertex seam = fused.AllVertices().First(v => !plain.AllVertices().Any(p => p.Point.DistanceTo(v.Point) < 1e-9));
        Shape kept = fused.Simplify(new SimplifyOptions { KeptShapes = [seam.AsShape()] }).Value.Shape;
        Assert.Equal(6, kept.AllFaces().Length);
        Assert.Contains(kept.AllVertices(), v => v.Point.DistanceTo(seam.Point) < 1e-9);
        Assert.True(kept.AllEdges().Length > plain.AllEdges().Length);
        Assert.Equal(plain.IntegrateVolume().Value, kept.IntegrateVolume().Value, 1e-6);
        Assert.True(kept.Validate().IsValid);
    }

    [Fact]
    public void Simplify_options_are_equal_by_their_kept_shapes()
    {
        Shape fused = Fixtures.TwoBoxesFused();
        var vertex = fused.AllVertices()[0].AsShape();
        Assert.Equal(new SimplifyOptions { KeptShapes = [vertex] }, new SimplifyOptions { KeptShapes = [vertex] });
        Assert.Equal(new SimplifyOptions { KeptShapes = [vertex] }.GetHashCode(), new SimplifyOptions { KeptShapes = [vertex] }.GetHashCode());
        Assert.NotEqual(new SimplifyOptions { KeptShapes = [vertex] }, SimplifyOptions.Default);
        Assert.Equal(new SimplifyOptions(), SimplifyOptions.Default);
        Assert.NotEqual(SimplifyOptions.Default with { MergeFaces = false }, SimplifyOptions.Default);
    }

    [Fact]
    public void Faces_sew_into_a_shell_that_makes_a_solid()
    {
        Solid box = Fixtures.Box();
        Result<ShapeWithHistory<Shape>> sewn = HealingOperations.Sew(box.AllFaces().Select(f => (Shape)f), new SewOptions { Tolerance = 1e-4 });
        Assert.True(sewn.IsSuccess);
        Assert.True(sewn.Value.Shape.TryAs(out Shell shell));
        Result<ShapeWithHistory<Solid>> solid = shell.MakeSolid();
        Assert.True(solid.IsSuccess);
        Assert.Equal(6000, Math.Abs(solid.Value.Shape.IntegrateVolume().Value), 1e-6);
    }

    // Two flat faces side by side along one quarter circle, a rational B-spline on each, run at another pace on one of them
    [Theory]
    [InlineData(1.5)]
    [InlineData(3)]
    public void An_edge_sewn_from_two_run_at_other_paces_is_fitted_closer_where_asked(double pace)
    {
        static Edge Arc(double c) => ShapeFactory.FromCurve(new BSplineCurve3D([new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)], [0, 1], [3, 3], 2, false,
                                                                               [1, Math.Sqrt(0.5) * c, c * c])).Value;
        static Edge Line(double x0, double y0, double x1, double y1) => ShapeFactory.Line(new Point3D(x0, y0, 0), new Point3D(x1, y1, 0)).Value;
        Face inside = Face.FromWire(Wire.FromEdges([Arc(1), Line(0, 10, 0, 0), Line(0, 0, 10, 0)]).Value).Value;
        Face outside = Face.FromWire(Wire.FromEdges([Arc(pace), Line(0, 10, 0, 20), Line(0, 20, 20, 20), Line(20, 20, 20, 0), Line(20, 0, 10, 0)]).Value).Value;
        (double Edge, double Vertex, double Area) Sewn(SewOptions options)
        {
            Shape sewn = HealingOperations.Sew([inside, outside], options).Value.Shape;
            Assert.Equal(7, sewn.AllEdges().Length);
            return (sewn.AllEdges().Max(e => e.Tolerance), sewn.AllVertices().Max(v => v.Tolerance), sewn.IntegrateArea().Value);
        }
        var options = new SewOptions { Tolerance = 1e-6 };
        Assert.False(options.RefitEdges);
        var loose = Sewn(options);
        var close = Sewn(options with { RefitEdges = true });
        Assert.InRange(loose.Edge, 1.01e-6, 1.01e-5);
        Assert.InRange(close.Edge, 0, 1e-6);
        Assert.InRange(close.Vertex, 0, 1.2e-5);
        Assert.Equal(400, close.Area, 1e-4);
    }

    [Fact]
    public void An_open_shell_makes_no_solid()
    {
        Shell open = Shell.Create(Fixtures.Box().AllFaces().Take(5));
        Result<ShapeWithHistory<Solid>> solid = open.MakeSolid();
        Assert.False(solid.IsSuccess);
        Assert.Equal(HealingDiagnostics.ShellNotClosed, solid.Error!.Code);
    }

    [Fact]
    public void Edges_connect_into_wires_and_free_boundaries_are_found()
    {
        Solid box = Fixtures.Box();
        Face face = box.AllFaces()[0];
        var wires = HealingOperations.ConnectEdges(face.AllEdges(), 1e-6).Value;
        Assert.Single(wires);
        Assert.Equal(4, wires[0].AllEdges().Length);

        Shell open = Shell.Create(box.AllFaces().Take(5));
        var bounds = open.OpenBoundaries().Value;
        Assert.Single(bounds);
        Assert.Equal(4, bounds[0].AllEdges().Length);
        Assert.Empty(box.AllShells()[0].OpenBoundaries().Value);
    }

    [Fact]
    public void Surfaces_convert_to_B_splines_and_wireframes_are_fixed()
    {
        Solid cylinder = Fixtures.Cylinder();
        Result<ShapeWithHistory<Shape>> converted = cylinder.ConvertToBSpline(new BSplineConversionOptions { ConvertPlanes = true });
        Assert.True(converted.IsSuccess);
        Assert.Equal(cylinder.IntegrateVolume().Value, converted.Value.Shape.IntegrateVolume().Value, 1e-3);

        Result<ShapeWithHistory<Shape>> wireframe = Fixtures.Box().FixWireframe(1e-4);
        Assert.True(wireframe.IsSuccess);
        Assert.Equal(12, wireframe.Value.Shape.AllEdges().Length);
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => Fixtures.Box().FixWireframe(0));
    }

    // OCCT #1573, from its numbers: the cap of a sphere of radius 10 above z = 5, one half from the sphere as it stands and the
    // other from the same sphere turned about its axis. OCCT's unify leaves the turned half's pole edge without a curve on the
    // first's surface and the merged face is invalid; decision 1816 then left the faces apart, three of them, or four where the
    // turned sphere's seam falls inside its half and the Boolean has split it there (123, 180, 200). The pole edge's curve is
    // now moved with the others and each curve brought into the surface's one period, so the cap is one face (decision 2262)
    [Theory]
    [InlineData(0)]
    [InlineData(10)]
    [InlineData(37)]
    [InlineData(90)]
    [InlineData(123)]
    [InlineData(180)]
    [InlineData(200)]
    [InlineData(270)]
    [InlineData(359)]
    public void Halves_of_a_cap_from_a_sphere_and_the_same_sphere_turned_unify(double degrees)
    {
        double turn = degrees * Math.PI / 180;
        Shape first = Solid.Sphere(10).Value.Shape;
        Shape turned = Solid.Sphere(10, new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ,
                                                                         new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape;
        var raw = new BooleanOptions { Simplify = false };
        Shape right = BooleanOperations.Intersect(first, Solid.Box(new Point3D(0, -20, 5), new Point3D(20, 20, 20)).Value.Shape, raw).Value.Shape;
        Shape left = BooleanOperations.Intersect(turned, Solid.Box(new Point3D(-20, -20, 5), new Point3D(0, 20, 20)).Value.Shape, raw).Value.Shape;
        Shape fused = BooleanOperations.Fuse(right, left, raw).Value.Shape;

        Result<ShapeWithHistory<Shape>> unified = fused.Simplify();
        Assert.True(unified.IsSuccess);
        Shape cap = unified.Value.Shape;
        Assert.True(cap.Validate().IsValid);
        // The cap of height 5: pi h^2 (3 r - h) / 3, and its curved face 2 pi r h
        Assert.Equal(Math.PI * 25 * 25 / 3, cap.IntegrateVolume().Value, 1e-6);
        Assert.Equal(2, cap.AllFaces().Length);
        Assert.Equal(2 * Math.PI * 10 * 5, cap.AllFaces().Single(static f => f.TryGetSurface(out Surface? surface) && surface is SphericalSurface).AsShape().IntegrateArea().Value, 1e-6);
    }

    [Fact]
    public void A_null_shape_is_misuse()
    {
        KernelAssert.Throws<ArgumentException>(() => default(Shape).Validate());
        KernelAssert.Throws<ArgumentException>(() => default(Shape).Fix());
        KernelAssert.Throws<ArgumentException>(() => HealingOperations.Sew([default(Shape)]));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => new SewOptions { Tolerance = 0 });
    }
}
