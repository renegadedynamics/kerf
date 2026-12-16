// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// No operation reports success for an invalid result (decision 1742): it fails with <c>kerf.invalid-result</c>, and a caller who
/// wants the shape asks for it. Each shape here was found invalid by the check before it was built in (unit 11R).
/// </summary>
public class InvalidResultTests
{
    private static Shape Box20() => Solid.Box(20, 20, 20).Value.Shape;

    // Radius 11 on a 20 mm box: the engine's done, with an invalid shape (decision 1740)
    private static Result<ShapeWithHistory<Shape>> OverFilleted(FilletOptions? options = null)
    {
        Shape box = Box20();
        return box.Fillet(box.AllEdges(), 11, options);
    }

    private static Shape Invalid() => OverFilleted(new FilletOptions { CheckResult = false }).Value.Shape;

    // Lines that cross, so a planar face on them isn't valid
    private static Wire Bowtie() =>
        Wire.Polygon([new Point3D(0, 0, 0), new Point3D(10, 10, 0), new Point3D(10, 0, 0), new Point3D(0, 10, 0)], closed: true).Value;

    private static Face BowtieFace() => Face.FromWire(Bowtie(), checkResult: false).Value;

    private static void Carries<T>(Result<T> result, Func<T, Shape> shape, string says)
    {
        Assert.True(result.IsFailure);
        Assert.Equal(DiagnosticCode.InvalidResult, result.Error!.Code);
        Assert.Contains(says, result.Error.Message, StringComparison.Ordinal);
        Assert.ThrowsAny<InvalidOperationException>(() => result.Value);
        Assert.False(result.TryGetValue(out _));
        Assert.True(result.TryGetInvalid(out T? invalid));
        Assert.False(shape(invalid).Validate().IsValid);
    }

    private static void Carries(Result<ShapeWithHistory<Shape>> result, string says) => Carries(result, static b => b.Shape, says);

    [Fact]
    public void A_fillet_says_what_is_wrong_and_names_the_shapes()
    {
        // A top that turns by 1 degree 5 along, and a radius just under that: no limit is claimed there, as the fillet rolls on to the
        // next face, and just here the engine's result isn't valid (fillet-design.md, section 8). The exact path, which has taken that over
        // for a circular section (decision 1910), makes no other kind
        double fall = 20 * Math.Tan(Math.PI / 180);
        Wire section = Wire.Polygon([new Point3D(0, 0, 0), new Point3D(0, -10, 0), new Point3D(25, -10, 0), new Point3D(25, -fall, 0), new Point3D(5, 0, 0)], closed: true).Value;
        Shape prism = Face.FromWire(section).Value.Extrude(new Vector3D(0, 0, 30)).Value.Shape;
        Edge side = prism.AllEdges().First(e => e.AllVertices().All(v => Math.Abs(v.Point.X) < 1e-9 && Math.Abs(v.Point.Y) < 1e-9));
        Result<ShapeWithHistory<Shape>> result = prism.Fillet([side], 5 - 1e-8, new FilletOptions { SurfaceForm = FilletSurfaceForm.Polynomial });
        Carries(result, "The fillet's result isn't valid: ");
        Assert.NotEmpty(result.Error!.Shapes);
        Assert.True(result.TryGetInvalid(out ShapeWithHistory<Shape>? invalid));
        Assert.NotNull(invalid.History);
    }

    [Fact]
    public void A_fillet_whose_tolerance_passes_its_radius_is_not_a_success()
    {
        // #1639: a drafted plate; a radius 2 fillet on the top arc and the straight edge meeting it. The engine reports
        // success and the check passes, with an edge's tolerance of 190 and a volume of 10,596 for a true 29,800.
        var arc = new Circle3D(new Frame3D(new Point3D(0, 22.5, 0), Direction3D.UnitZ), 50);
        Wire profile = Wire.FromEdges(
        [
            Edge.Line(new(0, 0, 0), new(0, 72.5, 0)).Value,
            Edge.Arc(arc, Angle.FromRadians(0.5 * Math.PI), Angle.FromRadians(Math.PI)).Value,
            Edge.Line(new(-50, 22.5, 0), new(-50, 0, 0)).Value,
            Edge.Line(new(-50, 0, 0), new(0, 0, 0)).Value,
        ]).Value;
        Shape prism = Face.FromWire(profile).Value.Extrude(new Vector3D(0, 0, 10)).Value.Shape;
        Face[] walls = [.. prism.AllFaces().Where(f => !IsCap(f))];
        Shape plate = prism.Draft(walls.Select(f => (f, Angle.FromRadians(5 * Math.PI / 180))), Direction3D.UnitZ, new Plane3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;
        Edge[] edges = [.. plate.AllEdges().Where(IsArcOrStraightOnTop)];
        Assert.Equal(2, edges.Length);

        Result<ShapeWithHistory<Shape>> result = plate.Fillet(edges, 2);

        if (result.IsSuccess)
        {
            Assert.Equal(29799.87, result.Value.Shape.IntegrateVolume().Value, 1);
        }
        else
        {
            Assert.Equal(DiagnosticCode.InvalidResult, result.Error!.Code);
            Assert.Contains("tolerance", result.Error.Message, StringComparison.Ordinal);
            Assert.True(result.TryGetInvalid(out _));
        }

        static bool IsCap(Face face) => face.AllVertices().Select(v => v.Point.Z).Distinct().Count() == 1;

        static bool IsArcOrStraightOnTop(Edge edge)
        {
            Point3D[] ends = [.. edge.AllVertices().Select(v => v.Point)];
            return ends.All(p => p.Z > 9.9) && ends.Any(p => p.Y > 70);
        }
    }

    [Fact]
    public void A_good_fillet_is_a_success_with_nothing_carried()
    {
        Shape box = Box20();
        Result<ShapeWithHistory<Shape>> result = box.Fillet(box.AllEdges(), 2);
        Assert.True(result.IsSuccess);
        Assert.False(result.TryGetInvalid(out _));
    }

    [Fact]
    public void The_check_can_be_left_out() =>
        Assert.True(OverFilleted(new FilletOptions { CheckResult = false }).IsSuccess);

    [Fact]
    public void A_failure_of_the_algorithm_carries_nothing()
    {
        Shape box = Box20();
        Result<ShapeWithHistory<Shape>> result = box.Chamfer(box.AllEdges(), 11);
        Assert.True(result.IsFailure);
        Assert.NotEqual(DiagnosticCode.InvalidResult, result.Error!.Code);
        Assert.False(result.TryGetInvalid(out _));
    }

    // The over-filleted box's broken faces reach some 1e20 out, and the Boolean's builder must classify a point there, where
    // no line from it can be placed near the box to better than about 1e4: it can't be decided (decision 2942), so the
    // Boolean fails saying so, with its check or without, and names its invalid object. Before, the classifier's guess was
    // read as outside, the Boolean built an invalid result, and failed with kerf.invalid-result, or succeeded with the check off.
    // Whether that point is decided hangs on the broken faces' last bits, which the platforms' maths libraries round apart
    // (decision 2588): on the Mac it isn't; on Windows x64, the reference platform, it is, and the Boolean builds and fails
    // kerf.invalid-result, carrying its result, or with the check off succeeds as asked. Both are loud where checked, and neither
    // is a wrong result, so either is taken (decision 2993)
    [Fact]
    public void A_boolean_of_an_invalid_shape_fails()
    {
        // Through the middle of the box
        Shape cylinder = Solid.Cylinder(5, 40).Value.Shape.Transformed(Transform3D.Translation(new Vector3D(10, 10, -10))).Value.Shape;
        Result<ShapeWithHistory<Shape>> checkedCut = Invalid().Cut(cylinder), uncheckedCut = Invalid().Cut(cylinder, new BooleanOptions { CheckResult = false });
        Assert.True(checkedCut.IsFailure);
        Assert.False(checkedCut.TryGetValue(out _));
        if (checkedCut.Error!.Code == MeasurementDiagnostics.ClassificationUnknown)
        {
            foreach (Result<ShapeWithHistory<Shape>> result in new[] { checkedCut, uncheckedCut })
            {
                Assert.True(result.IsFailure);
                Assert.Equal(MeasurementDiagnostics.ClassificationUnknown, result.Error!.Code);
                Assert.Contains("couldn't be decided", result.Error.Message, StringComparison.Ordinal);
                Assert.False(result.TryGetValue(out _));
                // The invalid object is named after it, validated only now that the Boolean has failed so
                Assert.Contains(result.Diagnostics, d => d.IsError && d.Message.StartsWith("The Boolean's object 1 isn't valid", StringComparison.Ordinal));
            }
        }
        else
        {
            // The point decided: the Boolean's result is checked, found invalid and carried; unchecked, it is what was asked for,
            // or fails where the result lost an edge where the cylinder crosses the broken faces, which is looked at checked or
            // not (decision 89101)
            Carries(checkedCut, "The Boolean's result isn't valid: ");
            Assert.True(uncheckedCut.IsSuccess || uncheckedCut.Error!.Code == MeasurementDiagnostics.ClassificationUnknown
                        || uncheckedCut.Error.Code == BooleanDiagnostics.SectionEdgeLost, uncheckedCut.Error?.Message);
        }

        Assert.True(Box20().Cut(cylinder).IsSuccess);
    }

    [Fact]
    public void Unifying_an_invalid_shape_fails()
    {
        Carries(Invalid().Simplify(), "The unified shape isn't valid: ");
        Assert.True(Invalid().Simplify(new SimplifyOptions { CheckResult = false }).IsSuccess);
    }

    [Fact]
    public void A_face_on_crossing_wires_fails()
    {
        Carries(Face.FromWire(Bowtie()), static f => f, "The face isn't valid: ");
        Carries(Face.FromWires(Bowtie(), []), static f => f, "The face isn't valid: ");
        Assert.True(Face.FromWire(Bowtie(), checkResult: false).IsSuccess);
    }

    [Fact]
    public void An_extrusion_is_as_good_as_its_profile()
    {
        Carries(BowtieFace().Extrude(new Vector3D(0, 0, 5)), "The extrusion isn't valid: ");
        Assert.True(BowtieFace().Extrude(new Vector3D(0, 0, 5), new ExtrudeOptions { CheckResult = false }).IsSuccess);
        Assert.True(Face.FromPlane(new Plane3D(Point3D.Origin, new Direction3D(0, 0, 1)), Wire.Polygon([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0)], closed: true).Value).Value
                        .Extrude(new Vector3D(0, 0, 5)).IsSuccess);
    }

    [Fact]
    public void A_sweep_that_folds_over_itself_fails()
    {
        Wire path = Wire.Polygon([new Point3D(0, 20, 0), new Point3D(20, 20, 0), new Point3D(20, 0, 0)]).Value;
        Wire section = Wire.Polygon([new Point3D(0, 15, -5), new Point3D(0, 25, -5), new Point3D(0, 25, 5), new Point3D(0, 15, 5)], closed: true).Value;
        // Transformed, OCCT's corner (the default, a right corner, builds the L: decision 86005)
        var transformed = new SweepOptions { MakeSolid = true, Transition = TransitionMode.Transformed };
        Carries(Sweeps.Sweep(section, path, transformed), "The sweep's result isn't valid: ");
        Assert.True(Sweeps.Sweep(section, path, transformed with { CheckResult = false }).IsSuccess);
    }

    [Fact]
    public void A_loft_through_crossing_wires_fails()
    {
        Wire top = Wire.Polygon([new Point3D(0, 0, 10), new Point3D(0, 10, 10), new Point3D(10, 10, 10), new Point3D(10, 0, 10)], closed: true).Value;
        var options = new LoftOptions { MakeSolid = true, Ruled = true };
        // Found crossing itself before its validity is checked (decision 2866), and carried as the invalid one was
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft([Bowtie(), top], options);
        Assert.Equal(ConstructionDiagnostics.LoftFolds, loft.Error!.Code);
        Assert.True(loft.TryGetInvalid(out _));
        Assert.True(Sweeps.Loft([Bowtie(), top], options with { CheckResult = false }).IsSuccess);
    }

    [Fact]
    public void A_2D_chamfer_past_the_face_fails()
    {
        Face square = Face.FromPlane(new Plane3D(Point3D.Origin, new Direction3D(0, 0, 1)), Wire.Polygon([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], closed: true).Value).Value;
        // Chamfers of 6 at both ends of each side 10 long overlap: refused before they're built, checked or not, as their
        // result can't be right (decision 2867), where it was built and found invalid
        Assert.Equal(FilletDiagnostics.TooLarge, square.Chamfer2D(square.AllVertices(), 6).Error!.Code);
        Assert.Equal(FilletDiagnostics.TooLarge, square.Chamfer2D(square.AllVertices(), 6, checkResult: false).Error!.Code);
        Assert.True(square.Chamfer2D(square.AllVertices(), 2).IsSuccess);
    }

    [Fact]
    public void A_sphere_touching_a_torus_along_a_circle_fuses_cuts_and_commons()
    {
        // OCCT #1567 (decision 1818): a sphere of the minor radius, centred on the centre circle where a torus sector ends,
        // touches it along that end's circle. Native reports success with an empty fuse, and a cut that removes nothing.
        Solid torus = Solid.Torus(5, 1, new TorusOptions { MajorAngle = Angle.FromRadians(Math.PI / 2) }).Value.Shape;
        Solid sphere = Solid.Sphere(1, new Frame3D(new Point3D(5, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))).Value.Shape;
        double sector = Math.PI * 5 * (Math.PI / 2), half = 2.0 / 3.0 * Math.PI;
        Assert.Equal(sector + half, torus.Fuse(sphere).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(sector - half, torus.Cut(sphere).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(half, torus.Intersect(sphere).Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Theory]
    [InlineData(1.0 + 1e-6)]
    [InlineData(1.0 - 1e-6)]
    [InlineData(1.0 + 1e-9)]
    public void A_fuse_is_never_empty_and_a_success(double theRadius)
    {
        // Just off that tangency the intersection is still walked, and a fuse holds all of what it was given
        Solid torus = Solid.Torus(5, 1, new TorusOptions { MajorAngle = Angle.FromRadians(Math.PI / 2) }).Value.Shape;
        Solid sphere = Solid.Sphere(theRadius, new Frame3D(new Point3D(5, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))).Value.Shape;
        Result<ShapeWithHistory<Shape>> result = torus.Fuse(sphere, new BooleanOptions { CheckResult = false });
        if (result.IsSuccess)
        {
            Assert.NotEmpty(result.Value.Shape.Children);
        }
        else
        {
            Assert.Equal(DiagnosticCode.InvalidResult, result.Error!.Code);
        }
    }

    [Fact]
    public void Approximating_keeps_a_valid_shape_valid()
    {
        // Decision 1817: native's are invalid, as its edges keep their tolerance when their faces move
        Solid cylinder = Fixtures.Cylinder();
        Result<ShapeWithHistory<Shape>> result = cylinder.ApproximateBSplines();
        Assert.True(result.IsSuccess);
        Assert.Equal(cylinder.IntegrateVolume().Value, result.Value.Shape.IntegrateVolume().Value, 1e-3 * cylinder.IntegrateVolume().Value);
        Assert.All(result.Value.Shape.AllEdges(), e => Assert.True(e.Tolerance < 0.02));
    }

    [Fact]
    public void A_primitive_too_small_to_be_valid_fails_carrying_it()
    {
        // OCCT builds these, and they aren't valid (decision 2029); a primitive made of a length under 1e-5 is checked
        Carries(Solid.Cylinder(1e-8, 1), static b => b.Shape, "The cylinder");
        Carries(Solid.Cylinder(1, 1, Angle.FromRadians(1e-9)), static b => b.Shape, "The cylinder");
        Carries(Solid.Sphere(1e-8), static b => b.Shape, "The sphere");
        Carries(Solid.Torus(1, 1e-8), static b => b.Shape, "The torus");
        Carries(Solid.Wedge(1, 1, 1, new WedgeOptions { TopMinimum = (0.5, 0.5), TopMaximum = (0.5 + 1e-9, 0.5 + 1e-9) }), static b => b.Shape, "The wedge");
        Carries(Face.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(0, 1e-9), new Interval(0, 1))),
                static f => f, "The face");
        // Small and valid: built as before
        Assert.True(Solid.Cylinder(2e-7, 1).Value.Shape.Validate().IsValid);
        Assert.True(Solid.Sphere(2e-7).IsSuccess);
        Assert.True(Solid.Wedge(1, 1, 1, new WedgeOptions { TopLengthX = 0 }).IsSuccess);
    }
}
