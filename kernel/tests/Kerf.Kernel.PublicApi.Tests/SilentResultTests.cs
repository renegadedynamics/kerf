// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>Results every check called valid and that were wrong, which the corpus's BAD cases led to (decisions 1918 and 1919).</summary>
public class SilentResultTests
{
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // A cone of radius 5 and height 12 has an inscribed sphere of radius 10/3 (its section's area 60 over half its perimeter
    // 18). Moved inwards by d, every face of it, its apex too, makes the same cone scaled by (10/3 - d) / (10/3) about that
    // sphere's centre: of volume 100 pi (1 + 0.3 d) cubed, whichever join. Round joins failed (decision 1918), so the offset is
    // made again with mitres and says so (decision 1938).
    [Theory]
    [InlineData(5, 0, -0.1, 286.7247)]
    [InlineData(5, 0, -0.5, 192.9331)]
    [InlineData(5, 0, -1, 107.7566)]
    [InlineData(5, 0, -2, 20.1062)]
    public void A_cone_with_its_apex_offset_inwards_is_made_with_mitres_and_says_so(double radius1, double radius2, double distance, double volume)
    {
        Result<ShapeWithHistory<Shape>> offset = Solid.Cone(radius1, radius2, 12).Value.Shape.Offset(distance);

        Assert.True(offset.IsSuccess, offset.Error?.Message);
        Assert.Equal(volume, offset.Value.Shape.IntegrateVolume(Measured).Value, 0.001);
        Assert.Equal(volume, 100 * Math.PI * Math.Pow(1 + 0.3 * distance, 3), 0.001);
        Assert.Contains(offset.Diagnostics, d => d.Code == OffsetDiagnostics.JoinChanged && d.Severity == Severity.Warning);
    }

    // Outwards, round joins are right as they are, by Steiner's formula: V + S d + M d^2 + 4/3 pi d^3, where S = 90 pi and
    // M is the lateral face's 12 pi plus the rim's 5 pi times its exterior angle, pi - atan(12/5). No retry, no warning.
    [Theory]
    [InlineData(0.5, 473.198)]
    [InlineData(1, 669.666)]
    [InlineData(2, 1187.454)]
    public void A_cone_offset_outwards_keeps_its_round_joins(double distance, double volume)
    {
        double m = 12 * Math.PI + 5 * Math.PI * (Math.PI - Math.Atan(12.0 / 5));
        double steiner = 100 * Math.PI + 90 * Math.PI * distance + m * distance * distance + 4.0 / 3 * Math.PI * Math.Pow(distance, 3);
        foreach (Shape cone in new[] { Solid.Cone(5, 0, 12).Value.Shape, Solid.Cone(0, 5, 12).Value.Shape })
        {
            Result<ShapeWithHistory<Shape>> offset = cone.Offset(distance);

            Assert.True(offset.IsSuccess, offset.Error?.Message);
            Assert.Equal(steiner, offset.Value.Shape.IntegrateVolume(Measured).Value, 0.01);
            Assert.Equal(volume, steiner, 0.01);
            Assert.DoesNotContain(offset.Diagnostics, d => d.Code == OffsetDiagnostics.JoinChanged);
        }
    }

    // The inverted cone, apex at the origin (its reference radius there), failed inwards with either join and outwards with
    // mitres (kerf.invalid-result); it is now made as the upright cone is (decision 2897). Eroded, with either join (a convex
    // solid's inner offset is its faces' moved inwards), and grown with mitres, it is a cone of the same half-angle, its apex
    // moved 13 d / 5 along the axis and its top d: height 12 - 18 |d| / 5 inwards, 12 + 18 d / 5 outwards
    [Theory]
    [InlineData(-0.1, JoinKind.Arc)]
    [InlineData(-1, JoinKind.Arc)]
    [InlineData(-1, JoinKind.Intersection)]
    [InlineData(1, JoinKind.Intersection)]
    public void An_inverted_cone_is_offset_exactly(double distance, JoinKind join)
    {
        Result<ShapeWithHistory<Shape>> offset = Solid.Cone(0, 5, 12).Value.Shape.Offset(distance, new OffsetOptions { Join = join });

        Assert.True(offset.IsSuccess, offset.Error?.Message);
        double h = 12 + 3.6 * distance, r = 5 * h / 12;
        Assert.Equal(Math.PI * r * r * h / 3, offset.Value.Shape.IntegrateVolume(Measured).Value, 1e-6);
    }

    // Hollowed through its base, inwards by t, the cone's cavity is a cone with its apex lowered by t / sin(half-angle) =
    // 13 t / 5: round joins failed in the engine; with mitres it is 100 pi - pi (5/12)^2 h^3 / 3, h = 12 - 13 t / 5
    [Theory]
    [InlineData(-0.5, 91.4402)]
    [InlineData(-1, 163.1548)]
    public void A_cone_hollowed_inwards_is_made_with_mitres_and_says_so(double thickness, double volume)
    {
        Solid cone = Solid.Cone(5, 0, 12).Value.Shape;
        Face bottom = cone.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface);

        Result<ShapeWithHistory<Solid>> hollow = cone.Hollow([bottom], thickness);

        double h = 12 + 13 * thickness / 5;
        Assert.True(hollow.IsSuccess, hollow.Error?.Message);
        Assert.Equal(volume, 100 * Math.PI - Math.PI * 25.0 / 144 * h * h * h / 3, 0.001);
        Assert.Equal(volume, hollow.Value.Shape.AsShape().IntegrateVolume(Measured).Value, 0.001);
        Assert.Contains(hollow.Diagnostics, d => d.Code == OffsetDiagnostics.JoinChanged);
    }

    // The inverted cone (its reference radius at its apex) hollowed inwards with mitres gave a "valid" solid holding all of its
    // input, then a failure (decision 1939); it is now built exactly as the upright cone is (decision 2897): the cone less
    // the cone 2.6 (1 / sin of its half-angle) higher, to its top
    [Fact]
    public void The_inverted_cone_hollowed_inwards_is_exact()
    {
        Solid cone = Solid.Cone(0, 5, 12).Value.Shape;
        Face top = cone.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface);

        Result<ShapeWithHistory<Solid>> hollow = cone.Hollow([top], -1, new OffsetOptions { Join = JoinKind.Intersection });

        Assert.True(hollow.IsSuccess, hollow.Error?.Message);
        Assert.Equal(100 * Math.PI - Math.PI * 25.0 / 144 * 9.4 * 9.4 * 9.4 / 3, hollow.Value.Shape.AsShape().IntegrateVolume(Measured).Value, 1e-6);
    }

    // ThickSolid, which Kerf.Modeling's Offset3D and Hollow call, had neither check nor retry: with no openings, the cone inwards
    // with round joins was a success holding a compound with no solid in it
    [Theory]
    [InlineData(-0.5, 192.9331)]
    [InlineData(-1, 107.7566)]
    public void A_thick_solid_of_a_cone_inwards_is_made_with_mitres_and_says_so(double thickness, double volume)
    {
        Result<ShapeWithHistory<Shape>> thick = Solid.Cone(5, 0, 12).Value.Shape.ThickSolid([], thickness);

        Assert.True(thick.IsSuccess, thick.Error?.Message);
        Assert.Equal(volume, thick.Value.Shape.IntegrateVolume(Measured).Value, 0.001);
        Assert.Contains(thick.Diagnostics, d => d.Code == OffsetDiagnostics.JoinChanged);
    }

    // Outwards with no openings OCCT's thick solid is the offset turned inside out, so its volume is negative, and right
    [Fact]
    public void A_thick_solid_outwards_is_checked_the_right_way_out()
    {
        Result<ShapeWithHistory<Shape>> thick = Solid.Cone(5, 0, 12).Value.Shape.ThickSolid([], 1);

        Assert.True(thick.IsSuccess, thick.Error?.Message);
        Assert.Equal(-669.666, thick.Value.Shape.IntegrateVolume(Measured).Value, 0.01);
        Assert.DoesNotContain(thick.Diagnostics, d => d.Code == OffsetDiagnostics.JoinChanged);
    }

    // The inverted cone's thick solids inwards failed (kerf.invalid-result); they are now made as the upright cone's (decision 2897):
    // with no opening the cone eroded by 1 (apex 2.6 up, top 1 down), with its top open the cone less the cone 2.6 higher
    [Fact]
    public void A_thick_solid_of_the_inverted_cone_inwards_is_exact()
    {
        Solid cone = Solid.Cone(0, 5, 12).Value.Shape;
        Face top = cone.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface);

        Result<ShapeWithHistory<Shape>> closed = cone.ThickSolid([], -1), open = cone.ThickSolid([top], -1);
        Assert.True(closed.IsSuccess, closed.Error?.Message);
        Assert.True(open.IsSuccess, open.Error?.Message);
        Assert.Equal(Math.PI * 3.5 * 3.5 * 8.4 / 3, closed.Value.Shape.IntegrateVolume(Measured).Value, 1e-6);
        Assert.Equal(100 * Math.PI - Math.PI * 25.0 / 144 * 9.4 * 9.4 * 9.4 / 3, open.Value.Shape.IntegrateVolume(Measured).Value, 1e-6);
    }

    // A wall made outwards lies outside its input: one that holds the input's centre is wrong, as the inverted cone's hollow
    // with mitres outwards was once repaired into the cone itself
    [Fact]
    public void A_wall_made_outwards_that_fills_its_input_is_wrong()
    {
        Solid cone = Solid.Cone(0, 5, 12).Value.Shape;

        Assert.NotNull(OffsetVolumes.Check(cone, 1, JoinKind.Intersection, cone, "The hollow solid", isWall: true));
        Solid upright = Solid.Cone(5, 0, 12).Value.Shape;
        Face bottom = upright.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface);
        Assert.True(upright.Hollow([bottom], 1).IsSuccess);
    }

    [Theory]
    [InlineData(-1, 107.757)] // by similar triangles: the cone's inscribed sphere has a radius of 10/3
    [InlineData(-2, 20.106)]
    public void The_same_cone_with_mitres_is_right(double distance, double volume)
    {
        Shape result = Solid.Cone(5, 0, 12).Value.Shape.Offset(distance, new OffsetOptions { Join = JoinKind.Intersection }).Value.Shape;

        Assert.Equal(volume, result.IntegrateVolume(Measured).Value, 2);
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(-0.1)]
    [InlineData(0.1)]
    [InlineData(1)]
    public void Offsets_of_other_shapes_pass(double distance)
    {
        Shape[] shapes =
        [
            Solid.Box(10, 12, 7).Value.Shape,
            Solid.Cylinder(5, 12).Value.Shape,
            Solid.Sphere(6).Value.Shape,
            Solid.Torus(9, 3).Value.Shape,
            Solid.Cone(5, 2, 12).Value.Shape,
        ];
        foreach (Shape shape in shapes)
        {
            Result<ShapeWithHistory<Shape>> offset = shape.Offset(distance);
            Assert.True(offset.IsSuccess, offset.Error?.Message);
            double before = shape.IntegrateVolume(Measured).Value, after = offset.Value.Shape.IntegrateVolume(Measured).Value;
            Assert.True(distance < 0 ? after < before : after > before);
        }
    }

    [Fact]
    public void A_face_with_bounds_off_its_surface_fails()
    {
        var curve = new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(2, 2, 2), new Point3D(4, 5, 2)]);
        var surface = new ExtrusionSurface(curve, Direction3D.UnitZ);

        Result<Face> off = Face.FromSurface(surface, (new Interval(0, 3), new Interval(0, 30)));
        Assert.False(off.IsSuccess);
        Assert.Equal("kerf.invalid-result", off.Error!.Code.Value);

        Assert.True(Face.FromSurface(surface, (new Interval(0, 1), new Interval(0, 30))).IsSuccess);
        Assert.True(Face.FromSurface(surface, (new Interval(0, 3), new Interval(0, 30)), checkResult: false).IsSuccess);
    }
}
