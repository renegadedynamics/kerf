using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// The kernel's check of an offset's size and its retry with mitres (decisions 1918 and 1938) through the modelling layer's
/// <c>Offset3D</c> and <c>Hollow</c>, which go through the kernel's thick solid, as Bento does.
/// </summary>
public class OffsetCheckTests
{
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    // A cone of radius 5 and height 12 has an inscribed sphere of radius 10/3. Moved inwards by d, every face of it makes the
    // same cone scaled about that sphere's centre by (10/3 - d) / (10/3): of volume 100 pi (1 + 0.3 d) cubed. Round joins gave
    // a compound with no solid in it, which went through as a shape of no volume; now it's made with mitres, and says so.
    [Theory]
    [InlineData(-0.1, 286.7247)]
    [InlineData(-0.5, 192.9331)]
    [InlineData(-1, 107.7566)]
    [InlineData(-2, 20.1062)]
    public void A_cone_offset_inwards_is_made_with_mitres_and_says_so(double distance, double volume)
    {
        var cone = global::Kerf.Construction.Primitives.Cone(5, 0, 12).Value.Shape;

        using var warnings = WarningLog.Open();
        var offset = cone.Offset3D(null, distance);

        Assert.Equal(volume, 100 * Math.PI * Math.Pow(1 + 0.3 * distance, 3), 0.001);
        Assert.Single(offset.Solids());
        Assert.Equal(volume, offset.AsShape().IntegrateVolume(Measured).Value, 0.001);
        Assert.Contains(warnings.Raised.Select(d => d.Message), m => m.StartsWith("Made with mitred joins", StringComparison.Ordinal));
    }

    // Operations.Offset, Bento's way in, carries the kernel's warning with its code
    [Fact]
    public void The_operation_carries_the_warning()
    {
        var offset = Operations.Offset((Shape)global::Kerf.Construction.Primitives.Cone(5, 0, 12).Value.Shape, -1);

        Assert.True(offset.IsSuccess, offset.ToString());
        Assert.Equal(107.7566, offset.Value.Shape.IntegrateVolume(Measured).Value, 0.001);
        var warning = Assert.Single(offset.Diagnostics, d => d.Severity != Severity.Info);
        Assert.Equal(OffsetDiagnostics.JoinChanged, warning.Code);
    }

    // Hollowed through its base, inwards by t, the cone's cavity is a cone with its apex lowered by 13 t / 5: round joins threw;
    // with mitres it is 100 pi - pi (5/12)^2 h^3 / 3, h = 12 - 13 t / 5
    [Theory]
    [InlineData(-0.5, 91.4402)]
    [InlineData(-1, 163.1548)]
    public void A_cone_hollowed_inwards_is_made_with_mitres(double thickness, double volume)
    {
        var cone = global::Kerf.Construction.Primitives.Cone(5, 0, 12).Value.Shape;
        double h = 12 + 13 * thickness / 5;
        Assert.Equal(volume, 100 * Math.PI - Math.PI * 25.0 / 144 * h * h * h / 3, 0.001);

        // The kernel shape's shorthands have nowhere to carry the warning that mitres were used: asked alone they throw it,
        // in a step it is the step's (decision 3032)
        Assert.Contains("mitred joins", Assert.Throws<ModelingException>(() => cone.Hollow(cone.Faces().Where(GeometryKind.Plane), thickness)).Message);
        using var step = WarningLog.Open();
        foreach (var made in new[] { cone.Hollow(cone.Faces().Where(GeometryKind.Plane), thickness),
                                     cone.Offset3D(cone.Faces().Where(GeometryKind.Plane), thickness) })
            Assert.Equal(volume, made.AsShape().IntegrateVolume(Measured).Value, 0.001);
        Assert.All(step.Raised.Where(w => w.Severity != Severity.Info), w => Assert.Contains("mitred joins", w.Message));
    }

    // The inverted cone (its reference radius at its apex) inwards with either join: before, a shape of no volume, or one of
    // -2e100, called a success, then a failure holding the shape; now made as the upright cone is (decision 2897). With no
    // opening it is the cone eroded (apex 13 |d| / 5 up, top |d| down: a convex solid's inner offset is the same with either
    // join); hollowed through its top, the cone less the cone 13 |d| / 5 higher
    [Theory]
    [InlineData(-1, JoinKind.Arc)]
    [InlineData(-1, JoinKind.Intersection)]
    [InlineData(-0.1, JoinKind.Arc)]
    public void An_inverted_cone_offset_inwards_is_exact(double distance, JoinKind kind)
    {
        var cone = global::Kerf.Construction.Primitives.Cone(0, 5, 12).Value.Shape;
        var top = cone.Faces().Where(GeometryKind.Plane);
        static double Cone(double h) => Math.PI * 25.0 / 144 * h * h * h / 3;
        // With round joins asked, mitres may be used where the round ones fail, warned of: the step carries it
        using var step = WarningLog.Open();

        Assert.Equal(Cone(12 + 3.6 * distance), cone.Offset3D(null, distance, kind: kind).AsShape().IntegrateVolume(Measured).Value, 1e-6);
        Assert.Equal(Cone(12) - Cone(12 + 2.6 * distance), cone.Hollow(top, distance, kind: kind).AsShape().IntegrateVolume(Measured).Value, 1e-6);
    }

    // Hollowed outwards with mitres, the inverted cone's thick solid wasn't valid, and ShapeFix made it the cone itself, 314.159,
    // with no wall; the repair was then checked and failed. It is now made right (decision 2897): the cone grown with its apex
    // 13 t / 5 lower, to its top, less the cone
    [Theory]
    [InlineData(0.5)]
    [InlineData(1)]
    public void The_inverted_cone_hollowed_outwards_with_mitres_is_its_wall(double thickness)
    {
        var cone = global::Kerf.Construction.Primitives.Cone(0, 5, 12).Value.Shape;
        var top = cone.Faces().Where(GeometryKind.Plane);
        static double Cone(double h) => Math.PI * 25.0 / 144 * h * h * h / 3;
        double wall = Cone(12 + 2.6 * thickness) - Cone(12);

        Assert.Equal(wall, cone.Hollow(top, thickness, kind: JoinKind.Intersection).AsShape().IntegrateVolume(Measured).Value, 1e-6);
        Assert.Equal(wall, cone.Offset3D(top, thickness, kind: JoinKind.Intersection).AsShape().IntegrateVolume(Measured).Value, 1e-6);
    }

    // Outwards, round joins are right as they are, by Steiner's formula, for both cones and both ways of asking: no warning
    [Theory]
    [InlineData(0.5, 473.198)]
    [InlineData(1, 669.666)]
    [InlineData(2, 1187.454)]
    public void A_cone_offset_outwards_keeps_its_round_joins(double distance, double volume)
    {
        foreach (var cone in new[] { global::Kerf.Construction.Primitives.Cone(5, 0, 12).Value.Shape, global::Kerf.Construction.Primitives.Cone(0, 5, 12).Value.Shape })
        {
            using var warnings = WarningLog.Open();
            var offset = cone.Offset3D(null, distance);

            Assert.Equal(volume, offset.AsShape().IntegrateVolume(Measured).Value, 0.01);
            Assert.Equal(volume - 100 * Math.PI, cone.Hollow([], distance).AsShape().IntegrateVolume(Measured).Value, 0.01);
            Assert.Empty(warnings.Raised.Where(d => d.Severity != Severity.Info).Select(d => d.Message));
        }
    }
}
