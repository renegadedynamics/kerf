// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// The hollow sphere with a window (FilletReseamTests' body; review 3 of lane splinebends; decisions 50001 and 50002,
/// placeholders): its floor's outer rim alone, rounded at 1.6 with the check on, came back valid with a volume of 505.76 for the
/// body's 2511.70. The rim ends on the sphere's seam (OCCT #26655), where ChFi3d's result there was wrong though valid, and nothing
/// held it to what a fillet can remove. Now the result is checked by volume, and the seam moved, as where ChFi3d fails, gives the
/// fillet, whose volume is checked here against Pappus's in closed form.
/// </summary>
public class FilletHollowSphereRimTests
{
    private static readonly MassOptions Precise = new() { Tolerance = 1e-12 };

    // Radii 10 and 7, the window where x > 0, y < 0 and -3 < z < 3; the spheres' seams at the angle given (0: on the window's side
    // y = 0, as FilletReseamTests' body)
    private static Shape Hollow(double seam)
    {
        var frame = new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(Math.Cos(seam), Math.Sin(seam), 0));
        return Primitives.Sphere(10, frame).Value.Shape.Cut(Primitives.Sphere(7, frame).Value.Shape).Value.Shape
                         .Cut(Primitives.Box(new Point3D(0, -25, -3), new Point3D(25, 0, 3)).Value.Shape).Value.Shape;
    }

    private static Point3D Middle(Edge e)
    {
        var curve = new EdgeCurveAdaptor(e);
        return curve.Value(0.5 * (curve.FirstParameter() + curve.LastParameter()));
    }

    // A rim of the window: on the floor (z = -3) or the roof (3), on the outer sphere or the inner
    private static Edge Rim(Shape body, double z, bool outer) =>
        body.AllEdges().Distinct().Single(e =>
        {
            Point3D p = Middle(e);
            double across = Math.Sqrt(p.X * p.X + p.Y * p.Y);
            return Math.Abs(p.Z - z) < 1e-6 && p.X > 1e-6 && p.Y < -1e-6 && (outer ? across > 9 : across < 7);
        });

    // What rounding the outer rim takes away, by Pappus: a quarter turn of the section between the floor, the sphere of radius 10
    // and the ball's arc, ∫∫ρ dA over it as ∮ρ²/2 dz (nothing along the floor), on the sphere from the rim to the ball's contact
    // and back along the ball's arc to its contact on the floor
    private static double Removed(double r)
    {
        double across = Math.Sqrt((10 - r) * (10 - r) - (3 + r) * (3 + r)), below = -3 - r;
        double rim = Math.Atan2(-3, Math.Sqrt(91)), contact = Math.Atan2(below, across);
        static double OnSphere(double a) => 500 * (Math.Sin(a) - Math.Pow(Math.Sin(a), 3) / 3);
        double OnBall(double b) => r / 2 * (across * across * Math.Sin(b) + across * r * (b + Math.Sin(b) * Math.Cos(b))
                                            + r * r * (Math.Sin(b) - Math.Pow(Math.Sin(b), 3) / 3));
        return Math.Abs(OnSphere(contact) - OnSphere(rim) + OnBall(Math.PI / 2) - OnBall(contact)) * Math.PI / 2;
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(1)]
    [InlineData(1.6)]
    [InlineData(1.9)]
    public void The_floors_outer_rim_alone_is_rounded_right(double radius)
    {
        Shape body = Hollow(0);
        double whole = body.IntegrateVolume(Precise);
        Result<Built<Shape>> made = body.Fillet([Rim(body, -3, outer: true)], radius);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(whole - Removed(radius), made.Value.Shape.IntegrateVolume(Precise), 1e-4);

        // As ChFi3d makes it on the same solid with its seams clear of the window
        Shape clear = Hollow(3 * Math.PI / 4);
        Assert.Equal(clear.Fillet([Rim(clear, -3, outer: true)], radius).Value.Shape.IntegrateVolume(Precise),
                     made.Value.Shape.IntegrateVolume(Precise), 1e-6);
    }

    [Fact]
    public void At_1_6_ChFi3ds_own_result_is_wrong_and_the_check_by_volume_says_so()
    {
        // Review 3's case: what ChFi3d makes, valid, a fifth of the body
        Shape body = Hollow(0);
        Edge rim = Rim(body, -3, outer: true);
        Shape chfi3d = body.Fillet([rim], 1.6, new FilletOptions { CheckResult = false }).Value.Shape;
        Assert.True(chfi3d.Validate().IsValid);
        Assert.Equal(505.76138, chfi3d.IntegrateVolume(Precise), 1e-4);
        Diagnostic? wrong = FilletLimits.VolumeChangeProblem(body, chfi3d, FilletLimits.FilletReaches(body, [new FilletSpec(rim, 1.6)]),
                                                              "The fillet's result", "a fillet of these radii");
        Assert.NotNull(wrong);
        Assert.Equal(DiagnosticCode.InvalidResult, wrong!.Code);
        Assert.Contains("its volume is 505.761 where the shape's was 2511.7", wrong.Message, StringComparison.Ordinal);

        // And the right one, from the seam moved, passes it
        Shape right = body.Fillet([rim], 1.6).Value.Shape;
        Assert.Null(FilletLimits.VolumeChangeProblem(body, right, FilletLimits.FilletReaches(body, [new FilletSpec(rim, 1.6)]),
                                                     "The fillet's result", "a fillet of these radii"));
    }

    [Fact]
    public void Past_where_the_floor_runs_out_it_fails_loudly()
    {
        // The ball's contact on the floor reaches the inner sphere at r = 51/26 (√((10 - r)² - (3 + r)²) = √40): ChFi3d builds the
        // seam-clear body at 1.96 and not at 1.97. The ball crosses the inner sphere from 1.5, but the fillet's face doesn't
        Shape body = Hollow(0);
        Edge rim = Rim(body, -3, outer: true);
        Assert.True(body.Fillet([rim], 1.96).IsSuccess);
        foreach (double radius in (ReadOnlySpan<double>)[1.97, 2, 2.5])
        {
            Result<Built<Shape>> made = body.Fillet([rim], radius);
            Assert.False(made.IsSuccess);
            Assert.Equal("fillet.no-starting-solution", made.Error!.Code.Value);
        }
    }

    [Theory]
    [InlineData(3, true)]
    [InlineData(-3, false)]
    [InlineData(3, false)]
    public void The_other_rims_alone_are_rounded_as_on_the_seam_clear_body(double z, bool outer)
    {
        Shape body = Hollow(0), clear = Hollow(3 * Math.PI / 4);
        foreach (double radius in (ReadOnlySpan<double>)[0.5, 1, 1.6])
        {
            Result<Built<Shape>> made = body.Fillet([Rim(body, z, outer)], radius);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.Shape.Validate().IsValid);
            Assert.Equal(clear.Fillet([Rim(clear, z, outer)], radius).Value.Shape.IntegrateVolume(Precise),
                         made.Value.Shape.IntegrateVolume(Precise), 1e-6);
        }
    }

    [Theory]
    [InlineData(0.5, 974.61652)]
    [InlineData(2.5, 537.36452)]
    public void A_chamfer_of_the_rim_that_ChFi3d_gets_wrong_is_refused(double length, double wrongVolume)
    {
        // ChFi3d's chamfers there are valid and wrong too; nothing moves the seam for a chamfer yet, so they're refused by volume
        Shape body = Hollow(0);
        Edge rim = Rim(body, -3, outer: true);
        Shape chfi3d = body.Chamfer([rim], length, new ChamferOptions { CheckResult = false }).Value.Shape;
        Assert.True(chfi3d.Validate().IsValid);
        Assert.Equal(wrongVolume, chfi3d.IntegrateVolume(Precise), 1e-4);
        Result<Built<Shape>> made = body.Chamfer([rim], length);
        Assert.False(made.IsSuccess);
        Assert.Equal(DiagnosticCode.InvalidResult, made.Error!.Code);
        Assert.Contains("The chamfer's result is wrong: its volume is", made.Error.Message, StringComparison.Ordinal);
        Assert.Contains(made.Diagnostics, d => d.Message.Contains("ends on a seam", StringComparison.Ordinal));
    }
}
