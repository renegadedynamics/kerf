// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// The hollow sphere with a window (FilletReseamTests' body; review 3 of lane splinebends; decisions 3085 and 3086,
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
        double whole = body.IntegrateVolume(Precise).Value;
        Result<ShapeWithHistory<Shape>> made = body.Fillet([Rim(body, -3, outer: true)], radius);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Equal(whole - Removed(radius), made.Value.Shape.IntegrateVolume(Precise).Value, 1e-4);

        // As ChFi3d makes it on the same solid with its seams clear of the window
        Shape clear = Hollow(3 * Math.PI / 4);
        Assert.Equal(clear.Fillet([Rim(clear, -3, outer: true)], radius).Value.Shape.IntegrateVolume(Precise).Value,
                     made.Value.Shape.IntegrateVolume(Precise).Value, 1e-6);
    }

    [Fact]
    public void At_1_6_ChFi3ds_own_result_is_wrong_and_the_check_by_volume_says_so()
    {
        // Review 3's case: what ChFi3d makes, valid, a fifth of the body
        Shape body = Hollow(0);
        Edge rim = Rim(body, -3, outer: true);
        Shape chfi3d = body.Fillet([rim], 1.6, new FilletOptions { CheckResult = false }).Value.Shape;
        Assert.True(chfi3d.Validate().IsValid);
        // 505.76155 since the plate's kernel is isotropic (decision 89005; 505.76138 before): the corner plates moved, the
        // result is as wrong as before, a fifth of the body
        Assert.Equal(505.76155, chfi3d.IntegrateVolume(Precise).Value, 1e-4);
        Diagnostic? wrong = FilletLimits.VolumeChangeProblem(body, chfi3d, FilletLimits.FilletReaches(body, [new EdgeFillet(rim, 1.6)], FilletOptions.Default),
                                                              "The fillet's result", "a fillet of these radii");
        Assert.NotNull(wrong);
        Assert.Equal(DiagnosticCode.InvalidResult, wrong!.Code);
        Assert.Contains("its volume is 505.762 where the shape's was 2511.7", wrong.Message, StringComparison.Ordinal);

        // And the right one, from the seam moved, passes it
        Shape right = body.Fillet([rim], 1.6).Value.Shape;
        Assert.Null(FilletLimits.VolumeChangeProblem(body, right, FilletLimits.FilletReaches(body, [new EdgeFillet(rim, 1.6)], FilletOptions.Default),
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
            Result<ShapeWithHistory<Shape>> made = body.Fillet([rim], radius);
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
            Result<ShapeWithHistory<Shape>> made = body.Fillet([Rim(body, z, outer)], radius);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.Shape.Validate().IsValid);
            Assert.Equal(clear.Fillet([Rim(clear, z, outer)], radius).Value.Shape.IntegrateVolume(Precise).Value,
                         made.Value.Shape.IntegrateVolume(Precise).Value, 1e-6);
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
        Assert.Equal(wrongVolume, chfi3d.IntegrateVolume(Precise).Value, 1e-4);
        Result<ShapeWithHistory<Shape>> made = body.Chamfer([rim], length);
        Assert.False(made.IsSuccess);
        Assert.Equal(DiagnosticCode.InvalidResult, made.Error!.Code);
        Assert.Contains("The chamfer's result is wrong: its volume is", made.Error.Message, StringComparison.Ordinal);
        Assert.Contains(made.Diagnostics, d => d.Message.Contains("ends on a seam", StringComparison.Ordinal));
    }

    // The seam-clear body's floor rim at 1.6, as ChFi3d makes it: the new faces (neither plane nor sphere), the faces the ball
    // rolls on (the floor and the outer sphere) and a test for those or their images in the result
    private static (Shape Middle, Shape Result, Face[] Blends, Face[] Supports, Func<Face, bool> Touched) ClearRimAt16()
    {
        Shape clear = Hollow(3 * Math.PI / 4);
        Edge rim = Rim(clear, -3, outer: true);
        Shape result = clear.Fillet([rim], 1.6).Value.Shape;
        static bool Floor(Face f) => new FaceSurfaceAdaptor(f) is var s && s.GetType() == SurfaceKind.Plane
                                     && Math.Abs(Math.Abs(s.Plane().Axis.Direction.Z) - 1) < 1e-9 && Math.Abs(s.Plane().Origin.Z + 3) < 1e-9;
        static bool Outer(Face f) => new FaceSurfaceAdaptor(f) is var s && s.GetType() == SurfaceKind.Sphere && Math.Abs(s.Sphere().Radius - 10) < 1e-9;
        Face[] blends = [.. result.AllFaces().Distinct().Where(f => new FaceSurfaceAdaptor(f).GetType() is not (SurfaceKind.Plane or SurfaceKind.Sphere))];
        Face[] supports = [.. clear.AllFaces().Distinct().Where(f => Floor(f) || Outer(f))];
        return (clear, result, blends, supports, f => Floor(f) || Outer(f) || blends.Any(b => b.IsSame(f)));
    }

    [Fact]
    public void The_seam_proof_accepts_the_fillet_held_to_its_supports_and_contacts()
    {
        var (middle, result, blends, supports, touched) = ClearRimAt16();
        Assert.NotEmpty(blends);
        Assert.Equal(2, supports.Length);
        Assert.True(FilletLimits.BallOnFacesForTests(middle, result, blends, 1.6, supports, touched));
        Assert.True(FilletLimits.ClearOfTheRest(result, [.. blends]));
    }

    [Fact]
    public void The_seam_proof_refuses_what_its_supports_and_contacts_dont_allow()
    {
        var (middle, result, blends, supports, touched) = ClearRimAt16();
        // Against every face of the body: refused, as before decision 3086 (the inner sphere, 1.4 from the ball's center, and
        // near the rim's ends perhaps the window's sides too)
        Assert.False(FilletLimits.BallOnFacesForTests(middle, result, blends, 1.6, [.. middle.AllFaces().Distinct()], touched));
        // Against the supports and the inner sphere alone: the inner sphere is what refuses it
        Face inner = middle.AllFaces().Distinct().Single(f => new FaceSurfaceAdaptor(f) is var a && a.GetType() == SurfaceKind.Sphere && Math.Abs(a.Sphere().Radius - 7) < 1e-9);
        Assert.False(FilletLimits.BallOnFacesForTests(middle, result, blends, 1.6, [.. supports, inner], touched));
        // Tangency asked across every edge: the fillet ends square on the window's sides, a kink
        Assert.False(FilletLimits.BallOnFacesForTests(middle, result, blends, 1.6, supports, static _ => true));
        // A face off the radius asked
        Assert.False(FilletLimits.BallOnFacesForTests(middle, result, blends, 1.7, supports, touched));
        // Contacts not found (a gap in the history): fewer than two edges checked, nothing proved
        Assert.False(FilletLimits.BallOnFacesForTests(middle, result, blends, 1.6, supports, static _ => false));
    }

    [Fact]
    public void The_closing_check_refuses_a_face_through_the_result()
    {
        // A face that crosses the shell and shares no vertex with it isn't clear of it
        var (_, result, blends, _, _) = ClearRimAt16();
        Face across = Primitives.Box(new Point3D(-20, -20, -5), new Point3D(20, 20, -4.9)).Value.Shape.AllFaces()
                                .First(f => f.AllVertices().All(v => Math.Abs(v.Point.Z + 5) < 1e-9));
        Assert.False(FilletLimits.ClearOfTheRest(result, [across]));
        Assert.False(FilletLimits.ClearOfTheRest(result, [.. blends, across]));
        Assert.True(FilletLimits.ClearOfTheRest(result, [.. blends]));
    }

    [Fact]
    public void A_support_whose_image_in_the_result_cant_be_found_refuses_the_proof()
    {
        // ChFi3d on the seam-clear body's rim: its supports' images are found; a face the history knows nothing of has none
        var (clear, _, _, supports, _) = ClearRimAt16();
        var fillet = new MakeFillet(clear);
        fillet.Add(1.6, Rim(clear, -3, outer: true));
        fillet.Build();
        Assert.True(fillet.IsDone);
        Shape result = fillet.Shape();
        Assert.True(FilletLimits.SupportImages(fillet, result, supports) is { Count: >= 2 });
        Face foreign = Primitives.Box(1, 1, 1).Value.Shape.AllFaces()[0];
        Assert.Null(FilletLimits.SupportImages(fillet, result, [.. supports, foreign]));
    }
}
