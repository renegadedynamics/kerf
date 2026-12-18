// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Features.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The draft's, the extrusion's and the face split's results checked by volume (decision 3139), and the
/// extrusion that reaches past the shape (decision 3138): lane volchk. The right results built, the false-refusal traps
/// passed (a tangent chain drafted whole from one face asked, a seam on an edge, a hole widening), and a wrong result refused.
/// </summary>
public class FeatureVolumeCheckTests
{
    private const double Deg = Math.PI / 180;

    private static readonly Plane3D Floor = new(Point3D.Origin, Direction3D.UnitZ);

    private static Shape Cut(Shape a, Shape b) => BooleanOperations.Cut([a], [b]).Value.Shape;

    private static Shape Box() => Primitives.Box(10, 10, 10).Value.Shape;

    private static SurfaceKind Kind(Face face) => face.TryGetSurface(out Surface? s) ? s!.Kind : SurfaceKind.OtherSurface;

    private static Face[] Faces(Shape shape, Func<Face, BoundingBox, bool> pick) => [.. shape.AllFaces().Where(f => pick(f, f.Bounds().Value))];

    private static Face Disc(double x, double y, double z, double r, bool up) =>
        ShapeFactory.FromWire(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(x, y, z),
            up ? Direction3D.UnitZ : new Direction3D(0, 0, -1)), r)).Value]).Value).Value;

    private static Face Top(Shape shape, double z) =>
        shape.AllFaces().First(f => Kind(f) == SurfaceKind.Plane && Math.Abs(f.Bounds().Value.Minimum.Z - z) < 1e-6 && f.Bounds().Value.Size.Z < 1e-6);

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    // The box less a rod of radius 2 through it upright at (5, 5)
    private static readonly double Holed = 1000 - Math.PI * 4 * 10;

    // ---------------- the extrusion's reach (decision 3138) ----------------

    [Theory]
    [InlineData(14.0, false)]
    [InlineData(25.0, false)]
    [InlineData(-4.0, true)]
    public void A_pocket_through_all_or_to_the_end_from_a_profile_off_the_shape_goes_through(double z, bool up)
    {
        // OCCT's height is the shape's largest box extent, the profile not in it: from 14 it cut 6 deep (924.60), from 25 and
        // -4 nothing (1000), each valid
        Shape box = Box();
        foreach (ExtrudeExtent until in (ReadOnlySpan<ExtrudeExtent>)[ExtrudeExtent.ThroughAll, ExtrudeExtent.End])
        {
            var made = box.ExtrudeUntil(Disc(5, 5, z, 2, up), new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = until, AddMaterial = false });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(Holed, Volume(made.Value.Shape), 1e-6 * 1000);
        }
    }

    [Theory]
    [InlineData(14.0)]
    [InlineData(25.0)]
    public void A_pocket_up_to_a_face_from_a_profile_off_the_shape_reaches_the_face(double z)
    {
        // From 14 it stopped at 4 (924.60), from 25 it cut nothing (1000)
        Shape box = Box();
        Face bottom = box.AllFaces().First(f => f.Bounds().Value.Maximum.Z < 1e-6);
        var made = box.ExtrudeUntil(Disc(5, 5, z, 2, false), new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.Face, Face = bottom, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Holed, Volume(made.Value.Shape), 1e-6 * 1000);
    }

    [Theory]
    [InlineData(5.0, 0.0, 12.0)]
    [InlineData(5.0, 0.0, 30.0)]
    [InlineData(5.0, -2.0, 12.0)]
    [InlineData(0.0, 0.0, 12.0)]
    public void Through_all_from_above_the_hollow_sphere_goes_through_both_its_walls(double x, double y, double z)
    {
        // The hollow sphere with a window (radii 10 and 7, its outer seam along the window's side y = 0): from z = 12 the prism
        // stopped at -8, short of the outer sphere's bottom at -8.66 (2461.24 for 2456.98), and from 30 it cut nothing
        Shape body = Cut(Cut(Primitives.Sphere(10).Value.Shape, Primitives.Sphere(7).Value.Shape), Primitives.Box(new Point3D(0, -25, -3), new Point3D(25, 0, 3)).Value.Shape);
        var made = body.ExtrudeUntil(Disc(x, y, z, 1.5, false), new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double expected = Volume(Cut(body, Primitives.Cylinder(1.5, 100, new Frame3D(new Point3D(x, y, -50), Direction3D.UnitZ)).Value.Shape));
        Assert.Equal(expected, Volume(made.Value.Shape), 1e-6 * expected);
    }

    [Theory]
    [InlineData(2.0)]
    [InlineData(5.0)]
    [InlineData(10.0)]
    public void A_tapered_pocket_through_all_leaves_no_skin(double taper)
    {
        // OCCT ran the side the shape's height along its slant, so the hole stopped 10 (1 - cos taper) short of the far side
        // (0.038 at 5 degrees), a skin across it. Now a cone widening from 2 at the top to 2 + 10 tan(taper) at the bottom
        Shape box = Box();
        var made = box.ExtrudeUntil(Disc(5, 5, 10, 2, true), Top(box, 10), Angle.FromDegrees(taper), new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double r1 = 2 + 10 * Math.Tan(taper * Deg);
        Assert.Equal(1000 - Math.PI * 10 / 3 * (4 + 2 * r1 + r1 * r1), Volume(made.Value.Shape), 1e-6 * 1000);
        Assert.DoesNotContain(made.Value.Shape.AllFaces(), f => Kind(f) == SurfaceKind.Plane && f.Bounds().Value.Size.Z < 1e-6 && f.Bounds().Value.Minimum.Z is > 1e-6 and < 9.99);
    }

    [Fact]
    public void The_reach_follows_the_profile_plane_however_its_face_is_turned_or_mirrored()
    {
        // The prism's side runs along the plane's main direction, whatever the face's orientation, and a mirrored plane's frame
        // is left-handed: reversed and mirrored profiles above and below the box each go through
        Shape box = Box();
        Face Mirrored(Face f) => (Face)f.Transformed(Transform3D.Mirror(new Frame3D(new Point3D(5, 5, 0), Direction3D.UnitX)), copyGeometry: true).Value.Shape;
        foreach (Face profile in (Face[])[(Face)Disc(5, 5, 14, 2, false).Reversed(), (Face)Disc(5, 5, -4, 2, true).Reversed(),
                                          Mirrored(Disc(5, 5, 14, 2, false)), Mirrored(Disc(5, 5, -4, 2, true)), Mirrored(Disc(5, 5, 14, 2, true))])
        {
            var made = box.ExtrudeUntil(profile, new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(Holed, Volume(made.Value.Shape), 1e-6 * 1000);
        }
    }

    [Fact]
    public void A_tilted_profile_goes_through_all()
    {
        Shape box = Box();
        var n = new Direction3D(1, 1, 1);
        Face tilted = ShapeFactory.FromWire(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(5, 5, 5), n), 1)).Value]).Value).Value;
        var made = box.ExtrudeUntil(tilted, new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double far = 30 / Math.Sqrt(3);
        double expected = Volume(Cut(box, Primitives.Cylinder(1, 60, new Frame3D(new Point3D(5 - far, 5 - far, 5 - far), n)).Value.Shape));
        Assert.Equal(expected, Volume(made.Value.Shape), 1e-6 * 1000);
    }

    [Fact]
    public void The_reach_is_off_by_default_as_OCCT_for_the_corpus()
    {
        // The DRAW commands the corpus replays build the engine's draft prism as OCCT does: from 14 above the box, 6 deep
        Shape box = Box();
        var prism = new Kerf.Engine.Features.MakeDraftPrism(box, Disc(5, 5, 14, 2, false), new Face(), 0, 0, false);
        Assert.False(prism.ReachPastShape);
        prism.PerformThruAll();
        Assert.Equal(1000 - Math.PI * 4 * 6, Volume(prism.Shape()), 1e-6 * 1000);
    }

    // ---------------- the draft's check (decision 3139) ----------------

    // A plate of side a and height 10, its upright edges rounded at 2
    private static Shape Rounded(double a)
    {
        Shape box = Primitives.Box(a, a, 10).Value.Shape;
        return box.Fillet(box.AllEdges().Where(e => e.Bounds().Value.Size.Z > 9).ToArray(), 2).Value.Shape;
    }

    // Its section offset inwards by d (a rounded square of side a − 2d, corners 2 − d), integrated over the height for a draft
    // of every side by an angle of tangent t about its foot: the area is quadratic in the height, so Simpson's rule is exact
    private static double RoundedFrustum(double a, double t)
    {
        double Area(double d) => Math.Pow(a - 2 * d, 2) - (4 - Math.PI) * Math.Pow(2 - d, 2);
        return 10.0 / 6 * (Area(0) + 4 * Area(5 * t) + Area(10 * t));
    }

    [Theory]
    [InlineData(10.0, 3.0)]
    [InlineData(10.0, 10.0)]
    [InlineData(200.0, 3.0)]
    [InlineData(200.0, 10.0)]
    public void One_rounding_of_a_rounded_plate_drafts_its_whole_tangent_loop_and_passes_the_check(double side, double angle)
    {
        // One rounding asked; the draft carries it round the eight faces tangent to it, the four sides with it. A bound over the
        // face asked alone refuses the right result on the wide plate (the trap review 1 of lane loudfix found for a fillet on a
        // tangent chain): the draft's change runs the whole rim
        Shape rounded = Rounded(side);
        Face[] corner = [.. Faces(rounded, (f, _) => Kind(f) == SurfaceKind.Cylinder).Take(1)];
        var made = rounded.Draft(corner, Direction3D.UnitZ, Angle.FromDegrees(angle), Floor);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(RoundedFrustum(side, Math.Tan(angle * Deg)), Volume(made.Value.Shape), 1e-6 * side * side * 10);

        var draft = new DraftAngle(rounded);
        draft.Add(corner[0], Direction3D.UnitZ, angle * Deg, Floor);
        draft.Build();
        List<(Face Face, Surface Surface)> drafted = draft.DraftedSurfaces();
        Assert.Equal(8, drafted.Count);
        Assert.Null(FeatureVolumes.DraftProblem(rounded, draft.Shape(), drafted));
        if (side > 100)
        {
            Assert.NotNull(FeatureVolumes.DraftProblem(rounded, draft.Shape(), [.. drafted.Where(d => d.Face.IsSame(corner[0]))]));
        }
    }

    [Theory]
    [InlineData(3.0)]
    [InlineData(10.0)]
    [InlineData(30.0)]
    public void Drafts_of_planes_cylinders_and_holes_pass_the_check_at_their_closed_forms(double angle)
    {
        double t = Math.Tan(angle * Deg);
        Shape box = Box();
        var side = box.Draft(Faces(box, (f, b) => Math.Abs(b.Center.X) < 1e-6), Direction3D.UnitZ, Angle.FromDegrees(angle), Floor);
        Assert.True(side.IsSuccess, side.Error?.Message);
        Assert.Equal(1000 - 500 * t, Volume(side.Value.Shape), 1e-6 * 1000);

        // About a plane 50 below, outwards: the face moves 50 tan to 60 tan
        var far = box.Draft(Faces(box, (f, b) => Math.Abs(b.Center.X) < 1e-6), Direction3D.UnitZ, Angle.FromDegrees(-angle), new Plane3D(new Point3D(0, 0, -50), Direction3D.UnitZ));
        Assert.True(far.IsSuccess, far.Error?.Message);
        Assert.Equal(1000 + 5500 * t, Volume(far.Value.Shape), 1e-6 * 1000);

        Shape cylinder = Primitives.Cylinder(10, 20).Value.Shape;
        if (angle < 20)
        {
            var cone = cylinder.Draft(Faces(cylinder, (f, _) => Kind(f) == SurfaceKind.Cylinder), Direction3D.UnitZ, Angle.FromDegrees(angle), Floor);
            Assert.True(cone.IsSuccess, cone.Error?.Message);
            double r1 = 10 - 20 * t;
            Assert.Equal(Math.PI * 20 / 3 * (100 + 10 * r1 + r1 * r1), Volume(cone.Value.Shape), 1e-6 * 6283);
        }

        // A hole in a plate widening downwards, its seam on the plate's side away from everything
        Shape plate = Cut(Primitives.Box(new Point3D(-15, -15, 0), new Point3D(15, 15, 10)).Value.Shape, Primitives.Cylinder(4, 10).Value.Shape);
        var hole = plate.Draft(Faces(plate, (f, _) => Kind(f) == SurfaceKind.Cylinder), Direction3D.UnitZ, Angle.FromDegrees(angle), Floor);
        Assert.True(hole.IsSuccess, hole.Error?.Message);
        double r = 4 + 10 * t;
        Assert.Equal(9000 - Math.PI * 10 / 3 * (16 + 4 * r + r * r), Volume(hole.Value.Shape), 1e-6 * 9000);
    }

    [Fact]
    public void Drafts_at_seams_pass_the_check()
    {
        // A half cylinder whose seam lies on its flat side's edge, and a keyhole slot whose wall runs into its hole's seam
        // (bug26655's window): each as the same body with its seam turned clear of the cut
        static Frame3D Turned(double seam) => new(Point3D.Origin, Direction3D.UnitZ, new Direction3D(Math.Cos(seam), Math.Sin(seam), 0));
        static Shape Half(double seam) => Cut(Primitives.Cylinder(10, 20, Turned(seam)).Value.Shape, Primitives.Box(new Point3D(-20, 0, -1), new Point3D(20, 20, 21)).Value.Shape);
        static Shape Keyhole(double seam) => Cut(Cut(Primitives.Box(new Point3D(-15, -15, 0), new Point3D(15, 15, 10)).Value.Shape, Primitives.Cylinder(4, 10, Turned(seam)).Value.Shape),
                                                Primitives.Box(new Point3D(0, -2, -1), new Point3D(16, 0, 11)).Value.Shape);
        foreach (double angle in (ReadOnlySpan<double>)[3, 10])
        {
            Result<ShapeWithHistory<Shape>> Half2(double seam) { Shape s = Half(seam); return s.Draft(Faces(s, (_, b) => b.Size.Z > 19), Direction3D.UnitZ, Angle.FromDegrees(angle), Floor); }
            Result<ShapeWithHistory<Shape>> Inner(double seam) { Shape s = Keyhole(seam); return s.Draft(Faces(s, (_, b) => b.Size.Z > 9 && b.Size.X < 13 && b.Size.Y < 13), Direction3D.UnitZ, Angle.FromDegrees(angle), Floor); }
            foreach (Func<double, Result<ShapeWithHistory<Shape>>> draft in (Func<double, Result<ShapeWithHistory<Shape>>>[])[Half2, Inner])
            {
                var atSeam = draft(0);
                var clear = draft(3 * Math.PI / 4);
                Assert.True(atSeam.IsSuccess, atSeam.Error?.Message);
                Assert.True(clear.IsSuccess, clear.Error?.Message);
                Assert.Equal(Volume(clear.Value.Shape), Volume(atSeam.Value.Shape), 1e-6 * 10000);
            }
        }
    }

    [Fact]
    public void A_drafts_result_wrong_by_a_large_part_of_the_body_is_refused()
    {
        Shape box = Box();
        Face side = Faces(box, (f, b) => Math.Abs(b.Center.X) < 1e-6)[0];
        var draft = new DraftAngle(box);
        draft.Add(side, Direction3D.UnitZ, 3 * Deg, Floor);
        draft.Build();
        Shape right = draft.Shape();
        Assert.Null(FeatureVolumes.DraftProblem(box, right, draft.DraftedSurfaces()));

        // The right result with its far half gone: valid, and a draft of one side by 3 degrees can't do that
        Shape wrong = Cut(right, Primitives.Box(new Point3D(5, -1, -1), new Point3D(11, 11, 11)).Value.Shape);
        Diagnostic? problem = FeatureVolumes.DraftProblem(box, wrong, draft.DraftedSurfaces());
        Assert.NotNull(problem);
        Assert.Equal(DiagnosticCode.InvalidResult, problem!.Code);
        Assert.StartsWith("The draft's result is wrong: its volume is 473.796 where the shape's was 1000, a change of 526.2, and a draft of these faces at these angles can change it by at most ",
                          problem.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("smaller", problem.Message, StringComparison.Ordinal);
    }

    // ---------------- the extrusion's check (decision 3139) ----------------

    [Fact]
    public void An_extrusions_result_wrong_by_more_than_its_tool_covers_is_refused()
    {
        Shape box = Box();
        Face profile = Disc(5, 5, 10, 2, true);
        var boss = box.ExtrudeUntil(profile, Top(box, 10), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.Height, Height = 5 });
        Assert.True(boss.IsSuccess, boss.Error?.Message);
        Assert.Equal(1000 + Math.PI * 4 * 5, Volume(boss.Value.Shape), 1e-6 * 1000);
        Assert.Null(FeatureVolumes.ExtrusionProblem(box, boss.Value.Shape, profile, 0, 5));

        // A boss 5 high that took a slab of the box away, and one that left nothing: no disc of radius 2 does either
        Shape wrong = Cut(boss.Value.Shape, Primitives.Box(new Point3D(-1, -1, -1), new Point3D(11, 11, 3)).Value.Shape);
        Diagnostic? problem = FeatureVolumes.ExtrusionProblem(box, wrong, profile, 0, 5);
        Assert.NotNull(problem);
        Assert.Equal(DiagnosticCode.InvalidResult, problem!.Code);
        Assert.StartsWith("The feature's result is wrong: its volume is ", problem.Message, StringComparison.Ordinal);
        Assert.Contains("and this profile extruded can change it by at most ", problem.Message, StringComparison.Ordinal);
        Assert.NotNull(FeatureVolumes.ExtrusionProblem(box, new Compound(), profile, 0, 5));

        // A pocket through all that took the whole box is within what a profile covering it can take
        Face wide = Disc(5, 5, 10, 20, true);
        Assert.Null(FeatureVolumes.ExtrusionProblem(box, new Compound(), wide, 0, null));
    }

    [Theory]
    [InlineData(-6.0, -6.0, -13.0, ExtrudeExtent.ThroughAll, false)]
    [InlineData(-6.0, -6.0, 0.0, ExtrudeExtent.ThroughAll, false)]
    [InlineData(-6.0, 6.0, 0.0, ExtrudeExtent.ThroughAll, false)]
    [InlineData(6.0, 6.0, 0.0, ExtrudeExtent.ThroughAll, true)]
    public void A_pocket_whose_cut_took_nothing_from_the_hollow_sphere_is_made_right_a_little_further_on(double x, double y, double z, ExtrudeExtent until, bool up)
    {
        // The prism's cut of the hollow sphere, at some places and lengths, took nothing away, valid (2511.70 for 2396.45), and
        // Kerf's own Boolean of the same prism is refused there too; the Boolean's check refuses the cut, and the prism run a
        // little further past the shape is cut right (decision 3139). The last two were right with OCCT's height
        Shape body = Cut(Cut(Primitives.Sphere(10).Value.Shape, Primitives.Sphere(7).Value.Shape), Primitives.Box(new Point3D(0, -25, -3), new Point3D(25, 0, 3)).Value.Shape);
        var made = body.ExtrudeUntil(Disc(x, y, z, 2, up), new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = until, AddMaterial = false });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double expected = Volume(Cut(body, Primitives.Cylinder(2, 100, new Frame3D(new Point3D(x, y, -50), Direction3D.UnitZ)).Value.Shape));
        Assert.Equal(expected, Volume(made.Value.Shape), 1e-6 * expected);
    }

    [Fact]
    public void A_pocket_to_the_end_whose_cut_takes_nothing_at_every_length_fails_loudly()
    {
        // At (−6, −6) from 10 down to the end the cut took nothing at every length tried, and Kerf's own Boolean of the prism is
        // refused too: loud, carrying the wrong result (it was valid and silent with OCCT's height). Should either Boolean be
        // made right there, the result is the Boolean's
        Shape body = Cut(Cut(Primitives.Sphere(10).Value.Shape, Primitives.Sphere(7).Value.Shape), Primitives.Box(new Point3D(0, -25, -3), new Point3D(25, 0, 3)).Value.Shape);
        var made = body.ExtrudeUntil(Disc(-6, -6, 10, 2, false), new Face(), Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.End, AddMaterial = false });
        double expected = Volume(Cut(body, Primitives.Cylinder(2, 100, new Frame3D(new Point3D(-6, -6, -50), Direction3D.UnitZ)).Value.Shape));
        if (made.IsSuccess)
        {
            Assert.Equal(expected, Volume(made.Value.Shape), 1e-6 * expected);
            return;
        }
        Assert.Equal(DiagnosticCode.InvalidResult, made.Error!.Code);
        Assert.StartsWith("The feature's result isn't the shape less the prism, as it should be: The cut's result is wrong: ", made.Error.Message, StringComparison.Ordinal);
        Assert.True(made.TryGetInvalid(out ShapeWithHistory<Shape>? wrong));
        Assert.Equal(Volume(body), Volume(wrong!.Shape), 1e-6 * expected);
    }

    [Theory]
    [InlineData(10.4, 0.5, true, -4.0, ExtrudeExtent.ThroughAll, 886.4300)]
    [InlineData(10.4, 2.0, false, 12.0, ExtrudeExtent.ThroughAll, 853.2007)]
    [InlineData(10.4, 2.0, false, 12.0, ExtrudeExtent.End, 853.2007)]
    [InlineData(10.4, 2.0, false, 12.0, ExtrudeExtent.Height, 858.7252)]
    [InlineData(-6.0, 0.5, true, 4.0, ExtrudeExtent.ThroughAll, 887.9003)]
    [InlineData(-6.0, 0.5, true, 4.0, ExtrudeExtent.End, 887.9003)]
    [InlineData(-6.0, 0.5, true, 4.0, ExtrudeExtent.Height, 888.0604)]
    public void A_tapered_pocket_whose_cut_took_nothing_from_a_torus_is_made_right(double at, double r, bool up, double taper, ExtrudeExtent until, double right)
    {
        // A torus (10, 3) cut in half; a disc at its top tangent plane (at 10.4 out, z = 3) or below its inner side (at (7.8,
        // −6.5, −6)), tapered: the prism's cut took nothing (888.26), with OCCT's height as with the reach, valid. The Boolean's
        // check refuses it, and Kerf's own Boolean of the same prism is the figure given (lane volchk's p5 and p6), saying its
        // history lacks the profile's generated faces (review 1, F5). At the top tapered −4° and below the inner side the engine's
        // own cut is right now (decision 3017: the line round the slender cone keeps its first point's parameter);
        // below the inner side through all and to the end were refused, as the prism was read half written (decision 3018), and are right
        Shape torus = Cut(Primitives.Torus(10, 3).Value.Shape, Primitives.Box(new Point3D(-20, 0, -5), new Point3D(20, 20, 5)).Value.Shape);
        Face disc = at > 0 ? Disc(0, -10.400000079999998, 3.0000001, r, up) : Disc(7.80000006, -6.500000049999999, -6.000000099999999, r, up);
        var made = torus.ExtrudeUntil(disc, new Face(), Angle.FromDegrees(taper), new ExtrudeUntilOptions { Until = until, AddMaterial = false, Height = 4 });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(right, Volume(made.Value.Shape), 1e-6 * 888);
        if (at > 0 && taper > 0)
        {
            Assert.Contains(made.Diagnostics, d => d.Code == FeatureDiagnostics.HistoryIncomplete && !d.IsError);
        }
    }

    [Theory]
    [InlineData(3.2)]
    [InlineData(3.5)]
    [InlineData(4.0)]
    [InlineData(4.5)]
    [InlineData(5.0)]
    [InlineData(6.0)]
    public void The_tapered_boss_on_the_halved_torus_overlaps_it_at_every_height(double height)
    {
        // The silent family (decision 3139's follow-up, review 1's F2): a disc of 0.5 at (7.8, −6.5, −6) under the halved
        // torus, extruded up 4 degrees to any height past the torus's underside, came back as the torus and the whole prism
        // (889.82 to 890.13), valid, every Boolean with the prism agreeing. The line round the cone, its first point's
        // parameter taken from its second (OCCT's ToSmooth), was approximated 0.035 off, and the fuse took the two as apart
        // (decision 3017). Right is the Boolean with a cone primitive of the same shape, 889.7722 at every
        // height (the frustum's common part with the torus integrated apart: 889.7721 to 889.7726), made by the engine itself
        Shape torus = Cut(Primitives.Torus(10, 3).Value.Shape, Primitives.Box(new Point3D(-20, 0, -5), new Point3D(20, 20, 5)).Value.Shape);
        var center = new Point3D(7.80000006, -6.500000049999999, -6.000000099999999);
        var made = torus.ExtrudeUntil(Disc(center.X, center.Y, center.Z, 0.5, true), new Face(), Angle.FromDegrees(4),
                                      new ExtrudeUntilOptions { Until = ExtrudeExtent.Height, Height = height });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == FeatureDiagnostics.HistoryIncomplete);
        Shape cone = Primitives.Cone(0.5, 0.5 - (height * Math.Tan(4 * Deg)), height, new Frame3D(center, Direction3D.UnitZ)).Value.Shape;
        double right = Volume(BooleanOperations.Fuse([torus], [cone]).Value.Shape);
        Assert.Equal(889.7722, right, 1e-4);
        Assert.Equal(right, Volume(made.Value.Shape), 1e-6 * 888);
    }

    [Fact]
    public void The_prism_handed_out_is_the_closed_solid_the_feature_used()
    {
        // The feature's Boolean writes into the prism in its working overlay; read as it stood after, its shell was open (not
        // closed, unorientable), so Kerf's own Boolean with it took the torus and the prism as apart (888.26, the torus alone,
        // passing its check) and their common part came back empty, and the feature's fallback and check, which run those, refused
        // the right cuts through all and to the end at (7.8, −6.5, −6) (decision 3018). Assembled out of the overlay,
        // it is the solid valid, its common part with the torus the cone primitive's
        Shape torus = Cut(Primitives.Torus(10, 3).Value.Shape, Primitives.Box(new Point3D(-20, 0, -5), new Point3D(20, 20, 5)).Value.Shape);
        var center = new Point3D(7.80000006, -6.500000049999999, -6.000000099999999);
        var prism = new Kerf.Engine.Features.MakeDraftPrism(torus, Disc(center.X, center.Y, center.Z, 0.5, true), new Face(), 4 * Deg, 1, false)
        {
            ReachPastShape = true,
        };
        prism.Perform(4);
        Shape tool = prism.Prism;
        Assert.True(tool.Validate().IsValid);
        Shape cone = Primitives.Cone(0.5, 0.5 - (4 * Math.Tan(4 * Deg)), 4, new Frame3D(center, Direction3D.UnitZ)).Value.Shape;
        Assert.Equal(Volume(cone), Volume(tool), 1e-9);
        double common = Volume(BooleanOperations.Intersect([torus], [tool]).Value.Shape);
        Assert.Equal(Volume(BooleanOperations.Intersect([torus], [cone]).Value.Shape), common, 1e-6);
        Assert.Equal(889.7722, Volume(BooleanOperations.Fuse([torus], [tool]).Value.Shape), 1e-4);
        // A disjoint sum still doesn't agree with it (review 1, F3)
        Assert.False(FeatureVolumes.AgreesWithCommon(torus, tool, Builder.MakeCompound(torus, tool), BooleanKind.Fuse));
    }

    [Fact]
    public void A_taper_at_a_right_angle_is_refused_as_an_argument()
    {
        // Within 0.06 degrees of a right angle there is no prism to run past the shape (review 1, F8); 89.9 degrees goes through
        Shape box = Box();
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => box.ExtrudeUntil(Disc(5, 5, 14, 2, false), new Face(), Angle.FromDegrees(89.95),
                                                                                  new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false }));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => box.ExtrudeUntil(Disc(5, 5, 14, 2, false), new Face(), Angle.FromDegrees(-90),
                                                                                  new ExtrudeUntilOptions { Until = ExtrudeExtent.ThroughAll, AddMaterial = false }));
    }

    [Fact]
    public void A_tapered_boss_whose_fuse_dropped_the_prism_is_not_taken_from_Kerfs_Boolean()
    {
        // A boss 4 down from the halved torus's top, tapered 12 degrees: the engine's fuse is refused (920.19, its edges'
        // tolerance half its size), and Kerf's own fuse of the same prism came back the torus alone (888.26), passing its own
        // check, where the Boolean with a cone primitive adds 2.39 (890.65). Held to the common part, it isn't taken: loud
        Shape torus = Cut(Primitives.Torus(10, 3).Value.Shape, Primitives.Box(new Point3D(-20, 0, -5), new Point3D(20, 20, 5)).Value.Shape);
        var made = torus.ExtrudeUntil(Disc(0, -10.400000079999998, 3.0000001, 2, false), new Face(), Angle.FromDegrees(12),
                                      new ExtrudeUntilOptions { Until = ExtrudeExtent.Height, Height = 4 });
        if (made.IsSuccess)
        {
            Assert.Equal(890.6502, Volume(made.Value.Shape), 1e-6 * 888);
            return;
        }
        Assert.Equal(DiagnosticCode.InvalidResult, made.Error!.Code);
    }

    // ---------------- the split's check (decision 3139) ----------------

    [Fact]
    public void Splitting_faces_keeps_the_volume_and_a_split_that_doesnt_is_refused()
    {
        Shape tube = Cut(Primitives.Cylinder(20, 30).Value.Shape, Primitives.Cylinder(10, 30).Value.Shape);
        Face outer = Faces(tube, (f, b) => Kind(f) == SurfaceKind.Cylinder && b.Size.X > 30)[0];
        Edge ring = ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, 25), Direction3D.UnitZ), 20)).Value;
        var split = tube.SplitFaces([(outer, (Shape)ring)]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Equal(Volume(tube), Volume(split.Value.Shape), 1e-9 * Volume(tube));
        Assert.Null(FeatureVolumes.SplitProblem(tube, split.Value.Shape, "The split shape"));

        // Measured on the faces that changed alone (each the cone to it from one point): the box's top split by a line changes
        // the top and the two sides the line ends on, and the sphere's outer face split by a ring; each passes
        Shape box0 = Box();
        var line = box0.SplitFaces([(Top(box0, 10), (Shape)ShapeFactory.Line(new(5, 0, 10), new(5, 10, 10)).Value)]);
        Assert.True(line.IsSuccess, line.Error?.Message);
        Assert.Equal(1000, Volume(line.Value.Shape), 1e-9 * 1000);
        Shape hollow = Cut(Cut(Primitives.Sphere(10).Value.Shape, Primitives.Sphere(7).Value.Shape), Primitives.Box(new Point3D(0, -25, -3), new Point3D(25, 0, 3)).Value.Shape);
        Face outerSphere = Faces(hollow, (f, b) => Kind(f) == SurfaceKind.Sphere && b.Size.X > 15)[0];
        var ring5 = hollow.SplitFaces([(outerSphere, (Shape)ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, 5), Direction3D.UnitZ), Math.Sqrt(75))).Value)]);
        Assert.True(ring5.IsSuccess, ring5.Error?.Message);
        // A loft's cap split by a chord, its B-spline side rebuilt only as its edge was split (left out, the same region), and its
        // side split along an iso curve (integrated to the margin's budget): both pass (review 1, F1)
        foreach (int sections in (ReadOnlySpan<int>)[4, 12])
        {
            var rings = new List<Shape>();
            for (int i = 0; i < sections; i++)
            {
                rings.Add(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(Math.Sin(i * 1.3) * 2, Math.Cos(i * 0.7), i * 20.0 / (sections - 1)),
                    Direction3D.UnitZ), i == 0 ? 10 : 7 + 3 * Math.Abs(Math.Sin(i * 0.9)))).Value]).Value);
            }
            // Unchecked through 12 rings (decision 93802): that loft overshoots below its first ring and back through its
            // cap, which the loft now refuses; the splits here are what is tested
            Shape loft = Sweeps.Loft(rings, new LoftOptions { CheckResult = sections < 12 }).Value.Shape;
            Face cap = loft.AllFaces().First(f => f.Bounds().Value.Size.Z < 1e-6 && f.Bounds().Value.Maximum.Z < 1e-6);
            var capSplit = loft.SplitFaces([(cap, (Shape)ShapeFactory.Line(new Point3D(-10, 0, 0), new Point3D(10, 0, 0)).Value)]);
            Assert.True(capSplit.IsSuccess, capSplit.Error?.Message);
            Face sideFace = loft.AllFaces().First(f => f.Bounds().Value.Size.Z > 1);
            sideFace.TryGetSurface(out Surface? surface);
            (Interval u, Interval v) = sideFace.UVBounds().Value;
            var sideSplit = loft.SplitFaces([(sideFace, (Shape)ShapeFactory.FromCurve(surface!.VIsoCurve(v.Middle), u).Value)]);
            Assert.True(sideSplit.IsSuccess, sideSplit.Error?.Message);
            Assert.Equal(Volume(loft), Volume(sideSplit.Value.Shape), 1e-6 * Volume(loft));
        }

        // The faces left out are those whose boundaries cancel, added less gone (review 2): a plane cut in two by a chord, and a
        // B-spline side cut along an iso curve, cancel with both pieces; with one piece, or one piece twice, they don't, and are
        // measured
        {
            var rings = new List<Shape>();
            for (int i = 0; i < 12; i++)
            {
                rings.Add(ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(Math.Sin(i * 1.3) * 2, Math.Cos(i * 0.7), i * 20.0 / 11),
                    Direction3D.UnitZ), i == 0 ? 10 : 7 + 3 * Math.Abs(Math.Sin(i * 0.9)))).Value]).Value);
            }
            // Unchecked (decision 93802), as above
            Shape loft = Sweeps.Loft(rings, new LoftOptions { CheckResult = false }).Value.Shape;
            Face cap = loft.AllFaces().First(f => f.Bounds().Value.Size.Z < 1e-6 && f.Bounds().Value.Maximum.Z < 1e-6);
            Shape halves = loft.SplitFaces([(cap, (Shape)ShapeFactory.Line(new Point3D(-10, 0, 0), new Point3D(10, 0, 0)).Value)]).Value.Shape;
            Shape[] pieces = [.. halves.AllFaces().Where(f => f.Bounds().Value.Size.Z < 1e-6 && f.Bounds().Value.Maximum.Z < 1e-6).Select(f => (Shape)f)];
            Assert.Equal(2, pieces.Length);
            // As the solid holds them, their orientation composed
            Shape Held(Shape s, Shape f) => s.AllSolids()[0].SubShapes<Face>().First(g => g.IsSame(f));
            Shape gone = Held(loft, cap);
            Shape[] held = [.. pieces.Select(p => Held(halves, p))];
            Assert.True(FeatureVolumes.Cancels([gone], [.. held], plane: true));
            Assert.False(FeatureVolumes.Cancels([gone], [held[0]], plane: true));
            Assert.False(FeatureVolumes.Cancels([gone], [held[0], held[0]], plane: true));
        }

        // And a copy whose volume nothing kept, its margin's scale integrated coarsely
        Shape copy = tube.Transformed(new Transform3D(), copyGeometry: true).Value.Shape;
        Face copyOuter = Faces(copy, (f, b) => Kind(f) == SurfaceKind.Cylinder && b.Size.X > 30)[0];
        var copySplit = copy.SplitFaces([(copyOuter, (Shape)ring)]);
        Assert.True(copySplit.IsSuccess, copySplit.Error?.Message);

        Shape box = Box();
        Diagnostic? problem = FeatureVolumes.SplitProblem(box, Primitives.Box(10, 10, 5).Value.Shape, "The split shape");
        Assert.NotNull(problem);
        Assert.Equal("The split shape is wrong: its volume is 500 where the shape's was 1000, a change of 500, and splitting its faces can't change it.", problem!.Message);

        // A face's area, for a shape with no solid
        Face square = ShapeFactory.FromWire(ShapeFactory.Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)], closed: true).Value).Value;
        Face half = ShapeFactory.FromWire(ShapeFactory.Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 5, 0), new(0, 5, 0)], closed: true).Value).Value;
        Assert.Null(FeatureVolumes.SplitProblem(square, square, "The split shape"));
        Assert.Equal("The split shape is wrong: its area is 50 where the shape's was 100, a change of 50, and splitting its faces can't change it.",
                     FeatureVolumes.SplitProblem(square, half, "The split shape")!.Message);
    }
}
