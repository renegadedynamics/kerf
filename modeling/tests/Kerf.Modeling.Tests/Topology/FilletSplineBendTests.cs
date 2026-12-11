using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Fillets on spline outlines past their tightest curvature (the kernel's decisions 3130 to 3133; review 1's finding 3 of lane
/// U4): a rounded rectangle whose corners are splines through five points of a circle of radius 5, as the review built it,
/// whose least radius of curvature is 1.7569 (near its ends, where the interpolation's tangents are short). OCCT built its top
/// loop valid and 0.80 to 13.4 mm³ low from 1.1 times that up, FilletLimit said 20 (the face's width) and MaxFillet hadn't
/// finished in 15 minutes, each try past the bend taking ChFi3d from seconds to minutes.
/// </summary>
public class FilletSplineBendTests
{
    // The review's least radius, by 20,000 samples of each corner (never below the true one), and the kernel's to nine places
    private const double Least = 1.756903081;

    private static Curve Corner(double cx, double cy, double a0, double rho = 5)
    {
        var points = Enumerable.Range(0, 5).Select(i => { double t = (a0 + 90.0 * i / 4) * Math.PI / 180; return new Point3D(cx + rho * Math.Cos(t), cy + rho * Math.Sin(t), 0); }).ToList();
        double t0 = a0 * Math.PI / 180, t1 = (a0 + 90) * Math.PI / 180;
        var spline = points.Select(p => new SplinePoint(p)).ToList();
        spline[0] = spline[0].With(new SplineTangent.Along(new Vector3D(-Math.Sin(t0), Math.Cos(t0), 0)));
        spline[^1] = spline[^1].With(new SplineTangent.Along(new Vector3D(-Math.Sin(t1), Math.Cos(t1), 0)));
        return new Spline(spline);
    }

    private static Sketch Outline(double rho = 5, double x = 20, double y = 15)
    {
        Curve[] curves =
        [
            new Line(new Point3D(-x + rho, -y, 0), new Point3D(x - rho, -y, 0)), Corner(x - rho, -y + rho, -90, rho),
            new Line(new Point3D(x, -y + rho, 0), new Point3D(x, y - rho, 0)), Corner(x - rho, y - rho, 0, rho),
            new Line(new Point3D(x - rho, y, 0), new Point3D(-x + rho, y, 0)), Corner(-x + rho, y - rho, 90, rho),
            new Line(new Point3D(-x, y - rho, 0), new Point3D(-x, -y + rho, 0)), Corner(-x + rho, -y + rho, 180, rho),
        ];
        return FillOutline(curves).Value;
    }

    private static readonly Part Plate = Extrude(Outline(), 20).Value;

    private static Edge[] TopAt(Part part, double z) =>
        [.. part.Edges().Where(e => Math.Abs(e.StartPoint().Z - z) < 1e-7 && Math.Abs(e.EndPoint().Z - z) < 1e-7)];

    // The top loop filleted r, by Pappus: the section r²(1 - π/4) swept round the convex outline, its centroid r(10 - 3π)/(12 - 3π)
    // in from it, along the perimeter less 2π times that
    private static double Pappus(Part part, double r)
    {
        double perimeter = TopAt(part, 20).Sum(e => e.Length);
        double section = r * r * (1 - Math.PI / 4), centroid = r * (10 - 3 * Math.PI) / (12 - 3 * Math.PI);
        return part.Volume - section * (perimeter - 2 * Math.PI * centroid);
    }

    [Fact]
    public void FilletRadiusBound_and_FindMaximumFilletRadius_give_the_least_radius_of_curvature()
    {
        Edge seed = TopAt(Plate, 20)[0];
        Assert.Equal(Least, Plate.Shape.FilletRadiusBound([seed]).Value!.Value.Value, 1e-12);
        // Its first try, at the limit, builds; before, every try past the bend reached ChFi3d
        Result<double> most = Plate.FindMaximumFilletRadius([seed], 1e-3);
        Assert.True(most.IsSuccess, most.Error?.Message);
        Assert.Equal(Least, most.Value, 1e-12);
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(0.99)]
    [InlineData(1.0)]
    public void Within_the_least_radius_the_top_loop_is_right(double share)
    {
        double r = share * Least;
        Result<Part> made = Fillet(Plate, [TopAt(Plate, 20)[0]], r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Pappus(Plate, r), made.Value.Volume, 1e-5);
    }

    [Theory]
    [InlineData(1.001)]
    [InlineData(1.1)]
    [InlineData(2.8)]
    public void Past_it_the_fillet_is_refused_with_the_most_that_fits(double share)
    {
        Result<Part> made = Fillet(Plate, [TopAt(Plate, 20)[0]], share * Least);
        Assert.True(made.IsFailure);
        Assert.Contains("the most that fits is 1.756903081", made.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void After_a_STEP_round_trip_the_limit_is_the_same()
    {
        string path = Path.Combine(Path.GetTempPath(), $"kerf-spline-bend-{Guid.NewGuid():N}.step");
        try
        {
            Assert.True(Exporters3D.ExportStep(Plate, path).IsSuccess);
            var back = new Part(Importers.ImportStep(path).Value.Shape);
            Edge seed = TopAt(back, 20)[0];
            Assert.Equal(Least, back.Shape.FilletRadiusBound([seed]).Value!.Value.Value, 1e-9);
            Assert.True(Fillet(back, [seed], 1.1 * Least).IsFailure);
            Assert.True(Fillet(back, [seed], 0.99 * Least).IsSuccess);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void A_tapered_spline_plate_is_judged_by_its_ruled_sides()
    {
        // The sides are ruled B-splines at 5°: the top's corners have a least radius of 0.882, the corner's rate tan(42.5°), so
        // the ball's contact closes at 0.882/0.9163 = 0.9625 (decision 3132, where the ball touches the side)
        Part tapered = Extrude(Outline(), 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value;
        Edge seed = TopAt(tapered, 10)[0];
        double limit = tapered.Shape.FilletRadiusBound([seed]).Value!.Value.Value;
        Assert.InRange(limit, 0.9625, 0.96254);
        Assert.True(Fillet(tapered, [seed], 0.9 * limit).IsSuccess);
        Assert.True(Fillet(tapered, [seed], 1.01 * limit).IsFailure);
    }

    [Fact]
    public void Every_edge_of_the_plate_takes_a_fillet_within_its_curvature()
    {
        // No false refusal of the ordinary case
        Result<Part> made = Fillet(Plate, Plate.Edges(), 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_loft_is_judged_where_the_ball_touches_its_side(bool ruled)
    {
        // The outline lofted to the same scaled 0.8, 10 above: the side curves more tightly where the ball touches it than at
        // the edge, so the limit, 1.4871, is well below ρ/k at the edge (2.06). Below it the probes found the fillet a true
        // rolling ball to 2.3e-6; ChFi3d at 1.01 times it made an invalid solid, at 1.1 one 0.031 off as a ball. A first form of
        // the judge said 1.723, and 1.55 built wrong with the check on
        Sketch top = Outline(4, 16, 12);
        Part loft = Loft(new IShape[] { Outline(), top.Moved(Placement.Translation(new Vector3D(0, 0, 10))) }, ruled).Value;
        Edge seed = TopAt(loft, 10)[0];
        double limit = loft.Shape.FilletRadiusBound([seed]).Value!.Value.Value;
        Assert.InRange(limit, 1.4870, 1.4872);
        Assert.True(Fillet(loft, [seed], 0.99 * limit).IsSuccess);
        Assert.True(Fillet(loft, [seed], 1.01 * limit).IsFailure);
        Assert.True(Fillet(loft, [seed], 1.55).IsFailure);
    }

    // Review 2's rolling-ball check: at points of the result's faces near the contour that lie on none of the original faces,
    // the ball's centre p - r·n must be at distance r from the plane and from the nearest face along the contour (a sample on any
    // original face is skipped: it isn't the fillet's)
    private static double BallError(Part original, Part made, double z, double r)
    {
        var all = original.Faces().ToList();
        var near = all.Where(o => o.Edges().Any(e => Math.Abs(e.StartPoint().Z - z) < 1e-6 && Math.Abs(e.EndPoint().Z - z) < 1e-6)).ToList();
        double worst = 0;
        foreach (var f in made.Faces())
        {
            if (Math.Abs(f.Center().Z - z) > 3 * r)
                continue;
            for (int i = 1; i < 8; i++)
                for (int j = 1; j < 8; j++)
                {
                    var p = f.PositionAt(i / 8.0, j / 8.0);
                    if (f.DistanceTo(p) > 1e-7 || all.Min(o => o.DistanceTo(p)) < 1e-6)
                        continue;
                    var c = p - f.NormalAt(i / 8.0, j / 8.0) * r;
                    worst = Math.Max(worst, Math.Max(Math.Abs(z - c.Z - r), Math.Abs(near.Min(o => o.DistanceTo(c)) - r)));
                }
        }
        return worst;
    }

    [Theory]
    [InlineData(5.0, 0.515, 0.5219)]
    [InlineData(8.5, 0.170, 0.1753)]
    public void A_loft_pinched_below_its_top_is_refused_past_what_Kerf_can_confirm(double pinchAt, double low, double high)
    {
        // Review 1 of this lane: the outline lofted through itself pinched 3 in, at mid-height or near the top. Its wall overhangs
        // the top (k 3.37 and 10.0 at the tightest point). Round 1's judge said 1.971 (1.781), and ChFi3d built valid solids 12%
        // off as rolling balls from about 1, with the check on. The limit now is the guard's (decision 3134), ρ/k at the edge less
        // the margin, 0.5219 (0.1753): what Kerf can confirm, not what fits. Review 2 built 0.5468 and 0.57 right with the check
        // off (about 10% more, at mid-height) and up to 0.3 near the top, beside a pinch at 9.5 (4 times): the refusals at 1.01
        // times and at 1.5 below are the guard's, and only 1.5 is known to be past what ChFi3d builds right
        Sketch Pinch() => pinchAt == 5.0 ? Outline(5, 17, 12).Moved(Placement.Translation(new Vector3D(0, 0, 5))) : Outline(5, 18, 13).Moved(Placement.Translation(new Vector3D(0, 0, 8.5)));
        IShape[] sections = pinchAt == 5.0
            ? [Outline(), Pinch(), Outline().Moved(Placement.Translation(new Vector3D(0, 0, 10)))]
            : [Outline(), Outline().Moved(Placement.Translation(new Vector3D(0, 0, 6))), Pinch(), Outline().Moved(Placement.Translation(new Vector3D(0, 0, 10)))];
        Part loft = Loft(sections).Value;
        Edge seed = TopAt(loft, 10)[0];
        double limit = loft.Shape.FilletRadiusBound([seed]).Value!.Value.Value;
        Assert.InRange(limit, low, high);
        foreach (double share in new[] { 0.5, 0.9 })
        {
            Result<Part> made = Fillet(loft, [seed], share * limit);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(BallError(loft, made.Value, 10, share * limit) < 1e-4);
        }
        Assert.True(Fillet(loft, [seed], 1.01 * limit).IsFailure);
        Assert.True(Fillet(loft, [seed], 1.5).IsFailure);
    }

    [Fact]
    public void A_half_bead_rim_takes_a_ball_of_half_its_tube()
    {
        // Review 1: a disc whose rim is a half bead (tube 2 about a circle of 8), its top through the tube's centre circle. The
        // section's corner is a quarter disc with its flat on top: no ball over 1 touches both. ρ/k said 10; the wall's meridian is
        // judged now (decision 3131)
        Curve profile = new Curve().Add([new Polyline(new Point3D(0, 0, 10), new Point3D(0, 0, 0), new Point3D(8, 0, 0), new Point3D(8, 0, 8)),
            new ThreePointArc(new Point3D(8, 0, 8), new Point3D(8 + Math.Sqrt(2), 0, 10 - Math.Sqrt(2)), new Point3D(10, 0, 10)),
            new Line(new Point3D(10, 0, 10), new Point3D(0, 0, 10))]).Value;
        Part disc = Revolve(FillOutline(profile).Value, Axis3D.ZAxis).Value;
        Edge rim = disc.Edges().First(e => Math.Abs(e.StartPoint().Z - 10) < 1e-7 && e.GeometryKind == GeometryKind.Circle);
        Assert.InRange(disc.Shape.FilletRadiusBound([rim]).Value!.Value.Value, 0.9999, 1.0);
        Result<Part> made = Fillet(disc, [rim], 0.9);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(BallError(disc, made.Value, 10, 0.9) < 1e-4);
        Assert.True(Fillet(disc, [rim], 1.01).IsFailure);
    }

    [Fact]
    public void The_limits_of_a_bezier_with_a_double_end_pole_fail_loudly_rather_than_throw()
    {
        // Review 1: FilletSizeLimit and MaxFillet threw from ChFi3d's contour; Fillet itself fails loudly there
        Edge curve = new Bezier([new Point3D(-10, 0, 0), new Point3D(-10, 0, 0), new Point3D(0, 12, 0), new Point3D(10, 0, 0)]).Edge;
        Part plate = Extrude(FillOutline(new IShape[] { curve, new Polyline([new Point3D(10, 0, 0), new Point3D(10, -20, 0), new Point3D(-10, -20, 0), new Point3D(-10, 0, 0)]) }).Value, 10).Value;
        Edge[] top = [.. TopAt(plate, 10).Where(e => e.GeometryKind != GeometryKind.Line)];
        Assert.Null(plate.Shape.FilletRadiusBound(top).Value);
        Assert.True(plate.FindMaximumFilletRadius(top, 1e-3).IsFailure);
    }

    [Fact]
    public void A_wall_split_across_a_smooth_seam_is_judged_as_one()
    {
        // Review 2 of this lane: a ruled draft lofted through a collinear section at 9.7, so its wall is one surface stored as two
        // faces. Past about 0.3 the ball touches the lower face: round 2 refused there (0.333), where the base built 1 and 1.5 right.
        // The contact search now carries on across the tangent seam (decision 3134), and the limit is the unsplit wall's
        Part one = Loft(new IShape[] { Outline(), Outline(5, 19, 14).Moved(Placement.Translation(new Vector3D(0, 0, 10))) }, ruled: true).Value;
        Part split = Loft(new IShape[] { Outline(), Outline(5, 19.03, 14.03).Moved(Placement.Translation(new Vector3D(0, 0, 9.7))), Outline(5, 19, 14).Moved(Placement.Translation(new Vector3D(0, 0, 10))) }, ruled: true).Value;
        Edge Tightest(Part part) => TopAt(part, 10).Where(e => e.GeometryKind == GeometryKind.BSpline).OrderBy(e => part.Shape.FilletRadiusBound([e]).Value?.Value ?? double.MaxValue).First();
        double whole = one.Shape.FilletRadiusBound([Tightest(one)]).Value!.Value.Value;
        Edge seed = Tightest(split);
        Assert.Equal(whole, split.Shape.FilletRadiusBound([seed]).Value!.Value.Value, 1e-6);
        foreach (double r in new[] { 1.0, 1.5 })
        {
            Result<Part> made = Fillet(split, [seed], r);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(BallError(split, made.Value, 10, r) < 1e-4);
        }
    }

    // A rim of revolution about z, its top at 10, from a profile in the xz plane closed along the axis
    private static Part Revolved(Curve side, double bottom, double top)
    {
        Curve profile = new Curve().Add([new Polyline(new Point3D(0, 0, 10), new Point3D(0, 0, 0), new Point3D(bottom, 0, 0)), side,
                                         new Line(new Point3D(top, 0, 10), new Point3D(0, 0, 10))]).Value;
        return Revolve(FillOutline(profile).Value, Axis3D.ZAxis).Value;
    }

    [Theory]
    [InlineData("spool", 8.367263, 6.0, 8.5, "closes to the center")]
    [InlineData("vase", 6.120603, 4.0, 6.3, "before that face ends at a sharp edge")]
    public void A_wall_of_revolution_that_curves_back_is_judged_by_its_contact(string name, double limit, double builds, double refused, string why)
    {
        // Review 2: beside a wall of revolution about the plane's normal the ball's contact is the same all round, so the contact
        // measured, closing to the axis, is exact (decision 3134), where round 2 also applied ρ/k at the edge and said 4.2857 and
        // 2.8676. The spool's meridian is an arc through (10, 0), (8, 5), (10, 10): its centre (15.25, 5), radius 7.25, and the ball
        // closes its contact at 205/24.5 = 8.367 by hand. The vase's ball, past its limit, would touch its side only below where
        // that meets the base at a sharp edge, and ChFi3d built a valid solid 0.2 off as a ball there
        Part part = name == "spool"
            ? Revolved(new ThreePointArc(new Point3D(10, 0, 0), new Point3D(8, 0, 5), new Point3D(10, 0, 10)), 10, 10)
            : Revolved(new Spline([new Point3D(6, 0, 0), new Point3D(8, 0, 4), new Point3D(6.5, 0, 7.5), new Point3D(7.5, 0, 10)]), 6, 7.5);
        Edge rim = part.Edges().First(e => Math.Abs(e.StartPoint().Z - 10) < 1e-7 && e.GeometryKind == GeometryKind.Circle);
        Assert.Equal(limit, part.Shape.FilletRadiusBound([rim]).Value!.Value.Value, 1e-4);
        Result<Part> made = Fillet(part, [rim], builds);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(BallError(part, made.Value, 10, builds) < 1e-4);
        Result<Part> past = Fillet(part, [rim], refused);
        Assert.True(past.IsFailure);
        Assert.Contains(why, past.Error!.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(3.0)]
    [InlineData(-3.0)]
    public void A_sphere_cut_off_its_centre_takes_a_ball_to_half_its_radius_and_height(double h)
    {
        // A ball inside a sphere of radius R, under a plane h above its centre, touches both only up to (R + h)/2, where its
        // contact on the plane closes to the axis. Round 1 took a sphere's limit as its radius and ρ/k (R + h), both past that
        // (ChFi3d failed loudly between); a sphere goes to the judge now, as a wall of revolution (decision 3134)
        Part cap = new Sphere(10) - new Box(40, 40, 40, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Moved(Placement.Translation(new Vector3D(0, 0, h)));
        Edge rim = cap.Edges().First(e => e.GeometryKind == GeometryKind.Circle);
        double truth = (10 + h) / 2;
        Assert.InRange(cap.Shape.FilletRadiusBound([rim]).Value!.Value.Value, truth * (1 - 2e-5), truth);
        Result<Part> made = Fillet(cap, [rim], 0.98 * truth);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(BallError(cap, made.Value, h, 0.98 * truth) < 1e-4);
        Assert.True(Fillet(cap, [rim], 1.02 * truth).IsFailure);
    }

    // A torus (major 10, minor 3) cut by the plane through (0, 0, zc) tilted about x, the part below kept, and the edges in that plane
    private static (Part Part, Edge[] Rim) TorusCut(double zc, double degrees)
    {
        Part torus = Revolve(Frame3D.XZ * new Circle(3).Moved(Placement.Translation(new Vector3D(10, 0, 0))), Axis3D.ZAxis).Value;
        double a = degrees * Math.PI / 180;
        var n = new Vector3D(0, Math.Sin(a), Math.Cos(a));
        Part part = new(Split(torus.Shape, Frame3D.At(new Point3D(0, 0, zc), new Vector3D(1, 0, 0), n), Keep.Bottom).Value.Shape);
        double Off(Point3D q) => Math.Abs(q.X * n.X + q.Y * n.Y + (q.Z - zc) * n.Z);
        return (part, [.. part.Edges().Where(e => Off(e.StartPoint()) < 1e-6 && Off(e.EndPoint()) < 1e-6 && Off(e.PositionAt(0.37)) < 1e-6)]);
    }

    // The worst a new face's point is off a ball of r touching the two nearest of the original's faces that are curved or hold the
    // rim (review 2's check)
    private static double BallOnRim(Part original, Part made, Edge[] rim, double r)
    {
        var all = original.Faces().ToList();
        var faces = all.Where(f => f.GeometryKind != GeometryKind.Plane || f.Edges().Any(e => rim.Any(x => x.IsSame(e)))).ToList();
        double worst = 0;
        foreach (var f in made.Faces())
            for (int i = 1; i < 8; i++)
                for (int j = 1; j < 8; j++)
                {
                    var p = f.PositionAt(i / 8.0, j / 8.0);
                    if (f.DistanceTo(p) > 1e-7 || all.Min(o => o.DistanceTo(p)) < 1e-6)
                        continue;
                    var c = p - f.NormalAt(i / 8.0, j / 8.0) * r;
                    var d = faces.Select(o => o.DistanceTo(c)).OrderBy(x => x).Take(2).ToArray();
                    worst = Math.Max(worst, Math.Max(Math.Abs(d[0] - r), Math.Abs(d[1] - r)));
                }
        return worst;
    }

    [Fact]
    public void A_torus_cut_square_above_its_centre_takes_a_ball_until_its_contact_closes()
    {
        // In the tube's section a ball under the plane z = 1.5 touches the tube from inside, its centre at (x, 1.5 - r) with
        // (x - 10)² + (1.5 - r)² = (3 - r)², up to r = 2.25, where its contact closes at the tube's foot. Its contact crosses the
        // torus's outer equator at r = 1.5, where a cut torus is two faces of one surface: review 3 found the walk stopped there,
        // 1.499985, "ends at a sharp edge" (decision 3134)
        var (part, rim) = TorusCut(1.5, 0);
        Edge[] outer = [.. rim.Where(e => e.PositionAt(0.3).X * e.PositionAt(0.3).X + e.PositionAt(0.3).Y * e.PositionAt(0.3).Y > 100)];
        Assert.Single(outer);
        Assert.InRange(part.Shape.FilletRadiusBound(outer).Value!.Value.Value, 2.25 * (1 - 2e-4), 2.25);
        foreach (double r in new[] { 1.6, 2.1 })
        {
            Result<Part> made = Fillet(part, outer, r);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(BallOnRim(part, made.Value, outer, r) < 1e-4);
        }
        Assert.True(Fillet(part, outer, 2.3).IsFailure);
    }

    [Theory]
    [InlineData(0.3)]
    [InlineData(1.0)]
    public void A_torus_cut_at_a_tilt_across_its_equator_takes_a_fillet(double r)
    {
        // Tilted 8°, the cut's rims are B-splines that end on the torus's seams, where the face beside an end is a sliver. Review 3
        // found the limit 0 there and these refused; the base built them right (decision 3134). Past what Kerf confirms, 1.546466,
        // ChFi3d fails loudly
        var (part, rim) = TorusCut(1.5, 8);
        Assert.InRange(part.Shape.FilletRadiusBound(rim).Value!.Value.Value, 1.5, 1.55);
        Result<Part> made = Fillet(part, rim, r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.True(BallOnRim(part, made.Value, rim, r) < 1e-4);
    }

    [Fact]
    public void A_torus_cut_at_a_tilt_under_its_tube_is_refused_loudly()
    {
        // Tilted 8° through z = -1.5, the plane passes under the tube's foot on one side. The limit is small but not nothing,
        // 0.0554, without an exception; ChFi3d builds 0.055 and 0.06 right and fails loudly from about 0.1 up (review 4)
        var (part, rim) = TorusCut(-1.5, 8);
        Assert.InRange(part.Shape.FilletRadiusBound(rim).Value!.Value.Value, 1e-3, 0.3);
        Assert.True(Fillet(part, rim, 0.3).IsFailure);
    }
}
