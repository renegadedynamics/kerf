// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// <c>BooleanOperations.SectionCurves</c> (decision 92501) keeps its curves on both faces: the review's repros of the
/// direct route's answers that left a face (an edge lying on the other face over a part of it, lines past a face's end),
/// a touch point beside a tangent circle, and the empty answer's warning. Each is judged by its closed form.
/// </summary>
public class SectionCurvesFaceBoundsTests
{
    private static CoordinateSystem Frame(Point3D origin, Vector3D z, Vector3D x) =>
        new(origin, new Direction3D(z.X, z.Y, z.Z), new Direction3D(x.X, x.Y, x.Z));

    private static Face Patch(Surface surface, double u0, double u1, double v0, double v1) =>
        Face.FromSurface(surface, (new Interval(u0, u1), new Interval(v0, v1))).Value;

    private static double Length(SectionCurve c)
    {
        double l = 0;
        Point3D prev = c.Curve.Evaluate(c.Range.Minimum);
        for (int k = 1; k <= 4000; k++)
        {
            Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 4000);
            l += p.DistanceTo(prev);
            prev = p;
        }
        return l;
    }

    private static string Route => SectionCurvesRoute.s_lastFallback ?? "direct";

    // Every sample of every curve inside the plane face's square [-h, h]² (in the plane's own x, y): a curve must not leave a face
    private static void AssertInsideSquare(SectionCurves found, Func<Point3D, (double X, double Y)> inPlane, double h, double tolerance)
    {
        foreach (SectionCurve c in found.Curves)
        {
            for (int k = 0; k <= 200; k++)
            {
                Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 200);
                (double x, double y) = inPlane(p);
                Assert.True(Math.Abs(x) <= h + tolerance && Math.Abs(y) <= h + tolerance, $"{p} is outside the plane face (route {Route})");
            }
        }
    }

    // A box's bottom face and a cylinder's side standing on it: the cylinder's bottom circle lies on the face, and the section
    // is its quarter inside the face, pi/2 long. The direct way gave two arcs, 2.18 long, running 0.3 out of the face.
    [Fact]
    public void A_cylinder_standing_on_a_box_face_meets_it_in_a_quarter_circle()
    {
        Shape cylinder = Solid.Cylinder(1, 4).Value.Shape.AsShape(), box = Solid.Box(3, 3, 3).Value.Shape.AsShape();
        Face side = cylinder.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is CylindricalSurface);
        Face bottom = box.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface p
                                                && Math.Abs(p.Plane.Axis.Direction.Z) > 0.99 && Math.Abs(p.Plane.Origin.Z) < 1e-12);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(side, bottom);

        Assert.True(made.IsSuccess, made.Error?.Message);
        AssertInsideSquare(made.Value, p => (p.X - 1.5, p.Y - 1.5), 1.5, 1e-6);
        Assert.Equal(Math.PI / 2, made.Value.Curves.Sum(Length), 6);
    }

    // The same with Face.FromSurface alone: a cylinder z in [0, 3] standing on the plane face x in [-0.5, 3], y in [-3, 3]
    // (a boss overhanging a plate's edge). Its bottom circle lies on the face over x >= -0.5: two arcs from (1, 0, 0) to
    // (-0.5, +-0.866, 0), 4pi/3 long. The direct way's ran on to x = -0.85, 0.35 out of the face, 5.17 long.
    [Fact]
    public void A_cylinder_overhanging_a_plane_faces_edge_meets_it_inside_the_face()
    {
        Face cylinder = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, 0, 3);
        Face plane = Patch(new PlaneSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0))), -0.5, 3, -3, 3);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(cylinder, plane);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.All(made.Value.Curves, c =>
        {
            for (int k = 0; k <= 100; k++)
            {
                Point3D p = c.Curve.Evaluate(c.Range.Minimum + c.Range.Length * k / 100);
                Assert.True(p.X >= -0.5 - 1e-6, $"{p} leaves the plane face (route {Route})");
            }
        });
        Assert.Equal(4 * Math.PI / 3, made.Value.Curves.Sum(Length), 6);
    }

    // A plane face shorter than the cylinder it cuts along two generators: two lines z in [-1, 1], inside the plane face
    [Fact]
    public void A_short_plane_face_cuts_a_long_cylinder_in_two_short_lines()
    {
        Face cylinder = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -2, 2);
        // the plane y = 0.5, its x along +x and its y along +z: the face x in [-1, 1], z in [-1, 1]
        Face plane = Patch(new PlaneSurface(Frame(new Point3D(0, 0.5, 0), new Vector3D(0, -1, 0), new Vector3D(1, 0, 0))), -1, 1, -1, 1);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(plane, cylinder);

        Assert.True(made.IsSuccess, made.Error?.Message);
        AssertInsideSquare(made.Value, p => (p.X, p.Z), 1, 1e-6);
        Assert.Equal(4, made.Value.Curves.Sum(Length), 6);
    }

    // A sphere in a cylinder of its radius touches it along a circle: the section is that circle and nothing else. The direct
    // way added a "touch" 1.5e-5 off the circle (where the sphere's seam meets the cylinder tangentially, located only to
    // about sqrt(2 R tol)) in 5 of 12 placements; the section never does.
    [Theory]
    [InlineData(0)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(7)]
    [InlineData(8)]
    [InlineData(10)]
    public void A_sphere_in_a_cylinder_of_its_radius_touches_it_along_a_circle_only(int k)
    {
        var axis = new Vector3D(Math.Sin(k), Math.Cos(2 * k), 0.5 + k % 3);
        double angle = 0.3 + 0.37 * k;
        var move = new Vector3D(k * 37.1, -k * 11.3, k * 71.7);
        Vector3D Rot(Vector3D v)
        {
            Vector3D n = axis * (1 / axis.Magnitude);
            return v * Math.Cos(angle) + n.Cross(v) * Math.Sin(angle) + n * (n.Dot(v) * (1 - Math.Cos(angle)));
        }
        var centre = new Point3D(move.X, move.Y, move.Z);
        Vector3D z = Rot(new Vector3D(0, 0, 1)), x = Rot(new Vector3D(1, 0, 0));
        Face sphere = Patch(new SphericalSurface(Frame(centre, z, x), 1), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);
        Face cylinder = Patch(new CylindricalSurface(Frame(centre, z, x), 1), 0, 2 * Math.PI, -2, 2);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(sphere, cylinder);

        Assert.True(made.IsSuccess, made.Error?.Message);
        SectionCurve circle = Assert.Single(made.Value.Curves);
        Assert.Empty(made.Value.Touches);
        Assert.InRange(Length(circle), 2 * Math.PI - 1e-5, 2 * Math.PI + 1e-5);
    }

    // An edge crossing the other face at a shallow angle is not a touch: a sphere whose seam runs through its loop of 1e-5
    // under a plane (SC3's c7_tiny_loop_sphere_1e-5), and a cylinder whose end circles dip 5e-7 below a plane
    // (c7_sunk_cyl_1e-3). Where the gap along the edge is least is not where the edge meets the face, and no touch point
    // is added there: the loop alone, the two lines alone
    [Fact]
    public void An_edge_crossing_the_other_face_at_a_shallow_angle_adds_no_touch()
    {
        Face plane = Patch(new PlaneSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0))), -1, 1, -1, 1);
        Face sphere = Patch(new SphericalSurface(Frame(new Point3D(0, 0, 1 - 5e-11), new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);
        Result<SectionCurves> loop = BooleanOperations.SectionCurves(plane, sphere);
        Assert.True(loop.IsSuccess, loop.Error?.Message);
        Assert.Single(loop.Value.Curves);
        Assert.Empty(loop.Value.Touches);
        Assert.InRange(Length(loop.Value.Curves[0]), 2 * Math.PI * 1e-5 * 0.999, 2 * Math.PI * 1e-5 * 1.001);

        Face wide = Patch(new PlaneSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0))), -3, 3, -3, 3);
        Face cylinder = Patch(new CylindricalSurface(Frame(new Point3D(2, 0, 1 - 5e-7), new Vector3D(-1, 0, 0), new Vector3D(0, 0, 1)), 1), 0, 2 * Math.PI, 0, 4);
        Result<SectionCurves> lines = BooleanOperations.SectionCurves(wide, cylinder);
        Assert.True(lines.IsSuccess, lines.Error?.Message);
        Assert.Equal(2, lines.Value.Curves.Length);
        Assert.Empty(lines.Value.Touches);
    }

    // Lines along a generator end on the faces' boundaries within their tolerance: the direct way's ran 6e-7 past both ends
    // (six tolerances), out of both faces; the section's end on them
    [Theory]
    [InlineData("plane x=1 tangent")]
    [InlineData("plane y=0.5 through")]
    [InlineData("cylinder inside, tangent")]
    public void A_line_along_a_generator_ends_on_the_boundary(string which)
    {
        Face cylinder = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(0, 1, 0)), 2), 0, 2 * Math.PI, -2, 2);
        Face other = which switch
        {
            "plane x=1 tangent" => Patch(new PlaneSurface(Frame(new Point3D(2, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0))), -10, 10, -10, 10),
            "plane y=0.5 through" => Patch(new PlaneSurface(Frame(new Point3D(0, 0.5, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))), -10, 10, -10, 10),
            _ => Patch(new CylindricalSurface(Frame(new Point3D(1, 0, 0), new Vector3D(0, 0, 1), new Vector3D(0, 1, 0)), 1), 0, 2 * Math.PI, -3, 3),
        };

        Result<SectionCurves> made = BooleanOperations.SectionCurves(other, cylinder);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.NotEmpty(made.Value.Curves);
        foreach (SectionCurve line in made.Value.Curves)
        {
            foreach (double t in new[] { line.Range.Minimum, line.Range.Maximum })
            {
                Point3D end = line.Curve.Evaluate(t);
                Assert.True(Math.Abs(Math.Abs(end.Z) - 2) <= line.Tolerance, $"the line ends at {end}, its tolerance {line.Tolerance:G3} (route {Route})");
            }
            Assert.Equal(4, Length(line), 6);
        }
    }

    // A circle just inside a square face's corners (radius sqrt(2) - g) meets the face in four arcs about 2g long. The
    // section merges each into the corner's vertex while it is under about 9e-7 long (at a tolerance of 1e-7) and keeps it
    // as an arc beyond: the direct way gives such short cut pieces to the section, so the routes agree on either side
    [Theory]
    [InlineData(1e-8, 1)]
    [InlineData(1e-7, 1)]
    [InlineData(3e-7, 1)]
    [InlineData(1e-7, 10)]
    [InlineData(1e-6, 1)]
    [InlineData(1e-5, 1)]
    public void A_circle_grazing_a_square_faces_corners_gives_the_sections_answer(double gap, double scale)
    {
        Face plane = Patch(new PlaneSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0))), -scale, scale, -scale, scale);
        Face cylinder = Patch(new CylindricalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0.3, 0)), scale * Math.Sqrt(2) - gap), 0, 2 * Math.PI, -scale, scale);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(plane, cylinder);
        Result<SectionCurves> section = SectionCurvesRoute.ViaSection(plane, cylinder, BooleanOptions.Default, default);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(section.Value.Curves.Length, made.Value.Curves.Length);
        Assert.Equal(section.Value.Touches.Length, made.Value.Touches.Length);
        Assert.Equal(4, made.Value.Curves.Length + made.Value.Touches.Length);
        Assert.All(made.Value.Touches, p => Assert.True(Math.Abs(Math.Abs(p.Point.X) - scale) < 1e-6 && Math.Abs(Math.Abs(p.Point.Y) - scale) < 1e-6, $"{p.Point} isn't at a corner"));
    }

    // The closed-form distance to a torus on a spindle torus (r > R), whose inner sheet is the far meridian circle's: zero on
    // both sheets, and the distance to the nearer sheet off them
    [Fact]
    public void The_distance_to_a_spindle_torus_counts_its_inner_sheet()
    {
        var torus = new ToroidalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1, 1.5);
        // inner sheet at rho = 0.2: (0.2 + 1)^2 + z^2 = 1.5^2; outer at rho = 2: (2 - 1)^2 + z^2 = 1.5^2
        double inner = Math.Sqrt(1.5 * 1.5 - 1.2 * 1.2), outer = Math.Sqrt(1.5 * 1.5 - 1);
        Assert.Equal(0, SectionCurvesRoute.Gap(torus, new Point3D(0.2, 0, inner)), 12);
        Assert.Equal(0, SectionCurvesRoute.Gap(torus, new Point3D(0, -0.2, -inner)), 12);
        Assert.Equal(0, SectionCurvesRoute.Gap(torus, new Point3D(0, 2, outer)), 12);
        // off the sheets: on the axis both circles are sqrt(1 + z^2) away; inside the inner sheet, near the centre, negative
        double z = Math.Sqrt(1.25) + 0.3;
        Assert.Equal(Math.Sqrt(1 + z * z) - 1.5, SectionCurvesRoute.Gap(torus, new Point3D(0, 0, z)), 12);
        Assert.Equal(Math.Sqrt(1.1 * 1.1) - 1.5, SectionCurvesRoute.Gap(torus, new Point3D(0.1, 0, 0)), 12);
    }

    // PRE-EXISTING on both routes (the intersector), for the tangent-tracing lane: a sphere r = 1 and a cylinder r = 0.5
    // whose axis is 0.4999 off the sphere's (nearly Viviani) meet in two closed loops about 1.89 long each; both routes
    // return success with no curves and four points
    [Fact(Skip = "Pre-existing on both routes, the intersector's: nearly Viviani loops lost; for the tangent-tracing lane's follow-up")]
    public void A_nearly_viviani_sphere_and_cylinder_meet_in_two_loops()
    {
        Face sphere = Patch(new SphericalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(0, 1, 0)), 1), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);
        Face cylinder = Patch(new CylindricalSurface(Frame(new Point3D(0.4999, 0, 0), new Vector3D(0, 0, 1), new Vector3D(-1, 0, 0)), 0.5), 0, 2 * Math.PI, -2, 2);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(sphere, cylinder);

        Assert.False(made.IsSuccess && made.Value.Curves.IsEmpty, "two loops of about 1.89 each came back as points only, with no diagnostic");
    }

    // Faces apart: no curves, no points, and the section's warning that the result is empty
    [Fact]
    public void An_empty_answer_warns_as_the_section_does()
    {
        Face plane = Patch(new PlaneSurface(Frame(new Point3D(0, 0, 5), new Vector3D(0, 0, 1), new Vector3D(1, 0, 0))), -1, 1, -1, 1);
        Face sphere = Patch(new SphericalSurface(Frame(Point3D.Origin, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)), 1), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2);

        Result<SectionCurves> made = BooleanOperations.SectionCurves(plane, sphere);
        Result<SectionCurves> section = SectionCurvesRoute.ViaSection(plane, sphere, BooleanOptions.Default, default);

        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Null(SectionCurvesRoute.s_lastFallback);
        Assert.Empty(made.Value.Curves);
        Assert.Empty(made.Value.Touches);
        Assert.Contains(made.Diagnostics, d => d.Code == BooleanDiagnostics.EmptyResult);
        Assert.Equal(section.Diagnostics.Select(d => d.Code), made.Diagnostics.Select(d => d.Code));
    }
}
