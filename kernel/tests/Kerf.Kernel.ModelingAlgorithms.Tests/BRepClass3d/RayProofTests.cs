// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Exchange.Brep.Binary;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Swarf's request 43 (decision 2941): the classifier's ray grazed a thread's flank, its face's intersector missed the
/// crossing, and a point a hundredth into the groove read IN. The crossings of the ray with each B-spline or Bézier face
/// nearer than the one that decided are now proved (<see cref="RayProof"/>).
/// </summary>
public class RayProofTests
{
    private static Shape Read(string name)
    {
        using Stream stream = typeof(RayProofTests).Assembly.GetManifestResourceStream($"BRepClass3d.Issues.{name}.bbrep")
                              ?? throw new InvalidOperationException(name);
        BinTools.Read(out Shape shape, stream);
        return shape;
    }

    // Swarf's tapped plate, made by Kerf.Modeling's API as Swarf cuts a thread (ThreadScenes.TappedPlate(8) in its tests): a
    // 20 x 20 x 8 box, top at 0, less an ISO 68-1 M5 screw with the 0.2 allowance, its faces ruled between one-turn helices,
    // and a core. Its form's crest is at z = 0 at angle 0, rising a pitch, 0.8, a turn
    private const double Pitch = 0.8, Major = 2.6;
    private static readonly double Minor = (5 - (1.0825317547305482 * Pitch) + 0.2) / 2;

    // The hole's side at (angle, z): the radius inside which is the hole
    private static double SideAt(double angle, double z)
    {
        double h = z - (angle / (2 * Math.PI) * Pitch);
        h -= Math.Floor((h / Pitch) + 0.5) * Pitch;
        (double R, double Z)[] side = [(Minor, -Pitch / 2), (Minor, -3 * Pitch / 8), (Major, -Pitch / 16), (Major, Pitch / 16), (Minor, 3 * Pitch / 8), (Minor, Pitch / 2)];
        for (int k = 0; k + 1 < side.Length; k++)
        {
            var (r1, z1) = side[k];
            var (r2, z2) = side[k + 1];
            if (h >= z1 && h <= z2)
            {
                return r1 + ((r2 - r1) * (h - z1) / (z2 - z1));
            }
        }

        return Minor;
    }

    // The ray from (0, 2.59, -3.84) runs along -X, aimed at the box's side, and meets the hole's lower flank 0.216 along at
    // about 5°: the flank's polyhedron, whose deflection is 0.014, lies inside the hole there, and the intersector found no
    // crossing, so the first was the box's side, 10 along, and the point read IN
    [Fact]
    public void Swarfs_point_a_hundredth_into_a_threads_groove_is_outside_the_plate()
    {
        Shape plate = Read("swarf43-tapped-plate");
        var point = new Point3D(0, 2.59, -3.84);
        Assert.Equal(Containment.Out, plate.ClassifyPoint(point).Value);
        Assert.Equal(Containment.Out, plate.ClassifyPoint(point, 1e-7).Value);
        Assert.Equal(Containment.Out, plate.ClassifyPoint(new Point3D(0, 2.59, -3.83)).Value);
        Assert.Equal(0.01, Vertex.VertexAt(point).Distance(plate).Value.Value, 9);

        // The ray alone, as before
        SClassifier.s_withoutProof = true;
        try
        {
            Assert.Equal(Containment.In, new SolidClassifier(plate, point, 1e-6).State());
        }
        finally
        {
            SClassifier.s_withoutProof = false;
        }
    }

    // Points round the thread, near where the ray along -X grazes it (90°, where it's aimed at the box's side), against the
    // form itself: two of 3,000 read wrong by the ray alone, none with the proof
    [Fact]
    public void Points_where_the_ray_grazes_the_thread_are_on_their_side()
    {
        Shape plate = Read("swarf43-tapped-plate");
        var classifier = new SolidClassifier(plate);
        var random = new Random(43);
        int corrected = SClassifier.s_corrected;
        var wrong = new List<string>();
        for (int k = 0; k < 3000; k++)
        {
            double r = 1.9 + (0.9 * random.NextDouble()), angle = (Math.PI / 2) + (0.05 * (random.NextDouble() - 0.5)), z = -7 + (6 * random.NextDouble());
            double side = SideAt(angle, z);
            if (Math.Abs(r - side) < 2e-4)
            {
                continue;
            }

            classifier.Perform(new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), z), 1e-6);
            Containment expected = r > side ? Containment.In : Containment.Out;
            if (classifier.State() != expected)
            {
                wrong.Add($"r {r}, angle {angle}, z {z}: {classifier.State()}");
            }
        }

        Assert.Empty(wrong);
        Assert.True(SClassifier.s_corrected > corrected);
    }

    // A face of a cylinder of radius 2 about Z, made a B-spline (rational, its quarter circles exact), 4 tall
    private static Face Cylinder()
    {
        var cylinder = new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 2);
        BSplineSurface spline = GeomConvert.SurfaceToBSplineSurface(new TrimmedSurface(cylinder, 0, 2 * Math.PI, 0, 4));
        return ShapeFactory.FromSurface(spline, boundary: null).Value;
    }

    private static (RayProof.Outcome Outcome, List<RayProof.Crossing> Found) Cross(Face face, Point3D from, Direction3D along, double to)
    {
        SplinePatches patches = SplinePatches.Of(face)!;
        var found = new List<RayProof.Crossing>();
        return (RayProof.Crossings(patches, new Line3D(from, along), 0, to, found), found);
    }

    [Fact]
    public void A_line_through_a_cylinder_crosses_it_twice_entering_then_leaving()
    {
        var (outcome, found) = Cross(Cylinder(), new Point3D(-5, 0.3, 1), new Direction3D(1, 0, 0), 10);
        Assert.Equal(RayProof.Outcome.Proved, outcome);
        Assert.Equal(2, found.Count);
        double x = Math.Sqrt(4 - (0.3 * 0.3));
        var sorted = found.OrderBy(c => c.W).ToList();
        Assert.Equal(5 - x, sorted[0].W, 10);
        Assert.Equal(5 + x, sorted[1].W, 10);
        // The face's normal points out of the cylinder, so its material is inside: in at the first, out at the second
        Assert.False(sorted[0].Leaving);
        Assert.True(sorted[1].Leaving);
    }

    // A line a micrometre inside the cylinder's side, along it but for a thousandth, crosses it twice 0.004 apart, each at
    // under a tenth of a degree; a micrometre outside it, not at all; and only the part of the line asked is searched
    [Fact]
    public void A_line_grazing_a_cylinder_is_proved_either_way()
    {
        Face cylinder = Cylinder();
        var (inside, twice) = Cross(cylinder, new Point3D(-5, 2 - 1e-6, 1), new Direction3D(1, 0, 0.001), 10);
        Assert.Equal(RayProof.Outcome.Proved, inside);
        Assert.Equal(2, twice.Count);
        Assert.InRange(Math.Abs(twice[0].W - twice[1].W), 0.0039, 0.0041);

        var (outside, none) = Cross(cylinder, new Point3D(-5, 2 + 1e-6, 1), new Direction3D(1, 0, 0.001), 10);
        Assert.Equal(RayProof.Outcome.Proved, outside);
        Assert.Empty(none);

        var (shorter, first) = Cross(cylinder, new Point3D(-5, 0.3, 1), new Direction3D(1, 0, 0), 5);
        Assert.Equal(RayProof.Outcome.Proved, shorter);
        Assert.Single(first);
    }

    // Tangent, the line neither crosses nor keeps clear, and lying in the surface it crosses everywhere: neither is proved
    [Fact]
    public void A_line_tangent_to_a_surface_or_in_it_is_unproved()
    {
        Face cylinder = Cylinder();
        Assert.Equal(RayProof.Outcome.Unproved, Cross(cylinder, new Point3D(-5, 2, 1), new Direction3D(1, 0, 0), 10).Outcome);
        Assert.Equal(RayProof.Outcome.Unproved, Cross(cylinder, new Point3D(2, 0, -1), new Direction3D(0, 0, 1), 10).Outcome);
    }

    // Where no line's crossings can be proved, the public classification is UNKNOWN, not OUT as for any other failure, and the
    // kernel's own callers get measurement.classification-unknown; a point outside the solid's box is still OUT, and one
    // whose lines meet no B-spline face is classified as before
    [Fact]
    public void A_point_no_line_can_be_proved_for_is_unknown()
    {
        Shape plate = Read("swarf43-tapped-plate");
        RayProof.s_proveNothing = true;
        try
        {
            var classifier = new SolidClassifier(plate, new Point3D(0, 2.59, -3.84), 1e-6);
            Assert.Equal(Containment.Unknown, classifier.StateOrUnknown());
            Assert.True(classifier.Rejected());
            Assert.Equal(Containment.Unknown, plate.ClassifyPoint(new Point3D(0, 2.59, -3.84)).Value);
            Assert.Equal(MeasurementDiagnostics.ClassificationUnknown,
                Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(Assert.ThrowsAny<ArithmeticException>(() => classifier.State())).Code);
            // IsOnFace's undecided point is a failed result with the code, not a throw
            Result<bool> onFace = plate.IsOnFace(new Point3D(0, 2.59, -3.84));
            Assert.True(onFace.IsFailure);
            Assert.Equal(MeasurementDiagnostics.ClassificationUnknown, onFace.Error!.Code);
            Assert.Equal(Containment.Out, plate.ClassifyPoint(new Point3D(0, 2.59, 3)).Value);
            Assert.Equal(Containment.In, plate.ClassifyPoint(new Point3D(8, 8, -4)).Value);
        }
        finally
        {
            RayProof.s_proveNothing = false;
        }
    }

    // Far from the origin the numbers the poles are held in are large, and their rounding with them: the proof's guards are
    // absolute, so a box, a cylinder, a sphere and a torus made B-splines, placed up to 1e6 out, classify every point well
    // clear of their surfaces right, with none undecided (the review: at 1e4 to 1e5, points on the cylinder's axis and the
    // torus's tube centre were UNKNOWN, and the box gave up 1,635 lines)
    [Theory]
    [InlineData(0.0)]
    [InlineData(1e3)]
    [InlineData(1e4)]
    [InlineData(1e5)]
    [InlineData(1e6)]
    public void Points_well_clear_of_B_spline_solids_far_from_the_origin_are_on_their_side(double offset)
    {
        var o = new Point3D(offset, offset / 2, -offset / 3);
        var z = new Direction3D(0, 0, 1);
        Shape Spline(Shape s) => new Kerf.Engine.Construction.Api.NurbsConvert(s).Shape();
        // Each solid, and its signed distance (negative inside) at a point relative to its frame
        var solids = new (string Name, Shape Shape, Func<double, double, double, double> Signed)[]
        {
            ("box", Spline(Primitives.Box(10, 10, 10, new Frame3D(o, z)).Value.Shape),
                (x, y, w) => Math.Max(Math.Max(Math.Abs(x - 5), Math.Abs(y - 5)), Math.Abs(w - 5)) - 5),
            ("cylinder", Spline(Primitives.Cylinder(3, 12, new Frame3D(o, z)).Value.Shape),
                (x, y, w) => Math.Max(Math.Sqrt((x * x) + (y * y)) - 3, Math.Abs(w - 6) - 6)),
            ("sphere", Spline(Primitives.Sphere(4, new Frame3D(o, z)).Value.Shape),
                (x, y, w) => Math.Sqrt((x * x) + (y * y) + (w * w)) - 4),
            ("torus", Spline(Primitives.Torus(5, 2, new Frame3D(o, z)).Value.Shape),
                (x, y, w) => Math.Sqrt(Math.Pow(Math.Sqrt((x * x) + (y * y)) - 5, 2) + (w * w)) - 2),
        };
        var wrong = new List<string>();
        foreach (var (name, shape, signed) in solids)
        {
            var points = new List<(double X, double Y, double Z)> { (0, 0, 6), (0, 0, 1), (0, 0, 11), (5, 0, 0), (0, 5, 0), (5, 5, 5), (-6, 0, 0), (0, 0, 0) };
            for (int i = -2; i <= 12; i += 2)
            {
                for (int j = -2; j <= 12; j += 2)
                {
                    points.Add((i - 5 + 0.37, j - 5 + 0.21, (i + j) / 2.0 - 4 + 0.13));
                }
            }

            foreach (var (x, y, w) in points)
            {
                double d = signed(x, y, w);
                if (Math.Abs(d) < 0.05)
                {
                    continue;
                }

                var p = new Point3D(o.X + x, o.Y + y, o.Z + w);
                Containment state = shape.ClassifyPoint(p).Value;
                if (state != (d < 0 ? Containment.In : Containment.Out))
                {
                    wrong.Add($"{name} at ({x}, {y}, {w}) + {offset}: {state}");
                }
            }
        }

        Assert.Empty(wrong);

        // Inside the torus's tube, the distance to it is 0, an inner solution
        DistanceResult inside = Vertex.VertexAt(new Point3D(o.X + 5, o.Y, o.Z)).Distance(solids[3].Shape).Value;
        Assert.Equal(0, inside.Value, 9);
    }

    // Decision 96301: a face across a periodic B-spline surface's seam, its parameters from 1.5π to 2.5π of the period 2π (as
    // the clean leaves a loft's merged faces, on trimmed surfaces): its patches are cut at the turns and placed back, so a
    // line's crossings are found, at the face's own parameters. Before, the face had no patches and its crossings no proof
    private static Face AcrossTheSeam()
    {
        var cylinder = new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 2);
        BSplineSurface periodic = GeomConvert.SurfaceToBSplineSurface(new TrimmedSurface(cylinder, 0, 2 * Math.PI, 0, 4)).WithUPeriodic();
        var trimmed = new TrimmedSurface(periodic, 1.5 * Math.PI, 2.5 * Math.PI, 0, 4);
        return ShapeFactory.FromSurface(trimmed, boundary: null).Value;
    }

    [Fact]
    public void A_face_across_a_periodic_surfaces_seam_is_proved_at_its_own_parameters()
    {
        Face face = AcrossTheSeam();
        Assert.NotNull(SplinePatches.Of(face));

        // x = 1 crosses at -60° and +60°, u = 2π - π/3 (the first turn) and 2π + π/3 (the second)
        var (outcome, found) = Cross(face, new Point3D(1, -5, 1), new Direction3D(0, 1, 0), 10);
        Assert.Equal(RayProof.Outcome.Proved, outcome);
        var sorted = found.OrderBy(c => c.W).ToList();
        Assert.Equal(2, sorted.Count);
        Assert.Equal(5 - Math.Sqrt(3), sorted[0].W, 10);
        Assert.Equal(5 + Math.Sqrt(3), sorted[1].W, 10);
        Assert.Equal((2 * Math.PI) - (Math.PI / 3), sorted[0].U, 9);
        Assert.Equal((2 * Math.PI) + (Math.PI / 3), sorted[1].U, 9);

        // Through the seam itself (u = 2π, where the turns meet): found once, at the seam; the crossing at π is on the
        // surface outside the face's box, and isn't found
        var (atSeam, seam) = Cross(face, new Point3D(-5, 0, 1), new Direction3D(1, 0, 0), 10);
        Assert.Equal(RayProof.Outcome.Proved, atSeam);
        RayProof.Crossing only = Assert.Single(seam);
        Assert.Equal(7, only.W, 10);
        Assert.Equal(2 * Math.PI, only.U, 9);

        // x = -1 crosses the surface at 120° and 240°, both outside the face's box: none
        var (outside, none) = Cross(face, new Point3D(-1, -5, 1), new Direction3D(0, 1, 0), 10);
        Assert.Equal(RayProof.Outcome.Proved, outside);
        Assert.Empty(none);
    }

    // A slanted line through the B-spline cylinder 1e5 out crosses it twice, proved
    [Fact]
    public void A_slanted_line_through_a_cylinder_far_from_the_origin_is_proved()
    {
        var o = new Point3D(1e5, 0, 0);
        var cylinder = new CylindricalSurface(new CoordinateSystem(o, new Direction3D(0, 0, 1)), 2);
        BSplineSurface spline = GeomConvert.SurfaceToBSplineSurface(new TrimmedSurface(cylinder, 0, 2 * Math.PI, 0, 4));
        Face face = ShapeFactory.FromSurface(spline, boundary: null).Value;
        var (outcome, found) = Cross(face, new Point3D(o.X - 5, 0.3, 1), new Direction3D(1, 0.01, 0.02), 10);
        Assert.Equal(RayProof.Outcome.Proved, outcome);
        Assert.Equal(2, found.Count);
    }

    // The proof's work for one point is bounded across all its lines: past it the point is UNKNOWN to the public
    // classification, and the kernel's own callers get its error, measurement.classification-unknown
    [Fact]
    public void A_point_whose_proof_runs_out_of_work_is_unknown_and_its_callers_fail_loudly()
    {
        Shape plate = Read("swarf43-tapped-plate");
        var point = new Point3D(0, 2.59, -3.84);
        int budget = SClassifier.s_pointBudget;
        SClassifier.s_pointBudget = 10;
        try
        {
            Assert.Equal(Containment.Unknown, new SolidClassifier(plate, point, 1e-6).StateOrUnknown());
            var e = Assert.ThrowsAny<ArithmeticException>(() => new SolidClassifier(plate, point, 1e-6).State());
            Assert.Equal(MeasurementDiagnostics.ClassificationUnknown, Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(e).Code);
            Assert.Contains("took more than", e.Message, StringComparison.Ordinal);
            var distance = Vertex.VertexAt(point).Distance(plate.AllSolids().Single(), new DistanceOptions { Parallel = false });
            Assert.False(distance.IsSuccess);
            Assert.Equal(MeasurementDiagnostics.ClassificationUnknown, distance.Diagnostics.First(d => d.IsError).Code);
            // The public members, results since 0.11 (decision 3008): the point is Unknown, a value (decision 2942), its
            // result neither failed nor warning; the work ran out on a real proof, not one told to prove nothing
            Result<Containment> classified = plate.ClassifyPoint(point, 1e-6);
            Assert.True(classified.IsSuccess);
            Assert.Equal(Containment.Unknown, classified.Value);
            Assert.Empty(classified.Diagnostics);
            Assert.Equal(Containment.Unknown, plate.AllSolids().Single().Classify(point, 1e-6).Value);
        }
        finally
        {
            SClassifier.s_pointBudget = budget;
        }
    }

    // The solid check classifies a point of one shell against another; one it can't decide is a problem in the report,
    // measurement.classification-unknown naming the point, and the shape isn't shown valid: never an exception out of a
    // check that promises a report (the review of 535c4b31d: a B-spline sphere with a box cut from its middle, two shells)
    [Fact]
    public void A_point_the_solid_check_cant_decide_is_a_problem_in_its_report()
    {
        Shape sphere = new Kerf.Engine.Construction.Api.NurbsConvert(Primitives.Sphere(10).Value.Shape).Shape();
        Shape hollow = sphere.Cut(Primitives.Box(4, 4, 4, new Frame3D(new Point3D(-2, -2, -2), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape;
        Assert.Equal(2, hollow.AllSolids().Single().Children.Count());
        Assert.True(hollow.Validate().IsValid);

        RayProof.s_proveNothing = true;
        try
        {
            ValidationReport report = hollow.Validate();
            Assert.False(report.IsValid);
            ShapeProblem problem = Assert.Single(report.Problems, p => p.Code == MeasurementDiagnostics.ClassificationUnknown);
            Assert.Contains("couldn't be decided", problem.Message, StringComparison.Ordinal);
        }
        finally
        {
            RayProof.s_proveNothing = false;
        }
    }
}
