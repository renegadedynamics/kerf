// A sweep through several sections passes through each of them (kernel decision 2917). OCCT places each section at its
// arc length along the path, but the sweep runs through the sections in proportion to the path's parameter, so along a
// spline it reached each section's place showing a blend of it and its neighbours: build123d's handle missed its
// rounded rectangles by up to 2.2e-3, 22 times the sweep's tolerance of 1e-4, and nothing said so. Each sweep through
// sections is now also measured against them after it is built, and warns where one is further than its tolerance.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepThroughSectionsTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    // The sweep's tolerance, Kerf's and OCCT's default
    private const double Tolerance = 1e-4;

    private static Spline HandleLine() =>
        new([new SplinePoint(P(-10, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 0, 1))], Weight = 1.5 }, P(0, 0, 5), new SplinePoint(P(10, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 0, -1))], Weight = 1.5 }]);

    private static Sketch Rounded(Placement at)
    {
        Sketch section = at * new Rectangle(1.25, 3);
        return (Sketch)Fillet(section, section.Vertices(), 0.2).Value;
    }

    // The handle of build123d's gallery: circles at the ends and the middle, rounded rectangles between
    private static List<Shape> HandleSections(Spline line) =>
        [.. Enumerable.Range(0, 7).Select(i => (Shape)(i % 6 == 0 ? line.PlacementAt(i / 6.0) * new Circle(1) : Rounded(line.PlacementAt(i / 6.0))).Faces()[0])];

    private static bool Misses(Diagnostic d) => d.Values.Any(v => v.Name == "section");

    [Fact]
    public void The_handle_passes_through_every_section()
    {
        var line = HandleLine();
        var sections = HandleSections(line);
        var result = Sweep(sections, line, new ModelSweepOptions { Multisection = true });
        var handle = (Part)result.Value.Shape;
        Assert.DoesNotContain(result.Diagnostics, Misses);
        // Measured as the reviewer did, apart from the sweep's own measure: each section's edges at eleven points, each
        // point's distance to the nearest face. It was 2.2e-3 at sections 1 and 5 and 8.3e-4 at 2 and 4.
        var faces = handle.Faces().ToList();
        for (int i = 0; i < sections.Count; i++)
        {
            double worst = sections[i].Edges().SelectMany(e => Enumerable.Range(0, 11).Select(k => e.PositionAt(k / 10.0)))
                                      .Max(q => faces.Min(f => f.DistanceTo(q)));
            Assert.True(worst <= Tolerance, $"section {i} is {worst:G3} from the sweep");
            Assert.True(global::Kerf.Construction.SectionDeviation.Measure(handle, [sections[i]]).Largest <= Tolerance);
        }
        // 94.7809 before decision 2917, with the sections missed, and so build123d's (OCCT's), within 0.01% of it; the
        // sweep now blends between the sections by length along the path
        Assert.Equal(94.9431, handle.Volume, 4);
    }

    public static TheoryData<string, int> Sweeps()
    {
        var data = new TheoryData<string, int>();
        foreach (string path in new[] { "line", "arc", "spline" })
            for (int n = 2; n <= 8; n++)
                data.Add(path, n);
        return data;
    }

    private static Curve PathOf(string name) => name switch
    {
        "line" => new Line(P(0, 0, 0), P(0, 0, 10)),
        "arc" => new CenterArc(P(0, 0, 0), 10, Angle.FromDegrees(0), Angle.FromDegrees(120)),
        _ => new Spline([P(0, 0, 0), P(3, 2, 4), P(1, 5, 9), P(4, 4, 14)]),
    };

    [Theory]
    [MemberData(nameof(Sweeps))]
    public void A_sweep_of_mixed_sections_passes_through_each(string pathName, int count)
    {
        Curve path = PathOf(pathName);
        var sections = Enumerable.Range(0, count).Select(i =>
        {
            Placement at = path.PlacementAt(i / (double)(count - 1));
            Sketch section = (i % 4) switch
            {
                0 => at * new Circle(1),
                1 => at * new Ellipse(1.4, 0.7),
                2 => at * new Rectangle(1.6, 1.2),
                _ => at * new RectangleRounded(1.8, 1.1, 0.3),
            };
            return (Shape)section.Faces()[0];
        }).ToList();
        // Placed in the path's minimal-twist frames (PlacementAt's default), the frames the sweep carries them in
        var result = Sweep(sections, path, new ModelSweepOptions { Multisection = true });
        if (!result.IsSuccess)
        {
            // Seven or eight of these can't be made to match edge for edge (BRepFill_CompatibleWires), before decision 2917
            // as after: a refusal, which is loud, not wrong, and the sweep's own failure. Along the spline, placed in its
            // Frenet frames, they matched; in its minimal-twist frames they don't, as along the line and the arc
            Assert.True(count >= 7, result.Error!.Message);
            Assert.Contains("uncompatible wires", result.Error!.Message, StringComparison.Ordinal);
            Assert.StartsWith("sweep failed", result.Error!.Message, StringComparison.Ordinal);
            return;
        }
        var swept = (Part)result.Value.Shape;
        Assert.DoesNotContain(result.Diagnostics, Misses);
        for (int i = 0; i < count; i++)
        {
            double off = global::Kerf.Construction.SectionDeviation.Measure(swept, [sections[i]]).Largest;
            Assert.True(off <= Tolerance, $"section {i} of {count} along the {pathName} is {off:G3} from the sweep");
        }
    }

    [Fact]
    public void A_single_section_sweep_is_as_it_was()
    {
        // Figures from before decision 2917, which changes only sweeps through several sections, as fitted to 1e-5 (kernel
        // decision 93201, placeholder), and each within 5e-8 of itself of its closed form (Pappus: the section's area times
        // the path's length, its centre on the path), where fitted to 1e-4 they were 9e-8 and 3.6e-7 short
        var line = HandleLine();
        double circle = Sweep(line.PlacementAt(0) * new Circle(1), line).Value.Shape.Volume;
        Assert.Equal(SingleCircleVolume, circle, 12);
        Assert.Equal(Math.PI * line.Length, circle, 5e-8 * circle);
        var wavy = PathOf("spline");
        var rounded = new RectangleRounded(1.8, 1.1, 0.3);
        double tube = Sweep(wavy.PlacementAt(0) * rounded, wavy).Value.Shape.Volume;
        Assert.Equal(SingleRoundedVolume, tube, 12);
        Assert.Equal(rounded.Area * wavy.Length, tube, 5e-8 * tube);
    }

    // The figures every precision gives since the integration breaks where a boundary crosses the surface's knots
    // (decision 2978): 81.45778651125124 and 35.55690672777819 before, the default's alone, 5.9e-6 and 6.6e-9 short of them.
    // Fitted to 1e-5 (decision 93201, placeholder): 81.45779243261475 and 35.556868422250147 at 1e-4; pi times the
    // length is 81.4577997746, so 2.3e-6 over, where it was 7.3e-6 short. Fitted by the sweep rule's default (decision
    // 97805: the part term, 1e-7 of the path's and section's box, tighter than 1e-5 on this part): 81.4578000401251,
    // 2.7e-7 over, nearer still (81.4578021144988 at 1e-5)
    private const double SingleCircleVolume = 81.4578000401251;
    // Along the 3D spline the minimal-twist frame turns the rounded rectangle less than the corrected Frenet law did (kernel
    // decision 3381): 35.55690673435213 before. The sweep is as it was; its measure isn't (decision 3407). Its
    // surfaces are fitted, and its eight edges along the path (18.7 long) grew to 7.1e-5 to 1.2e-4: the faces' figure,
    // 35.556833014946314, moved by 2.6e-6 across the sweep's box with the point it was taken about, and the strips from the
    // faces' boundaries to the edges' curves add 3.54e-5 about any point. Closed, below: 1.26e-5 under the tube's own
    // volume, the section's area times the path's length (Pappus, its centre on the path: 1.9027433388 x 18.6871662079 =
    // 35.5568810235), where the faces' figure was 4.8e-5 under. Fitted to 1e-5 (decision 93201, placeholder): 5.2e-7 over
    // Fitted by the sweep rule's default (decision 97805, tighter on this part): 35.5568811424432, 1.2e-7 over, nearer still
    private const double SingleRoundedVolume = 35.5568811424432;

    // Placed in the path's Frenet frames instead, the four sections along the 3D spline are 11.7°, 152.1° and 161.1° off the
    // frames the sweep carries them in (the first is placed alike), so the surface between them turns against itself and
    // crosses another stretch of it: found and said. Before 0.12 the corrected Frenet sweep failed and fell back on Frenet
    [Fact]
    public void Sections_placed_in_frenet_frames_along_a_3d_path_turn_against_the_sweep()
    {
        Curve path = PathOf("spline");
        Sketch[] shapes = [new Circle(1), new Ellipse(1.4, 0.7), new Rectangle(1.6, 1.2), new RectangleRounded(1.8, 1.1, 0.3)];
        var sections = Enumerable.Range(0, 4).Select(i => (Shape)(path.PlacementAt(i / 3.0, frameMode: CurveFrameMode.Frenet) * shapes[i]).Faces()[0]).ToList();
        var result = Sweep(sections, path, new ModelSweepOptions { Multisection = true });
        Assert.Equal("construction.sweep-folds", result.Error!.Code.Value);
        var twisted = Enumerable.Range(0, 4).Select(i => (Shape)(path.PlacementAt(i / 3.0) * shapes[i]).Faces()[0]).ToList();
        // Fitted to 1e-5 (kernel decision 93201, placeholder; 46.788942 at 1e-4): 6.3e-6 above what 1e-6 and 1e-8 give,
        // 46.7889649 and 46.7889644, where 1e-4's was 2.2e-5 under
        Assert.Equal(46.788971, Sweep(twisted, path, new ModelSweepOptions { Multisection = true }).Value.Shape.Volume, 5);
    }

    [Fact]
    public void A_sweep_further_from_a_section_than_its_tolerance_says_so()
    {
        // At a tolerance of 1e-8 the swept surface's own approximation is further than that from the circles (5.6e-8), which
        // the kernel's sweep says with its figures
        var line = HandleLine();
        var wires = Enumerable.Range(0, 5).Select(i => (Shape)(i % 2 == 0 ? line.PlacementAt(i / 4.0) * new Circle(1) : Rounded(line.PlacementAt(i / 4.0))).Faces()[0].OuterWire().Value).ToList();
        var swept = global::Kerf.Construction.Sweeps.Sweep(wires, ShapeFactory.FromEdgesInAnyOrder(line.Edges()).Value, new global::Kerf.Construction.SweepOptions { Tolerance = 1e-8 });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        var misses = Assert.Single(swept.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepMissesSection);
        Assert.False(misses.IsError);
        Assert.InRange(misses.Values.Single(v => v.Name == "largest").Value, 1e-8, 1e-4);
        Assert.Equal(1e-8, misses.Values.Single(v => v.Name == "tolerance").Value);
        Assert.InRange(misses.Values.Single(v => v.Name == "section").Value, 1, 5);
    }

    [Fact]
    public void The_measure_finds_a_section_the_sweep_misses()
    {
        var line = HandleLine();
        var sections = HandleSections(line);
        var handle = (Part)Sweep(sections, line, new ModelSweepOptions { Multisection = true }).Value.Shape;
        // Section 2 moved 1e-3 sideways, square to the path's plane: the sides of it facing that way are that far from the
        // sweep, near enough (moved along the path, it would stay on the sweep's sides)
        var moved = Placement.Translation(0, 1e-3, 0) * sections[2];
        var (largest, section) = global::Kerf.Construction.SectionDeviation.Measure(handle, [sections[0], moved, sections[4]]);
        Assert.Equal(1, section);
        Assert.InRange(largest, 0.9e-3, 1.1e-3);
    }

    [Fact]
    public void The_measure_sees_a_section_that_strays_between_even_samples()
    {
        // A section of one edge, a degree-1 B-spline through 481 points of r = 1 + 0.01 sin 24θ, against a cylinder of
        // radius 1: 1e-2 off at its knots, where the waves peak, but 25 points evenly along the edge all fall where the
        // wave crosses the cylinder, and measured 1.2e-15. Each knot span is now sampled
        Wire path = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, 0), P(0, 0, 10)).Value]).Value;
        var cylinder = (Solid)global::Kerf.Construction.Sweeps.Sweep(new List<Shape> { ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.XY.Offset(10), 1)).Value]).Value }, path).Value.Shape;
        const int count = 480;
        var points = Enumerable.Range(0, count + 1).Select(i =>
        {
            double angle = 2 * Math.PI * i / count, r = 1 + 0.01 * Math.Sin(24 * angle);
            return new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 5);
        }).ToArray();
        double[] knots = [.. Enumerable.Range(0, count + 1).Select(i => (double)i)];
        int[] multiplicities = [.. Enumerable.Range(0, count + 1).Select(i => i == 0 || i == count ? 2 : 1)];
        Shape wave = global::Kerf.Construction.ShapeFactory.FromCurve(new global::Kerf.Geometry.BSplineCurve3D(points, knots, multiplicities, 1)).Value;
        var (largest, section) = global::Kerf.Construction.SectionDeviation.Measure(cylinder, [wave]);
        Assert.Equal(0, section);
        Assert.InRange(largest, 0.99e-2, 1.01e-2);
    }

    [Fact]
    public void A_sweep_that_cant_be_measured_is_kept_and_says_so()
    {
        // The measure's failure must not lose the sweep: it once did, as its warning carried an infinite figure, which a
        // diagnostic refuses
        var line = HandleLine();
        var sections = HandleSections(line);
        Result<Swept<ModelShape>> result;
        using (global::Kerf.Construction.SectionDeviation.FailWith(new InvalidOperationException("a measure that fails")))
            result = Sweep(sections, line, new ModelSweepOptions { Multisection = true });
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.Contains(result.Diagnostics, d => d.Message.Contains("couldn't be measured against its sections", StringComparison.Ordinal));
        Assert.Equal(94.9431, ((Part)result.Value.Shape).Volume, 4);
    }

    [Fact]
    public void A_sweep_through_several_sections_along_a_guide_in_contact_is_refused()
    {
        // A guide in contact fits its rotation to the sections by the path's parameter, so it can't sweep by length: through
        // several sections the solid would depend on the parametrisation, so it is refused (decision 2917)
        var line = HandleLine();
        var pipe = new global::Kerf.Engine.Construction.Api.MakePipeShell(ShapeFactory.FromEdgesInAnyOrder(line.Edges()).Value);
        Wire guide = ShapeFactory.FromEdgesInAnyOrder([new Spline([P(-10, 3, 0), P(0, 3, 5), P(10, 3, 0)]).Edge]).Value;
        pipe.SetMode(guide, true, global::Kerf.Engine.Construction.Filling.TypeOfContact.Contact);
        foreach (Shape section in HandleSections(line).Take(3))
            pipe.Add(section.Faces()[0].OuterWire().Value);
        var refused = Assert.ThrowsAny<Exception>(() => pipe.Build());
        Assert.Contains("guide kept in contact isn't supported", refused.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(30.0)]
    [InlineData(100.0)]
    [InlineData(1000.0)]
    [InlineData(10000.0)]
    public void The_paths_length_follows_a_speed_crowded_near_its_ends(double weight)
    {
        // A rational quadratic of weights 1, w, 1 runs almost all its length near its ends when w is large: eight equal
        // pieces measured it 1.2e-5 short at w = 30 and 92% short at w = 10000, so the sweep's blend by length was
        // distorted (decision 2917). Against the chord length of 2^21 and 2^22 equal steps, extrapolated
        var curve = new global::Kerf.Geometry.BSplineCurve3D([P(0, 0, 0), P(5, 5, 0), P(10, 0, 0)], [0.0, 1.0], [3, 3], 2,
                                                              weights: [1, weight, 1]);
        var length = new global::Kerf.Engine.Construction.Surfaces.PathLength(new global::Kerf.Engine.Geometry.Adaptors.CurveAdaptor(curve), 0, 1);
        double Chords(int n)
        {
            double sum = 0;
            Point3D previous = curve.Value(0);
            for (int i = 1; i <= n; i++)
            {
                Point3D next = curve.Value(i / (double)n);
                sum += previous.DistanceTo(next);
                previous = next;
            }
            return sum;
        }
        double coarse = Chords(1 << 21), fine = Chords(1 << 22), reference = (4 * fine - coarse) / 3;
        Assert.True(Math.Abs(length.Total - reference) <= 1e-9 * reference, $"{length.Total} against {reference} at weight {weight}");
        // and halfway, by symmetry
        Assert.True(Math.Abs(length.At(0.5) - reference / 2) <= 1e-9 * reference, $"{length.At(0.5)} at the middle");
    }

    [Fact]
    public void The_measure_samples_a_Bezier_by_its_degree()
    {
        // A side of a square sweep, y = 1, with a section edge of a degree-25 Bézier, y = 1 + e·∏(u − k/24): it is on the side
        // at 25 even samples and 1e-3 off between them, and measured 3.2e-5 at those 25
        Wire path = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, 0), P(0, 0, 10)).Value]).Value;
        var box = (Solid)global::Kerf.Construction.Sweeps.Sweep(new List<Shape> { ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 2 / 2.0, 0))], closed: true).Value, ShapeFactory.Polygon([Frame3D.XY.Offset(10).FromLocalCoordinates(new Point3D(2 / 2.0, 2 / 2.0, 0)), Frame3D.XY.Offset(10).FromLocalCoordinates(new Point3D(2 / 2.0, 2 / -2.0, 0)), Frame3D.XY.Offset(10).FromLocalCoordinates(new Point3D(2 / -2.0, 2 / -2.0, 0)), Frame3D.XY.Offset(10).FromLocalCoordinates(new Point3D(2 / -2.0, 2 / 2.0, 0))], closed: true).Value }, path).Value.Shape;
        const int degree = 25;
        var power = new double[degree + 1];
        power[0] = 1;
        for (int k = 0; k <= 24; k++)
        {
            double root = k / 24.0;
            for (int j = degree; j >= 1; j--)
                power[j] = power[j - 1] - root * power[j];
            power[0] = -root * power[0];
        }
        static double Choose(int n, int k)
        {
            double c = 1;
            for (int i = 1; i <= k; i++)
                c = c * (n - k + i) / i;
            return c;
        }
        var bernstein = new double[degree + 1];
        for (int i = 0; i <= degree; i++)
            for (int j = 0; j <= i; j++)
                bernstein[i] += Choose(i, j) / Choose(degree, j) * power[j];
        double peak = Enumerable.Range(0, 20001).Max(i =>
        {
            double u = i / 20000.0, p = 1;
            for (int k = 0; k <= 24; k++)
                p *= u - k / 24.0;
            return Math.Abs(p);
        });
        double scale = 1e-3 / peak;
        Point3D[] poles = [.. Enumerable.Range(0, degree + 1).Select(i => P(-0.8 + 1.6 * i / degree, 1 + scale * bernstein[i], 5))];
        Shape side = global::Kerf.Construction.ShapeFactory.FromCurve(new global::Kerf.Geometry.BezierCurve3D(poles)).Value;
        var (largest, _) = global::Kerf.Construction.SectionDeviation.Measure(box, [side]);
        // 50 steps don't land on the waves' peaks, but see them well past any tolerance
        Assert.InRange(largest, 0.5e-3, 1.01e-3);
    }

    [Fact]
    public void A_face_is_taken_as_its_parameter_box_only_where_that_is_proved()
    {
        // A unit square in the plane z = 0 whose left side is a zigzag, x = 0 at every eighth of its parameter and 0.05 at
        // each sixteenth between: nine samples of each edge's curve on the surface, which decided whether a face was the
        // whole of its parameter box, saw it only at x = 0 and took the face as the box, so a point in a tooth of the zigzag,
        // off the face, was measured nought from it (decision 2913)
        const double h = 0.05;
        Point3D[] teeth = [.. Enumerable.Range(0, 17).Select(i => P(i % 2 == 1 ? h : 0, 1 - i / 16.0))];
        double[] knots = [.. Enumerable.Range(0, 17).Select(i => i / 16.0)];
        int[] multiplicities = [.. Enumerable.Range(0, 17).Select(i => i == 0 || i == 16 ? 2 : 1)];
        var zigzag = new global::Kerf.Geometry.BSplineCurve3D(teeth, knots, multiplicities, 1);
        Shape square = global::Kerf.Construction.ShapeFactory.FromPlane(new global::Kerf.Geometry.Plane3D(),
            global::Kerf.Construction.ShapeFactory.FromEdges([
                global::Kerf.Construction.ShapeFactory.Line(P(0, 0), P(1, 0)).Value,
                global::Kerf.Construction.ShapeFactory.Line(P(1, 0), P(1, 1)).Value,
                global::Kerf.Construction.ShapeFactory.Line(P(1, 1), P(0, 1)).Value,
                global::Kerf.Construction.ShapeFactory.FromCurve(zigzag).Value]).Value).Value;
        Assert.False(global::Kerf.Construction.SectionDeviation.CoversItsBox(square.Faces()[0]));
        // Halfway into the second tooth, level with its tip: nearest the tooth's sides, (h/32)/√(h² + 1/256) from each
        Point3D inTooth = P(h / 2, 1 - 1 / 16.0);
        double expected = h / 32 / Math.Sqrt(h * h + 1 / 256.0);
        var (largest, section) = global::Kerf.Construction.SectionDeviation.Measure(square, [global::Kerf.Construction.ShapeFactory.VertexAt(inTooth)]);
        Assert.Equal(0, section);
        Assert.True(Math.Abs(largest - expected) <= 1e-9, $"measured {largest:G6}, {expected:G6} from the face");
    }

    [Fact]
    public void A_sweeps_sides_are_taken_as_their_parameter_boxes()
    {
        // The proof that a face is its whole box must still find a sweep's sides, or the measure asks the classifier of each
        // and costs many times what it did (decision 2917's star sweep); the caps aren't
        var line = HandleLine();
        var handle = (Part)Sweep(HandleSections(line), line, new ModelSweepOptions { Multisection = true }).Value.Shape;
        var faces = handle.Faces().ToList();
        int whole = faces.Count(f => global::Kerf.Construction.SectionDeviation.CoversItsBox(f));
        Assert.Equal(faces.Count - 2, whole);
    }

    [Fact]
    public void A_fault_set_inside_another_puts_the_outer_one_back()
    {
        // The test seam restores what was set before it, not nothing, so a use inside another leaves the outer in force
        var line = HandleLine();
        Shape swept = Sweep(line.PlacementAt(0) * new Circle(1), line).Value.Shape;
        Shape[] sections = [line.PlacementAt(0) * new Circle(1)];
        using (global::Kerf.Construction.SectionDeviation.FailWith(new InvalidOperationException("outer")))
        {
            using (global::Kerf.Construction.SectionDeviation.FailWith(new InvalidOperationException("inner")))
                Assert.Equal("inner", Assert.Throws<InvalidOperationException>(() => global::Kerf.Construction.SectionDeviation.Measure(swept, sections)).Message);
            Assert.Equal("outer", Assert.Throws<InvalidOperationException>(() => global::Kerf.Construction.SectionDeviation.Measure(swept, sections)).Message);
        }
        Assert.Equal(0, global::Kerf.Construction.SectionDeviation.Measure(swept, sections).Section);
    }

    // A path up the z axis from (5, 5, 0), away from the origin, a circle of radius 1 round its start, and a guide from
    // (6, 5, 0) leaving it at a slope of 1 in 10
    private static (global::Kerf.Engine.Construction.Api.MakePipeShell Pipe, Wire Circle) ContactOnBorder(bool curvilinear, Wire? guide = null)
    {
        var pipe = new global::Kerf.Engine.Construction.Api.MakePipeShell(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(5, 5, 0), P(5, 5, 10)).Value]).Value);
        pipe.SetMode(guide ?? ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(6, 5, 0), P(7, 5, 10)).Value]).Value, curvilinear,
                     global::Kerf.Engine.Construction.Filling.TypeOfContact.ContactOnBorder);
        return (pipe, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(5, 5, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 1)).Value]).Value);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_section_kept_on_its_border_is_sized_by_the_guide(bool curvilinear)
    {
        // The guide is 1 + z/10 from the path, so the circle grows to it: a cone frustum of radii 1 and 2, 10 high,
        // π·10·(1 + 2 + 4)/3. By the plane normal to the path, the section was sized by its distance from the origin, as
        // OCCT's trihedron never kept its point on the guide (decision 2913)
        var (pipe, circle) = ContactOnBorder(curvilinear);
        pipe.Add(circle);
        pipe.Build();
        Assert.True(pipe.IsDone, pipe.GetStatus().ToString());
        Assert.True(pipe.MakeSolid());
        Shape cone = pipe.Shape();
        Assert.True(Math.Abs(cone.Volume - 70 * Math.PI / 3) <= 1e-4 * 70 * Math.PI / 3, $"{cone.Volume} against {70 * Math.PI / 3}");
    }

    [Fact]
    public void A_guide_kept_in_contact_on_its_border_takes_one_section()
    {
        // OCCT kept only the last section added, so a second given wasn't swept through, and nothing said so
        var (pipe, circle) = ContactOnBorder(true);
        pipe.Add(circle);
        var refused = Assert.ThrowsAny<Exception>(() => pipe.Add(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(5, 5, 5), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 1.5)).Value]).Value));
        Assert.Contains("takes one section", refused.Message, StringComparison.Ordinal);
        Assert.Equal("engine.construction-error", global::Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(refused).Code.Value);
    }

    [Fact]
    public void A_guide_that_misses_the_sections_plane_is_refused_with_its_reason()
    {
        // A guide in the plane z = -1, which the section's plane, z = 0, doesn't meet: OCCT took the guide's point there as
        // the origin, then failed the build with a plane said not to meet the guide (decision 2913)
        var (pipe, circle) = ContactOnBorder(false, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, -1), P(10, 0, -1)).Value]).Value);
        var refused = Assert.ThrowsAny<Exception>(() => pipe.Add(circle));
        Assert.Contains("guide doesn't cross the plane", refused.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(true, 3.0)]
    [InlineData(true, 0.5)]
    [InlineData(false, 3.0)]
    [InlineData(false, 0.5)]
    public void A_section_kept_on_its_border_must_touch_its_guide(bool curvilinear, double from)
    {
        // A circle of radius 1 and a guide parallel to the path, 3 or 0.5 from it: the section is sized by the guide's
        // distance relative to where it starts, so it stays the circle given, its border 2 or 0.5 off the guide all along.
        // OCCT failed the first, IsDone false and the contact said to be impossible, and built the second (decision 2913)
        var (pipe, circle) = ContactOnBorder(curvilinear, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(5 + from, 5, 0), P(5 + from, 5, 10)).Value]).Value);
        var refused = Assert.ThrowsAny<Exception>(() => pipe.Add(circle));
        Assert.Contains("must touch the guide where it is placed, but it is " + (from - 1 > 0 ? "2" : "0.5") + " from it", refused.Message, StringComparison.Ordinal);
        Assert.Equal("engine.construction-error", global::Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(refused).Code.Value);
    }

    [Fact]
    public void A_face_the_other_way_round_isnt_taken_as_its_box()
    {
        // The unit square's wire reversed, inside false: the plane all but the square, whose rim is the square's, so the
        // curves alone prove only that the face is the box or all but it, and the box's centre, 0.5 from the face, was
        // measured nought (decision 2913, round 2)
        var plane = new global::Kerf.Geometry.Plane3D();
        Shape patch = new global::Kerf.Engine.Construction.Api.MakeFace(plane, 0, 1, 0, 1).Face();
        Wire rim = patch.Faces()[0].OuterWire().Value;
        Shape rest = new global::Kerf.Engine.Construction.Api.MakeFace(plane, (Wire)rim.Reversed(), false).Face();
        Assert.True(global::Kerf.Construction.SectionDeviation.CoversItsBox(patch.Faces()[0]));
        Assert.False(global::Kerf.Construction.SectionDeviation.CoversItsBox(rest.Faces()[0]));
        var (largest, _) = global::Kerf.Construction.SectionDeviation.Measure(rest, [global::Kerf.Construction.ShapeFactory.VertexAt(P(0.5, 0.5))]);
        Assert.True(Math.Abs(largest - 0.5) <= 1e-9, $"measured {largest:G6}");
    }

    // A circle of radius 0.5 round the path's start, half its distance from the guide
    private static Wire HalfCircle() => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(5, 5, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 0.5)).Value]).Value;

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_refused_section_leaves_the_builder_as_it_was(bool curvilinear)
    {
        // The circle of radius 0.5 is 0.5 from the guide, and is refused; the circle of radius 1, touching it, is then the
        // one section, and sweeps the frustum 70π/3. The refused one was kept, so the second was refused as a second
        // section, and a build without it made a sweep with no law to keep it to the guide (decision 2913, round 2)
        var (pipe, circle) = ContactOnBorder(curvilinear);
        Assert.Contains("it is 0.5 from it", Assert.ThrowsAny<Exception>(() => pipe.Add(HalfCircle())).Message, StringComparison.Ordinal);
        pipe.Add(circle);
        pipe.Build();
        Assert.True(pipe.IsDone, pipe.GetStatus().ToString());
        Assert.True(pipe.MakeSolid());
        Shape frustum = pipe.Shape();
        Assert.True(Math.Abs(frustum.Volume - 70 * Math.PI / 3) <= 1e-4 * 70 * Math.PI / 3, $"{frustum.Volume} against {70 * Math.PI / 3}");
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_build_after_a_refused_section_has_no_section(bool curvilinear)
    {
        var (pipe, _) = ContactOnBorder(curvilinear);
        Assert.ThrowsAny<Exception>(() => pipe.Add(HalfCircle()));
        Assert.ThrowsAny<Exception>(() => pipe.Build());
        Assert.False(pipe.IsDone);
    }

    [Theory]
    [InlineData(true, 1.0, "passes up to")]
    [InlineData(false, 1.0, "passes up to")]
    [InlineData(true, 3.0, "couldn't be built: an edge along it")]
    public void A_circle_kept_on_a_parallel_guide_is_refused_where_it_strays(bool curvilinear, double radius, string why)
    {
        // A guide parallel to the path, as far from it as the circle's radius: the sweep ought to be the cylinder, but the
        // contact's turn about the path is free for a circle and comes out uneven. Of radius 1, the fitted surface strayed
        // from the guide by up to 0.38 between its spans and was built with nothing said; of radius 3, by curvilinear
        // equivalence, an edge couldn't be made, and only the member's name was given (decision 2913, round 2)
        var (pipe, _) = ContactOnBorder(curvilinear, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(5 + radius, 5, 0), P(5 + radius, 5, 10)).Value]).Value);
        pipe.Add(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(5, 5, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), radius)).Value]).Value);
        var refused = Assert.ThrowsAny<Exception>(() => pipe.Build());
        Assert.Contains(why, refused.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_section_kept_on_its_border_is_checked_against_the_tolerance_it_is_built_to()
    {
        // 2e-4 from its guide: within a tolerance of 1e-3 when added, beyond the 1e-4 it is then built to
        var (pipe, circle) = ContactOnBorder(true, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(6.0002, 5, 0), P(7.0002, 5, 10)).Value]).Value);
        pipe.SetTolerance(1e-3);
        pipe.Add(circle);
        pipe.SetTolerance(1e-4);
        var refused = Assert.ThrowsAny<Exception>(() => pipe.Build());
        Assert.Contains("must touch the guide where it is placed, but it is 0.0002 from it", refused.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_sweep_that_doesnt_keep_to_its_guide_is_refused(bool curvilinear)
    {
        // A guide straight up to z = 5, then bent out to (8, 5, 10): the circle ought to stay of radius 1 to z = 5 and then
        // grow to 3, but its size is fitted to samples of the guide's distance, which smooths the corner away; by the plane
        // it missed the true contact circles by 6.2e-4 to 0.242, against a tolerance of 1e-4, and was built with nothing
        // said (decision 2913, round 2)
        var (pipe, circle) = ContactOnBorder(curvilinear, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(6, 5, 0), P(6, 5, 5)).Value, ShapeFactory.Line(P(6, 5, 5), P(8, 5, 10)).Value]).Value);
        pipe.Add(circle);
        var refused = Assert.ThrowsAny<Exception>(() => pipe.Build());
        Assert.Contains("passes up to", refused.Message, StringComparison.Ordinal);
        Assert.False(pipe.IsDone);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_section_partway_along_a_cornered_guide_is_refused_in_words(bool curvilinear)
    {
        // The same guide, the circle at z = 5, at its corner: by curvilinear equivalence the sweep failed with only the name
        // of the member that couldn't make an edge (decision 2913, round 2)
        var pipe = new global::Kerf.Engine.Construction.Api.MakePipeShell(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(5, 5, 0), P(5, 5, 10)).Value]).Value);
        pipe.SetMode(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(6, 5, 0), P(6, 5, 5)).Value, ShapeFactory.Line(P(6, 5, 5), P(8, 5, 10)).Value]).Value, curvilinear,
                     global::Kerf.Engine.Construction.Filling.TypeOfContact.ContactOnBorder);
        pipe.Add(ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(5, 5, 5), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), 1)).Value]).Value);
        var refused = Assert.ThrowsAny<Exception>(() => pipe.Build());
        Assert.Contains("The sweep kept in contact with its guide", global::Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(refused).Message, StringComparison.OrdinalIgnoreCase);
    }

    // A helix of radius 1 round the path, two turns over its 10
    private static Wire HelixGuide() => ShapeFactory.FromEdgesInAnyOrder([new Helix(5, 10, 1, P(5, 5, 0)).Edge]).Value;

    [Fact]
    public void A_circle_kept_on_a_helix_by_its_length_is_built()
    {
        // The circle of radius 1 on a helix of radius 1 sweeps the cylinder, 10π, within 9.2e-6 of the guide; the quick
        // measure read 9.8e-5 against the tolerance of 1e-4, so a less lucky grid would have refused it: a figure past the
        // tolerance is measured exactly before the sweep is refused (decision 2913, round 3)
        var (pipe, circle) = ContactOnBorder(true, HelixGuide());
        // A tolerance of 5e-5, which the quick measure's 9.8e-5 is past and the exact one's 9.2e-6 within
        pipe.SetTolerance(5e-5);
        pipe.Add(circle);
        pipe.Build();
        Assert.True(pipe.IsDone, pipe.GetStatus().ToString());
        Assert.True(pipe.MakeSolid());
        Shape cylinder = pipe.Shape();
        Assert.True(Math.Abs(cylinder.Volume - 10 * Math.PI) <= 1e-4 * 10 * Math.PI, $"{cylinder.Volume} against {10 * Math.PI}");
    }

    [Fact]
    public void A_circle_kept_on_a_helix_by_the_plane_is_refused()
    {
        // By the plane normal to the path the same circle strays, as along a parallel guide (decision 2913, round 3)
        var (pipe, circle) = ContactOnBorder(false, HelixGuide());
        pipe.Add(circle);
        Assert.Contains("passes up to", Assert.ThrowsAny<Exception>(() => pipe.Build()).Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_narrow_bump_on_the_guide_is_refused(bool curvilinear)
    {
        // A bump 0.3 out between z = 6.42 and 6.48, between the size law's 21 samples and the measure's 33: the sweep smooths
        // it away, and is still refused when the samples past the tolerance are measured exactly (decision 2913, round 3)
        var (pipe, circle) = ContactOnBorder(curvilinear, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(6, 5, 0), P(6, 5, 6.42)).Value, ShapeFactory.Line(P(6, 5, 6.42), P(6.3, 5, 6.45)).Value,
                                                                    ShapeFactory.Line(P(6.3, 5, 6.45), P(6, 5, 6.48)).Value, ShapeFactory.Line(P(6, 5, 6.48), P(6, 5, 10)).Value]).Value);
        pipe.Add(circle);
        Assert.Contains("passes up to", Assert.ThrowsAny<Exception>(() => pipe.Build()).Message, StringComparison.Ordinal);
    }
}
