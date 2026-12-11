// Patch (decisions 87003 to 87006) and Operations.Enclose (decision 87007): the variant sweep of lane PA's brief, each
// patch measured by the test itself (its face's validity, area, and how far the face's boundary is from the loop), the
// refusals by code, the scales, the threads, and collapsed corners used downstream (Enclose, a Boolean cut, an offset and a
// mesh: the review's ruling 3, which sent two- and three-sided loops to the plate when the offset refused them).
using System.Collections.Concurrent;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Objects;

public class PatchTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Edge Line(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    private static Edge Spline(params Point3D[] points) => new Spline(points).Edges()[0];

    private static Point3D S(Point3D p, double scale) => new(p.X * scale, p.Y * scale, p.Z * scale);

    private static List<Edge> Square(double size = 10) =>
        [Line(P(0, 0, 0), P(size, 0, 0)), Line(P(size, 0, 0), P(size, size, 0)), Line(P(size, size, 0), P(0, size, 0)), Line(P(0, size, 0), P(0, 0, 0))];

    private static Edge Circle(double r, double z = 0) => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), r)).Value;

    // Splines round a star of n points on a circle of radius 5, each bowed up and out between them
    private static List<Edge> SplineLoop(int n, double scale = 1)
    {
        var edges = new List<Edge>();
        for (int i = 0; i < n; i++)
        {
            double a = 2 * Math.PI * i / n, b = 2 * Math.PI * (i + 1) / n, m = (a + b) / 2;
            edges.Add(Spline(S(P(5 * Math.Cos(a), 5 * Math.Sin(a), 0), scale), S(P(6 * Math.Cos(m), 6 * Math.Sin(m), 1.5 + 0.3 * i), scale),
                             S(P(5 * Math.Cos(b), 5 * Math.Sin(b), 0), scale)));
        }
        return edges;
    }

    // Lines round a pentagon of radius 5 * scale, its corners up and down by 1.5 * scale: a plate (five sides, not planar)
    private static List<Edge> Pentagon(double scale = 1)
    {
        var corners = Enumerable.Range(0, 5).Select(i => S(P(5 * Math.Cos(2 * Math.PI * i / 5), 5 * Math.Sin(2 * Math.PI * i / 5), i % 2 == 0 ? 1.5 : -1.5 + 0.5 * i), scale)).ToList();
        return [.. Enumerable.Range(0, 5).Select(i => Line(corners[i], corners[(i + 1) % 5]))];
    }

    // How far the face's boundary is from the loop, measured here: each loop edge's points to the nearest face edge
    private static double Off(Face face, IEnumerable<Edge> loop)
    {
        var faceEdges = face.Edges().Where(e => !e.IsDegenerate).ToList();
        double largest = 0;
        foreach (var edge in loop)
        {
            var curve = edge.ToCurve();
            for (int k = 0; k <= 40; k++)
            {
                var p = curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / 40);
                largest = Math.Max(largest, faceEdges.Min(f => f.DistanceTo(p)));
            }
        }
        return largest;
    }

    private static Face FaceOf(Patch patch) => patch.Faces().Single();

    private void Say(string name, Patch patch) =>
        output.WriteLine(FormattableString.Invariant($"{name}: {patch.Report.Construction}, {patch.Report.Sides} sides, deviation {patch.Report.Deviation:G3}, tolerance {patch.Report.Tolerance:G3}, angle {patch.Report.TangentAngle?.Degrees:G3}, area {FaceOf(patch).Area:R}"));

    // ---- The sweep ----

    [Fact]
    public void A_planar_square_is_an_exact_plane()
    {
        var made = Patch.Make(Square().Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Empty(made.Diagnostics);
        var patch = made.Value;
        Say("square", patch);
        Assert.Equal(PatchConstruction.Plane, patch.Report.Construction);
        Assert.Equal(4, patch.Report.Sides);
        Assert.Equal(100, FaceOf(patch).Area, 9);
        Assert.True(patch.Report.Deviation <= 1e-12);
        Assert.True(FaceOf(patch).Validate().IsValid);
        Assert.Equal(4, patch.Report.Edges.Length);
        Assert.All(patch.Report.Edges, e => Assert.Null(e.TangentTo));
    }

    [Fact]
    public void A_planar_circle_is_an_exact_plane()
    {
        var patch = new Patch([Circle(5)]);
        Say("circle", patch);
        Assert.Equal(PatchConstruction.Plane, patch.Report.Construction);
        Assert.Equal(1, patch.Report.Sides);
        Assert.Equal(25 * Math.PI, FaceOf(patch).Area, 9);
        Assert.True(Off(FaceOf(patch), [Circle(5)]) <= 1e-9);
    }

    [Fact]
    public void A_saddle_of_four_lines_is_a_Coons_patch_on_them_exactly()
    {
        Edge[] saddle = [Line(P(0, 0, 0), P(10, 0, 5)), Line(P(10, 0, 5), P(10, 10, 0)), Line(P(10, 10, 0), P(0, 10, 5)), Line(P(0, 10, 5), P(0, 0, 0))];
        // Given out of order and either way round
        var patch = new Patch([saddle[2], saddle[0].Reversed(), saddle[3], saddle[1]]);
        Say("saddle", patch);
        Assert.Equal(PatchConstruction.Coons, patch.Report.Construction);
        Assert.Equal(4, patch.Report.Sides);
        Assert.True(patch.Report.Deviation <= 1e-12);
        Assert.True(Off(FaceOf(patch), saddle) <= 1e-12);
        Assert.True(FaceOf(patch).Validate().IsValid);
        // The hyperbolic paraboloid through the four corners: its middle at (5, 5, 2.5)
        Assert.True(FaceOf(patch).DistanceTo(P(5, 5, 2.5)) <= 1e-12);
    }

    [Fact]
    public void A_loop_of_four_splines_is_a_Coons_patch_on_them_exactly()
    {
        var loop = SplineLoop(4);
        var made = Patch.Make(loop.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Assert.Empty(made.Diagnostics);
        var patch = made.Value;
        Say("spline4", patch);
        Assert.Equal(PatchConstruction.Coons, patch.Report.Construction);
        Assert.Equal(4, patch.Report.Sides);
        Assert.True(patch.Report.Deviation <= 1e-12, $"{patch.Report.Deviation}");
        Assert.True(Off(FaceOf(patch), loop) <= 1e-12);
        Assert.True(FaceOf(patch).Validate().IsValid);
    }

    [Fact]
    public void A_non_planar_pentagon_of_lines_is_a_plate_within_its_tolerance()
    {
        var loop = Pentagon();
        var made = Patch.Make(loop.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        var patch = made.Value;
        Say("pentagon", patch);
        Assert.Equal(PatchConstruction.Plate, patch.Report.Construction);
        Assert.Equal(5, patch.Report.Sides);
        Assert.Equal(1e-4, patch.Report.Tolerance);
        Assert.True(patch.Report.Deviation <= 1e-4);
        Assert.True(Off(FaceOf(patch), loop) <= 1e-4);
        Assert.True(FaceOf(patch).Validate().IsValid);
        // Off by more than the edges' own tolerance, if it is: said, with the figure
        if (patch.Report.Deviation > 1e-7)
        {
            var raised = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchToleranceRaised);
            Assert.True(raised.TryGetValue("largest", out var largest) && largest == patch.Report.Deviation);
        }
    }

    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    public void Loops_of_three_and_five_splines_whose_plates_bulge_are_refused(int sides)
    {
        // The kernel's plate through these curved boundaries bulges far out of them (three sides: some 44 mm up, from a
        // loop 2 mm high), its boundary exact all the while (decision 87005): refused, never returned. Three sides go to the
        // plate, not a Coons patch with a collapsed corner, which an offset can't cross (ruling 3, decision 87004)
        var made = Patch.Make(SplineLoop(sides).Select(e => (IShape)e));
        Assert.False(made.IsSuccess);
        output.WriteLine($"spline{sides}: {made.Error!.Message}");
        Assert.Equal(ModelingDiagnostics.PatchStrays, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("distance", out var d) && made.Error.TryGetValue("extent", out var extent) && d > extent);
    }

    [Fact]
    public void A_swept_tubes_open_end_closes_with_a_plane_and_encloses()
    {
        // A tube swept along an arc, open at both ends: each end's circle is patched with a plane, and the three sewn
        var path = new CenterArc(P(0, 0, 0), 30, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var frame = Frame3D.At(P(30, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0));
        var tube = Sweeps.Sweep(Wire.FromEdges([Circle(4)]).Value.Moved(Placement.FromFrame(frame)), Wire.FromEdges([path.Edges()[0]]).Value).Value.Shape;
        var sheet = tube.SubShapes<Face>().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        output.WriteLine($"tube: {tube.Type}, {sheet.Count} faces");
        var ends = sheet.SelectMany(f => f.SubShapes<Edge>().Where(e => !e.IsDegenerate && !e.IsSeam(f))).GroupBy(e => e, ShapeComparer<Edge>.Same)
                        .Where(g => g.Count() == 1).Select(g => g.Key).ToList();
        Assert.Equal(2, ends.Count);
        var caps = ends.Select(e => new Patch([e])).ToList();
        foreach (var cap in caps)
        {
            Say("tube end", cap);
            Assert.Equal(PatchConstruction.Plane, cap.Report.Construction);
            Assert.Equal(16 * Math.PI, FaceOf(cap).Area, 9);
        }
        var solid = Enclose([.. sheet.Select(f => (IShape)f), .. caps]);
        Assert.True(solid.IsSuccess, string.Join("; ", solid.Diagnostics));
        // A torus's quarter: π r² · (π R / 2)
        Assert.Equal(16 * Math.PI * Math.PI * 30 / 2, solid.Value.Volume, 6);
        Assert.True(solid.Value.IsValid);
    }

    // A closed spline through eight points on a circle of radius 10 at height z, bent or waved
    private static Edge Ring(double z, Func<double, double, double> height) => new Spline(Enumerable.Range(0, 8).Select(k =>
        P(10 * Math.Cos(k * Math.PI / 4), 10 * Math.Sin(k * Math.PI / 4), z + height(10 * Math.Cos(k * Math.PI / 4), 10 * Math.Sin(k * Math.PI / 4)))), periodic: true).Edges()[0];

    [Fact]
    public void A_lofted_tubes_open_ends_close_with_planes_and_enclose()
    {
        // A sheet lofted between two rings, each end patched by a plane and sewn into a solid: the ends are alike, so its
        // volume is the ring's area times the height
        Edge low = Ring(0, (_, _) => 0), high = Ring(20, (_, _) => 0);
        var loft = Sweeps.Loft([Wire.FromEdges([low]).Value, Wire.FromEdges([high]).Value], new LoftOptions { MakeSolid = false }).Value.Shape;
        var caps = new[] { low, high }.Select(e => new Patch([e])).ToList();
        foreach (var cap in caps)
        {
            Say("loft end", cap);
            Assert.Equal(PatchConstruction.Plane, cap.Report.Construction);
        }
        var solid = Enclose([loft, .. caps]);
        Assert.True(solid.IsSuccess, string.Join("; ", solid.Diagnostics));
        Assert.True(solid.Value.IsValid);
        output.WriteLine(FormattableString.Invariant($"loft solid volume {solid.Value.Volume:R}, ring area {FaceOf(caps[0]).Area:R}"));
        Assert.Equal(FaceOf(caps[0]).Area * 20, solid.Value.Volume, 1e-3);
    }

    [Fact]
    public void A_lofted_tubes_waved_end_whose_plate_bulges_is_refused()
    {
        // A lofted tube's end of a space curve: the kernel's plate through a ring waved ±2 up and down (a saddle) has its middle near 7 mm up, where any surface
        // the ring bounds evenly is at 0 (a thin-plate spline through it: 0): refused, never returned
        var made = Patch.Make([Ring(0, (x, y) => 2 * (x * x - y * y) / 100)]);
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchStrays, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("distance", out var d) && d > 1);
    }

    [Fact]
    public void A_shelled_boxs_open_top_closes_with_a_plane_and_encloses()
    {
        Part box = new Box(20, 20, 10);
        var top = box.Faces().MaxBy(f => f.Center().Z);
        var open = box.Faces().Where(f => !f.IsSame(top)).ToList();
        // The open top's edges, taken from the walls: the edges on one face only
        var rim = open.SelectMany(f => f.Edges()).GroupBy(e => e, ShapeComparer<Edge>.Same).Where(g => g.Count() == 1).Select(g => g.Key).ToList();
        Assert.Equal(4, rim.Count);
        var lid = new Patch([.. rim.Select(e => (IShape)e)]);
        Say("box top", lid);
        Assert.Equal(PatchConstruction.Plane, lid.Report.Construction);
        Assert.Equal(400, FaceOf(lid).Area, 9);
        var solid = Enclose([.. open.Select(f => (IShape)f), lid]);
        Assert.True(solid.IsSuccess, string.Join("; ", solid.Diagnostics));
        Assert.Equal(4000, solid.Value.Volume, 6);

        // The cup Offset makes of the box, open at the top: its two rims are two loops, so patched one at a time
        Part cup = Offset(box, -1.5, new ModelOffsetOptions { Openings = [top] }).Value;
        var free = cup.Faces().SelectMany(f => f.Edges()).GroupBy(e => e, ShapeComparer<Edge>.Same).Where(g => g.Count() == 1).ToList();
        Assert.Empty(free);   // the cup is closed: its open top is a rim face, nothing to patch
        var both = Patch.Make([.. cup.Faces().MaxBy(f => f.Center().Z).Edges().Select(e => (IShape)e)]);
        Assert.Equal(ModelingDiagnostics.PatchNotOneLoop, both.Error!.Code);
    }

    [Fact]
    public void A_hole_in_a_plane_patched_tangent_to_it_is_a_plane()
    {
        // A plate with a square hole; the hole patched tangent to the plate's face, along the hole's edges, its own
        Part plate = new Box(40, 40, 2) - new Box(10, 10, 2);
        var face = plate.Faces().Where(f => f.ToSurface().Value.TryGetPlane(out var pl) && Math.Abs(pl.Axis.Direction.Z) > 0.5).MaxBy(f => f.Center().Z);
        var hole = face.InnerWires().Single().Edges().ToList();
        var made = Patch.Make([.. hole.Select(e => (IShape)e)], new PatchOptions { TangentTo = [face] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("hole", made.Value);
        Assert.Equal(PatchConstruction.Plane, made.Value.Report.Construction);
        Assert.Equal(0, made.Value.Report.TangentAngle!.Value.Degrees, 9);
        Assert.All(made.Value.Report.Edges, e => { Assert.True(e.TangentTo!.Value.IsSame(face)); Assert.Equal(PatchTangentMatch.Same, e.Match); });
        // The same edges' copies match by geometry, and the report says so
        var copies = hole.Select(e => ShapeFactory.Line(e.FirstVertex.Point, e.LastVertex.Point).Value).ToList();
        var matched = new Patch([.. copies.Select(e => (IShape)e)], new PatchOptions { TangentTo = [face] });
        Assert.All(matched.Report.Edges, e => Assert.Equal(PatchTangentMatch.Coincident, e.Match));
    }

    [Fact]
    public void A_wing_tangent_to_a_cylinder_along_its_seam_is_a_plane_or_a_plate()
    {
        Part cylinder = new Cylinder(5, 10);
        var side = cylinder.Faces().Single(f => f.ToSurface().Value.TryGetCylinder(out _));
        var seam = side.Edges().Single(e => e.IsSeam(side));
        Point3D a = seam.FirstVertex.Point, b = seam.LastVertex.Point;
        // The plane tangent to the cylinder along its seam, out to one side
        var off = new Vector3D(0, 10, 0);
        Edge[] flat = [seam, Line(b, b + off), Line(b + off, a + off), Line(a + off, a)];
        var plane = new Patch([.. flat.Select(e => (IShape)e)], new PatchOptions { TangentTo = [side] });
        Say("wing", plane);
        Assert.Equal(PatchConstruction.Plane, plane.Report.Construction);
        Assert.True(plane.Report.TangentAngle!.Value.Degrees <= 1e-6);
        // Its far edge bowed out: a plate, tangent along the seam
        var mid = new Point3D((a.X + b.X) / 2, (a.Y + b.Y) / 2, (a.Z + b.Z) / 2) + off + new Vector3D(1.5, 0, 0);
        Edge[] bowed = [seam, Line(b, b + off), Spline(b + off, mid, a + off), Line(a + off, a)];
        var made = Patch.Make([.. bowed.Select(e => (IShape)e)], new PatchOptions { TangentTo = [side], AngularTolerance = Angle.FromDegrees(0.05) });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("bowed wing", made.Value);
        Assert.Equal(PatchConstruction.Plate, made.Value.Report.Construction);
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 0.05);
        Assert.True(made.Value.Report.Edges[0].Angle!.Value.Degrees <= 0.05);
        // At the default 0.01° the plate can't be made tangent enough along the seam: refused with its figure
        var tight = Patch.Make([.. bowed.Select(e => (IShape)e)], new PatchOptions { TangentTo = [side] });
        if (!tight.IsSuccess)
        {
            output.WriteLine(tight.Error!.Message);
            Assert.Equal(ModelingDiagnostics.PatchNotTangent, tight.Error!.Code);
        }
    }

    [Fact]
    public void A_cone_frustums_top_patched_tangent_to_its_side_is_a_plate()
    {
        Part cone = new Cone(10, 5, 10);
        var side = cone.Faces().Single(f => f.ToSurface().Value.TryGetCone(out _));
        var rim = side.Edges().Where(e => !e.IsSeam(side)).MaxBy(e => e.Center().Z);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [side] });
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("cone top", made.Value);
        Assert.Equal(PatchConstruction.Plate, made.Value.Report.Construction);
        Assert.True(made.Value.Report.TangentAngle!.Value.Degrees <= 0.01);
        // A dome above the rim, as a surface tangent to a 45° side must be
        var surface = FaceOf(made.Value).ToSurface().Value;
        var (u, v) = surface.Bounds;
        Assert.True(surface.Evaluate((u.Minimum + u.Maximum) / 2, (v.Minimum + v.Maximum) / 2).Z > rim.Center().Z + 1);
    }

    [Fact]
    public void A_reversed_wire_and_a_curve_object_are_read_by_their_edges()
    {
        // A wire's own direction doesn't matter: the loop is chained from its edges' ends
        var wire = Wire.FromEdges(SplineLoop(4)).Value;
        var forward = new Patch([wire]);
        var backward = new Patch([wire.Reversed()]);
        var curve = new Patch([new Curve([.. SplineLoop(4).Select(e => (Shape)e)])]);
        Assert.Equal(PatchConstruction.Coons, backward.Report.Construction);
        Assert.Equal(FaceOf(forward).Area, FaceOf(backward).Area, 9);
        Assert.Equal(FaceOf(forward).Area, FaceOf(curve).Area, 9);
        Assert.True(backward.Report.Deviation <= 1e-12 && curve.Report.Deviation <= 1e-12);
    }

    // ---- Refusals ----

    [Fact]
    public void A_cylinders_top_asked_tangent_to_its_side_fails_with_the_angle()
    {
        Part cylinder = new Cylinder(5, 10);
        var side = cylinder.Faces().Single(f => f.ToSurface().Value.TryGetCylinder(out _));
        var rim = side.Edges().Where(e => !e.IsSeam(side)).MaxBy(e => e.Center().Z);
        var made = Patch.Make([rim], new PatchOptions { TangentTo = [side] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchNotTangent, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("angle", out var angle) && angle > 80, $"{angle}");
        Assert.True(made.Error.TryGetValue("edge", out var edge) && edge == 1);
    }

    [Fact]
    public void A_box_top_asked_tangent_to_its_walls_fails_naming_its_corners()
    {
        Part box = new Box(20, 20, 10);
        var top = box.Faces().MaxBy(f => f.Center().Z);
        var walls = box.Faces().Where(f => Math.Abs(f.Center().Z) < 1e-9).ToList();
        Assert.Equal(4, walls.Count);
        var made = Patch.Make([.. top.Edges().Select(e => (IShape)e)], new PatchOptions { TangentTo = [.. walls] });
        Assert.False(made.IsSuccess);
        output.WriteLine(made.Error!.Message);
        Assert.Equal(ModelingDiagnostics.PatchCornerOverconstrained, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("angle", out var angle) && Math.Abs(angle - 90) < 1e-6);
        Assert.Contains("4 corners", made.Error.Message);
    }

    public static TheoryData<string> Refusals() => [.. RefusalCases.Keys];

    private static readonly Dictionary<string, (Func<List<Edge>> Loop, DiagnosticCode Code)> RefusalCases = new()
    {
        ["open"] = (() => Square().Take(3).ToList(), ModelingDiagnostics.PatchNotClosed),
        ["gap of 1e-5"] = (() => [.. Square().Take(3), Line(P(0, 10, 0), P(0, 1e-5, 0))], ModelingDiagnostics.PatchNotClosed),
        ["two loops"] = (() => [.. Square(), .. Square(5).Select(e => e.Moved(Placement.Translation(new Vector3D(20, 0, 0))))], ModelingDiagnostics.PatchNotOneLoop),
        ["branch"] = (() => [.. Square(), Line(P(0, 0, 0), P(-5, -5, 0))], ModelingDiagnostics.PatchNotOneLoop),
        ["bowtie"] = (() => [Line(P(0, 0, 0), P(10, 10, 0)), Line(P(10, 10, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 0, 0))], ModelingDiagnostics.PatchLoopCrosses),
        ["crossing in space"] = (() => [Spline(P(0, 0, 0), P(5, 5, 1), P(10, 10, 0)), Line(P(10, 10, 0), P(10, 0, 0)), Spline(P(10, 0, 0), P(5, 5, 1), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 0, 0))], ModelingDiagnostics.PatchLoopCrosses),
        ["turning back"] = (() => [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(5, 0, 0)), Line(P(5, 0, 0), P(5, 5, 0)), Line(P(5, 5, 0), P(0, 0, 0))], ModelingDiagnostics.PatchLoopCrosses),
        ["two coincident arcs"] = (() => [new ThreePointArc(P(0, 0, 0), P(5, 5, 0), P(10, 0, 0)).Edges()[0], new ThreePointArc(P(10, 0, 0), P(5, 5, 0), P(0, 0, 0)).Edges()[0]], ModelingDiagnostics.PatchDegenerate),
        ["collinear"] = (() => [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(20, 0, 0)), Spline(P(20, 0, 0), P(10, 1e-6, 0), P(0, 0, 0))], ModelingDiagnostics.PatchDegenerate),
        ["sliver"] = (() => [Spline(P(0, 0, 0), P(5, 2e-5, 0), P(10, 0, 0)), Spline(P(10, 0, 0), P(5, -2e-5, 0), P(0, 0, 0))], ModelingDiagnostics.PatchDegenerate),
    };

    [Theory]
    [MemberData(nameof(Refusals))]
    public void Loops_bounding_no_one_surface_are_refused_by_code(string name)
    {
        var (loop, code) = RefusalCases[name];
        var made = Patch.Make(loop().Select(e => (IShape)e));
        Assert.False(made.IsSuccess, name);
        output.WriteLine($"{name}: {made.Error!.Code} {made.Error.Message}");
        Assert.Equal(code, made.Error!.Code);
        Assert.NotEmpty(made.Error.Shapes);
        Assert.Throws<ModelingException>(() => new Patch(loop().Select(e => (IShape)e)));
    }

    [Fact]
    public void A_face_touching_no_edge_of_the_loop_is_refused()
    {
        Part box = new Box(20, 20, 10);
        var bottom = box.Faces().MinBy(f => f.Center().Z);
        var made = Patch.Make(Square().Select(e => (IShape)e.Moved(Placement.Translation(new Vector3D(100, 0, 0)))), new PatchOptions { TangentTo = [bottom] });
        Assert.Equal(ModelingDiagnostics.PatchTangentFace, made.Error!.Code);
    }

    [Fact]
    public void Arguments_wrong_on_their_own_throw()
    {
        Assert.Throws<ArgumentNullException>(() => new Patch(null!));
        Assert.Throws<ArgumentException>(() => new Patch([]));
        Assert.Throws<ArgumentException>(() => new Patch([new Box(1, 1, 1)]));
        Assert.Throws<ArgumentException>(() => new Patch(Square().Select(e => (IShape)e), new PatchOptions { Tolerance = 0 }));
        Assert.Throws<ArgumentException>(() => new Patch(Square().Select(e => (IShape)e), new PatchOptions { MaxDegree = 2 }));
        Assert.Throws<ArgumentException>(() => new Patch(Square().Select(e => (IShape)e), new PatchOptions { MaxSegments = 0 }));
    }

    // ---- Scales, gaps, threads ----

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void Coons_patches_are_exact_at_any_scale_and_their_tolerance_follows_the_size(double scale)
    {
        var loop = SplineLoop(4, scale);
        var patch = new Patch([.. loop.Select(e => (IShape)e)]);
        Say($"spline4 at {scale}", patch);
        Assert.Equal(PatchConstruction.Coons, patch.Report.Construction);
        Assert.True(scale < 1 ? patch.Report.Tolerance < 1e-6 : patch.Report.Tolerance == 1e-4, $"{patch.Report.Tolerance}");
        Assert.True(patch.Report.Deviation <= 1e-12 * scale * 10);
        Assert.True(FaceOf(patch).Validate().IsValid);
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void A_plate_at_any_scale_is_within_its_tolerance_or_refused_with_the_figure(double scale)
    {
        var made = Patch.Make(Pentagon(scale).Select(e => (IShape)e));
        if (made.IsSuccess)
        {
            Say($"pentagon at {scale}", made.Value);
            Assert.True(made.Value.Report.Deviation <= made.Value.Report.Tolerance);
            Assert.True(made.Value.Report.Tolerance <= 1e-5 * 20 * scale);
            Assert.True(Off(FaceOf(made.Value), Pentagon(scale)) <= made.Value.Report.Tolerance);
        }
        else
        {
            output.WriteLine($"pentagon at {scale}: {made.Error!.Message}");
            Assert.Equal(ModelingDiagnostics.PatchInexact, made.Error!.Code);
            Assert.True(made.Error.TryGetValue("deviation", out var d) && made.Error.TryGetValue("tolerance", out var t) && d > t);
        }
    }

    [Fact]
    public void A_gap_under_the_join_tolerance_is_closed_and_counted()
    {
        Edge[] loop = [Line(P(0, 0, 0), P(10, 0, 0)), Line(P(10, 0, 0), P(10, 10, 0)), Spline(P(10, 10, 0), P(5, 12, 1), P(0, 10, 0)), Line(P(0, 10, 0), P(0, 4e-7, 0))];
        var made = Patch.Make(loop.Select(e => (IShape)e));
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        Say("gap 4e-7", made.Value);
        Assert.True(made.Value.Report.Deviation is >= 1.9e-7 and <= 1e-4);
        Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.PatchToleranceRaised);
    }

    [Fact]
    public void Patches_made_on_sixteen_threads_are_the_same_as_one()
    {
        Patch One() => new([.. Pentagon().Select(e => (IShape)e)]);
        var first = One();
        var results = new ConcurrentBag<(double Area, double Deviation)>();
        Parallel.For(0, 32, new ParallelOptions { MaxDegreeOfParallelism = 16 }, _ =>
        {
            var p = One();
            results.Add((FaceOf(p).Area, p.Report.Deviation));
        });
        Assert.All(results, r => { Assert.Equal(FaceOf(first).Area, r.Area); Assert.Equal(first.Report.Deviation, r.Deviation); });
    }

    // ---- Two- and three-sided loops downstream (ruling 3) ----

    // A pillow: three corners, a three-sided surface above and below, and between each pair of their sides a two-sided one
    private static (List<Edge> Top, List<Edge> Bottom) PillowLoops()
    {
        Point3D[] corners = [P(10, 0, 0), P(-5, 8.66, 0), P(-5, -8.66, 0)];
        Edge Bowed(Point3D a, Point3D b, double z) => Spline(a, new Point3D((a.X + b.X) / 2 * 1.3, (a.Y + b.Y) / 2 * 1.3, z), b);
        return ([.. Enumerable.Range(0, 3).Select(i => Bowed(corners[i], corners[(i + 1) % 3], 3))],
                [.. Enumerable.Range(0, 3).Select(i => Bowed(corners[i], corners[(i + 1) % 3], -3))]);
    }

    [Fact]
    public void Collapsed_corners_enclose_cut_and_mesh_but_refuse_an_offset()
    {
        // The kernel's Coons patches of the pillow's loops, three sides and two, each with collapsed corners: they enclose a
        // valid solid that takes a cut and a closed mesh, but an offset refuses the point a collapsed corner makes. So
        // Patch sends two- and three-sided loops to the plate (ruling 3, decision 87004)
        var (top, bottom) = PillowLoops();
        var faces = new List<Face> { Surfaces.Coons(top).Value.Shape, Surfaces.Coons(bottom).Value.Shape };
        for (int i = 0; i < 3; i++)
            faces.Add(Surfaces.Coons([top[i], bottom[i]]).Value.Shape);
        Assert.Equal(2 + 3 * 2, faces.Sum(f => f.SubShapes<Edge>().Count(e => e.IsDegenerate)));
        var made = Enclose([.. faces.Select(f => (IShape)f)]);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics));
        var solid = made.Value;
        Assert.True(solid.IsValid);
        output.WriteLine(FormattableString.Invariant($"pillow volume {solid.Volume:R}"));

        var cut = solid - new Cylinder(2, 20);
        Assert.True(cut.IsValid);
        Assert.True(cut.Volume < solid.Volume && cut.Volume > solid.Volume * 0.5);
        var corner = solid - new Box(4, 4, 20).Moved(Placement.Translation(new Vector3D(10, 0, 0)));
        Assert.True(corner.IsValid && corner.Volume < solid.Volume);

        var mesh = solid.Shape.Mesh(new MeshOptions { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.3) });
        Assert.True(mesh.IsSuccess, string.Join("; ", mesh.Diagnostics));
        var points = mesh.Value.ToPointArray();
        var triangles = mesh.Value.ToPointTriangleArray();
        var sides = new Dictionary<(int, int), int>();
        double volume = 0;
        foreach (var t in triangles)
        {
            foreach (var (a, b) in new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
                sides[(a, b)] = sides.GetValueOrDefault((a, b)) + 1;
            Vector3D pa = points[t.A] - Point3D.Origin, pb = points[t.B] - Point3D.Origin, pc = points[t.C] - Point3D.Origin;
            volume += pa.Dot(pb.Cross(pc)) / 6;
        }
        Assert.All(sides, s => Assert.Equal(1, sides.GetValueOrDefault((s.Key.Item2, s.Key.Item1))));
        Assert.Equal(solid.Volume, Math.Abs(volume), solid.Volume * 1e-2);

        var grown = Offset(solid, 0.5);
        Assert.False(grown.IsSuccess);
        output.WriteLine(grown.Error!.Message);
        Assert.Contains(grown.Diagnostics, d => d.Code == new DiagnosticCode("offset.cone-apex"));
    }

    [Fact]
    public void Two_and_three_sided_loops_are_plates_not_collapsed_Coons_patches()
    {
        var (top, bottom) = PillowLoops();
        foreach (var loop in new[] { top, [top[0], bottom[0]] })
        {
            var made = Patch.Make(loop.Select(e => (IShape)e));
            output.WriteLine(made.IsSuccess ? $"{loop.Count} sides: {made.Value.Report.Construction}" : $"{loop.Count} sides: {made.Error!.Message}");
            // A plate, or the plate's bulge refused: never a Coons patch with a collapsed corner
            if (made.IsSuccess)
            {
                Assert.Equal(PatchConstruction.Plate, made.Value.Report.Construction);
                Assert.Equal(0, FaceOf(made.Value).SubShapes<Edge>().Count(e => e.IsDegenerate));
            }
            else
                Assert.Equal(ModelingDiagnostics.PatchStrays, made.Error!.Code);
        }
    }

    // ---- Enclose ----

    [Fact]
    public void Faces_that_dont_close_are_refused_with_the_free_edges()
    {
        Part box = new Box(20, 20, 10);
        var open = box.Faces().Skip(1).Select(f => (IShape)f).ToList();
        var made = Enclose(open);
        Assert.Equal(ModelingDiagnostics.EncloseOpen, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("count", out var count) && count == 4);
        Assert.Equal(4, made.Error.Shapes.Length);
    }

    [Fact]
    public void Enclose_given_no_faces_says_so()
    {
        var made = Enclose([Line(P(0, 0, 0), P(1, 0, 0))]);
        Assert.Equal(ModelingDiagnostics.NoFaces, made.Error!.Code);
        Assert.Throws<ArgumentNullException>(() => Enclose(null!));
    }
}
