// ASR re-review (round 3) attacks: each writes what it found; asserts are the honest outcome, so a failure is a finding.
using System.Diagnostics;
using System.Globalization;
using Kerf.Measurement;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

public class AsrRev2Tests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Patch BumpyPatch()
    {
        IShape[] loop =
        [
            new Bezier(P(0, 0, 0), P(3, 0, 1), P(7, 0, -1), P(10, 0, 0)),
            new Bezier(P(10, 0, 0), P(10, 3, 2), P(10, 7, 0.5), P(10, 10, 0)),
            new Bezier(P(10, 10, 0), P(7, 10, -1.5), P(3, 10, 1), P(0, 10, 0)),
            new Bezier(P(0, 10, 0), P(0, 7, 2), P(0, 3, -1), P(0, 0, 0)),
        ];
        return Patch.Make(loop, new PatchOptions { Tolerance = 0.01, MaxDegree = 3, MaxSegments = 2 }).Value;
    }

    private static string Brep(IShape shape)
    {
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportBrep(shape, stream).IsSuccess);
        return System.Text.Encoding.ASCII.GetString(stream.ToArray()).Replace("\r\n", "\n");
    }

    private static Result<ModelShape> FromBrep(string text) =>
        Importers.ImportBrep(new MemoryStream(System.Text.Encoding.ASCII.GetBytes(text)));

    private void Say(string what, Result<ShapeAssurance> v) =>
        output.WriteLine($"{what}: {v.Value} (step {v.Value.StepClass}); edges {v.Value.Edges.Length}; diags: {string.Join(" | ", v.Diagnostics)}");

    // R1: a compound of a solid and an STL mesh, written and read back as BRep (an import, settled by edges)
    [Fact]
    public void R1_compound_solid_and_mesh_import()
    {
        using var stl = new MemoryStream();
        Assert.True(Exporters3D.ExportStl(new Sphere(5), stl).IsSuccess);
        stl.Position = 0;
        var mesh = Importers.ImportStl(stl).Value;
        output.WriteLine($"mesh faces {mesh.Shape.SubShapes<Face>().Count()} edges {mesh.Shape.SubShapes<Edge>().Count()}");
        var box = new Box(10, 10, 10).Moved(Placement.Translation(new Vector3D(20, 0, 0)));
        var compound = new Assembly([box, mesh]);
        string text = Brep(compound);
        var read = FromBrep(text);
        output.WriteLine($"import ok {read.IsSuccess}; {string.Join("; ", read.Diagnostics)}");
        var shape = read.Value;
        output.WriteLine($"read faces {shape.Shape.SubShapes<Face>().Count()}; faces with a surface {shape.Shape.SubShapes<Face>().Count(f => f.ToSurface().IsSuccess)}; valid {shape.IsValid}");
        var v = shape.Verify();
        Say("box + mesh", v);
        Assert.NotEqual(AssuranceClass.Proved, v.Value.Class);
    }

    // R2: the margin on proved refutations. A fused pair's fitted section edges get their tolerance lowered under their
    // proved distance by a fraction; IsValid and Verify read
    [Fact]
    public void R2_margin_hides_proved_excess()
    {
        var fused = new Cylinder(5, 40).Add(new Cylinder(3, 40).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)).Moved(Placement.Translation(new Vector3D(1.3, 0, 0.4)))).Value;
        var v0 = fused.Verify().Value;
        var diag = fused.Bounds(false).Value.Diagonal;
        output.WriteLine($"fused verified {v0}; diag {diag:G6}; margin 1e-9*size {1e-9 * Math.Max(1, diag):G3}");
        var fitted = v0.Edges.Where(e => e.Distance.Basis == FigureBasis.Proved && e.Tolerance > 1e-7).OrderByDescending(e => e.Distance.Value).ToList();
        foreach (var e in fitted)
            output.WriteLine($"  edge tol {e.Tolerance:R} proved {e.Distance}");
        Assert.NotEmpty(fitted);
        var target = fitted[0];
        string text = Brep(fused);
        foreach (double ratio in new[] { 0.99, 0.9, 0.7, 0.5, 0.2, 0.05 })
        {
            double lowered = target.Distance.Value * ratio;
            string edited = ReplaceEdgeTolerance(text, target.Tolerance, lowered, out int hits);
            var shape = FromBrep(edited).Value;
            var v = shape.Verify();
            var mine = v.Value.Edges.Where(e => Math.Abs(e.Tolerance - lowered) <= 1e-12 * lowered).ToList();
            output.WriteLine($"ratio {ratio}: tol {lowered:G6} (edits {hits}); valid {shape.IsValid}; class {v.Value.Class}; edge {string.Join(",", mine.Select(m => m.Distance.ToString()))}; {string.Join(" | ", v.Diagnostics.Select(d => d.Code.Value + ":" + d.Message))}");
        }
    }

    private static string ReplaceEdgeTolerance(string text, double tolerance, double with, out int hits)
    {
        var lines = text.Split('\n');
        hits = 0;
        for (int i = 0; i + 1 < lines.Length; i++)
        {
            if (lines[i] != "Ed")
                continue;
            var parts = lines[i + 1].Split(' ', StringSplitOptions.RemoveEmptyEntries);
            double t = double.Parse(parts[0], CultureInfo.InvariantCulture);
            if (Math.Abs(t - tolerance) <= 1e-9 * tolerance)
            {
                parts[0] = with.ToString("R", CultureInfo.InvariantCulture);
                lines[i + 1] = " " + string.Join(" ", parts);
                hits++;
            }
        }
        return string.Join("\n", lines);
    }

    // R3: an assembly of a patch scaled: are the child's figures scaled too?
    [Fact]
    public void R3_assembly_scaled_children_figures()
    {
        var patch = BumpyPatch();
        double dev = patch.Assurance.Faces[0].Deviation.Value;
        var assembly = new Assembly([patch]);
        var big = assembly.Scaled(1000);
        var child = big.Children[0];
        output.WriteLine($"patch {patch.Assurance} dev {dev:G6}; assembly {assembly.Assurance}; scaled assembly {big.Assurance} faces {string.Join(",", big.Assurance.Faces)}");
        output.WriteLine($"scaled child {child.GetType().Name} {child.Assurance}; faces {string.Join(",", child.Assurance.Faces)}; tolerances {string.Join(",", child.Assurance.Tolerances)}");
        var cv = child.Verify();
        Say("scaled child verified", cv);
        foreach (var f in child.Assurance.Faces)
            Assert.True(f.Deviation.Value >= 999 * dev, $"child states {f.Deviation.Value:G6}, true ~{1000 * dev:G6}");
    }

    // R4: non-uniform, vector-uniform, negative and mirroring transforms
    [Fact]
    public void R4_other_transforms()
    {
        var patch = BumpyPatch();
        double dev = patch.Assurance.Faces[0].Deviation.Value;
        void Show(string what, ModelShape s) =>
            output.WriteLine($"{what}: {s.Assurance} faces {string.Join(",", s.Assurance.Faces.Select(f => f.Deviation))}; tol {string.Join(",", s.Assurance.Tolerances.Select(t => t.Value))}");
        Show("patch", patch);
        Show("Scaled(vector 1000,1000,1000)", patch.Scaled(new Vector3D(1000, 1000, 1000)));
        Show("Scaled(vector 1,2,3)", patch.Scaled(new Vector3D(1, 2, 3)));
        Show("Scaled(-1000)", patch.Scaled(-1000));
        Show("Operations.Scale(1000)", Scale((IShape)patch, 1000));
        Show("Mirrored", patch.Mirrored(Frame3D.XY));
        Show("Moved by scale -1 placement", patch.Moved(Placement.FromTransform(Transform3D.Scale(P(0, 0, 0), -1))));
        var verified = patch.Verify().Value;
        var mirrored = patch.Mirrored(Frame3D.XY);
        Say("mirrored verify", mirrored.Verify());
        var scaledVec = patch.Scaled(new Vector3D(1000, 1000, 1000));
        Assert.False(scaledVec.Assurance.Class <= AssuranceClass.Measured && scaledVec.Assurance.Faces.Any(f => f.Deviation.Value < 999 * dev),
            "a vector-uniform scale kept a class with unscaled figures");
    }

    // R5: what IsValid costs inside Verify on a big import, and whether a cancel during it is heard
    [Fact]
    public void R5_isvalid_cost_on_motor()
    {
        string path = Path.Combine(FindDeps(), "occt-testdata", "opencascade-dataset-7.9.0", "step", "as1_motor.step");
        var motor = Importers.ImportStep(path).Value;
        var sw = Stopwatch.StartNew();
        bool valid = motor.IsValid;
        double tValid = sw.Elapsed.TotalSeconds;
        sw.Restart();
        var v = motor.Verify();
        double tVerify = sw.Elapsed.TotalSeconds;
        output.WriteLine($"motor: IsValid {valid} {tValid:F2} s (first call); Verify {tVerify:F2} s; {v.Value}; {string.Join(" | ", v.Diagnostics.Select(d => d.Code.Value))}");
        // A second IsValid (the remembered clean faces)
        var motor2 = Importers.ImportStep(path).Value;
        sw.Restart();
        _ = motor2.IsValid;
        output.WriteLine($"fresh import IsValid again {sw.Elapsed.TotalSeconds:F2} s");
    }

    private static string FindDeps()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !Directory.Exists(Path.Combine(dir.FullName, "kernel", ".deps")))
            dir = dir.Parent;
        return Path.Combine(dir!.FullName, "kernel", ".deps");
    }

    // R6: Require on values the walk doesn't enter (System tuples and dictionaries holding kernel shapes) - via a direct call
    [Fact]
    public void R6_require_walk_tuples_dictionaries()
    {
        var box = new Box(10, 10, 10);
        var refusal = typeof(AssuranceOptions).GetMethod("Refusal", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic)!;
        using (AssuranceOptions.Use(new AssuranceOptions { Require = AssuranceClass.Measured }))
        {
            object?[] values =
            [
                box.Shape,
                new List<Shape> { box.Shape },
                (box.Shape, 1),
                new Dictionary<string, Shape> { ["a"] = box.Shape },
                new KeyValuePair<int, Shape>(1, box.Shape),
                Tuple.Create(box.Shape),
                new[] { new[] { new[] { new[] { box.Shape } } } },
            ];
            foreach (var value in values)
                output.WriteLine($"{value!.GetType().Name}: {(refusal.Invoke(null, [value]) is null ? "PASSES unjudged" : "refused")}");
        }
    }

    // R7: a vertex whose ball misses its edges' ends by under the 1e-9 x size margin, the edges' own tolerances loose enough
    // for the kernel's check (which takes the larger of the vertex's and the edge's): does Verify still say Proved?
    [Theory]
    [InlineData(20.0, 1.2e-7, 1e-5)]
    [InlineData(1e6, 1e-3, 2e-3)]
    public void R7_vertex_within_margin(double size, double shift, double edgeTolerance)
    {
        string text = Brep(new Box(size, size, size / 2));
        var lines = text.Split('\n');
        bool movedOne = false;
        for (int i = 0; i + 2 < lines.Length; i++)
        {
            if (lines[i] == "Ed")
            {
                var parts = lines[i + 1].Split(' ', StringSplitOptions.RemoveEmptyEntries);
                parts[0] = edgeTolerance.ToString("R", CultureInfo.InvariantCulture);
                lines[i + 1] = " " + string.Join(" ", parts);
            }
            if (lines[i] == "Ve" && !movedOne)
            {
                var xyz = lines[i + 2].Split(' ', StringSplitOptions.RemoveEmptyEntries).Select(v => double.Parse(v, CultureInfo.InvariantCulture)).ToArray();
                lines[i + 2] = string.Join(" ", new[] { xyz[0] + shift, xyz[1], xyz[2] }.Select(v => v.ToString("R", CultureInfo.InvariantCulture)));
                output.WriteLine($"vertex tol {lines[i + 1]}; moved by {shift:G3}");
                movedOne = true;
            }
        }
        var shape = FromBrep(string.Join("\n", lines)).Value;
        output.WriteLine($"size {size:G3}: valid {shape.IsValid}; vertex tols {string.Join(",", shape.Vertices().Select(v => v.Tolerance).Distinct())}; edge tols {string.Join(",", shape.Edges().Select(e => e.Tolerance).Distinct())}");
        var v = shape.Verify();
        Say("verified", v);
        Assert.NotEqual(AssuranceClass.Proved, v.Value.Class);
    }
}
