// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Exchange;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Exchange;

// Inside the namespace, so they win over the modelling layer's own Shape, Face and Edge
using Shape = Kerf.Topology.Shape;
using Face = Kerf.Topology.Face;
using Edge = Kerf.Topology.Edge;
using KernelMesh = Kerf.Meshing.ShapeMesh;
using FaceMesh = Kerf.Meshing.FaceMesh;
using Triangle = Kerf.Meshing.MeshTriangle;

/// <summary>
/// A probe of one outside STEP file, from end to end: import (the kernel's reader and ImportStep), validity, measures by
/// two routes, boxes against a dense sample of each face (loose, optimal, and K-40b's proved core where it takes the
/// face), a mesh checked closed and against its surfaces, STL and 3MF written, and a STEP round trip; each stage timed.
/// Runs only with <c>KERF_STEP_FILE</c> set to the file, so outside files are never a test dependency; it writes one
/// JSON line per stage to <c>KERF_STEP_OUT</c> as it goes, so a hang or crash still leaves what came before it.
/// </summary>
/// <remarks>
/// It asserts nothing: it records. The findings it leads to are reduced to small fixtures in tests of their own.
/// </remarks>
public class ExternalStepProbe(ITestOutputHelper output)
{
    private static string? FilePath => Environment.GetEnvironmentVariable("KERF_STEP_FILE");

    private string _out = "";
    private long _peakWorkingSet;

    [Fact]
    public void Probe()
    {
        if (string.IsNullOrEmpty(FilePath))
        {
            output.WriteLine("KERF_STEP_FILE=path runs the probe (KERF_STEP_OUT=results.jsonl)");
            return;
        }
        string path = Path.GetFullPath(FilePath);
        _out = Environment.GetEnvironmentVariable("KERF_STEP_OUT") ?? Path.Combine(Path.GetTempPath(), "kerf-step-probe.jsonl");
        int stageSeconds = int.TryParse(Environment.GetEnvironmentVariable("KERF_STEP_STAGE_SECONDS"), out int s) ? s : 600;
        string scratch = Path.Combine(Path.GetTempPath(), "kerf-step-probe", Path.GetFileNameWithoutExtension(path));
        Directory.CreateDirectory(scratch);

        // The working set, sampled, since macOS gives no peak for a process
        using var sampler = new Timer(_ => _peakWorkingSet = Math.Max(_peakWorkingSet, Environment.WorkingSet), null, 0, 100);

        Emit("file", new() { ["path"] = path, ["bytes"] = new FileInfo(path).Length, ["declared"] = Declared(path) });

        // 1. Import: the kernel's reader, then the modelling layer's
        Stage("read", stageSeconds, d =>
        {
            Result<ModelNode> read = Step.Read(path, new StepReadOptions { ReadExternalReferences = false });
            d["ok"] = read.IsSuccess;
            d["diagnostics"] = Diagnostics(read.Diagnostics);
            if (read.IsSuccess)
            {
                var tree = new List<string>();
                Tree(read.Value, 0, tree);
                d["units"] = string.Join(",", read.Value.FileUnits);
                d["tree"] = tree.Take(60).ToList();
                d["nodes"] = tree.Count;
                d["meshParts"] = CountMeshes(read.Value);
            }
        });
        ModelShape? model = null;
        Stage("import", stageSeconds, d =>
        {
            Result<ModelShape> imported = Importers.ImportStep(path);
            d["ok"] = imported.IsSuccess;
            d["diagnostics"] = Diagnostics(imported.Diagnostics);
            if (imported.IsSuccess)
            {
                model = imported.Value;
                d["kind"] = model.GetType().Name;
                d["units"] = string.Join(",", model.FileUnits);
                d["label"] = model.Label;
            }
        });
        if (model is null)
        {
            return;
        }
        // Everything is measured where drawn: the root's own placement (if any) taken off, as the mesher does, so a mesh's
        // faces and the shape's are the same faces
        Shape shape = model.Shape;
        Shape drawn = shape.Located(new Placement());
        Emit("counts", Counts(drawn));

        // 2. Validity, of each solid and each free shell
        Stage("validate", stageSeconds, d =>
        {
            var problems = new Dictionary<string, int>();
            int invalidSolids = 0, invalidShells = 0, n = 0;
            var first = new List<string>();
            foreach (Solid solid in drawn.AllSolids())
            {
                ValidationReport report = solid.Validate();
                n++;
                invalidSolids += report.IsValid ? 0 : 1;
                Tally(problems, first, report);
            }
            foreach (Shell shell in FreeShells(drawn))
            {
                ValidationReport report = shell.Validate();
                invalidShells += report.IsValid ? 0 : 1;
                Tally(problems, first, report);
            }
            ValidationReport whole = drawn.Validate();
            d["solids"] = n;
            d["invalidSolids"] = invalidSolids;
            d["invalidFreeShells"] = invalidShells;
            d["wholeValid"] = whole.IsValid;
            d["problemCodes"] = problems;
            d["firstProblems"] = first;
        });

        // 2b. The same check measuring each edge on its faces exactly, not by sampling: what the default one may miss
        Stage("validate-exact", stageSeconds, d =>
        {
            var problems = new Dictionary<string, int>();
            var first = new List<string>();
            int invalid = 0, n = 0;
            foreach (Solid solid in drawn.AllSolids())
            {
                ValidationReport report = solid.Validate(new ValidationOptions { Exact = true });
                n++;
                invalid += report.IsValid ? 0 : 1;
                Tally(problems, first, report);
            }
            int invalidShells = 0;
            foreach (Shell shell in FreeShells(drawn))
            {
                ValidationReport report = shell.Validate(new ValidationOptions { Exact = true });
                invalidShells += report.IsValid ? 0 : 1;
                Tally(problems, first, report);
            }
            d["solids"] = n;
            d["invalidSolids"] = invalid;
            d["invalidFreeShells"] = invalidShells;
            d["problemCodes"] = problems;
            d["firstProblems"] = first;
        });

        // 3. Measures, by the adaptive integration and by OCCT's fixed Gauss rule, each solid and the whole
        double exactVolume = double.NaN, exactArea = double.NaN;
        Stage("measure", stageSeconds, d =>
        {
            var solids = new List<object>();
            double volume = 0, gauss = 0;
            int unconfirmed = 0;
            foreach (Solid solid in drawn.AllSolids())
            {
                var row = new Dictionary<string, object?>();
                Result<MassProperties> m = solid.Measure(Dimension.Volume);
                if (m.IsSuccess)
                {
                    row["volume"] = m.Value.Mass;
                    row["centre"] = P(m.Value.CenterOfMass);
                    volume += m.Value.Mass;
                }
                else
                {
                    unconfirmed++;
                    row["error"] = m.Error?.ToString();
                }
                double g = solid.IntegrateVolume(new MassOptions { Tolerance = 0 }).Value;
                row["gauss"] = g;
                gauss += g;
                if (solids.Count < 40)
                {
                    solids.Add(row);
                }
            }
            Result<MassProperties> area = drawn.Measure(Dimension.Area);
            d["volume"] = volume;
            d["gaussVolume"] = gauss;
            d["unconfirmedSolids"] = unconfirmed;
            d["area"] = area.IsSuccess ? area.Value.Mass : null;
            d["areaError"] = area.Error?.ToString();
            d["areaCentre"] = area.IsSuccess ? P(area.Value.CenterOfMass) : null;
            d["solidsDetail"] = solids;
            exactVolume = volume;
            exactArea = area.IsSuccess ? area.Value.Mass : double.NaN;
        });

        // 5 first, as the boxes use the mesh's nodes among their samples. Kerf's default tolerance: 0.1% of the diagonal
        KernelMesh? mesh = null;
        double deflection = MeshOptions.For(drawn).LinearDeflection!.Value;
        Stage("mesh", stageSeconds, d =>
        {
            Result<KernelMesh> made = drawn.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.2) });
            d["deflection"] = deflection;
            d["ok"] = made.IsSuccess;
            d["diagnostics"] = Diagnostics(made.Diagnostics);
            mesh = made.IsSuccess ? made.Value : made.Diagnostics.Length > 0 ? null : null;
            if (mesh is not null)
            {
                d["triangles"] = mesh.TriangleCount;
                d["nodes"] = mesh.NodeCount;
                d["faces"] = mesh.Faces.Count;
                d["unmeshedFaces"] = mesh.Faces.Count(f => f.NodeCount == 0);
            }
        });
        if (mesh is not null)
        {
            Stage("mesh-check", stageSeconds, d => MeshCheck(mesh, drawn, deflection, exactVolume, exactArea, d));
            Stage("mesh-write", stageSeconds, d =>
            {
                TriangleMesh? triangles = mesh.ToTriangleMesh();
                if (triangles is null)
                {
                    d["stl"] = "no triangles";
                    return;
                }
                string stl = Path.Combine(scratch, "probe.stl");
                using (var file = File.Create(stl))
                {
                    Result r = Stl.Write(triangles, file);
                    d["stlOk"] = r.IsSuccess;
                    d["stlDiagnostics"] = Diagnostics(r.Diagnostics);
                }
                d["stlBytes"] = new FileInfo(stl).Length;
                string threeMf = Path.Combine(scratch, "probe.3mf");
                using (var file = File.Create(threeMf))
                {
                    Result r = ThreeMf.Write(new ModelNode { Shape = drawn }, file, new ThreeMfWriteOptions { LinearDeflection = Math.Max(0.01, deflection) });
                    d["threeMfOk"] = r.IsSuccess;
                    d["threeMfDiagnostics"] = Diagnostics(r.Diagnostics);
                }
                d["threeMfBytes"] = new FileInfo(threeMf).Length;
            });
        }

        // 4. Boxes against a dense sample of each face
        Stage("boxes", stageSeconds, d => Boxes(drawn, mesh, d));

        // 6. Round trip through STEP
        Stage("roundtrip", stageSeconds, d =>
        {
            string again = Path.Combine(scratch, "roundtrip.step");
            using (var file = File.Create(again))
            {
                Result written = Step.Write(drawn, file);
                d["writeOk"] = written.IsSuccess;
                d["writeDiagnostics"] = Diagnostics(written.Diagnostics);
            }
            d["bytes"] = new FileInfo(again).Length;
            Result<ModelShape> back = Importers.ImportStep(again);
            d["readOk"] = back.IsSuccess;
            d["readDiagnostics"] = Diagnostics(back.Diagnostics);
            if (!back.IsSuccess)
            {
                return;
            }
            Shape b = back.Value.Shape;
            d["countsBefore"] = Counts(drawn);
            d["countsAfter"] = Counts(b);
            double volume = 0;
            foreach (Solid solid in b.AllSolids())
            {
                Result<MassProperties> m = solid.Measure(Dimension.Volume);
                volume += m.IsSuccess ? m.Value.Mass : double.NaN;
            }
            d["volumeBefore"] = exactVolume;
            d["volumeAfter"] = volume;
            BoundingBox before = Kerf.Measurement.MeasureOperations.Bounds(drawn, optimal: true).Value, after = Kerf.Measurement.MeasureOperations.Bounds(b, optimal: true).Value;
            d["boxBefore"] = B(before);
            d["boxAfter"] = B(after);
            d["boxDelta"] = before.IsEmpty || after.IsEmpty ? null
                : Math.Max((before.Minimum - after.Minimum).Magnitude, (before.Maximum - after.Maximum).Magnitude);
        });
        Emit("done", new() { ["peakWorkingSetMB"] = _peakWorkingSet / 1048576.0 });
    }

    /// <summary>
    /// The boxes stage alone over every BREP and STEP file under the folders <c>KERF_BOX_SWEEP_FOLDERS</c> names (separated by
    /// the path separator), one JSON line a file to <c>KERF_STEP_OUT</c>: each face's loose, optimal and proved boxes
    /// against a dense sample of it, as <see cref="Probe"/> takes them (decision 2683's sweep of the repository's fixtures).
    /// </summary>
    [Fact]
    public void BoxSweep()
    {
        string? folders = Environment.GetEnvironmentVariable("KERF_BOX_SWEEP_FOLDERS");
        if (string.IsNullOrEmpty(folders))
        {
            output.WriteLine("KERF_BOX_SWEEP_FOLDERS=folder[:folder] runs the boxes over every BREP and STEP file in them (KERF_STEP_OUT=results.jsonl)");
            return;
        }
        _out = Environment.GetEnvironmentVariable("KERF_STEP_OUT") ?? Path.Combine(Path.GetTempPath(), "kerf-box-sweep.jsonl");
        string[] extensions = [".brep", ".stp", ".step"];
        foreach (string folder in folders.Split(Path.PathSeparator, StringSplitOptions.RemoveEmptyEntries))
        {
            foreach (string file in Directory.EnumerateFiles(folder, "*", SearchOption.AllDirectories)
                                             .Where(f => extensions.Contains(Path.GetExtension(f).ToLowerInvariant()))
                                             .Where(f => !f.Contains($"{Path.DirectorySeparatorChar}bin{Path.DirectorySeparatorChar}", StringComparison.Ordinal)
                                                         && !f.Contains($"{Path.DirectorySeparatorChar}obj{Path.DirectorySeparatorChar}", StringComparison.Ordinal))
                                             .Order(StringComparer.Ordinal))
            {
                var d = new Dictionary<string, object?> { ["path"] = file };
                try
                {
                    Result<ModelShape> imported = Path.GetExtension(file).Equals(".brep", StringComparison.OrdinalIgnoreCase)
                        ? Importers.ImportBrep(file) : Importers.ImportStep(file);
                    d["ok"] = imported.IsSuccess;
                    if (imported.IsSuccess)
                    {
                        Boxes(imported.Value.Shape.Located(new Placement()), null, d);
                    }
                }
                catch (Exception e)
                {
                    d["threw"] = e.GetType().Name + ": " + e.Message;
                }
                Emit("sweep", d);
            }
        }
    }

    /// <summary>
    /// Writes faces of an outside file as BREP, for a fault's small reproduction: <c>KERF_STEP_EXTRACT</c> is the STEP
    /// file, <c>KERF_STEP_FACES</c> the faces' indices in its <c>AllFaces</c> order (comma-separated, as the probe numbers
    /// them), <c>KERF_STEP_EXTRACT_OUT</c> a folder; each face is written alone, as face-N.brep, where drawn.
    /// </summary>
    [Fact]
    public void Extract()
    {
        string? file = Environment.GetEnvironmentVariable("KERF_STEP_EXTRACT");
        if (string.IsNullOrEmpty(file))
        {
            output.WriteLine("KERF_STEP_EXTRACT=path KERF_STEP_FACES=1,2 KERF_STEP_EXTRACT_OUT=folder writes faces as BREP");
            return;
        }
        string folder = Environment.GetEnvironmentVariable("KERF_STEP_EXTRACT_OUT") ?? Path.GetTempPath();
        Directory.CreateDirectory(folder);
        Shape drawn = Importers.ImportStep(file).Value.Shape.Located(new Placement());
        Face[] faces = [.. drawn.AllFaces()];
        foreach (string item in (Environment.GetEnvironmentVariable("KERF_STEP_FACES") ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries))
        {
            int i = int.Parse(item, System.Globalization.CultureInfo.InvariantCulture);
            string target = Path.Combine(folder, $"face-{i}.brep");
            File.WriteAllBytes(target, Extras.WriteBRep(faces[i]));
            output.WriteLine($"face {i} ({BasisKind(faces[i])}): {target}");
        }
    }

    // Runs one stage on its own thread, bounded: a stage past its time is recorded as a hang and the process ends, as
    // nothing can stop a thread that won't stop; what came before is already written
    private void Stage(string name, int seconds, Action<Dictionary<string, object?>> body)
    {
        var d = new Dictionary<string, object?> { ["load1"] = Load() };
        // KERF_STEP_SKIP names stages to leave out (comma-separated), for a file whose earlier run hung in one
        if ((Environment.GetEnvironmentVariable("KERF_STEP_SKIP") ?? "").Split(',').Contains(name))
        {
            d["skipped"] = true;
            Emit(name, d);
            return;
        }
        GC.Collect();
        long allocated = GC.GetTotalAllocatedBytes(precise: false);
        _peakWorkingSet = Environment.WorkingSet;
        var sw = Stopwatch.StartNew();
        Exception? thrown = null;
        var thread = new Thread(() =>
        {
            try
            {
                body(d);
            }
            catch (Exception e)
            {
                thrown = e;
            }
        }, 256 * 1024 * 1024);
        thread.Start();
        bool finished = thread.Join(TimeSpan.FromSeconds(seconds));
        d["seconds"] = sw.Elapsed.TotalSeconds;
        d["allocatedMB"] = (GC.GetTotalAllocatedBytes(precise: false) - allocated) / 1048576.0;
        d["peakWorkingSetMB"] = Math.Max(_peakWorkingSet, Environment.WorkingSet) / 1048576.0;
        if (!finished)
        {
            d["hang"] = $"not finished in {seconds} s";
            Emit(name, d);
            output.WriteLine($"{name}: hang");
            Environment.Exit(3);
        }
        if (thrown is not null)
        {
            d["exception"] = $"{thrown.GetType().Name}: {thrown.Message}";
            d["stack"] = thrown.StackTrace?.Split('\n').Take(12).Select(l => l.Trim()).ToList();
        }
        Emit(name, d);
    }

    private void Emit(string stage, Dictionary<string, object?> d)
    {
        d["stage"] = stage;
        d["file"] = Path.GetFileName(FilePath);
        string line = JsonSerializer.Serialize(d, Json);
        File.AppendAllText(_out, line + "\n");
        output.WriteLine(line);
    }

    private static readonly JsonSerializerOptions Json = new() { NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals };

    private static double Load()
    {
        try
        {
            var p = Process.Start(new ProcessStartInfo("/usr/sbin/sysctl", "-n vm.loadavg") { RedirectStandardOutput = true })!;
            string text = p.StandardOutput.ReadToEnd();
            p.WaitForExit(5000);
            return double.Parse(text.Trim('{', '}', ' ', '\n').Split(' ')[0], System.Globalization.CultureInfo.InvariantCulture);
        }
        catch (Exception)
        {
            return double.NaN;
        }
    }

    // What the file declares, counted from its text: the entities of its B-rep and its products
    private static Dictionary<string, int> Declared(string path)
    {
        string[] names = ["MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "CLOSED_SHELL", "OPEN_SHELL", "SHELL_BASED_SURFACE_MODEL",
                          "ADVANCED_FACE", "FACE_SURFACE", "EDGE_CURVE", "VERTEX_POINT", "PRODUCT", "NEXT_ASSEMBLY_USAGE_OCCURRENCE",
                          "B_SPLINE_SURFACE_WITH_KNOTS", "RATIONAL_B_SPLINE_SURFACE", "OFFSET_SURFACE", "SURFACE_OF_REVOLUTION",
                          "SURFACE_OF_LINEAR_EXTRUSION", "PLANE", "CYLINDRICAL_SURFACE", "CONICAL_SURFACE", "SPHERICAL_SURFACE",
                          "TOROIDAL_SURFACE", "TESSELLATED_SHELL", "TRIANGULATED_FACE", "COMPLEX_TRIANGULATED_FACE",
                          "GEOMETRIC_CURVE_SET", "TRIMMED_CURVE", "SI_UNIT", "CONVERSION_BASED_UNIT"];
        var counts = names.ToDictionary(n => n, _ => 0);
        var regex = new Regex(@"=\s*\(?\s*([A-Z0-9_]+)\s*\(", RegexOptions.Compiled);
        var complex = new Regex(@"\b([A-Z][A-Z0-9_]+)\s*\(", RegexOptions.Compiled);
        // Records end with a semicolon; lines may split them, so read whole records
        var record = new StringBuilder();
        foreach (string line in File.ReadLines(path))
        {
            record.Append(line);
            if (!line.TrimEnd().EndsWith(';'))
            {
                continue;
            }
            string r = record.ToString();
            record.Clear();
            int eq = r.IndexOf('=');
            if (eq < 0)
            {
                continue;
            }
            string body = r[(eq + 1)..].TrimStart();
            if (body.StartsWith('('))
            {
                // A complex entity: each of its parts' names
                foreach (Match m in complex.Matches(body))
                {
                    if (counts.ContainsKey(m.Groups[1].Value))
                    {
                        counts[m.Groups[1].Value]++;
                    }
                }
                continue;
            }
            Match one = regex.Match(r);
            if (one.Success && counts.ContainsKey(one.Groups[1].Value))
            {
                counts[one.Groups[1].Value]++;
            }
        }
        return counts.Where(kv => kv.Value > 0).ToDictionary(kv => kv.Key, kv => kv.Value);
    }

    private static List<string> Diagnostics(IEnumerable<Diagnostic> diagnostics) =>
        [.. diagnostics.Select(x => $"{x.Severity} {x.Code.Value}: {Truncate(x.Message, 400)}")];

    private static string Truncate(string s, int n) => s.Length <= n ? s : s[..n] + "…";

    private static void Tree(ModelNode node, int depth, List<string> lines)
    {
        string kind = node.Shape is { } s ? s.ShapeType.ToString() : node.Mesh is not null ? "mesh" : "assembly";
        lines.Add($"{new string(' ', 2 * depth)}{node.Name ?? "(no name)"} [{kind}]{(node.Placement.IsIdentity ? "" : " placed")}");
        foreach (ModelNode child in node.Children)
        {
            Tree(child, depth + 1, lines);
        }
    }

    private static int CountMeshes(ModelNode node) => (node.Mesh is not null ? 1 : 0) + node.Children.Sum(CountMeshes);

    private static Dictionary<string, object?> Counts(Shape shape)
    {
        var kinds = new Dictionary<string, int>();
        foreach (Face face in shape.AllFaces())
        {
            string k = BasisKind(face);
            kinds[k] = kinds.GetValueOrDefault(k) + 1;
        }
        return new()
        {
            ["solids"] = shape.AllSolids().Length,
            ["shells"] = shape.AllShells().Length,
            ["freeShells"] = FreeShells(shape).Count,
            ["faces"] = shape.AllFaces().Length,
            ["edges"] = shape.AllEdges().Length,
            ["vertices"] = shape.AllVertices().Length,
            ["faceKinds"] = kinds,
        };
    }

    private static List<Shell> FreeShells(Shape shape)
    {
        var inSolids = new HashSet<Shell>(shape.AllSolids().SelectMany(s => s.AllShells()));
        return [.. shape.AllShells().Where(s => !inSolids.Contains(s))];
    }

    private static void Tally(Dictionary<string, int> problems, List<string> first, ValidationReport report)
    {
        foreach (ShapeProblem p in report.Problems)
        {
            problems[p.Code.Value] = problems.GetValueOrDefault(p.Code.Value) + 1;
            if (first.Count < 12)
            {
                first.Add($"{p.Code.Value} on {p.Shape.ShapeType}: {Truncate(p.Message, 200)}");
            }
        }
    }

    // The face's surface with trims and offsets named: what the proved core is asked to take
    private static string BasisKind(Face face)
    {
        Surface? s = Tool.Surface(face, out _);
        string prefix = "";
        while (true)
        {
            switch (s)
            {
                case TrimmedSurface t:
                    s = t.BasisSurface;
                    continue;
                case OffsetSurface o:
                    prefix += "Offset ";
                    s = o.BasisSurface;
                    continue;
            }
            break;
        }
        return prefix + (s?.GetType().Name ?? "none");
    }

    private static double[] P(Point3D p) => [p.X, p.Y, p.Z];

    private static double[]? B(BoundingBox b) => b.IsEmpty ? null : [b.Minimum.X, b.Minimum.Y, b.Minimum.Z, b.Maximum.X, b.Maximum.Y, b.Maximum.Z];

    // The mesh: closed on its shared points, each solid's part of it; triangles' distances from their surfaces; its volume
    private static void MeshCheck(KernelMesh mesh, Shape drawn, double deflection, double exactVolume, double exactArea, Dictionary<string, object?> d)
    {
        Point3D[] points = mesh.ToPointArray();
        ReadOnlySpan<int> nodePoints = mesh.NodePointIndices.Span;
        // Closed is asked of each solid's faces alone: a free shell (a surface model beside the solid) is open by nature
        var faceSolid = new Dictionary<Face, int>();
        Solid[] solids = [.. drawn.AllSolids()];
        for (int i = 0; i < solids.Length; i++)
        {
            foreach (Face f in solids[i].AllFaces())
            {
                faceSolid.TryAdd(f, i);
            }
        }
        var perSolid = new List<Dictionary<(int, int), int>>();
        var solidVolume = new double[solids.Length];
        for (int i = 0; i < solids.Length; i++)
        {
            perSolid.Add([]);
        }
        int degenerate = 0, freeFaceTriangles = 0;
        double area = 0;
        foreach (FaceMesh fm in mesh.Faces)
        {
            ReadOnlySpan<int> idx = fm.Triangles.Span;
            int solid = faceSolid.GetValueOrDefault(fm.Face, -1);
            for (int i = 0; i + 2 < idx.Length; i += 3)
            {
                int a = nodePoints[fm.FirstNode + idx[i]], b = nodePoints[fm.FirstNode + idx[i + 1]], c = nodePoints[fm.FirstNode + idx[i + 2]];
                Vector3D ab = points[b] - points[a], ac = points[c] - points[a];
                double ar = 0.5 * ab.Cross(ac).Magnitude;
                area += ar;
                if (a == b || b == c || a == c)
                {
                    // Two corners at one point: at an apex or pole, left out of every written mesh
                    continue;
                }
                degenerate += ar <= 1e-14 * Math.Max(1, Math.Max(ab.MagnitudeSquared, ac.MagnitudeSquared)) ? 1 : 0;
                if (solid < 0)
                {
                    freeFaceTriangles++;
                    continue;
                }
                var directed = perSolid[solid];
                foreach (var e in new[] { (a, b), (b, c), (c, a) })
                {
                    directed[e] = directed.GetValueOrDefault(e) + 1;
                }
                solidVolume[solid] += points[a].ToVector().Dot(points[b].ToVector().Cross(points[c].ToVector())) / 6;
            }
        }
        int open = 0, doubled = 0, openSolids = 0;
        var openDetail = new List<string>();
        for (int i = 0; i < solids.Length; i++)
        {
            int o = 0, t = 0;
            foreach (var (e, n) in perSolid[i])
            {
                if (n > 1)
                {
                    t++;
                }
                else if (!perSolid[i].ContainsKey((e.Item2, e.Item1)))
                {
                    o++;
                }
            }
            open += o;
            doubled += t;
            if (o + t > 0)
            {
                openSolids++;
                if (openDetail.Count < 10)
                {
                    openDetail.Add($"solid {i}: {o} open, {t} met twice the same way");
                }
            }
        }
        double volume = solidVolume.Sum();
        d["solids"] = solids.Length;
        d["openEdges"] = open;
        d["edgesUsedTwiceSameWay"] = doubled;
        d["openSolids"] = openSolids;
        d["openDetail"] = openDetail;
        d["freeFaceTriangles"] = freeFaceTriangles;
        d["degenerateTriangles"] = degenerate;
        d["meshArea"] = area;
        d["meshVolume"] = volume;
        d["exactVolume"] = exactVolume;
        d["exactArea"] = exactArea;
        // A mesh within δ of its surfaces is within about area·δ of the volume (each facet's chord against its face)
        d["volumeGapOverAreaDeflection"] = Math.Abs(volume - exactVolume) / Math.Max(1e-300, exactArea * deflection);

        // Each triangle's centroid against the surface at its parameters' centroid (at least the distance to the surface),
        // and where that exceeds the deflection, the true distance by projection
        int faces = 0, checkedTriangles = 0, over = 0, projected = 0, flipped = 0;
        var flippedFaces = new Dictionary<string, int>();
        var faceIndex = new Dictionary<Face, int>();
        foreach (Face f in drawn.AllFaces())
        {
            faceIndex.TryAdd(f, faceIndex.Count);
        }
        double worst = 0, worstRatio = 0;
        string worstFace = "";
        foreach (FaceMesh fm in mesh.Faces)
        {
            if (fm.NodeCount == 0)
            {
                continue;
            }
            faces++;
            bool inSolid = faceSolid.ContainsKey(fm.Face);
            Point2D[] uv = fm.ToSurfaceParameterArray();
            Point3D[] nodes = fm.ToNodeArray();
            Triangle[] tris = fm.ToTriangleArray();
            if (uv.Length != nodes.Length)
            {
                continue;
            }
            var adaptor = new FaceSurfaceAdaptor(fm.Face);
            Surface? surface = Tool.Surface(fm.Face, out Placement placement);
            Transform3D? toLocal = placement.IsIdentity ? null : placement.Transform.Inverted();
            ReadOnlySpan<float> normals = fm.Normals.Span;
            int stride = Math.Max(1, tris.Length / 400);
            for (int i = 0; i < tris.Length; i += stride)
            {
                Triangle t = tris[i];
                checkedTriangles++;
                var c = new Point3D((nodes[t.A].X + nodes[t.B].X + nodes[t.C].X) / 3, (nodes[t.A].Y + nodes[t.B].Y + nodes[t.C].Y) / 3,
                                    (nodes[t.A].Z + nodes[t.B].Z + nodes[t.C].Z) / 3);
                Point3D onSurface = adaptor.EvalD0((uv[t.A].X + uv[t.B].X + uv[t.C].X) / 3, (uv[t.A].Y + uv[t.B].Y + uv[t.C].Y) / 3);
                double dist = (c - onSurface).Magnitude;
                if (dist > deflection && surface is not null)
                {
                    projected++;
                    var proj = new ProjectPointOnSurface(toLocal is { } inv ? c.Transformed(inv) : c, surface);
                    if (proj.NbPoints() > 0)
                    {
                        dist = Math.Min(dist, proj.LowerDistance());
                    }
                }
                if (dist > deflection * 1.0001)
                {
                    over++;
                }
                if (dist > worst)
                {
                    worst = dist;
                    worstFace = $"{fm.Kind} face {faces - 1}";
                }
                worstRatio = Math.Max(worstRatio, dist / deflection);
                // The triangle's winding against the node normals: a facet facing against its surface is flipped
                Vector3D n = (nodes[t.B] - nodes[t.A]).Cross(nodes[t.C] - nodes[t.A]);
                var avg = new Vector3D(normals[3 * t.A] + normals[3 * t.B] + normals[3 * t.C], normals[3 * t.A + 1] + normals[3 * t.B + 1] + normals[3 * t.C + 1],
                                       normals[3 * t.A + 2] + normals[3 * t.B + 2] + normals[3 * t.C + 2]);
                if (inSolid && n.Magnitude > 0 && avg.Magnitude > 0 && n.Dot(avg) < -0.5 * n.Magnitude * avg.Magnitude)
                {
                    flipped++;
                    string key = $"face {faceIndex.GetValueOrDefault(fm.Face, -1)} ({fm.Kind})";
                    flippedFaces[key] = flippedFaces.GetValueOrDefault(key) + 1;
                }
            }
        }
        d["checkedTriangles"] = checkedTriangles;
        d["projected"] = projected;
        d["trianglesOverDeflection"] = over;
        d["worstDistance"] = worst;
        d["worstOverDeflection"] = worstRatio;
        d["worstFace"] = worstFace;
        d["flippedTriangles"] = flipped;
        d["flippedFaces"] = flippedFaces.Take(20).ToDictionary(kv => kv.Key, kv => kv.Value);
    }

    // Each face's boxes against a dense sample of it: a grid of its parameters inside its trim, every edge, and its mesh
    private static void Boxes(Shape drawn, KernelMesh? mesh, Dictionary<string, object?> d)
    {
        var meshNodes = new Dictionary<Face, Point3D[]>();
        if (mesh is not null)
        {
            foreach (FaceMesh fm in mesh.Faces)
            {
                meshNodes[fm.Face] = fm.ToNodeArray();
            }
        }
        int faces = 0, optimalShort = 0, looseShort = 0, provedTaken = 0, provedShort = 0, provedLoose = 0, provedExhausted = 0, provedNull = 0;
        double worstOptimal = 0, worstLoose = 0, worstProved = 0, worstRawOptimal = 0, worstRawProved = 0, worstInterior = 0;
        int interiorShort = 0, interiorBeyond = 0;
        double worstBeyond = 0;
        var interiorFaces = new List<string>();
        var notTaken = new Dictionary<string, int>();
        var shortFaces = new List<string>();
        var looseFaces = new List<string>();
        // KERF_STEP_PROVED_TIMES: each face's proved-core time, for timing like for like against another build
        string? timesPath = Environment.GetEnvironmentVariable("KERF_STEP_PROVED_TIMES");
        StringBuilder? times = string.IsNullOrEmpty(timesPath) ? null : new StringBuilder();
        double provedSeconds = 0, optimalSeconds = 0;
        var whole = new BoundingBox();
        var sw = new Stopwatch();
        int faceIndex = -1;
        foreach (Face face in drawn.AllFaces())
        {
            faceIndex++;
            List<(Point3D P, double Allow)> samples = Sample(face, meshNodes.GetValueOrDefault(face));
            if (samples.Count == 0)
            {
                continue;
            }
            faces++;
            foreach (var (p, _) in samples)
            {
                whole = whole.Including(p);
            }
            string kind = BasisKind(face);
            BoundingBox loose = Kerf.Measurement.MeasureOperations.Bounds(face, optimal: false).Value;
            sw.Restart();
            BoundingBox optimal = Kerf.Measurement.MeasureOperations.Bounds(face, optimal: true).Value;
            optimalSeconds += sw.Elapsed.TotalSeconds;
            double so = Shortfall(optimal, samples, out double rawOptimal), sl = Shortfall(loose, samples);
            worstRawOptimal = Math.Max(worstRawOptimal, rawOptimal);
            // The interior grid alone: exact points of the surface inside the trim, which no box may fall short of
            double interior = Shortfall(optimal, samples.Where(x => x.Allow == 0));
            worstInterior = Math.Max(worstInterior, interior);
            // Within the face's largest edge or vertex tolerance of its boundary, the trim (its pcurves) and its edges may
            // differ, so a box short by no more than that is short of the face's fuzzy edge, not of the face
            double fuzz = FaceFuzz(face);
            if (interior > 1e-6)
            {
                interiorShort++;
                interiorBeyond += interior > fuzz + 1e-6 ? 1 : 0;
                worstBeyond = Math.Max(worstBeyond, interior - fuzz);
                if (interiorFaces.Count < 25)
                {
                    interiorFaces.Add($"face {faceIndex} ({kind}): optimal box short of interior points by {interior:G4} (largest edge or vertex tolerance {fuzz:G3})");
                }
            }
            worstOptimal = Math.Max(worstOptimal, so);
            worstLoose = Math.Max(worstLoose, sl);
            if (so > 1e-6)
            {
                optimalShort++;
                if (shortFaces.Count < 25)
                {
                    shortFaces.Add($"face {faceIndex} ({kind}, tol {Tool.Tolerance(face):G3}): optimal box short by {so:G4} past the allowances (raw {rawOptimal:G4})");
                }
            }
            looseShort += sl > 1e-6 ? 1 : 0;
            if (sl > 1e-6 && looseFaces.Count < 25)
            {
                looseFaces.Add($"face {faceIndex} ({kind}, tol {Tool.Tolerance(face):G3}): loose box short by {sl:G4} past the allowances");
            }

            // The proved core, over the face's parameter rectangle (PR 1 has no trim region yet): its box holds the
            // rectangle, so must hold every sample of the face
            Surface? s = Tool.Surface(face, out Placement placement);
            double offset = 0;
            while (true)
            {
                if (s is TrimmedSurface t)
                {
                    s = t.BasisSurface;
                }
                else if (s is OffsetSurface o)
                {
                    offset += o.Offset;
                    s = o.BasisSurface;
                }
                else
                {
                    break;
                }
            }
            if (s is BSplineSurface or BezierSurface)
            {
                // The range the face's pcurves reach, past the knots too, as the boxes take it (decision 2683)
                BrepTools.ReachedUVBounds(face, out double u1, out double u2, out double v1, out double v2);
                sw.Restart();
                ProvedBox? box = s is BSplineSurface bs ? ProvedBounds.Surface(bs, u1, u2, v1, v2, offset: offset)
                    : ProvedBounds.Surface((BezierSurface)s, u1, u2, v1, v2, offset: offset);
                provedSeconds += sw.Elapsed.TotalSeconds;
                times?.AppendLine(System.FormattableString.Invariant($"{faceIndex} {sw.Elapsed.TotalSeconds:R} {(box is null ? "refused" : "taken")}"));
                if (box is null)
                {
                    provedNull++;
                    notTaken["refused (null): " + kind] = notTaken.GetValueOrDefault("refused (null): " + kind) + 1;
                }
                else
                {
                    provedTaken++;
                    provedLoose += box.IsTight ? 0 : 1;
                    provedExhausted += box.Exhausted ? 1 : 0;
                    BoundingBox outer = Placed(box.Outer, placement);
                    double sp = Shortfall(outer, samples, out double rawProved);
                    worstRawProved = Math.Max(worstRawProved, rawProved);
                    worstProved = Math.Max(worstProved, sp);
                    if (sp > 1e-6)
                    {
                        provedShort++;
                        if (shortFaces.Count < 25)
                        {
                            shortFaces.Add($"face {faceIndex} ({kind}): proved outer short by {sp:G4} past the allowances (raw {rawProved:G4}) over [{u1}, {u2}] x [{v1}, {v2}]");
                        }
                    }
                }
            }
            else
            {
                notTaken[kind] = notTaken.GetValueOrDefault(kind) + 1;
            }
        }
        if (times is not null)
        {
            File.WriteAllText(timesPath!, times.ToString());
        }
        // The whole shape's boxes, timed alone: K-40b's timing gate reads these
        sw.Restart();
        BoundingBox shapeLoose = Kerf.Measurement.MeasureOperations.Bounds(drawn, optimal: false).Value;
        d["shapeLooseSeconds"] = sw.Elapsed.TotalSeconds;
        sw.Restart();
        BoundingBox shapeOptimal = Kerf.Measurement.MeasureOperations.Bounds(drawn, optimal: true).Value;
        d["shapeOptimalSeconds"] = sw.Elapsed.TotalSeconds;
        long before = GC.GetTotalAllocatedBytes(precise: true);
        sw.Restart();
        _ = Kerf.Measurement.MeasureOperations.Bounds(drawn, optimal: true).Value;
        d["shapeOptimalSecondsAgain"] = sw.Elapsed.TotalSeconds;
        d["shapeOptimalAllocatedMB"] = (GC.GetTotalAllocatedBytes(precise: true) - before) / 1048576.0;
        d["faces"] = faces;
        d["optimalShortFaces"] = optimalShort;
        d["looseShortFaces"] = looseShort;
        d["worstOptimalShortfall"] = worstOptimal;
        d["worstOptimalShortfallRaw"] = worstRawOptimal;
        d["interiorShortFaces"] = interiorShort;
        d["interiorShortBeyondToleranceFaces"] = interiorBeyond;
        d["worstInteriorBeyondTolerance"] = worstBeyond;
        d["worstInteriorShortfall"] = worstInterior;
        d["interiorFaces"] = interiorFaces;
        d["worstProvedShortfallRaw"] = worstRawProved;
        d["worstLooseShortfall"] = worstLoose;
        d["optimalSeconds"] = optimalSeconds;
        d["provedFaces"] = provedTaken;
        d["provedRefused"] = provedNull;
        d["provedShortFaces"] = provedShort;
        d["worstProvedShortfall"] = worstProved;
        d["provedNotTight"] = provedLoose;
        d["provedExhausted"] = provedExhausted;
        d["provedSeconds"] = provedSeconds;
        d["provedNotTaken"] = notTaken;
        d["shortFaces"] = shortFaces;
        d["looseFaces"] = looseFaces;
        d["shapeLoose"] = B(shapeLoose);
        d["shapeOptimal"] = B(shapeOptimal);
        d["sampled"] = B(whole);
        d["shapeOptimalShortfall"] = whole.IsEmpty || shapeOptimal.IsEmpty ? null : Shortfall(shapeOptimal, [whole.Minimum, whole.Maximum]);
        // How much bigger the loose box is than the sample, per side at most: a measure of looseness, not a fault
        d["looseExcess"] = whole.IsEmpty || shapeLoose.IsEmpty ? null : Math.Max((shapeLoose.Minimum - whole.Minimum).Magnitude, (shapeLoose.Maximum - whole.Maximum).Magnitude);
        d["optimalExcess"] = whole.IsEmpty || shapeOptimal.IsEmpty ? null : Math.Max((shapeOptimal.Minimum - whole.Minimum).Magnitude, (shapeOptimal.Maximum - whole.Maximum).Magnitude);
    }

    // The largest tolerance of a face's edges and vertices
    private static double FaceFuzz(Face face)
    {
        double fuzz = Tool.Tolerance(face);
        foreach (Edge edge in face.AllEdges())
        {
            fuzz = Math.Max(fuzz, Tool.Tolerance(edge));
        }
        foreach (Vertex vertex in face.AllVertices())
        {
            fuzz = Math.Max(fuzz, Tool.Tolerance(vertex));
        }
        return fuzz;
    }

    // A box in a face's own frame, placed: its corners moved, so it still holds what it held
    private static BoundingBox Placed(double[] outer, Placement placement)
    {
        var box = new BoundingBox();
        Transform3D? t = placement.IsIdentity ? null : placement.Transform;
        for (int k = 0; k < 8; k++)
        {
            var p = new Point3D(outer[(k & 1) == 0 ? 0 : 3], outer[(k & 2) == 0 ? 1 : 4], outer[(k & 4) == 0 ? 2 : 5]);
            box = box.Including(t is { } tr ? p.Transformed(tr) : p);
        }
        return box;
    }

    // How far the farthest sample lies outside the box, along any axis, less its allowance
    private static double Shortfall(BoundingBox box, IEnumerable<(Point3D P, double Allow)> samples) =>
        Shortfall(box, samples, out _);

    private static double Shortfall(BoundingBox box, IEnumerable<(Point3D P, double Allow)> samples, out double raw)
    {
        raw = 0;
        if (box.IsEmpty)
        {
            return double.PositiveInfinity;
        }
        double worst = 0;
        Point3D lo = box.Minimum, hi = box.Maximum;
        foreach (var (p, allow) in samples)
        {
            double sh = Math.Max(Math.Max(lo.X - p.X, p.X - hi.X), Math.Max(Math.Max(lo.Y - p.Y, p.Y - hi.Y), Math.Max(lo.Z - p.Z, p.Z - hi.Z)));
            raw = Math.Max(raw, sh);
            worst = Math.Max(worst, sh - allow);
        }
        return worst;
    }

    private static double Shortfall(BoundingBox box, IEnumerable<Point3D> samples)
    {
        if (box.IsEmpty)
        {
            return double.PositiveInfinity;
        }
        double worst = 0;
        Point3D lo = box.Minimum, hi = box.Maximum;
        foreach (Point3D p in samples)
        {
            worst = Math.Max(worst, Math.Max(Math.Max(lo.X - p.X, p.X - hi.X), Math.Max(Math.Max(lo.Y - p.Y, p.Y - hi.Y), Math.Max(lo.Z - p.Z, p.Z - hi.Z))));
        }
        return worst;
    }

    // Points of a face, each with the allowance a box may fall short of it by: a 33 × 33 grid of its parameter rectangle
    // kept where the classifier puts it inside (exact surface points: none), 65 points along each of its edges' 3D curves
    // (the edge's tolerance, as a curve may stray from the surface by that), and its mesh's nodes (the face's largest edge
    // or vertex tolerance, as its boundary nodes lie on the edges and vertices)
    private static List<(Point3D P, double Allow)> Sample(Face face, Point3D[]? meshNodes)
    {
        var points = new List<(Point3D, double)>();
        if (Tool.Surface(face, out _) is null)
        {
            return points;
        }
        var adaptor = new FaceSurfaceAdaptor(face);
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        if (double.IsFinite(u1) && double.IsFinite(u2) && double.IsFinite(v1) && double.IsFinite(v2))
        {
            var classifier = new FClass2d(face, 1e-9);
            const int n = 32;
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; j <= n; j++)
                {
                    double u = u1 + (u2 - u1) * i / n, v = v1 + (v2 - v1) * j / n;
                    if (classifier.Perform(new Point2D(u, v)) == Containment.In)
                    {
                        points.Add((adaptor.EvalD0(u, v), 0));
                    }
                }
            }
        }
        double largest = Tool.Tolerance(face);
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.Degenerated(edge) || Tool.Curve(edge, out _, out _) is null)
            {
                continue;
            }
            double tol = Tool.Tolerance(edge);
            largest = Math.Max(largest, tol);
            var curve = new EdgeCurveAdaptor(edge);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            if (!double.IsFinite(a) || !double.IsFinite(b))
            {
                continue;
            }
            for (int k = 0; k <= 64; k++)
            {
                points.Add((curve.EvalD0(a + (b - a) * k / 64), tol));
            }
        }
        // A mesh's boundary nodes sit on the vertices too, whose tolerance may be the largest
        foreach (Vertex vertex in face.AllVertices())
        {
            largest = Math.Max(largest, Tool.Tolerance(vertex));
        }
        if (meshNodes is not null)
        {
            points.AddRange(meshNodes.Select(p => (p, largest)));
        }
        return points;
    }
}
