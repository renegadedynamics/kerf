// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using RoslynDiagnostic = Microsoft.CodeAnalysis.Diagnostic;

namespace Kerf.Sketching.Tests;

/// <summary>
/// Every C# example of the modelling guide (modeling/docs/guide.md) compiles as a reader would paste it (issue 177): with
/// the usings of the guide's first example and no more, but Kerf.Sketching's in section 10, whose own first example adds
/// it, and in an example that names a constrained sketch. An example that needs another namespace must show it. It is here
/// and not with Kerf.Modeling's tests because the guide covers both libraries. It compiles the examples; it doesn't run
/// them (modeling/tools/guide-check does, on a release's packages).
/// </summary>
public class GuideCompileTests
{
    // What an example uses without making it, "a part" say: how each name is declared. Only names the compiler doesn't
    // find are declared, so an example's own come first. A namespace or a type left out isn't here, and so fails
    private static readonly Dictionary<string, string> Given = new()
    {
        ["P"] = "static Point3D P(double x, double y, double z = 0) => new(x, y, z);",
        ["ProfileAt"] = "static Point3D[] ProfileAt(double angle) => [];",
        ["BuildEnclosure"] = "static Part BuildEnclosure() => new Box(1, 1, 1);",
        ["points"] = "Point3D[] points = [];",
        ["part"] = "Part part = null!;",
        ["box"] = "Part box = null!;",
        ["boss"] = "Part boss = null!;",
        ["plate"] = "Part plate = null!;",
        ["flange"] = "Part flange = null!;",
        ["loft"] = "Part loft = null!;",
        ["target"] = "Part target = null!;",
        ["narrowStep"] = "Part narrowStep = null!;",
        ["axis"] = "Axis3D axis = default;",
        ["hole"] = "Part hole = null!;",
        ["circle"] = "Sketch circle = null!;",
        ["square"] = "Sketch square = null!;",
        ["small"] = "Sketch small = null!;",
        ["wide"] = "Sketch wide = null!;",
        ["lowCircle"] = "Sketch lowCircle = null!;",
        ["highCircle"] = "Sketch highCircle = null!;",
        ["section"] = "Sketch section = null!;",
        ["circlePoint"] = "Point3D circlePoint = default;",
        ["near"] = "Point3D near = default;",
        ["lowArc"] = "ThreePointArc lowArc = null!;",
        ["highArc"] = "ThreePointArc highArc = null!;",
        ["edgeA"] = "Edge edgeA = default;",
        ["edgeB"] = "Edge edgeB = default;",
        ["edge"] = "Edge edge = default;",
        ["face"] = "Face face = default;",
        ["faceA"] = "Face faceA = default;",
        ["faceB"] = "Face faceB = default;",
        ["planeFace"] = "Face planeFace = default;",
        ["sphereFace"] = "Face sphereFace = default;",
        ["sphere"] = "Face sphere = default;",
        ["cylinder"] = "Face cylinder = default;",
        ["back"] = "Face back = default;",
        ["top"] = "Face top = default;",
        ["plan"] = "Curve plan = null!;",
        ["elevation"] = "Curve elevation = null!;",
        ["square200"] = "IShape[] square200 = [];",
        ["around"] = "Face[] around = [];",
        ["middleAcross"] = "IShape middleAcross = null!;",
        ["middleAlong"] = "IShape middleAlong = null!;",
        ["sections"] = "IShape[] sections = [];",
        ["rails"] = "IShape[] rails = [];",
        ["edges"] = "ShapeList<Edge> edges = null!;",
        ["topEdges"] = "ShapeList<Edge> topEdges = null!;",
        ["vertical"] = "ShapeList<Edge> vertical = null!;",
        ["roof"] = "Patch roof = null!;",
        ["tooBig"] = "Result<Part> tooBig = default!;",
        ["rounded"] = "Result<Part> rounded = default!;",
        ["pinMesh"] = "Kerf.Meshing.ShapeMesh pinMesh = null!;",
        ["token"] = "CancellationToken token = default;",
        ["block"] = "Shape block = default;",
        ["holes"] = "Shape[] holes = [];",
        ["rectangle"] = "ConstrainedSketch rectangle = null!;",
        ["sketch"] = "ConstrainedSketch sketch = null!;",
        ["withoutHeight"] = "ConstrainedSketch withoutHeight = null!;",
        ["solution"] = "SketchSolution solution = null!;",
    };

    // Where one name stands for something else, by a phrase of the example
    private static readonly (string In, string Name, string Declared)[] GivenIn =
    [
        ("A square hole in a smooth body", "hole", "Edge[] hole = [];"),
        ("UsualDrillPoint", "top", "Placement top = default;"),
    ];

    /// <summary>The guide's examples: the chapter, heading and line each is under, and its text.</summary>
    private static List<(string Chapter, string Heading, int Line, string Text)> Examples()
    {
        string folder = AppContext.BaseDirectory;
        while (!File.Exists(Path.Combine(folder, "modeling", "docs", "guide.md")))
            folder = Path.GetDirectoryName(folder) ?? throw new FileNotFoundException("No modeling/docs/guide.md above the tests.");
        var found = new List<(string, string, int, string)>();
        string chapter = "", heading = "";
        List<string>? text = null;
        int start = 0, line = 0;
        bool isOther = false;
        foreach (string s in File.ReadLines(Path.Combine(folder, "modeling", "docs", "guide.md")))
        {
            line++;
            if (text is null && !isOther)
            {
                if (s.StartsWith('#'))
                {
                    heading = s.TrimStart('#', ' ');
                    if (s.StartsWith("## ", StringComparison.Ordinal))
                        chapter = heading;
                }
                else if (s.StartsWith("```csharp", StringComparison.Ordinal))
                    (text, start) = ([], line);
                else if (s.StartsWith("```", StringComparison.Ordinal))
                    isOther = true;
            }
            else if (s.StartsWith("```", StringComparison.Ordinal))
            {
                if (text is not null)
                    found.Add((chapter, heading, start, string.Join('\n', text)));
                (text, isOther) = (null, false);
            }
            else
                text?.Add(s);
        }
        return found;
    }

    [Fact]
    public void Every_example_of_the_guide_compiles_with_the_usings_the_guide_gives()
    {
        var examples = Examples();
        // None lost to a change of the guide's form
        Assert.True(examples.Count >= 85, $"{examples.Count} examples found");
        string Usings(string text) => string.Join('\n', text.Split('\n').Where(s => s.StartsWith("using ", StringComparison.Ordinal))) + "\n";
        string first = Usings(examples[0].Text);
        string sketching = Usings(examples.Single(e => e.Heading == "The package").Text);
        Assert.Contains("using Kerf.Modeling;", first);
        Assert.Contains("using Kerf.Sketching;", sketching);
        var references = References();
        var failed = new List<string>();
        foreach (var (chapter, heading, line, text) in examples)
        {
            bool isWhole = text.StartsWith("#:package", StringComparison.Ordinal);
            var errors = Errors(isWhole ? "" : first, text, references);
            if (errors.Count > 0 && !isWhole && (chapter.StartsWith("10.", StringComparison.Ordinal) || text.Contains("ConstrainedSketch")))
                errors = Errors(sketching, text, references);
            // An example of usings alone has nothing to start
            if (text.Split('\n').All(s => s.Length == 0 || s[0] == '#' || s.StartsWith("using ", StringComparison.Ordinal)))
                errors.RemoveAll(e => e.Id == "CS5001");
            failed.AddRange(errors.Select(e => $"guide.md line {line + 1 + e.Location.GetMappedLineSpan().StartLinePosition.Line} ({heading}): {e.Id} {e.GetMessage(System.Globalization.CultureInfo.InvariantCulture)}"));
        }
        Assert.True(failed.Count == 0, string.Join('\n', failed));
    }

    // The names the compiler doesn't find
    private static List<string> Missing(List<RoslynDiagnostic> errors) =>
        [.. errors.Where(e => e.Id == "CS0103").Select(e => e.Location.SourceTree!.GetText().ToString(e.Location.SourceSpan)).Distinct()];

    private static List<RoslynDiagnostic> Errors(string usings, string text, List<MetadataReference> references)
    {
        var errors = Compiled(usings, "", text, references);
        var missing = Missing(errors);
        string declared = string.Join(' ', missing.Select(n => GivenIn.FirstOrDefault(g => g.Name == n && text.Contains(g.In)).Declared ?? Given.GetValueOrDefault(n)).Where(d => d is not null));
        return declared.Length == 0 ? errors : Compiled(usings, declared, text, references);
    }

    private static List<RoslynDiagnostic> Compiled(string usings, string declared, string text, List<MetadataReference> references)
    {
        // An example's own usings go to the top; its lines keep their numbers
        var lines = text.Split('\n');
        string own = string.Join('\n', lines.Where(s => s.StartsWith("using ", StringComparison.Ordinal) && s.Contains(';') && !s.Contains('(')));
        string body = string.Join('\n', lines.Select(s => s.StartsWith("#:", StringComparison.Ordinal) || (own.Length > 0 && own.Split('\n').Contains(s)) ? "" : s));
        string source = $"{Implicit}{usings}{own}\n{declared}\n#line 1\n{body}\n";
        var tree = CSharpSyntaxTree.ParseText(source, new CSharpParseOptions(LanguageVersion.Latest));
        var compilation = CSharpCompilation.Create("Example", [tree], references,
            new CSharpCompilationOptions(OutputKind.ConsoleApplication, nullableContextOptions: NullableContextOptions.Enable));
        return [.. compilation.GetDiagnostics().Where(d => d.Severity == DiagnosticSeverity.Error)];
    }

    // The usings the SDK gives a console program
    private const string Implicit = """
        using System; using System.Collections.Generic; using System.IO; using System.Linq; using System.Net.Http; using System.Threading; using System.Threading.Tasks;

        """;

    // The platform's assemblies and Kerf's own that a user of Kerf.Sketching has: never a test assembly
    private static List<MetadataReference> References()
    {
        var paths = ((string)AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES")!).Split(Path.PathSeparator)
            .Where(p => !Path.GetFileName(p).StartsWith("Kerf.", StringComparison.Ordinal)).ToList();
        paths.AddRange(Directory.GetFiles(Path.GetDirectoryName(typeof(ConstrainedSketch).Assembly.Location)!, "Kerf.*.dll")
            .Where(p => !Path.GetFileName(p).Contains("Tests", StringComparison.Ordinal)));
        return [.. paths.Select(p => (MetadataReference)MetadataReference.CreateFromFile(p))];
    }
}
