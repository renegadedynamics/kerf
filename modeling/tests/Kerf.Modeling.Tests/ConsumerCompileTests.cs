// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using RoslynDiagnostic = Microsoft.CodeAnalysis.Diagnostic;

namespace Kerf.Modeling.Tests;

/// <summary>
/// Code compiled as a consumer of Kerf.Modeling would compile it: an assembly that Kerf.Modeling grants no internals to,
/// against the libraries this test runs on (OPS-A review, S3). Before OPS-A, <c>v1 - v2</c> of two vertices bound to
/// Kerf.Modeling's internal extension operators on kernel shapes, compiled, and threw <see cref="MethodAccessException"/>
/// when run: the compiler bound an internal extension operator it couldn't call. The algebra on kernel shapes is named
/// methods now (decision 66010), so each of these is a compile error.
/// </summary>
public class ConsumerCompileTests
{
    private const string Usings = "using Kerf.Geometry; using Kerf.Modeling; using Kerf.Topology;\n";

    private const string Shapes = """
        var box = new Box(1, 1, 1);
        Vertex v1 = box.Vertices()[0], v2 = box.Vertices()[1];
        Solid s = box.Solids()[0];
        Face f = box.Faces()[0];
        Edge e = box.Edges()[0];
        Shape any = box.Shape;
        """;

    // The control: the objects' operators, which are public, compile in the consumer
    [Fact]
    public void The_objects_algebra_compiles_in_a_consumer() =>
        Assert.Empty(Errors("Part sum = box + new Box(2, 2, 2); Part cut = box - new Box(2, 2, 2); Part both = box & new Box(2, 2, 2);"));

    [Theory]
    [InlineData("var x = v1 + v2;")]
    [InlineData("var x = v1 - v2;")]
    [InlineData("var x = s + s;")]
    [InlineData("var x = s - s;")]
    [InlineData("var x = s & s;")]
    [InlineData("var x = f + f;")]
    [InlineData("var x = e - any;")]
    [InlineData("var x = s - new[] { any };")]
    [InlineData("var x = any & any;")]
    public void The_algebra_on_kernel_shapes_is_a_compile_error_in_a_consumer(string statement)
    {
        var errors = Errors(statement);
        Assert.Contains(errors, d => d.Id is "CS0019" or "CS0122");
    }

    private static List<RoslynDiagnostic> Errors(string statement)
    {
        var tree = CSharpSyntaxTree.ParseText(Usings + Shapes + "\n" + statement + "\n",
                                              new CSharpParseOptions(LanguageVersion.Preview));
        var compilation = CSharpCompilation.Create("Consumer", [tree], References(),
                                                   new CSharpCompilationOptions(OutputKind.ConsoleApplication));
        return [.. compilation.GetDiagnostics().Where(d => d.Severity == DiagnosticSeverity.Error)];
    }

    // The platform's assemblies and Kerf's own as this test runs on them: never the test assembly, which Kerf.Modeling grants
    // its internals
    private static List<MetadataReference> References()
    {
        var paths = ((string)AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES")!).Split(Path.PathSeparator)
            .Where(p => !Path.GetFileName(p).StartsWith("Kerf.", StringComparison.Ordinal))
            .ToList();
        string here = Path.GetDirectoryName(typeof(Kerf.Modeling.Part).Assembly.Location)!;
        paths.AddRange(Directory.GetFiles(here, "Kerf.*.dll")
                                .Where(p => !Path.GetFileName(p).Contains("Tests", StringComparison.Ordinal)
                                            && !Path.GetFileName(p).StartsWith("Kerf.UserCases", StringComparison.Ordinal)));
        return [.. paths.Select(p => (MetadataReference)MetadataReference.CreateFromFile(p))];
    }
}
