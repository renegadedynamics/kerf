// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Text;
using System.Text.RegularExpressions;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Microsoft.CodeAnalysis.Text;

namespace Kerf.Tools.Rename;

/// <summary>
/// <c>strip-casts</c> (unit D3): the kernel's typed shapes (<c>Face</c>, <c>Edge</c>, …) return their own type from
/// <c>Moved</c>, <c>Located</c>, <c>Oriented</c> and <c>WithComplementedOrientation</c>, where they returned <c>Shape</c>, so
/// the casts R2's <c>rewrite-twins</c> wrote round those calls (<c>(Face)face.Moved(p)</c>) are identity conversions. It
/// removes each such cast (and the parentheses that only held it), and proves nothing else changes: it compiles the
/// solution a second time with those members' return types written back as <c>Shape</c> (in memory) and compares, in every
/// document that calls them, each call's, creation's, operator's and indexer's bound symbol and each inferred type
/// (<c>var</c>, an implicit array, a collection expression, a lambda's return). A difference is listed, never changed:
/// the target is none.
/// Run on a tree that has the typed members (after D3's merge); nothing changes where it has not.
/// </summary>
internal static class CastStripper
{
    private static readonly string[] Members = ["Moved", "Located", "Oriented", "WithComplementedOrientation"];

    private static readonly string[] TypedShapes = ["Vertex", "Edge", "Wire", "Face", "Shell", "Solid", "CompositeSolid", "Compound"];

    // The typed members' declarations, as the kernel writes them: "public readonly Face Moved(" and the like
    private static readonly Regex Declaration = new(
        @"public readonly (?<type>" + string.Join("|", TypedShapes) + @") (?<name>" + string.Join("|", Members) + @")\(",
        RegexOptions.CultureInvariant);

    public static async Task<int> RunAsync(Loaded loaded, bool dryRun, string? reportPath, TextWriter log)
    {
        // The solution as it was: the typed members' return types written back as Shape
        Solution before = loaded.Solution;
        int retyped = 0;
        foreach (Project project in loaded.Solution.Projects)
        {
            foreach (Document document in project.Documents)
            {
                if (document.FilePath is not { } path || !path.Replace('\\', '/').Contains("/TopoDS/", StringComparison.Ordinal))
                {
                    continue;
                }

                string text = (await document.GetTextAsync()).ToString();
                string old = Declaration.Replace(text, m => m.Groups["type"].Value == Path.GetFileNameWithoutExtension(path)
                    ? $"public readonly Shape {m.Groups["name"].Value}(" : m.Value);
                if (old != text)
                {
                    retyped += Declaration.Matches(text).Count(m => m.Groups["type"].Value == Path.GetFileNameWithoutExtension(path));
                    before = before.WithDocumentText(document.Id, SourceText.From(old, Encoding.UTF8));
                }
            }
        }

        // Where the kernel is a package (Swarf, Bento), its sources aren't here to compile a second time: the casts are
        // stripped where the kernel referenced returns the typed shape, and the bindings aren't compared (said in the report)
        bool compare = retyped > 0;
        if (!compare)
        {
            bool typed = loaded.Compilations.Values.Any(c => c.GetTypeByMetadataName("Kerf.Topology.Face") is { } face
                && face.GetMembers("Moved").OfType<IMethodSymbol>().Any(m => m.ReturnType.Name == "Face"));
            if (!typed)
            {
                log.WriteLine("strip-casts: the kernel referenced doesn't return its typed shapes from Moved/Located (before 0.11.0): nothing to do");
                return 1;
            }

            log.WriteLine("strip-casts: the kernel is referenced as a package: stripping the identity casts, without comparing the bindings");
        }
        else
        {
            log.WriteLine($"strip-casts: {retyped} typed members; comparing the bindings with them returning Shape");
        }

        var notices = new ConcurrentBag<string>();
        var results = new ConcurrentBag<(string Path, string Text, int Count)>();
        int compared = 0;
        await Parallel.ForEachAsync(loaded.Documents, async (document, ct) =>
        {
            string text = (await document.GetTextAsync(ct)).ToString();
            if (!Members.Any(m => text.Contains(m + "(", StringComparison.Ordinal)) || document.FilePath!.Replace('\\', '/').Contains("/TopoDS/", StringComparison.Ordinal))
            {
                return;
            }

            Interlocked.Increment(ref compared);
            SemanticModel after = (await document.GetSemanticModelAsync(ct))!;
            SyntaxNode root = (await document.GetSyntaxRootAsync(ct))!;
            Document? old = before.GetDocument(document.Id);
            SemanticModel? was = old is null ? null : await old.GetSemanticModelAsync(ct);
            SyntaxNode? oldRoot = old is null ? null : await old.GetSyntaxRootAsync(ct);
            string Where(SyntaxNode n) => $"{document.FilePath}({n.GetLocation().GetLineSpan().StartLinePosition.Line + 1})";

            // 1. The bindings, before and after, node by node (the document's text is the same in both)
            if (compare && was is not null && oldRoot is not null)
            {
                var oldNodes = oldRoot.DescendantNodes().ToDictionary(n => (n.Span, n.RawKind));
                foreach (SyntaxNode node in root.DescendantNodes())
                {
                    if (!oldNodes.TryGetValue((node.Span, node.RawKind), out SyntaxNode? oldNode))
                    {
                        continue;
                    }

                    switch (node)
                    {
                        case InvocationExpressionSyntax or BaseObjectCreationExpressionSyntax or BinaryExpressionSyntax or AssignmentExpressionSyntax
                            or ElementAccessExpressionSyntax or PrefixUnaryExpressionSyntax or ConditionalAccessExpressionSyntax:
                            string a = Key(after.GetSymbolInfo(node, ct).Symbol), b = Key(was.GetSymbolInfo(oldNode, ct).Symbol);
                            if (a != b)
                            {
                                notices.Add($"{Where(node)}: binds {a}, was {b}: {Short(node)}");
                            }

                            break;
                        case VariableDeclarationSyntax { Type.IsVar: true } declaration:
                            foreach (VariableDeclaratorSyntax variable in declaration.Variables)
                            {
                                Compare(variable, after.GetDeclaredSymbol(variable, ct) is ILocalSymbol l ? l.Type : null,
                                        was.GetDeclaredSymbol(oldNodes[(variable.Span, variable.RawKind)], ct) is ILocalSymbol o ? o.Type : null, "var");
                            }

                            break;
                        case ImplicitArrayCreationExpressionSyntax or CollectionExpressionSyntax or LambdaExpressionSyntax or ConditionalExpressionSyntax
                            or SwitchExpressionSyntax or DeclarationExpressionSyntax:
                            Compare(node, after.GetTypeInfo(node, ct).ConvertedType, was.GetTypeInfo(oldNode, ct).ConvertedType, "type");
                            break;
                    }
                }
            }

            void Compare(SyntaxNode node, ITypeSymbol? a, ITypeSymbol? b, string what)
            {
                string ta = a?.ToDisplayString() ?? "?", tb = b?.ToDisplayString() ?? "?";
                if (ta != tb)
                {
                    notices.Add($"{Where(node)}: {what} is {ta}, was {tb}: {Short(node)}");
                }
            }

            // 2. The casts that are identity conversions now
            var edits = new List<(TextSpan Span, string Text)>();
            foreach (CastExpressionSyntax cast in root.DescendantNodes().OfType<CastExpressionSyntax>())
            {
                if (cast.Ancestors().OfType<CastExpressionSyntax>().Any(outer => edits.Any(e => e.Span.Contains(outer.Span))))
                {
                    continue;   // inside a cast already removed (a doubled cast): its text is the outer edit's
                }

                ExpressionSyntax operand = cast.Expression;
                while (operand is ParenthesizedExpressionSyntax p)
                {
                    operand = p.Expression;
                }

                // A doubled cast, (Face)(Face)face.Moved(p): look through the inner one too
                ExpressionSyntax inner = operand;
                while (inner is CastExpressionSyntax c2 && SymbolEqualityComparer.Default.Equals(after.GetTypeInfo(c2.Type, ct).Type, after.GetTypeInfo(cast.Type, ct).Type))
                {
                    inner = c2.Expression;
                    while (inner is ParenthesizedExpressionSyntax p2)
                    {
                        inner = p2.Expression;
                    }
                }

                if (inner is not InvocationExpressionSyntax call
                    || after.GetSymbolInfo(call, ct).Symbol is not IMethodSymbol { Name: var name } method
                    || !Members.Contains(name)
                    || method.ContainingType is not { ContainingNamespace: var ns, Name: var owner }
                    || ns.ToDisplayString() != "Kerf.Topology" || !TypedShapes.Contains(owner)
                    || !SymbolEqualityComparer.Default.Equals(after.GetTypeInfo(cast.Type, ct).Type, method.ReturnType))
                {
                    continue;
                }

                // The parentheses that held only the cast (R2 wrote ((Face)x.Moved(p)).Member): they go with it
                SyntaxNode replaced = cast.Parent is ParenthesizedExpressionSyntax held ? held : cast;
                edits.Add((replaced.Span, inner.ToString()));
            }

            if (edits.Count > 0)
            {
                var builder = new StringBuilder(text);
                foreach (var (span, written) in edits.OrderByDescending(e => e.Span.Start))
                {
                    builder.Remove(span.Start, span.Length).Insert(span.Start, written);
                }

                results.Add((document.FilePath!, builder.ToString(), edits.Count));
            }
        });

        int casts = results.Sum(r => r.Count);
        var report = new StringBuilder();
        report.AppendLine($"strip-casts: {casts} casts removed in {results.Count} files; {compared} documents compared; {notices.Count} differences");
        foreach (var (path, _, count) in results.OrderBy(r => r.Path, StringComparer.Ordinal))
        {
            report.AppendLine($"  {count,4}  {path}");
        }

        report.AppendLine();
        report.AppendLine(compare
            ? "Bindings that differ with the typed members (judge each; the target is none):"
            : "Bindings not compared: the kernel is a package here, so there are no sources to compile with the members returning Shape.");
        foreach (string notice in notices.OrderBy(n => n, StringComparer.Ordinal))
        {
            report.AppendLine("  " + notice);
        }

        if (reportPath is not null)
        {
            File.WriteAllText(reportPath, report.ToString());
        }

        log.WriteLine(report.ToString().Split('\n')[0]);
        if (!dryRun)
        {
            foreach (var (path, written, _) in results)
            {
                File.WriteAllText(path, written, new UTF8Encoding(File.ReadAllBytes(path).AsSpan().StartsWith((byte[])[0xEF, 0xBB, 0xBF])));
            }
        }

        return notices.IsEmpty ? 0 : 3;
    }

    private static string Key(ISymbol? symbol) => symbol is null ? "(nothing)"
        : (symbol is IMethodSymbol m ? (m.ReducedFrom ?? m).OriginalDefinition : symbol.OriginalDefinition).ToDisplayString();

    private static string Short(SyntaxNode node)
    {
        string s = Regex.Replace(node.ToString(), @"\s+", " ");
        return s.Length > 140 ? s[..140] + "…" : s;
    }
}
