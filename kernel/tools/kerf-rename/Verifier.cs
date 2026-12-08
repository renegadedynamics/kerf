// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Text;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Microsoft.CodeAnalysis.Text;

namespace Kerf.Tools.Rename;

/// <summary>
/// Checks a run before it is written: compiles the solution with the new text, in memory, and lists the errors the
/// renames made; and finds the call sites whose bound symbol changed other than by the rename (risk 2 of the rename
/// spec: <c>Common</c> becoming <c>Intersect</c> can bind a call to another overload, silently).
/// </summary>
/// <remarks>
/// A name is checked where its text is an old name the plan renames or a new name the plan gives: the first are the
/// sites edited, the second the sites a new name could capture. A site keeps its binding when the symbol bound after is
/// the one bound before, renamed: found by the declaration's position, mapped through the edits of the declaring file.
/// A merged type's site must bind the target; a moved member's, the target type's member of the new name.
/// </remarks>
internal static class Verifier
{
    public static async Task<string> RunAsync(Loaded loaded, Plan plan, IReadOnlyDictionary<string, (string NewText, List<TextChange> Changes)> edits, TextWriter log)
    {
        var report = new StringBuilder();
        Solution after = loaded.Solution;
        foreach ((string path, (string newText, _)) in edits)
        {
            foreach (DocumentId id in after.GetDocumentIdsWithFilePath(path))
            {
                after = after.WithDocumentText(id, SourceText.From(newText));
            }
        }

        // Errors, before and after, by project
        var newErrors = new ConcurrentBag<(string Project, Diagnostic Diagnostic)>();
        var counts = new ConcurrentDictionary<string, (int Before, int After)>();
        var afterCompilations = new ConcurrentDictionary<ProjectId, Compilation>();
        await Parallel.ForEachAsync(after.Projects, async (project, ct) =>
        {
            Compilation compilation = (await project.GetCompilationAsync(ct))!;
            afterCompilations[project.Id] = compilation;
            var before = loaded.Compilations[project.Id].GetDiagnostics(ct).Where(d => d.Severity == DiagnosticSeverity.Error).ToList();
            var errors = compilation.GetDiagnostics(ct).Where(d => d.Severity == DiagnosticSeverity.Error).ToList();
            counts[project.Name] = (before.Count, errors.Count);
            var known = before.Select(d => d.Id + " " + d.GetMessage()).ToHashSet(StringComparer.Ordinal);
            foreach (Diagnostic error in errors.Where(d => !known.Contains(d.Id + " " + d.GetMessage())))
            {
                newErrors.Add((project.Name, error));
            }
        });

        log.WriteLine($"Verified: compiled with the new text; {newErrors.Count} new errors");
        report.AppendLine("Compile check (in memory, the new text):");
        foreach ((string project, (int before, int afterCount)) in counts.OrderBy(c => c.Key, StringComparer.Ordinal))
        {
            report.AppendLine($"  {project,-45} errors before {before,5}, after {afterCount,5}");
        }

        report.AppendLine();
        var distinct = newErrors.GroupBy(e => (e.Diagnostic.Location.SourceTree?.FilePath ?? "", e.Diagnostic.Location.SourceSpan.Start, e.Diagnostic.Id))
            .Select(g => g.First()).OrderBy(e => e.Diagnostic.Location.SourceTree?.FilePath, StringComparer.Ordinal)
            .ThenBy(e => e.Diagnostic.Location.SourceSpan.Start).ToList();
        report.AppendLine($"New errors ({distinct.Count} distinct sites), by code:");
        foreach (var group in distinct.GroupBy(e => e.Diagnostic.Id).OrderByDescending(g => g.Count()))
        {
            report.AppendLine($"  {group.Key}: {group.Count()}");
        }

        report.AppendLine();
        foreach ((string project, Diagnostic diagnostic) in distinct)
        {
            FileLinePositionSpan span = diagnostic.Location.GetLineSpan();
            string line = diagnostic.Location.SourceTree is { } tree ? tree.GetText().Lines[span.StartLinePosition.Line].ToString().Trim() : "";
            report.AppendLine($"  {span.Path}({span.StartLinePosition.Line + 1}): {diagnostic.Id} {diagnostic.GetMessage()}");
            report.AppendLine($"      | {(line.Length > 160 ? line[..160] + "…" : line)}");
        }

        report.AppendLine();
        report.Append(await RebindsAsync(loaded, plan, edits, after, afterCompilations, log));
        return report.ToString();
    }

    private static async Task<string> RebindsAsync(Loaded loaded, Plan plan, IReadOnlyDictionary<string, (string NewText, List<TextChange> Changes)> edits,
        Solution after, ConcurrentDictionary<ProjectId, Compilation> afterCompilations, TextWriter log)
    {
        var names = new HashSet<string>(plan.OldNames.Keys, StringComparer.Ordinal);
        names.UnionWith(plan.Names.Values);
        var rebinds = new ConcurrentBag<string>();
        var checkedSites = 0;
        var changesByPath = edits.ToDictionary(e => e.Key, e => e.Value.Changes.OrderBy(c => c.Span.Start).ToList(), StringComparer.OrdinalIgnoreCase);

        await Parallel.ForEachAsync(loaded.Documents, async (document, ct) =>
        {
            SyntaxNode root = (await document.GetSyntaxRootAsync(ct))!;
            SemanticModel? model = null;
            Document? afterDocument = null;
            SyntaxNode? afterRoot = null;
            SemanticModel? afterModel = null;
            List<TextChange> changes = changesByPath.GetValueOrDefault(document.FilePath!) ?? [];
            foreach (SyntaxToken token in root.DescendantTokens(descendIntoTrivia: true))
            {
                if (!token.IsKind(SyntaxKind.IdentifierToken) || !names.Contains(token.ValueText) || token.Parent is not SimpleNameSyntax name
                    || name.IsPartOfStructuredTrivia())
                {
                    continue;
                }

                model ??= await document.GetSemanticModelAsync(ct);
                ISymbol? before = Bound(model!, name, ct);
                if (before is null)
                {
                    continue;
                }

                int position = Map(changes, token.SpanStart);
                if (position < 0)
                {
                    continue;
                }

                afterDocument ??= after.GetDocument(document.Id)!;
                afterRoot ??= await afterDocument.GetSyntaxRootAsync(ct);
                afterModel ??= afterCompilations[document.Project.Id].GetSemanticModel(afterRoot!.SyntaxTree);
                SyntaxToken afterToken = afterRoot!.FindToken(position, findInsideTrivia: true);
                Interlocked.Increment(ref checkedSites);
                ISymbol? bound = afterToken.Parent is SimpleNameSyntax afterName ? Bound(afterModel, afterName, ct) : null;
                if (!Expected(before, bound, plan, changesByPath))
                {
                    FileLinePositionSpan line = name.GetLocation().GetLineSpan();
                    rebinds.Add($"  {line.Path}({line.StartLinePosition.Line + 1}): {token.ValueText}: {Describe(before)} -> {(bound is null ? "(nothing)" : Describe(bound))}");
                }
            }
        });

        log.WriteLine($"Rebinding check: {checkedSites} sites, {rebinds.Count} changed");
        var report = new StringBuilder();
        report.AppendLine($"Rebinding check: {checkedSites} sites named by an old or new name; {rebinds.Count} bind to something other than the renamed symbol:");
        foreach (string rebind in rebinds.Order(StringComparer.Ordinal))
        {
            report.AppendLine(rebind);
        }

        return report.ToString();
    }

    private static ISymbol? Bound(SemanticModel model, SimpleNameSyntax name, CancellationToken ct)
    {
        if (name.Parent is NameColonSyntax or NameEqualsSyntax && model.GetSymbolInfo(name, ct).Symbol is null)
        {
            return null;
        }

        SyntaxNode node = name;
        if (name.Parent is MemberAccessExpressionSyntax access && access.Name == name || name.Parent is MemberBindingExpressionSyntax)
        {
            node = name.Parent;
        }

        SymbolInfo info = model.GetSymbolInfo(node, ct);
        ISymbol? symbol = info.Symbol ?? (info.CandidateSymbols.Length == 1 ? info.CandidateSymbols[0] : null);
        if (symbol is null && node != name)
        {
            info = model.GetSymbolInfo(name, ct);
            symbol = info.Symbol ?? (info.CandidateSymbols.Length == 1 ? info.CandidateSymbols[0] : null);
        }

        return symbol is null ? null : Keys.Normalize(symbol);
    }

    /// <summary>A position in the old text mapped to the new.</summary>
    private static int Map(List<TextChange> changes, int position, bool last = true)
    {
        int delta = 0;
        foreach (TextChange change in changes)
        {
            if (change.Span.End <= position && !(change.Span.Length == 0 && change.Span.Start == position))
            {
                delta += change.NewText!.Length - change.Span.Length;
            }
            else if (change.Span.Start <= position && position < change.Span.End)
            {
                // Inside an edit: the last character of what replaced it (a renamed name, or Target.Name for a moved one)
                return change.Span.Start + delta + (last ? Math.Max(0, change.NewText!.Length - 1) : 0);
            }
            else
            {
                break;
            }
        }

        return position + delta;
    }

    private static bool Expected(ISymbol before, ISymbol? after, Plan plan, Dictionary<string, List<TextChange>> changesByPath)
    {
        if (after is null)
        {
            return false;
        }

        string? beforeKey = Keys.Of(before);
        if (beforeKey is not null && plan.Merges.TryGetValue(beforeKey, out INamedTypeSymbol? mergeTarget))
        {
            return SameDeclaration(mergeTarget, after, changesByPath);
        }

        if (beforeKey is not null && plan.Moves.TryGetValue(beforeKey, out INamedTypeSymbol? moveTarget))
        {
            if (plan.MoveStays.ContainsKey(beforeKey) && SameDeclaration(before, after, changesByPath))
            {
                return true;
            }

            return after.Name == plan.NameOf(beforeKey) && after.ContainingType?.Name == moveTarget.Name;
        }

        // The qualifier of a moved member becomes the target type
        if (before is INamedTypeSymbol && after is INamedTypeSymbol afterType && plan.MoveTargets.ContainsKey(Keys.Of(afterType) ?? ""))
        {
            return true;
        }

        if (before.ContainingType is { } owner && Keys.Of(owner) is { } ownerKey && plan.Merges.TryGetValue(ownerKey, out INamedTypeSymbol? ownerTarget))
        {
            return after.ContainingType?.Name == ownerTarget.Name && after.Name == (plan.NameOf(beforeKey ?? "") ?? before.Name);
        }

        return SameDeclaration(before, after, changesByPath);
    }

    /// <summary>Whether two symbols are one declaration, before and after the edits, by their declarations' positions.</summary>
    private static bool SameDeclaration(ISymbol before, ISymbol after, Dictionary<string, List<TextChange>> changesByPath)
    {
        Location? b = before.Locations.FirstOrDefault(l => l.IsInSource);
        Location? a = after.Locations.FirstOrDefault(l => l.IsInSource);
        if (b is null || a is null)
        {
            return b is null && a is null && DocumentationCommentId.CreateDeclarationId(before) == DocumentationCommentId.CreateDeclarationId(after);
        }

        if (!string.Equals(b.SourceTree!.FilePath, a.SourceTree!.FilePath, StringComparison.OrdinalIgnoreCase))
        {
            return false;
        }

        int mapped = Map(changesByPath.GetValueOrDefault(b.SourceTree.FilePath) ?? [], b.SourceSpan.Start, last: false);
        return mapped == a.SourceSpan.Start && before.Kind == after.Kind;
    }

    private static string Describe(ISymbol symbol) => symbol.ToDisplayString(SymbolDisplayFormat.CSharpShortErrorMessageFormat)
                                                      + (symbol.ContainingAssembly is { } assembly ? " [" + assembly.Name + "]" : "");
}

/// <summary>
/// Call sites of a member that leave a parameter to its default (unit R1: a default that changes, and every caller that
/// relied on the old one, to be given the old value explicitly).
/// </summary>
internal static class DefaultedCalls
{
    public static async Task<string> FindAsync(Loaded loaded, IReadOnlyCollection<ISymbol> members, string parameterName, TextWriter log)
    {
        var keys = members.Select(m => Keys.Of(m)).Where(k => k is not null).ToHashSet(StringComparer.Ordinal);
        var names = members.Select(m => m.Name).ToHashSet(StringComparer.Ordinal);
        var sites = new System.Collections.Concurrent.ConcurrentBag<string>();
        await Parallel.ForEachAsync(loaded.Documents, async (document, ct) =>
        {
            SyntaxNode root = (await document.GetSyntaxRootAsync(ct))!;
            SemanticModel? model = null;
            foreach (InvocationExpressionSyntax call in root.DescendantNodes().OfType<InvocationExpressionSyntax>())
            {
                string? called = call.Expression switch
                {
                    MemberAccessExpressionSyntax access => access.Name.Identifier.ValueText,
                    IdentifierNameSyntax identifier => identifier.Identifier.ValueText,
                    MemberBindingExpressionSyntax binding => binding.Name.Identifier.ValueText,
                    _ => null,
                };
                if (called is null || !names.Contains(called))
                {
                    continue;
                }

                model ??= await document.GetSemanticModelAsync(ct);
                if (model!.GetSymbolInfo(call, ct).Symbol is not IMethodSymbol method || Keys.Of(method) is not { } key || !keys.Contains(key))
                {
                    continue;
                }

                IMethodSymbol declared = (IMethodSymbol)Keys.Normalize(method);
                int ordinal = declared.Parameters.ToList().FindIndex(p => p.Name == parameterName);
                // The receiver of an extension called as one is not in the argument list
                int given = call.ArgumentList.Arguments.Count(a => a.NameColon is null);
                bool named = call.ArgumentList.Arguments.Any(a => a.NameColon?.Name.Identifier.ValueText == parameterName);
                bool staticForm = method.ReducedFrom is null && call.Expression is MemberAccessExpressionSyntax { Expression: var left }
                                  && model.GetSymbolInfo(left, ct).Symbol is INamedTypeSymbol && declared.ContainingType?.IsExtension == true;
                if (!named && given - (staticForm ? 1 : 0) <= ordinal)
                {
                    FileLinePositionSpan line = call.GetLocation().GetLineSpan();
                    sites.Add($"  {line.Path}({line.StartLinePosition.Line + 1}): {call.ToString().Split('\n')[0].Trim()}");
                }
            }
        });

        log.WriteLine($"Calls leaving {parameterName} to its default: {sites.Count}");
        var report = new StringBuilder();
        report.AppendLine($"Calls of {string.Join(", ", members.Select(m => m.ToDisplayString()))} leaving {parameterName} to its default ({sites.Count}):");
        foreach (string site in sites.Order(StringComparer.Ordinal))
        {
            report.AppendLine(site);
        }

        return report.ToString();
    }
}
