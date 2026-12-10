// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Text;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Microsoft.CodeAnalysis.Operations;
using Microsoft.CodeAnalysis.Text;

namespace Kerf.Tools.Rename;

/// <summary>
/// <c>wrap-angles</c> (unit ANG): rewrites the call sites of members whose angles become <c>Kerf.Geometry.Angle</c>,
/// binding them on the code as it is, before the signatures change. A table names each angle: its member, its slot
/// (a parameter's name, <c>return</c> for a method's result, <c>value</c> for a property or field) and the unit the
/// number is in today.
/// <list type="bullet">
/// <item>An argument bound to a listed parameter, an assignment or initializer of a listed property: written
/// <c>Angle.FromDegrees(e)</c> or <c>Angle.FromRadians(e)</c>.</item>
/// <item>A listed method's result or a listed property read, used as a number: <c>.Degrees</c> or <c>.Radians</c>
/// appended (<c>?.</c> when the member is nullable).</item>
/// <item>A listed result passed straight to a listed parameter in the same unit: left as it is (the angle flows).</item>
/// <item><c>x * DegToRad</c> (or <c>* (Math.PI / 180)</c>) given in radians becomes <c>Angle.FromDegrees(x)</c>, and a
/// radian result times <c>RadToDeg</c> becomes <c>.Degrees</c>: the same multiplication the angle makes, so the same
/// bits. No other form is collapsed.</item>
/// <item>Rows marked <c>keeps-double</c> keep an internal <c>double</c> overload: callers in the
/// <c>--internal-callers</c> assemblies, which see it, aren't wrapped.</item>
/// </list>
/// It never guesses: anything else (a method group, a <c>default</c> argument, a compound assignment) is listed.
/// </summary>
internal static class AngleWrapper
{
    private sealed record Row(string Member, string Slot, bool Degrees, bool KeepsDouble, bool Retype, bool Report = false);

    /// <summary>A retyped parameter's uses: the number it held, read from the angle, and whether the angle can be passed on as it is.</summary>
    private sealed record Retyped(string Access, bool PassesAsIs, bool Degrees);

    /// <summary>Inserts <paramref name="Text"/> at <paramref name="Position"/> of the original text and deletes the
    /// <paramref name="Length"/> characters from there; at one position, insertions go in by <paramref name="Order"/>.</summary>
    private sealed record Edit(int Position, int Length, string Text, int Order);

    public static async Task<int> RunAsync(Loaded loaded, string tablePath, IReadOnlyCollection<string> internalCallers, bool dryRun,
        string? reportPath, TextWriter log, string? renamesPath = null)
    {
        var rows = new Dictionary<(string, string), Row>();
        foreach (string raw in File.ReadLines(tablePath))
        {
            string line = raw.Split('#')[0].TrimEnd();
            if (line.Length == 0 || line.StartsWith("member\t", StringComparison.Ordinal))
            {
                continue;
            }

            string[] f = line.Split('\t');
            if (f.Length < 3 || f[2] is not ("degrees" or "radians"))
            {
                throw new FormatException("wrap-angles: bad row: " + raw);
            }

            string flag = f.Length > 3 ? f[3] : "";
            rows[(f[0], f[1])] = new Row(f[0], f[1], f[2] == "degrees", flag == "keeps-double", flag == "retype", flag == "report");
        }

        // A tree already renamed (apply-tsv run first, while it still compiles): a row also matches by the new name of its
        // member or parameter, from the release's parameter and member rows
        if (renamesPath is not null)
        {
            foreach (string raw in File.ReadLines(renamesPath))
            {
                string[] f = raw.Split('\t');
                if (f.Length < 3 || f[0] is not ("parameter" or "member"))
                {
                    continue;
                }

                if (f[0] == "parameter" && f[1].IndexOf('(') is var open and > 0 && f[1].EndsWith(')'))
                {
                    string member = f[1][..open], oldName = f[1][(open + 1)..^1];
                    if (rows.TryGetValue((member, oldName), out Row? row))
                    {
                        rows.TryAdd((member, f[2]), row with { Slot = f[2] });
                    }
                }
                else if (f[0] == "member" && f[1].LastIndexOf('.') is var dot and > 0)
                {
                    string renamed = f[1][..dot] + "." + f[2];
                    foreach (var key in rows.Keys.Where(k => k.Item1 == f[1]).ToList())
                    {
                        rows.TryAdd((renamed, key.Item2), rows[key] with { Member = renamed });
                    }
                }
            }
        }

        var used = new ConcurrentDictionary<(string, string), int>();
        var notices = new ConcurrentBag<string>();
        var results = new ConcurrentBag<(string Path, string Text, int Count)>();
        await Parallel.ForEachAsync(loaded.Documents, async (document, ct) =>
        {
            SemanticModel model = (await document.GetSemanticModelAsync(ct))!;
            SyntaxNode root = (await document.GetSyntaxRootAsync(ct))!;
            Microsoft.CodeAnalysis.Text.SourceText text = await document.GetTextAsync(ct);
            bool internalCaller = internalCallers.Contains(document.Project.AssemblyName);
            var edits = new List<Edit>();
            var needsAngle = new List<int>();
            string Where(SyntaxNode n) => $"{document.FilePath}({n.GetLocation().GetLineSpan().StartLinePosition.Line + 1})";

            // The results and reads of listed members, by the expression that carries them
            var carried = new Dictionary<TextSpan, (Row Row, ExpressionSyntax At, bool Nullable)>();
            foreach (SyntaxNode node in root.DescendantNodes())
            {
                if (node is InvocationExpressionSyntax called && model.GetSymbolInfo(called, ct).Symbol is IMethodSymbol target
                    && rows.TryGetValue((KeyOf(target), "call"), out Row? reported) && reported.Report
                    && target.Parameters.Any(p => p.Type.SpecialType == SpecialType.System_Double))
                {
                    // A call that still compiles but may now be refused at run time (a number given where the member
                    // wants an Angle for some of its cases): listed, never changed
                    used.AddOrUpdate((reported.Member, reported.Slot), 1, (_, n) => n + 1);
                    notices.Add($"{Where(called)}: {reported.Member} with a number, refused if the constraint is an angle's (give an Angle then): {called}");
                }

                if (node is InvocationExpressionSyntax invocation && model.GetSymbolInfo(invocation, ct).Symbol is IMethodSymbol method
                    && rows.TryGetValue((KeyOf(method), "return"), out Row? row))
                {
                    carried[invocation.Span] = (row, invocation, method.ReturnType.OriginalDefinition.SpecialType == SpecialType.System_Nullable_T);
                }
                else if (node is SimpleNameSyntax name && model.GetSymbolInfo(name, ct).Symbol is IPropertySymbol or IFieldSymbol
                         && model.GetSymbolInfo(name, ct).Symbol is { } member && rows.TryGetValue((KeyOf(member), "value"), out Row? valueRow)
                         && !IsWritten(name) && !IsDeclarationOrNameOf(name))
                {
                    ExpressionSyntax at = name.Parent is MemberAccessExpressionSyntax access && access.Name == name ? access
                        : name.Parent is MemberBindingExpressionSyntax binding ? binding : name;
                    ITypeSymbol type = member is IPropertySymbol p ? p.Type : ((IFieldSymbol)member).Type;
                    carried[at.Span] = (valueRow, at, type.OriginalDefinition.SpecialType == SpecialType.System_Nullable_T);
                }
            }

            // Retyped parameters (rows marked retype): the declaration takes an Angle, and each use in the body reads the
            // number it held before, in its unit, so the body computes exactly as it did
            var retyped = new Dictionary<IParameterSymbol, Retyped>(SymbolEqualityComparer.Default);
            foreach (ParameterSyntax declaration in root.DescendantNodes().OfType<ParameterSyntax>())
            {
                if (declaration.Type is null || model.GetDeclaredSymbol(declaration, ct) is not IParameterSymbol parameter
                    || parameter.ContainingSymbol is not IMethodSymbol owner || !rows.TryGetValue((KeyOf(owner), parameter.Name), out Row? row) || !row.Retype)
                {
                    continue;
                }

                if (owner.MethodKind == MethodKind.Constructor && owner.ContainingType.IsRecord && declaration.Parent?.Parent is TypeDeclarationSyntax)
                {
                    notices.Add($"{Where(declaration)}: {row.Member}({row.Slot}) is a positional record parameter, by hand");
                    continue;
                }

                used.AddOrUpdate((row.Member, row.Slot), 1, (_, n) => n + 1);
                string unit = row.Degrees ? "Degrees" : "Radians";
                bool nullableBefore = parameter.Type.OriginalDefinition.SpecialType == SpecialType.System_Nullable_T;
                needsAngle.Add(declaration.SpanStart);
                if (declaration.Default is null || (parameter.HasExplicitDefaultValue && parameter.ExplicitDefaultValue is double d && d == 0 && !double.IsNegative(d)))
                {
                    edits.Add(new Edit(declaration.Type.SpanStart, declaration.Type.Span.Length, AngleAt(model, declaration.SpanStart) + (nullableBefore ? "?" : ""), 0));
                    if (declaration.Default is not null)
                    {
                        edits.Add(new Edit(declaration.Default.Value.SpanStart, declaration.Default.Value.Span.Length, "default", 0));
                    }

                    retyped[parameter] = new Retyped(nullableBefore ? $"{parameter.Name}?.{unit}" : $"{parameter.Name}.{unit}", PassesAsIs: !nullableBefore, row.Degrees);
                }
                else
                {
                    edits.Add(new Edit(declaration.Type.SpanStart, declaration.Type.Span.Length, "Angle?", 0));
                    edits.Add(new Edit(declaration.Default.Value.SpanStart, declaration.Default.Value.Span.Length, "null", 0));
                    string fallback = declaration.Default.Value.ToString();
                    retyped[parameter] = new Retyped(fallback == "null" ? $"{parameter.Name}?.{unit}" : $"({parameter.Name}?.{unit} ?? {fallback})", PassesAsIs: false, row.Degrees);
                }
            }

            var uses = new List<(IdentifierNameSyntax Name, Retyped How)>();
            if (retyped.Count > 0)
            {
                foreach (IdentifierNameSyntax name in root.DescendantNodes().OfType<IdentifierNameSyntax>())
                {
                    if (model.GetSymbolInfo(name, ct).Symbol is IParameterSymbol p && retyped.TryGetValue(p.OriginalDefinition, out Retyped? how)
                        && name.Parent is not NameColonSyntax && !IsDeclarationOrNameOf(name))
                    {
                        uses.Add((name, how));
                    }
                }
            }

            var flows = new HashSet<TextSpan>();
            foreach (SyntaxNode node in root.DescendantNodes())
            {
                switch (node)
                {
                    case ArgumentSyntax argument when model.GetOperation(argument, ct) is IArgumentOperation { Parameter: { } parameter } op:
                    {
                        if (parameter.ContainingSymbol is not IMethodSymbol owner || !rows.TryGetValue((KeyOf(owner), parameter.Name), out Row? row))
                        {
                            break;
                        }

                        if (row.KeepsDouble && internalCaller)
                        {
                            break;
                        }

                        used.AddOrUpdate((row.Member, row.Slot), 1, (_, n) => n + 1);
                        Wrap(argument.Expression, row, op.ArgumentKind == ArgumentKind.DefaultValue);
                        break;
                    }

                    case AssignmentExpressionSyntax assignment when Written(assignment.Left) is { } target
                                                                && model.GetSymbolInfo(target, ct).Symbol is IPropertySymbol or IFieldSymbol
                                                                && model.GetSymbolInfo(target, ct).Symbol is { } member
                                                                && rows.TryGetValue((KeyOf(member), "value"), out Row? row):
                        used.AddOrUpdate((row.Member, row.Slot), 1, (_, n) => n + 1);
                        if (!assignment.IsKind(SyntaxKind.SimpleAssignmentExpression))
                        {
                            notices.Add($"{Where(assignment)}: compound assignment of {row.Member}, by hand: {assignment}");
                            break;
                        }

                        Wrap(assignment.Right, row, false);
                        break;
                }
            }

            foreach ((IdentifierNameSyntax name, Retyped how) in uses)
            {
                if (flows.Contains(name.Span))
                {
                    continue;
                }

                if (name.Parent is AssignmentExpressionSyntax assigned && assigned.Left == name || name.Parent is PrefixUnaryExpressionSyntax or PostfixUnaryExpressionSyntax
                    || name.Parent is ArgumentSyntax { RefKindKeyword.RawKind: not 0 })
                {
                    notices.Add($"{Where(name)}: {name} (now an Angle) is written, by hand");
                    continue;
                }

                edits.Add(new Edit(name.SpanStart, name.Span.Length, how.Access, 0));
            }

            foreach ((TextSpan span, (Row row, ExpressionSyntax at, bool nullable)) in carried)
            {
                if (flows.Contains(span))
                {
                    continue;
                }

                used.AddOrUpdate((row.Member, row.Slot), 1, (_, n) => n + 1);
                if (at.Parent is ExpressionStatementSyntax)
                {
                    continue;   // a result thrown away
                }

                string unit = row.Degrees ? "Degrees" : "Radians";
                // r * RadToDeg (radians given as degrees): the angle's own .Degrees is the same multiplication
                if (!row.Degrees && Parent(at) is BinaryExpressionSyntax { RawKind: (int)SyntaxKind.MultiplyExpression } times
                    && Skip(times.Left) == at && IsFactor(times.Right, toRadians: false))
                {
                    edits.Add(new Edit(at.Span.End, 0, (nullable ? "?." : ".") + "Degrees", 1));
                    edits.Add(new Edit(times.Left.Span.End, times.Span.End - times.Left.Span.End, "", 0));
                    continue;
                }

                if (!row.Degrees && Parent(at) is BinaryExpressionSyntax { RawKind: (int)SyntaxKind.MultiplyExpression } times2
                    && Skip(times2.Right) == at && IsFactor(times2.Left, toRadians: false))
                {
                    edits.Add(new Edit(times2.Span.Start, at.SpanStart - times2.Span.Start, "", -1));
                    edits.Add(new Edit(at.Span.End, 0, (nullable ? "?." : ".") + "Degrees", 1));
                    continue;
                }

                edits.Add(new Edit(at.Span.End, 0, (nullable ? "?." : ".") + unit, 1));
            }

            if (edits.Count == 0)
            {
                return;
            }

            string newText = Apply(text.ToString(), edits);
            if (needsAngle.Count > 0 && !HasAngleInScope(model, needsAngle[0]))
            {
                newText = AddUsing(newText);
            }

            results.Add((document.FilePath!, newText, edits.Count));
            return;

            void Wrap(ExpressionSyntax expression, Row row, bool defaulted)
            {
                if (defaulted)
                {
                    return;
                }

                ExpressionSyntax inner = Skip(expression);
                if (carried.TryGetValue(inner.Span, out var c) && c.Row.Degrees == row.Degrees)
                {
                    flows.Add(inner.Span);   // an angle passed on in its unit: nothing to write
                    return;
                }

                if (inner is IdentifierNameSyntax id && uses.FirstOrDefault(u => u.Name.Span == id.Span).How is { PassesAsIs: true } how && how.Degrees == row.Degrees)
                {
                    flows.Add(id.Span);      // a retyped parameter passed on in its unit
                    return;
                }

                if (inner is LiteralExpressionSyntax { RawKind: (int)SyntaxKind.DefaultLiteralExpression or (int)SyntaxKind.NullLiteralExpression })
                {
                    notices.Add($"{Where(expression)}: {inner} given for {row.Member}({row.Slot}), by hand");
                    return;
                }

                needsAngle.Add(expression.SpanStart);
                // x * DegToRad given in radians: Angle.FromDegrees(x) is the same multiplication
                if (!row.Degrees && inner is BinaryExpressionSyntax { RawKind: (int)SyntaxKind.MultiplyExpression } times && IsFactor(times.Right, toRadians: true))
                {
                    edits.Add(new Edit(expression.SpanStart, inner.SpanStart - expression.SpanStart, AngleAt(model, expression.SpanStart) + ".FromDegrees(", -1000 - expression.Span.Length));
                    edits.Add(new Edit(times.Left.Span.End, expression.Span.End - times.Left.Span.End, ")", 1000 - expression.Span.Length));
                    return;
                }

                string factory = AngleAt(model, expression.SpanStart) + (row.Degrees ? ".FromDegrees(" : ".FromRadians(");
                edits.Add(new Edit(expression.SpanStart, 0, factory, -1000 - expression.Span.Length));
                edits.Add(new Edit(expression.Span.End, 0, ")", 1000 + expression.Span.Length));
            }
        });

        int files = 0, changes = 0;
        foreach ((string path, string newText, int count) in results.OrderBy(r => r.Path, StringComparer.Ordinal))
        {
            files++;
            changes += count;
            if (!dryRun)
            {
                File.WriteAllText(path, newText, Program.EncodingOf(path));
            }
        }

        var report = new StringBuilder();
        report.AppendLine($"kerf-rename wrap-angles {tablePath}: {(dryRun ? "would change" : "changed")} {files} files, {changes} edits");
        report.AppendLine();
        report.AppendLine("Rows and the sites they matched:");
        foreach (Row row in rows.Values.OrderBy(r => r.Member, StringComparer.Ordinal).ThenBy(r => r.Slot, StringComparer.Ordinal))
        {
            report.AppendLine($"  {used.GetValueOrDefault((row.Member, row.Slot)),6}  {row.Member}({row.Slot}) {(row.Degrees ? "degrees" : "radians")}{(row.KeepsDouble ? " keeps-double" : "")}");
        }

        report.AppendLine();
        report.AppendLine($"Left for hand work ({notices.Count}):");
        foreach (string notice in notices.Order(StringComparer.Ordinal))
        {
            report.AppendLine("  " + notice);
        }

        if (reportPath is not null)
        {
            File.WriteAllText(reportPath, report.ToString());
        }

        log.Write(report.ToString());
        return 0;
    }

    /// <summary>The table's name for a member: its type's full name (an extension block's, its static class's) and name.</summary>
    private static string KeyOf(ISymbol symbol)
    {
        if (symbol is IMethodSymbol method)
        {
            method = method.ReducedFrom ?? method;
            symbol = method.OriginalDefinition;
            if (method.MethodKind == MethodKind.Constructor)
            {
                return TypeName(method.ContainingType) + "." + method.ContainingType.Name;
            }

            if (method.AssociatedSymbol is IPropertySymbol property)
            {
                symbol = property;
            }
        }

        // A symbol with no containing type (a local function's parameter, a top-level statement's local, a namespace's
        // type) is no table's member: an empty key matches no row (SWA, 9 December 2026: a NullReferenceException on Swarf)
        if (symbol.ContainingType is not { } type)
        {
            return "";
        }

        if (type.IsExtension)
        {
            type = type.ContainingType;
        }

        return TypeName(type) + "." + symbol.Name;
    }

    private static string TypeName(INamedTypeSymbol type)
    {
        string name = type.Name;
        for (INamedTypeSymbol? outer = type.ContainingType; outer is not null; outer = outer.ContainingType)
        {
            name = outer.Name + "." + name;
        }

        return type.ContainingNamespace is { IsGlobalNamespace: false } ns ? ns.ToDisplayString() + "." + name : name;
    }

    private static ExpressionSyntax Skip(ExpressionSyntax expression)
        => expression is ParenthesizedExpressionSyntax p ? Skip(p.Expression) : expression;

    private static SyntaxNode? Parent(SyntaxNode node)
    {
        SyntaxNode? parent = node.Parent;
        while (parent is ParenthesizedExpressionSyntax)
        {
            parent = parent.Parent;
        }

        return parent;
    }

    /// <summary>Whether the expression is π/180 (to radians) or 180/π (to degrees) as Kerf writes them.</summary>
    private static bool IsFactor(ExpressionSyntax expression, bool toRadians)
    {
        string text = string.Concat(expression.ToString().Where(c => !char.IsWhiteSpace(c)));
        string constant = toRadians ? "DegToRad" : "RadToDeg";
        if (text == constant || text.EndsWith("." + constant, StringComparison.Ordinal))
        {
            return true;
        }

        return toRadians ? text is "(Math.PI/180)" or "(Math.PI/180.0)" : text is "(180/Math.PI)" or "(180.0/Math.PI)";
    }

    private static ExpressionSyntax? Written(ExpressionSyntax left)
        => left switch
        {
            SimpleNameSyntax name => name,
            MemberAccessExpressionSyntax access => access.Name,
            MemberBindingExpressionSyntax binding => binding.Name,
            _ => null,
        };

    private static bool IsWritten(SimpleNameSyntax name)
    {
        SyntaxNode expression = name.Parent is MemberAccessExpressionSyntax access && access.Name == name ? access
            : name.Parent is MemberBindingExpressionSyntax binding ? binding : name;
        return expression.Parent is AssignmentExpressionSyntax assignment && assignment.Left == expression;
    }

    private static bool IsDeclarationOrNameOf(SimpleNameSyntax name)
        => name.Parent is NameColonSyntax or NameEqualsSyntax
           || name.Ancestors().Any(a => a is InvocationExpressionSyntax { Expression: IdentifierNameSyntax { Identifier.Text: "nameof" } } or XmlCrefAttributeSyntax);

    // How Kerf.Geometry's Angle is written here: in full where the simple name means something else at that point (a
    // member, local or parameter called Angle, or another type of the name: SWA's SketchDerived.cs, where a string
    // property Angle captured Angle.FromDegrees), else Angle.
    private static string AngleAt(SemanticModel model, int position)
        => model.LookupSymbols(position, name: "Angle").Any(s => !IsKerfAngle(s switch
            {
                INamedTypeSymbol type => type,
                IPropertySymbol property => property.Type,   // Color Color: a member Angle of type Angle still finds the type
                IFieldSymbol field => field.Type,
                ILocalSymbol local => local.Type,
                IParameterSymbol parameter => parameter.Type,
                _ => null,
            }))
            ? "Kerf.Geometry.Angle"
            : "Angle";

    private static bool IsKerfAngle(ITypeSymbol? type)
        => type is INamedTypeSymbol { Name: "Angle", ContainingNamespace: { } ns } && ns.ToDisplayString() == "Kerf.Geometry";

    // Whether Kerf.Geometry's Angle needs no using here: the type is in scope (a tree with ANG), or the namespace is (a
    // tree before ANG, where the type doesn't exist yet): imported by the file, its namespace or a global using, or the
    // file is in it. Never a second using: CS0105 and CS8933 are errors under -warnaserror.
    private static bool HasAngleInScope(SemanticModel model, int position)
    {
        if (model.LookupNamespacesAndTypes(position, name: "Angle").Any(s => s is INamedTypeSymbol { ContainingNamespace: { } ns } && ns.ToDisplayString() == "Kerf.Geometry"))
        {
            return true;
        }

        if (model.GetImportScopes(position).Any(scope => scope.Imports.Any(i => i.NamespaceOrType is INamespaceSymbol ns && ns.ToDisplayString() == "Kerf.Geometry")))
        {
            return true;
        }

        for (INamespaceSymbol? ns = model.GetEnclosingSymbol(position)?.ContainingNamespace; ns is { IsGlobalNamespace: false }; ns = ns.ContainingNamespace)
        {
            if (ns.ToDisplayString() == "Kerf.Geometry")
            {
                return true;
            }
        }

        return false;
    }

    private static string AddUsing(string text)
    {
        // After the last top-level using, or before the namespace
        int at = 0;
        foreach (System.Text.RegularExpressions.Match m in System.Text.RegularExpressions.Regex.Matches(text, @"^using [^=\r\n(]+;\r?\n", System.Text.RegularExpressions.RegexOptions.Multiline))
        {
            at = m.Index + m.Length;
        }

        string newline = text.Contains("\r\n", StringComparison.Ordinal) ? "\r\n" : "\n";
        if (at == 0)
        {
            int ns = text.IndexOf("namespace ", StringComparison.Ordinal);
            at = ns < 0 ? 0 : ns;
            return text[..at] + "using Kerf.Geometry;" + newline + newline + text[at..];
        }

        return text[..at] + "using Kerf.Geometry;" + newline + text[at..];
    }

    private static string Apply(string text, List<Edit> edits)
    {
        // Against the original text: every insertion at its position, in order, and the deleted ranges left out
        var deleted = new bool[text.Length];
        foreach (Edit edit in edits)
        {
            for (int i = edit.Position; i < edit.Position + edit.Length; i++)
            {
                deleted[i] = true;
            }
        }

        ILookup<int, Edit> at = edits.Where(e => e.Text.Length > 0).ToLookup(e => e.Position);
        var builder = new StringBuilder(text.Length + 64 * edits.Count);
        for (int i = 0; i <= text.Length; i++)
        {
            foreach (Edit edit in at[i].OrderBy(e => e.Order))
            {
                builder.Append(edit.Text);
            }

            if (i < text.Length && !deleted[i])
            {
                builder.Append(text[i]);
            }
        }

        return builder.ToString();
    }
}
