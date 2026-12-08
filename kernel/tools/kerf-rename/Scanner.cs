// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Microsoft.CodeAnalysis.Text;

namespace Kerf.Tools.Rename;

/// <summary>
/// One pass over a document: plans the parameters and locals of the scope's bodies, then finds every token that names
/// something planned.
/// </summary>
internal sealed class Scanner(Plan plan, NameMap map, Scope scope)
{
    private readonly bool _parameters = map.Rule(NameMap.Rules.Parameters);
    private readonly bool _locals = map.Rule(NameMap.Rules.Locals);

    public async Task<DocumentScan> ScanAsync(Document document, CancellationToken ct)
    {
        SyntaxNode root = (await document.GetSyntaxRootAsync(ct))!;
        SemanticModel model = (await document.GetSemanticModelAsync(ct))!;
        var scan = new DocumentScan(document.FilePath!, await document.GetTextAsync(ct));

        var unit = (CompilationUnitSyntax)root;
        scan.FirstTokenStart = unit.GetFirstToken(includeZeroWidth: true).SpanStart;
        foreach (UsingDirectiveSyntax @using in unit.Usings)
        {
            scan.Usings.Add((@using.Span, @using.Alias is null && @using.StaticKeyword == default && @using.GlobalKeyword == default
                ? @using.NamespaceOrType.ToString()
                : null));
        }

        foreach (BaseNamespaceDeclarationSyntax declaration in root.DescendantNodes(n => n is CompilationUnitSyntax or BaseNamespaceDeclarationSyntax)
                     .OfType<BaseNamespaceDeclarationSyntax>())
        {
            List<string> types = [];
            foreach (MemberDeclarationSyntax member in declaration.Members)
            {
                if (member is BaseTypeDeclarationSyntax or DelegateDeclarationSyntax && model.GetDeclaredSymbol(member, ct) is { } type
                    && Keys.Of(type) is { } key)
                {
                    types.Add(key);
                }
            }

            scan.NamespaceDeclarations.Add((declaration.SpanStart, declaration.Name.Span, FullName(declaration), types));
        }

        // Bodies first: they plan the parameters and locals that the tokens below then find
        bool inScope = false;
        foreach (BaseTypeDeclarationSyntax typeDeclaration in root.DescendantNodes().OfType<BaseTypeDeclarationSyntax>())
        {
            if (model.GetDeclaredSymbol(typeDeclaration, ct) is not { } type || !scope.Contains(type))
            {
                continue;
            }

            if (Keys.Of(type) is { } typeKey && plan.MoveTargets.ContainsKey(typeKey) && typeDeclaration is TypeDeclarationSyntax target)
            {
                TextLine line = scan.Text.Lines.GetLineFromPosition(target.SpanStart);
                string text = scan.Text.ToString(line.Span);
                scan.MoveTargets.Add((typeKey, scan.Text.Lines.GetLineFromPosition(target.CloseBraceToken.SpanStart).Start,
                    text[..(text.Length - text.TrimStart().Length)] + "    "));
            }

            inScope = true;
            if (typeDeclaration is TypeDeclarationSyntax withMembers)
            {
                foreach (MemberDeclarationSyntax member in withMembers.Members)
                {
                    if (member is not BaseTypeDeclarationSyntax)
                    {
                        PlanBody(model, member, ct);
                    }
                }
            }
        }

        foreach (DelegateDeclarationSyntax @delegate in root.DescendantNodes().OfType<DelegateDeclarationSyntax>())
        {
            if (model.GetDeclaredSymbol(@delegate, ct) is { } type && scope.Contains(type))
            {
                PlanBody(model, @delegate, ct);
            }
        }

        foreach (SyntaxToken token in root.DescendantTokens(descendIntoTrivia: true))
        {
            if (!token.IsKind(SyntaxKind.IdentifierToken))
            {
                if (token.IsKind(SyntaxKind.StringLiteralToken) || token.IsKind(SyntaxKind.InterpolatedStringTextToken))
                {
                    NoticeString(scan, token);
                }

                continue;
            }

            string text = token.ValueText;
            if (plan.MovedTypeNames.ContainsKey(text) && token.Parent is SimpleNameSyntax typeName && !typeName.IsPartOfStructuredTrivia()
                && model.GetSymbolInfo(typeName, ct).Symbol is INamedTypeSymbol reached && !Encloses(reached.ContainingNamespace, typeName))
            {
                scan.TypeNames.Add(text);
            }

            if (text == "UnsafeAccessor" && token.Parent is IdentifierNameSyntax { Parent: AttributeSyntax attribute })
            {
                ScanAccessor(scan, model, attribute, ct);
                continue;
            }

            if (plan.OldNames.ContainsKey(text) || (inScope && _locals && Naming.Local(text) is not null))
            {
                ScanToken(scan, model, token, ct);
            }
            else if (plan.NewMemberNames.ContainsKey(text) && token.Parent is SimpleNameSyntax captured)
            {
                ScanCapture(scan, model, captured, ct);
            }
        }

        return scan;
    }

    /// <summary>Whether a namespace is the one the node is declared in, or encloses it: its types are found before any using's.</summary>
    private static bool Encloses(INamespaceSymbol? @namespace, SyntaxNode node)
    {
        string name = @namespace?.ToDisplayString() ?? "";
        string from = node.FirstAncestorOrSelf<BaseNamespaceDeclarationSyntax>() is { } declaration ? FullName(declaration) : "";
        return @namespace is null || @namespace.IsGlobalNamespace || from == name || from.StartsWith(name + ".", StringComparison.Ordinal);
    }

    private static string FullName(BaseNamespaceDeclarationSyntax declaration)
    {
        string name = declaration.Name.ToString();
        return declaration.Parent is BaseNamespaceDeclarationSyntax outer ? FullName(outer) + "." + name : name;
    }

    /// <summary>
    /// Plans the renames of a member's parameters and locals, dropping any that would collide: two names in the body that
    /// were different becoming the same, or a reserved word.
    /// </summary>
    private void PlanBody(SemanticModel model, MemberDeclarationSyntax member, CancellationToken ct)
    {
        if (member is MethodDeclarationSyntax method && method.Modifiers.Any(SyntaxKind.PartialKeyword))
        {
            return;
        }

        if (member is TypeDeclarationSyntax { ParameterList: not null })
        {
            return;
        }

        // Everything named in the body: the candidates and everything they could collide with
        var candidates = new Dictionary<string, (ISymbol Symbol, string NewName, Category Category)>(StringComparer.Ordinal);
        var symbols = new Dictionary<string, ISymbol>(StringComparer.Ordinal);
        bool inAccessor = false;
        foreach (SyntaxNode node in member.DescendantNodesAndSelf(n => n is not BaseTypeDeclarationSyntax))
        {
            if (node is AccessorDeclarationSyntax)
            {
                inAccessor = true;
            }

            ISymbol? declared = node switch
            {
                ParameterSyntax or VariableDeclaratorSyntax { Parent.Parent: not BaseFieldDeclarationSyntax } or SingleVariableDesignationSyntax
                    or ForEachStatementSyntax or CatchDeclarationSyntax or LocalFunctionStatementSyntax or FromClauseSyntax
                    or LetClauseSyntax or JoinClauseSyntax or QueryContinuationSyntax or TypeParameterSyntax
                    => model.GetDeclaredSymbol(node, ct),
                _ => null,
            };

            if (declared is not null && Keys.Of(declared) is { } declaredKey)
            {
                symbols[declaredKey] = declared;
                if (map.Keep.Contains(declaredKey))
                {
                    continue;
                }

                if (declared is IParameterSymbol parameter && (_parameters || map.Params.ContainsKey(declaredKey)))
                {
                    string? newName = map.Params.GetValueOrDefault(declaredKey) ?? Naming.Parameter(parameter.Name);
                    if (newName is not null && !IsPositional(parameter))
                    {
                        candidates[declaredKey] = (declared, newName, Category.Parameter);
                    }
                }
                else if (declared is ILocalSymbol or IRangeVariableSymbol && _locals && Naming.Local(declared.Name) is { } newName)
                {
                    candidates[declaredKey] = (declared, newName, Category.Local);
                }
            }
            else if (node is SimpleNameSyntax name && IsScopeBound(name))
            {
                SymbolInfo info = model.GetSymbolInfo(name, ct);
                if ((info.Symbol ?? info.CandidateSymbols.FirstOrDefault()) is { } referenced && Keys.Of(referenced) is { } referencedKey)
                {
                    symbols.TryAdd(referencedKey, referenced);
                }
                else if (info.Symbol is INamespaceSymbol @namespace)
                {
                    symbols.TryAdd("N:" + @namespace.ToDisplayString(), @namespace);
                }
            }
        }

        if (candidates.Count == 0)
        {
            return;
        }

        // Parameters of the member itself, which its body may not mention
        var accepted = new Dictionary<string, (ISymbol Symbol, string NewName, Category Category)>(candidates, StringComparer.Ordinal);
        foreach ((string key, (ISymbol symbol, string newName, _)) in candidates)
        {
            if (Naming.IsReserved(newName) && !(newName is "value" or "field" && !inAccessor) || newName == "args")
            {
                accepted.Remove(key);
                Cancel(key, symbol, $"'{newName}' is reserved");
            }
        }

        // Drop renames until no final name stands for two symbols that had different names; locals give way first
        bool changed = true;
        while (changed)
        {
            changed = false;
            var groups = symbols.GroupBy(pair => accepted.TryGetValue(pair.Key, out var candidate) ? candidate.NewName : FinalName(pair.Key, pair.Value));
            foreach (var group in groups)
            {
                if (group.Select(pair => pair.Value.Name).Distinct().Count() < 2)
                {
                    continue;
                }

                string[] renamed = [.. group.Where(pair => accepted.ContainsKey(pair.Key))
                    .OrderBy(pair => accepted[pair.Key].Category == Category.Local ? 0 : 1).Select(pair => pair.Key)];
                if (renamed.Length == 0)
                {
                    continue;
                }

                string loser = renamed[0];
                Cancel(loser, symbols[loser], $"'{group.Key}' would also name {string.Join(", ", group.Where(p => p.Key != loser).Select(p => Describe(p.Value)))}");
                accepted.Remove(loser);
                changed = true;
                break;
            }
        }

        foreach ((string key, (ISymbol symbol, string newName, Category category)) in accepted)
        {
            plan.Add(key, symbol.Name, newName, category);
        }
    }

    private string FinalName(string key, ISymbol symbol) => plan.NameOf(key) ?? symbol.Name;

    private void Cancel(string key, ISymbol symbol, string reason)
    {
        plan.Cancelled[key] = reason;
        plan.Names.TryRemove(key, out _);
    }

    private static string Describe(ISymbol symbol) => symbol.Kind.ToString().ToLowerInvariant() + " " + symbol.Name;

    /// <summary>A record's or a primary constructor's parameter is also a property: the map names it.</summary>
    private static bool IsPositional(IParameterSymbol parameter)
        => parameter.ContainingSymbol is IMethodSymbol { MethodKind: MethodKind.Constructor } constructor
           && constructor.DeclaringSyntaxReferences.Any(r => r.GetSyntax() is TypeDeclarationSyntax);

    /// <summary>Whether a simple name is looked up in the enclosing scopes, as opposed to a member of something.</summary>
    private static bool IsScopeBound(SimpleNameSyntax name) => name.Parent switch
    {
        MemberAccessExpressionSyntax access => access.Expression == name,
        QualifiedNameSyntax qualified => qualified.Left == name,
        MemberBindingExpressionSyntax or NameColonSyntax or NameEqualsSyntax or AliasQualifiedNameSyntax or XmlNameAttributeSyntax => false,
        AssignmentExpressionSyntax { Parent: InitializerExpressionSyntax } assignment => assignment.Right == name,
        _ => !name.IsPartOfStructuredTrivia(),
    };

    private void ScanToken(DocumentScan scan, SemanticModel model, SyntaxToken token, CancellationToken ct)
    {
        SyntaxNode parent = token.Parent!;
        if (parent is SimpleNameSyntax name)
        {
            ScanReference(scan, model, name, ct);
            return;
        }

        ISymbol? declared = parent switch
        {
            BaseTypeDeclarationSyntax or DelegateDeclarationSyntax or MethodDeclarationSyntax or PropertyDeclarationSyntax
                or EventDeclarationSyntax or VariableDeclaratorSyntax or EnumMemberDeclarationSyntax or ParameterSyntax
                or SingleVariableDesignationSyntax or ForEachStatementSyntax or CatchDeclarationSyntax or LocalFunctionStatementSyntax
                or FromClauseSyntax or LetClauseSyntax or JoinClauseSyntax or QueryContinuationSyntax
                => model.GetDeclaredSymbol(parent, ct),
            ConstructorDeclarationSyntax or DestructorDeclarationSyntax => model.GetDeclaredSymbol(parent, ct)?.ContainingType,
            _ => null,
        };

        if (declared is null || Keys.Of(declared) is not { } key || !plan.Names.ContainsKey(key) || plan.Merges.ContainsKey(key))
        {
            return;
        }

        if (plan.Moves.ContainsKey(key))
        {
            SyntaxNode? declaration = parent switch
            {
                PropertyDeclarationSyntax property => property,
                VariableDeclaratorSyntax { Parent: VariableDeclarationSyntax { Variables.Count: 1, Parent: FieldDeclarationSyntax field } } => field,
                _ => null,
            };
            if (declaration is null)
            {
                plan.Cancel(key, "a moved member must be a property or a field declared alone");
                return;
            }

            scan.Occurrences.Add(new(token.Span, key, OccurrenceKind.MovedDeclaration) { Extra = FullLines(scan.Text, declaration) });
            return;
        }

        if (parent is MethodDeclarationSyntax method && plan.Converts(key))
        {
            string? blocker = method.AttributeLists.Count > 0 ? "a declaration has attributes"
                : method.ExplicitInterfaceSpecifier is not null ? "a declaration implements an interface explicitly"
                : method.Body is { } block && block.DescendantTokens().Any(t => t.Span.Length > 0 && t.ToString().Contains('\n')) ? "a declaration's body has a multi-line string"
                : null;
            Occurrence occurrence = method switch
            {
                { ExpressionBody: not null } => new(token.Span, key, OccurrenceKind.DeclaredExpression) { Extra = method.ParameterList.Span },
                { Body: { } body } => new(token.Span, key, OccurrenceKind.DeclaredBlock) { Extra = method.ParameterList.Span, Body = body.Span },
                _ => new(token.Span, key, OccurrenceKind.DeclaredAbstract) { Extra = TextSpan.FromBounds(method.ParameterList.SpanStart, method.SemicolonToken.Span.End) },
            };
            scan.Occurrences.Add(occurrence with { Blocker = blocker });
            return;
        }

        scan.Occurrences.Add(new(token.Span, key, OccurrenceKind.Name));
    }

    private void ScanReference(DocumentScan scan, SemanticModel model, SimpleNameSyntax name, CancellationToken ct)
    {
        // <param name="theX"/>, <paramref name="theX"/>: the parameter of the documented member
        if (name.Parent is XmlNameAttributeSyntax)
        {
            if (name.FirstAncestorOrSelf<DocumentationCommentTriviaSyntax>()?.ParentTrivia.Token.Parent?.FirstAncestorOrSelf<MemberDeclarationSyntax>() is { } documented)
            {
                foreach (ParameterSyntax parameterSyntax in documented.DescendantNodes(n => n is not BlockSyntax and not ArrowExpressionClauseSyntax).OfType<ParameterSyntax>())
                {
                    if (parameterSyntax.Identifier.ValueText == name.Identifier.ValueText
                        && model.GetDeclaredSymbol(parameterSyntax, ct) is { } parameter && Keys.Of(parameter) is { } parameterKey
                        && plan.Names.ContainsKey(parameterKey))
                    {
                        scan.Occurrences.Add(new(name.Identifier.Span, parameterKey, OccurrenceKind.Name));
                        return;
                    }
                }
            }

            return;
        }

        // A using alias (math_Vector), where it's declared and where it's used
        if (name.Parent is NameEqualsSyntax { Parent: UsingDirectiveSyntax })
        {
            if (map.Aliases.ContainsKey(name.Identifier.ValueText))
            {
                scan.Occurrences.Add(new(name.Identifier.Span, "A:" + name.Identifier.ValueText, OccurrenceKind.Name));
            }

            return;
        }

        if (model.GetAliasInfo(name, ct) is { } alias)
        {
            if (map.Aliases.ContainsKey(alias.Name))
            {
                scan.Occurrences.Add(new(name.Identifier.Span, "A:" + alias.Name, OccurrenceKind.Name));
            }

            return;
        }

        SyntaxNode bound = name.Parent is NameMemberCrefSyntax member
            ? member.Parent is QualifiedCrefSyntax qualifiedCref && qualifiedCref.Member == member ? qualifiedCref : member
            : name;
        SymbolInfo info = model.GetSymbolInfo(bound, ct);
        ISymbol? symbol = info.Symbol ?? info.CandidateSymbols.FirstOrDefault();
        if (symbol is null || Keys.Of(symbol) is not { } key)
        {
            return;
        }

        if (!plan.Names.ContainsKey(key) && symbol is IParameterSymbol named && name.Parent is NameColonSyntax { Parent: ArgumentSyntax { Parent: BaseArgumentListSyntax { Parent: { } call } } }
            && model.GetSymbolInfo(call, ct).Symbol is { } callee && Keys.Normalize(callee) is IMethodSymbol owner
            && owner.Parameters.FirstOrDefault(p => p.Name == named.Name) is { } declared && Keys.Of(declared) is { } declaredKey && plan.Names.ContainsKey(declaredKey))
        {
            // A named argument of a call bound through another symbol than the declaration (an extension member called
            // in its static form): the declared parameter's
            key = declaredKey;
        }

        if (!plan.Names.ContainsKey(key))
        {
            // A parameter of a method compiled elsewhere (another repository applying the map): the rule, unless kept
            if (symbol is IParameterSymbol parameter && _parameters && !parameter.Locations.Any(l => l.IsInSource)
                && scope.Contains(parameter.ContainingSymbol) && !map.Keep.Contains(key)
                && (map.Params.GetValueOrDefault(key) ?? Naming.Parameter(parameter.Name)) is { } ruleName)
            {
                plan.Add(key, parameter.Name, ruleName, Category.Parameter);
            }
            else
            {
                return;
            }
        }

        if (plan.Merges.TryGetValue(key, out INamedTypeSymbol? mergeTarget))
        {
            ScanMerged(scan, model, name, key, mergeTarget, ct);
            return;
        }

        if (plan.Moves.TryGetValue(key, out INamedTypeSymbol? moveTarget))
        {
            ScanMoved(scan, model, name, key, moveTarget, ct);
            return;
        }

        if (Keys.Normalize(symbol) is INamedTypeSymbol)
        {
            ScanTypeReference(scan, model, name, key, ct);
            return;
        }

        if (name.Parent is NameMemberCrefSyntax cref)
        {
            scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.Cref) { Extra = cref.Parameters?.Span ?? default });
            return;
        }

        if (symbol is IMethodSymbol && plan.Converts(key))
        {
            ExpressionSyntax expression = name.Parent is MemberAccessExpressionSyntax access && access.Name == name ? access
                : name.Parent is MemberBindingExpressionSyntax binding ? binding
                : name;
            if (expression.Parent is InvocationExpressionSyntax invocation && invocation.Expression == expression)
            {
                // A call made only for its effects becomes a discard: a property read isn't a statement
                scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.Invoked)
                {
                    Extra = invocation.ArgumentList.Span,
                    Body = invocation.Parent is ExpressionStatementSyntax ? new TextSpan(invocation.SpanStart, 0) : default,
                });
            }
            else if (IsInNameof(name))
            {
                scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.Name));
            }
            else
            {
                scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.MethodGroup)
                {
                    Blocker = $"used as a method group at {scan.Path}({scan.Text.Lines.GetLinePosition(name.SpanStart).Line + 1})",
                });
            }

            return;
        }

        // A member named on its own (an enum member through using static, a field in its type): would its new name
        // mean something else here?
        bool simple = name.Parent is not (MemberAccessExpressionSyntax { Name: var right } and var _) || right != name;
        // An object initializer's or a with expression's member is looked up in the type made, not in scope
        bool initializer = name.Parent is AssignmentExpressionSyntax { Parent: InitializerExpressionSyntax } assigned && assigned.Left == name;
        if (simple && !initializer && name.Parent is not (MemberBindingExpressionSyntax or NameColonSyntax or NameEqualsSyntax) && !name.IsPartOfStructuredTrivia()
            && symbol is IFieldSymbol or IPropertySymbol or IMethodSymbol or IEventSymbol && plan.NameOf(key) is { } newMemberName
            && model.LookupSymbols(name.SpanStart, name: newMemberName).Any(s => Keys.Of(s) != key))
        {
            scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.Name)
            {
                Ambiguous = true,
                Qualified = symbol.IsStatic || symbol is IFieldSymbol { IsConst: true }
                    ? (name.FirstAncestorOrSelf<InterpolationSyntax>() is null ? "global::" : "") + QualifiedTypeName(symbol.ContainingType) + "." + newMemberName
                    : "this." + newMemberName,
            });
            return;
        }

        scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.Name));
    }

    /// <summary>
    /// A declaration's span from the start of its first line (its documentation and attributes included) to the end of
    /// its last line, so that removing it leaves no blank indentation behind.
    /// </summary>
    private static TextSpan FullLines(SourceText text, SyntaxNode declaration)
    {
        int start = text.Lines.GetLineFromPosition(declaration.FullSpan.Start).Start;
        // Leading blank lines belong to the previous member's spacing: keep one
        while (start < declaration.SpanStart && text.Lines.GetLineFromPosition(start) is var line && string.IsNullOrWhiteSpace(text.ToString(line.Span))
               && line.EndIncludingLineBreak <= declaration.SpanStart)
        {
            start = line.EndIncludingLineBreak;
        }

        TextLine last = text.Lines.GetLineFromPosition(declaration.Span.End);
        int end = last.EndIncludingLineBreak;
        // And one blank line after it, if there is one
        if (last.LineNumber + 1 < text.Lines.Count && string.IsNullOrWhiteSpace(text.ToString(text.Lines[last.LineNumber + 1].Span)))
        {
            end = text.Lines[last.LineNumber + 1].EndIncludingLineBreak;
        }

        return TextSpan.FromBounds(start, end);
    }

    /// <summary>How to write a type at a position: its simple name if that finds it there or finds nothing (then with a using).</summary>
    private (string Text, string? Using) TypeText(SemanticModel model, SyntaxNode at, INamedTypeSymbol type)
    {
        int position = at.SpanStart;
        if (at.IsPartOfStructuredTrivia() && at.FirstAncestorOrSelf<DocumentationCommentTriviaSyntax>()?.ParentTrivia.Token is { } token)
        {
            position = token.SpanStart;
        }

        // The target may itself be renamed or moved by the plan: found by its present name, written by its final one
        string key = Keys.Of(type)!;
        string finalName = plan.NameOf(key) ?? type.Name;
        string finalNamespace = plan.Namespaces.GetValueOrDefault(key) ?? type.ContainingNamespace.ToDisplayString();
        string full = finalNamespace + "." + finalName;
        var found = (at is SimpleNameSyntax simple && SyntaxFacts.IsInTypeOnlyContext(simple)
            ? model.LookupNamespacesAndTypes(position, name: type.Name)
            : model.LookupSymbols(position, name: type.Name)).Select(s => s.OriginalDefinition).ToList();
        if (found.Count == 0)
        {
            return (finalName, finalNamespace);
        }

        return found.Count == 1 && SymbolEqualityComparer.Default.Equals(found[0], type.OriginalDefinition) && finalNamespace == type.ContainingNamespace.ToDisplayString()
            ? (finalName, null)
            : (full, null);
    }

    private static bool CanSee(Compilation compilation, INamedTypeSymbol type)
        => compilation.Assembly.Name == type.ContainingAssembly.Name || compilation.ReferencedAssemblyNames.Any(n => n.Name == type.ContainingAssembly.Name);

    /// <summary>A type's full name after the plan.</summary>
    private string FullName(INamedTypeSymbol type)
    {
        string key = Keys.Of(type)!;
        return (plan.Namespaces.GetValueOrDefault(key) ?? type.ContainingNamespace.ToDisplayString()) + "." + (plan.NameOf(key) ?? type.Name);
    }

    /// <summary>A merged type: its name (with its qualifier, if any) becomes the target's.</summary>
    private void ScanMerged(DocumentScan scan, SemanticModel model, SimpleNameSyntax name, string key, INamedTypeSymbol target, CancellationToken ct)
    {
        SyntaxNode replaced = name;
        if (name.Parent is QualifiedNameSyntax qualified && qualified.Right == name)
        {
            replaced = qualified;
        }
        else if (name.Parent is MemberAccessExpressionSyntax access && access.Name == name && model.GetSymbolInfo(access.Expression, ct).Symbol is INamespaceOrTypeSymbol)
        {
            replaced = access;
        }
        else if (name.Parent is NameMemberCrefSyntax { Parent: QualifiedCrefSyntax cref } member && cref.Member == member)
        {
            // cref="Outer.Merged": the container goes too
            scan.Occurrences.Add(new(TextSpan.FromBounds(cref.Container.SpanStart, name.Span.End), key, OccurrenceKind.Merged)
            {
                Target = FullName(target),
            });
            return;
        }

        (string text, string? needsUsing) = replaced == name ? TypeText(model, name, target) : (FullName(target), null);
        scan.Occurrences.Add(new(TextSpan.FromBounds(replaced.SpanStart, name.Identifier.Span.End), key, OccurrenceKind.Merged)
        {
            Target = text,
            NeedsUsing = needsUsing,
        });
    }

    /// <summary>A member that moves to another type: its qualifier becomes the target, or it gets the target as one.</summary>
    private void ScanMoved(DocumentScan scan, SemanticModel model, SimpleNameSyntax name, string key, INamedTypeSymbol target, CancellationToken ct)
    {
        // Code that can't see the target (a lower layer) keeps naming the declaration that stays
        if (plan.MoveStays.ContainsKey(key) && !CanSee(model.Compilation, target))
        {
            return;
        }

        SyntaxNode? qualifier = name.Parent switch
        {
            MemberAccessExpressionSyntax access when access.Name == name && model.GetSymbolInfo(access.Expression, ct).Symbol is INamedTypeSymbol => access.Expression,
            QualifiedNameSyntax qualified when qualified.Right == name => qualified.Left,
            NameMemberCrefSyntax { Parent: QualifiedCrefSyntax cref } member when cref.Member == member => cref.Container,
            _ => null,
        };
        (string text, string? needsUsing) = TypeText(model, qualifier ?? name, target);
        if (qualifier is not null)
        {
            scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.MovedQualified) { Extra = qualifier.Span, Target = text, NeedsUsing = needsUsing });
        }
        else if (name.Parent is MemberAccessExpressionSyntax or MemberBindingExpressionSyntax)
        {
            // Through an instance or something else: only the name changes, the compile check will say if that's wrong
            scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.Name));
        }
        else
        {
            scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.MovedSimple) { Target = text, NeedsUsing = needsUsing });
        }
    }

    /// <summary>A type's name after the plan, in full.</summary>
    private string QualifiedTypeName(INamedTypeSymbol type)
    {
        string key = Keys.Of(type)!;
        string name = plan.NameOf(key) ?? type.Name;
        return type.ContainingType is { } outer
            ? QualifiedTypeName(outer) + "." + name
            : (plan.Namespaces.GetValueOrDefault(key) ?? type.ContainingNamespace.ToDisplayString()) + "." + name;
    }

    private void ScanTypeReference(DocumentScan scan, SemanticModel model, SimpleNameSyntax name, string key, CancellationToken ct)
    {
        if (!plan.Namespaces.TryGetValue(key, out string? newNamespace))
        {
            // A renamed type named on its own: would its new name find another type or member here (an internal
            // enum of the new name in the modelling layer)? Then it's written in full
            string renamed = plan.NameOf(key)!;
            bool own = name.Parent is not (QualifiedNameSyntax { Right: var r } and var _) || r != name;
            own &= name.Parent is not MemberAccessExpressionSyntax { Name: var n } || n != name;
            int position = name.IsPartOfStructuredTrivia() && name.FirstAncestorOrSelf<DocumentationCommentTriviaSyntax>()?.ParentTrivia.Token is { } documented
                ? documented.SpanStart
                : name.SpanStart;
            bool clash = own && name.Parent is not NameColonSyntax
                         && (SyntaxFacts.IsInTypeOnlyContext(name)
                             ? model.LookupNamespacesAndTypes(position, name: renamed)
                             : model.LookupSymbols(position, name: renamed)).Any(s => Keys.Of(s) != key);
            INamedTypeSymbol? renamedType = model.GetSymbolInfo(name, ct).Symbol is { } bound ? Keys.Normalize(bound) as INamedTypeSymbol : null;
            scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.Name)
            {
                Qualified = clash && renamedType is not null
                    ? (name.FirstAncestorOrSelf<InterpolationSyntax>() is null && !name.IsPartOfStructuredTrivia() ? "global::" : "") + QualifiedTypeName(renamedType)
                    : null,
            });
            return;
        }

        // Qualified by a namespace: Occt.gp_Pnt, global::Occt.gp_Pnt, O.gp_Pnt through an alias
        SyntaxNode? left = name.Parent switch
        {
            QualifiedNameSyntax qualified when qualified.Right == name => qualified.Left,
            MemberAccessExpressionSyntax access when access.Name == name => access.Expression,
            _ => null,
        };
        if (left is not null)
        {
            if (model.GetSymbolInfo(left, ct).Symbol is INamespaceSymbol)
            {
                bool global = left.ToString().StartsWith("global::", StringComparison.Ordinal)
                              || (left is IdentifierNameSyntax leftName && model.GetAliasInfo(leftName, ct) is not null);
                scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.TypeQualified) { Extra = left.Span, GlobalQualifier = global });
            }
            else
            {
                scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.Name));
            }

            return;
        }

        if (name.Parent is AliasQualifiedNameSyntax)
        {
            plan.Notices.Add($"{scan.Path}: {name.Parent} names a type that moves; not changed");
            return;
        }

        // On its own: would the new name mean something else here?
        string newName = plan.NameOf(key)!;
        // In a type-only context only types count; elsewhere a member of that name would win
        bool ambiguous = !name.IsPartOfStructuredTrivia()
                         && (SyntaxFacts.IsInTypeOnlyContext(name)
                             ? model.LookupNamespacesAndTypes(name.SpanStart, name: newName)
                             : model.LookupSymbols(name.SpanStart, name: newName)).Length > 0;
        BaseNamespaceDeclarationSyntax? enclosing = name.FirstAncestorOrSelf<BaseNamespaceDeclarationSyntax>();
        scan.Occurrences.Add(new(name.Identifier.Span, key, OccurrenceKind.TypeUnqualified)
        {
            NamespaceDeclaration = enclosing?.SpanStart ?? -1,
            Namespace = enclosing is null ? "" : FullName(enclosing),
            Ambiguous = ambiguous,
            InInterpolation = name.FirstAncestorOrSelf<InterpolationSyntax>() is not null,
        });
    }

    // A type or namespace named on its own, not renamed, where a member of an enclosing type (or its bases) is renamed
    // to its name: after the rename the simple name would find the member (CS0119), so it's written in full
    private void ScanCapture(DocumentScan scan, SemanticModel model, SimpleNameSyntax name, CancellationToken ct)
    {
        if (name.IsPartOfStructuredTrivia() || SyntaxFacts.IsInTypeOnlyContext(name)
            || name.Parent is QualifiedNameSyntax { Right: var right } && right == name
            || name.Parent is MemberAccessExpressionSyntax { Name: var accessed } && accessed == name
            || name.Parent is MemberBindingExpressionSyntax or NameColonSyntax or NameEqualsSyntax or AliasQualifiedNameSyntax
            || model.GetAliasInfo(name, ct) is not null)
        {
            return;
        }

        ISymbol? symbol = model.GetSymbolInfo(name, ct).Symbol;
        if (symbol is not (INamedTypeSymbol or INamespaceSymbol) || (Keys.Of(symbol) is { } key && plan.Names.ContainsKey(key)))
        {
            return;
        }

        string text = name.Identifier.ValueText;
        for (INamedTypeSymbol? type = model.GetEnclosingSymbol(name.SpanStart, ct)?.ContainingType ?? model.GetEnclosingSymbol(name.SpanStart, ct) as INamedTypeSymbol;
             type is not null; type = type.ContainingType)
        {
            for (INamedTypeSymbol? level = type; level is not null; level = level.BaseType)
            {
                if (level.GetMembers().Any(m => Keys.Of(m) is { } memberKey && plan.NameOf(memberKey) == text))
                {
                    // The name's own type arguments, if any, stay where they are: only the identifier is replaced
                    string full = "global::" + (symbol is INamedTypeSymbol { ContainingType: { } outer }
                        ? outer.ToDisplayString()
                        : symbol.ContainingNamespace?.ToDisplayString()) + "." + text;
                    if (name.FirstAncestorOrSelf<InterpolationSyntax>() is not null)
                    {
                        full = full.Replace("global::", "", StringComparison.Ordinal);
                    }

                    scan.Occurrences.Add(new(name.Identifier.Span, "capture:" + text, OccurrenceKind.Captured) { Qualified = full });
                    return;
                }
            }
        }
    }

    private static bool IsInNameof(SyntaxNode node)
        => node.Ancestors().OfType<InvocationExpressionSyntax>().Any(i => i.Expression is IdentifierNameSyntax { Identifier.ValueText: "nameof" });

    /// <summary>[UnsafeAccessor(Kind, Name = "member")] on an extern method: the member is looked up in its first parameter's type.</summary>
    private void ScanAccessor(DocumentScan scan, SemanticModel model, AttributeSyntax attribute, CancellationToken ct)
    {
        if (attribute.FirstAncestorOrSelf<MethodDeclarationSyntax>() is not { } method || model.GetDeclaredSymbol(method, ct) is not { } accessor)
        {
            return;
        }

        foreach (AttributeData data in accessor.GetReturnTypeAttributes().Concat(accessor.Parameters.SelectMany(p => p.GetAttributes())))
        {
            if (data.AttributeClass?.Name == "UnsafeAccessorTypeAttribute")
            {
                plan.Notices.Add($"{scan.Path}: {accessor.Name} names a type in a string ({data.ConstructorArguments.FirstOrDefault().Value}): not checked");
            }
        }

        AttributeArgumentSyntax? nameArgument = attribute.ArgumentList?.Arguments.FirstOrDefault(a => a.NameEquals?.Name.Identifier.ValueText == "Name");
        if (nameArgument?.Expression is not LiteralExpressionSyntax literal || accessor.Parameters.Length == 0)
        {
            return;
        }

        string memberName = literal.Token.ValueText;
        for (ITypeSymbol? type = accessor.Parameters[0].Type; type is not null; type = type.BaseType)
        {
            foreach (ISymbol member in type.GetMembers(memberName))
            {
                if (Keys.Of(member) is { } key && plan.Names.ContainsKey(key))
                {
                    scan.Occurrences.Add(new(literal.Token.Span, key, OccurrenceKind.AccessorName));
                    return;
                }
            }
        }
    }

    /// <summary>A string that names a renamed type: reported, never changed (messages and reflection need judgement).</summary>
    private void NoticeString(DocumentScan scan, SyntaxToken token)
    {
        string value = token.ValueText;
        if (value.Length < 3 || !value.Contains('_'))
        {
            return;
        }

        foreach (string word in value.Split((char[])[' ', '.', '(', ')', ',', ':', '"', '\'', '`', '<', '>', '[', ']', '\n', '\t'], StringSplitOptions.RemoveEmptyEntries))
        {
            if (plan.OldNames.ContainsKey(word) && plan.TypeOldNames.ContainsKey(word))
            {
                plan.Notices.Add($"{scan.Path}({scan.Text.Lines.GetLinePosition(token.SpanStart).Line + 1}): string names {word}");
                return;
            }
        }
    }
}
