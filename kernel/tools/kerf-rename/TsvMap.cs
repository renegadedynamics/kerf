// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using Microsoft.CodeAnalysis;

namespace Kerf.Tools.Rename;

/// <summary>
/// A public rename map in the release form (<c>docs/name-map/renames/*.tsv</c>: <c>kind</c>, <c>old</c>, <c>new</c>,
/// <c>note</c>, names as the public API baselines print them) resolved to the tool's map of documentation ids.
/// </summary>
/// <remarks>
/// <list type="bullet">
/// <item><c>type</c>: <c>type</c> (a nested type's name may be given with dots).</item>
/// <item><c>member</c>, <c>enum-member</c>: every overload of the member, or the ones a parameter list in <c>old</c>
/// names (<c>WithAxis(in Frame2D)</c>); members declared in the type's extension blocks count as the type's.</item>
/// <item><c>parameter</c>: <c>Type.Member(name)</c>, in every overload that has the parameter; a constructor is
/// <c>Type.Type(name)</c>, an indexer <c>Type.this[](name)</c>. A positional record's parameter follows its property.</item>
/// <item><c>diagnostic</c>: a member rename when the holder stays, otherwise a <c>move</c>. The old holder may be given by
/// its simple name (an internal class).</item>
/// <item><c>merge-type</c>: a <c>merge</c>. Its members are matched by name; the TSV's member rows rename the others first.</item>
/// <item><c>code</c>, <c>remove</c>, <c>make-internal</c>, <c>namespace</c>, <c>note</c> and an <c>enum-member</c> whose new name
/// is <c>(remove)</c> are hand work, listed in the report.</item>
/// </list>
/// </remarks>
internal static class TsvMap
{
    public sealed record Row(int Line, string Kind, string Old, string New, string Note);

    public static List<Row> Read(string path)
    {
        var rows = new List<Row>();
        int line = 0;
        foreach (string raw in File.ReadLines(path))
        {
            line++;
            if (line == 1 && raw.StartsWith("kind\t", StringComparison.Ordinal) || raw.Length == 0 || raw.StartsWith('#'))
            {
                continue;
            }

            string[] parts = raw.Split('\t');
            rows.Add(new Row(line, parts[0], parts.ElementAtOrDefault(1) ?? "", parts.ElementAtOrDefault(2) ?? "", parts.ElementAtOrDefault(3) ?? ""));
        }

        return rows;
    }

    public static NameMap Resolve(Loaded loaded, List<Row> rows, IReadOnlyCollection<string> allowOverloads, StringBuilder report)
    {
        var map = new NameMap();
        var index = new TypeIndex(loaded);
        var hand = new List<string>();
        var unresolved = new List<string>();
        int resolved = 0;

        foreach (Row row in rows)
        {
            string note = $"line {row.Line}: {row.Kind} {row.Old}";
            try
            {
                bool found = false;
                switch (row.Kind)
                {
                    case "type":
                    {
                        INamedTypeSymbol type = index.Type(row.Old) ?? throw new ResolveException("no such type");
                        map.Types[Keys.Of(type)!] = StripTypeArguments(row.New);
                        found = true;
                        break;
                    }
                    case "member":
                    case "enum-member" when row.New != "(remove)":
                    {
                        foreach (ISymbol member in index.Members(row.Old))
                        {
                            found = true;
                            string key = Keys.Of(member)!;
                            map.Members[key] = row.New;
                            if (allowOverloads.Contains(row.Old))
                            {
                                map.Overloads.Add(key);
                            }

                            // A positional record's property is also its constructor's parameter
                            if (member is IPropertySymbol property && PositionalParameter(property) is { } parameter)
                            {
                                map.Params[Keys.Of(parameter)!] = row.New;
                            }
                        }

                        break;
                    }
                    case "parameter":
                    {
                        foreach (IParameterSymbol parameter in index.Parameters(row.Old))
                        {
                            map.Params[Keys.Of(parameter)!] = row.New;
                            found = true;
                        }

                        break;
                    }
                    case "diagnostic":
                    {
                        ISymbol member = index.Diagnostic(row.Old);
                        (string holderName, string newName) = SplitLast(row.New);
                        // A holder renamed by a type row (SketchingDiagnostics to SketchingDiagnostics) is found by its old name
                        INamedTypeSymbol holder = index.Type(holderName)
                            ?? rows.Where(r => r.Kind == "type" && r.New == holderName).Select(r => index.Type(r.Old)).FirstOrDefault(t => t is not null)
                            ?? throw new ResolveException("no holder " + holderName + " (add it first)");
                        found = true;
                        string key = Keys.Of(member)!;
                        if (SymbolEqualityComparer.Default.Equals(member.ContainingType, holder))
                        {
                            if (member.Name != newName)
                            {
                                map.Members[key] = newName;
                            }
                            else
                            {
                                resolved++;
                                continue;
                            }
                        }
                        else
                        {
                            map.Moves[key] = holder.ToDisplayString() + "." + newName;
                        }

                        break;
                    }
                    case "merge-type":
                    {
                        INamedTypeSymbol from = index.Type(row.Old) ?? throw new ResolveException("no such type");
                        // The survivor may itself be renamed by a type row: merge into its present name
                        string target = row.New;
                        INamedTypeSymbol into = index.Type(target)
                            ?? rows.Where(r => r.Kind == "type" && r.New == target).Select(r => index.Type(r.Old)).FirstOrDefault(t => t is not null)
                            ?? throw new ResolveException("no target type " + target);
                        map.Merges[Keys.Of(from)!] = into.ToDisplayString();
                        found = true;
                        foreach (ISymbol member in from.GetMembers().Where(m => m.CanBeReferencedByName && !m.IsImplicitlyDeclared))
                        {
                            string? ownRow = rows.FirstOrDefault(r => r.Kind is "member" or "enum-member" && r.Old == row.Old + "." + member.Name)?.New;
                            string? targetRow = rows.FirstOrDefault(r => r.Kind is "member" or "enum-member" && r.Old == into.ToDisplayString() + "." + member.Name
                                                                         && r.New != "(remove)")?.New;
                            if (ownRow is null && targetRow is not null && into.GetMembers(member.Name).Any())
                            {
                                // The survivor's member of the same name is renamed: the merged one follows it
                                map.Members[Keys.Of(member)!] = targetRow;
                                map.Notes["member " + Keys.Of(member)] = $"follows {into.Name}.{member.Name} ({row.Kind} line {row.Line})";
                                if (member is IPropertySymbol property && PositionalParameter(property) is { } positional)
                                {
                                    map.Params[Keys.Of(positional)!] = targetRow;
                                }
                            }

                            string finalName = ownRow ?? targetRow ?? member.Name;
                            if (!into.GetMembers(finalName).Any() && !rows.Any(r => r.Kind is "member" or "enum-member" && r.New == finalName
                                                                                  && r.Old.StartsWith(into.ToDisplayString() + ".", StringComparison.Ordinal)))
                            {
                                hand.Add($"{note}: {into.ToDisplayString()} has no member {finalName} for {from.Name}.{member.Name}");
                            }
                        }

                        break;
                    }
                    default:
                        hand.Add($"{note} -> {row.New}");
                        continue;
                }

                if (!found)
                {
                    throw new ResolveException("nothing found");
                }

                resolved++;
            }
            catch (ResolveException e)
            {
                unresolved.Add($"{note}: {e.Message}");
            }
        }

        // Interface members and their implementations rename together: a member renamed by a row takes the interface
        // member it implements with it, and that interface member every other implementation
        var interfaceNotes = new List<string>();
        bool grew = true;
        while (grew)
        {
            grew = false;
            foreach (INamedTypeSymbol type in loaded.SourceTypes())
            {
                foreach (INamedTypeSymbol @interface in type.AllInterfaces)
                {
                    foreach (ISymbol interfaceMember in @interface.GetMembers())
                    {
                        if (type.FindImplementationForInterfaceMember(interfaceMember) is not { } implementation
                            || Keys.Of(implementation) is not { } implementationKey || Keys.Of(interfaceMember) is not { } interfaceKey
                            || implementation.Name != interfaceMember.Name)
                        {
                            continue;
                        }

                        if (map.Members.TryGetValue(implementationKey, out string? newName) && !map.Members.ContainsKey(interfaceKey)
                            && interfaceMember.Locations.Any(l => l.IsInSource))
                        {
                            map.Members[interfaceKey] = newName;
                            interfaceNotes.Add($"{interfaceMember.ToDisplayString()} -> {newName}, with {implementation.ToDisplayString()}");
                            grew = true;
                        }
                        else if (map.Members.TryGetValue(interfaceKey, out newName) && !map.Members.ContainsKey(implementationKey)
                                 && implementation.Locations.Any(l => l.IsInSource))
                        {
                            map.Members[implementationKey] = newName;
                            interfaceNotes.Add($"{implementation.ToDisplayString()} -> {newName}, implementing {interfaceMember.ToDisplayString()}");
                            grew = true;
                        }
                    }
                }
            }
        }

        report.AppendLine($"TSV rows: {rows.Count}; resolved {resolved}; unresolved {unresolved.Count}; hand work {hand.Count}");
        report.AppendLine($"Map entries: {map.Types.Count} types, {map.Members.Count} members, {map.Params.Count} parameters, "
                          + $"{map.Moves.Count} moves, {map.Merges.Count} merges, {map.Overloads.Count} overloads allowed");
        report.AppendLine();
        report.AppendLine($"Unresolved ({unresolved.Count}):");
        unresolved.ForEach(u => report.AppendLine("  " + u));
        report.AppendLine();
        report.AppendLine($"Interface members renamed with their implementations ({interfaceNotes.Count}):");
        interfaceNotes.ForEach(n => report.AppendLine("  " + n));
        report.AppendLine();
        report.AppendLine($"Hand work ({hand.Count}):");
        hand.ForEach(h => report.AppendLine("  " + h));
        return map;
    }

    private static string StripTypeArguments(string name) => System.Text.RegularExpressions.Regex.Replace(name, @"<[^<>]*>", "");

    private sealed class ResolveException(string message) : Exception(message);

    /// <summary>The constructor parameter a record's positional property was declared by, if it was.</summary>
    public static IParameterSymbol? PositionalParameter(IPropertySymbol property)
    {
        foreach (SyntaxReference reference in property.DeclaringSyntaxReferences)
        {
            if (reference.GetSyntax() is Microsoft.CodeAnalysis.CSharp.Syntax.ParameterSyntax)
            {
                foreach (IMethodSymbol constructor in property.ContainingType.InstanceConstructors)
                {
                    if (constructor.DeclaringSyntaxReferences.Any(r => r.GetSyntax() is Microsoft.CodeAnalysis.CSharp.Syntax.TypeDeclarationSyntax)
                        && constructor.Parameters.FirstOrDefault(p => p.Name == property.Name) is { } parameter)
                    {
                        return parameter;
                    }
                }
            }
        }

        return null;
    }

    /// <summary><c>A.B.C(x, y)</c> to <c>A.B</c> and <c>C(x, y)</c>, ignoring dots inside brackets.</summary>
    public static (string Head, string Last) SplitLast(string name)
    {
        int depth = 0;
        for (int i = name.Length - 1; i >= 0; i--)
        {
            char c = name[i];
            if (c is ')' or '>' or ']')
            {
                depth++;
            }
            else if (c is '(' or '<' or '[')
            {
                depth--;
            }
            else if (c == '.' && depth == 0)
            {
                return (name[..i], name[(i + 1)..]);
            }
        }

        return ("", name);
    }

    /// <summary>Types by the baselines' spelling, in source or in referenced assemblies.</summary>
    private sealed class TypeIndex(Loaded loaded)
    {
        private readonly Dictionary<string, List<INamedTypeSymbol>> _bySimpleName = loaded.SourceTypes()
            .GroupBy(t => t.Name, StringComparer.Ordinal).ToDictionary(g => g.Key, g => g.ToList(), StringComparer.Ordinal);

        public INamedTypeSymbol? Type(string name)
        {
            // Kerf.ShapeWithHistory<TShape> -> Kerf.ShapeWithHistory`1; nested types by dots or pluses
            string metadata = System.Text.RegularExpressions.Regex.Replace(name, @"<([^<>]*)>", m => "`" + (m.Groups[1].Value.Count(c => c == ',') + 1));
            string[] parts = metadata.Split('.');
            for (int nested = 0; nested < parts.Length; nested++)
            {
                string candidate = string.Join('.', parts[..(parts.Length - nested)]) + string.Concat(parts[(parts.Length - nested)..].Select(p => "+" + p));
                foreach (Compilation compilation in loaded.Compilations.Values)
                {
                    if (compilation.GetTypeByMetadataName(candidate) is { } type)
                    {
                        return type;
                    }
                }
            }

            // An internal holder given by its simple name
            if (!name.Contains('.') && _bySimpleName.TryGetValue(name, out List<INamedTypeSymbol>? types))
            {
                return types.Count == 1 ? types[0] : throw new ResolveException($"{types.Count} types are called {name}: "
                                                                                + string.Join(", ", types.Select(t => t.ToDisplayString())));
            }

            return null;
        }

        /// <summary>
        /// A diagnostic code's property or field: by its holder's full name, or by an internal holder's simple name, the
        /// holders in test projects left out and a static <c>DiagnosticCode</c> member of the name required.
        /// </summary>
        public ISymbol Diagnostic(string old)
        {
            (string holderName, string member) = SplitLast(old);
            if (holderName.Contains('.') && Type(holderName) is { } holder && MembersNamed(holder, member).FirstOrDefault() is { } found)
            {
                return found;
            }

            string simple = holderName[(holderName.LastIndexOf('.') + 1)..];
            var candidates = (_bySimpleName.GetValueOrDefault(simple) ?? [])
                .SelectMany(t => t.GetMembers(member))
                .Where(m => m.IsStatic && ((m as IPropertySymbol)?.Type.Name is "DiagnosticCode" || (m as IFieldSymbol)?.Type.Name is "DiagnosticCode"))
                .Where(m => !m.ContainingAssembly.Name.EndsWith(".Tests", StringComparison.Ordinal) && m.ContainingAssembly.Name.StartsWith("Kerf.", StringComparison.Ordinal))
                .ToList();
            return candidates.Count == 1 ? candidates[0]
                : throw new ResolveException($"{candidates.Count} diagnostic members called {simple}.{member}"
                                             + (candidates.Count > 0 ? ": " + string.Join(", ", candidates.Select(c => c.ToDisplayString())) : ""));
        }

        /// <summary>Members of a type by name, its extension blocks' too, optionally only the overloads a parameter list names.</summary>
        public List<ISymbol> Members(string old, bool holderBySimpleName = false)
        {
            (string typeName, string member) = SplitLast(old);
            INamedTypeSymbol type = Type(typeName) ?? throw new ResolveException("no type " + typeName);
            string? signature = null;
            int paren = member.IndexOf('(');
            if (paren > 0 && !member.StartsWith("this[", StringComparison.Ordinal))
            {
                signature = member[(paren + 1)..^1];
                member = member[..paren];
            }

            List<ISymbol> found = [.. MembersNamed(type, member == "this[]" ? "this[]" : member)];
            if (signature is not null)
            {
                found = [.. found.Where(m => m is IMethodSymbol method && Signature(method) == Normalize(signature))];
            }

            if (found.Count == 0)
            {
                throw new ResolveException($"{type.ToDisplayString()} has no member {member}{(signature is null ? "" : "(" + signature + ")")}");
            }

            return found;
        }

        public IEnumerable<IParameterSymbol> Parameters(string old)
        {
            (string typeName, string member) = SplitLast(old);
            int paren = member.IndexOf('(', member.StartsWith("this[", StringComparison.Ordinal) ? 5 : 0);
            string name = member[(paren + 1)..^1];
            member = member[..paren];
            INamedTypeSymbol type = Type(typeName) ?? throw new ResolveException("no type " + typeName);
            IEnumerable<ISymbol> owners = member == type.Name ? type.InstanceConstructors.Concat<ISymbol>(type.StaticConstructors) : MembersNamed(type, member);
            var found = new List<IParameterSymbol>();
            foreach (ISymbol owner in owners)
            {
                ImmutableParameters parameters = owner switch
                {
                    IMethodSymbol method => new(method.Parameters),
                    IPropertySymbol property => new(property.Parameters),
                    _ => new([]),
                };
                if (parameters.Items.FirstOrDefault(p => p.Name == name) is { } parameter)
                {
                    found.Add(parameter);
                }
                else if (owner.ContainingType is { IsExtension: true, ExtensionParameter: { } receiver } && receiver.Name == name)
                {
                    // The receiver of an extension block: one parameter for all of the block's members
                    found.Add(receiver);
                }
            }

            if (found.Count == 0)
            {
                throw new ResolveException($"no parameter {name} on {type.ToDisplayString()}.{member}");
            }

            return found.Distinct<IParameterSymbol>(SymbolEqualityComparer.Default);
        }

        private readonly record struct ImmutableParameters(System.Collections.Immutable.ImmutableArray<IParameterSymbol> Items);

        private static IEnumerable<ISymbol> MembersNamed(INamedTypeSymbol type, string name)
        {
            foreach (ISymbol member in type.GetMembers(name))
            {
                if (!member.IsImplicitlyDeclared)
                {
                    yield return member;
                }
            }

            foreach (INamedTypeSymbol block in type.GetTypeMembers().Where(t => t.IsExtension))
            {
                foreach (ISymbol member in block.GetMembers(name))
                {
                    yield return member;
                }
            }
        }

        private static string Signature(IMethodSymbol method)
            => Normalize(string.Join(", ", method.Parameters.Select(p => (p.RefKind switch
            {
                RefKind.In => "in ",
                RefKind.Ref => "ref ",
                RefKind.Out => "out ",
                RefKind.RefReadOnlyParameter => "ref readonly ",
                _ => "",
            }) + p.Type.ToDisplayString(SymbolDisplayFormat.MinimallyQualifiedFormat))));

        private static string Normalize(string signature) => signature.Replace(" ", "", StringComparison.Ordinal);
    }
}
