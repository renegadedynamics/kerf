// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using System.Text.RegularExpressions;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.Text;

namespace Kerf.Tools.Rename;

/// <summary>Turns a document's occurrences into text changes, and MSBuild's Using items into their new names.</summary>
internal sealed class Editor(Plan plan)
{
    private readonly Dictionary<string, HashSet<string>> _newNamesByNamespace = plan.Namespaces
        .GroupBy(p => p.Value, p => plan.NameOf(p.Key)!)
        .ToDictionary(g => g.Key, g => g.ToHashSet(StringComparer.Ordinal), StringComparer.Ordinal);

    /// <summary>A document's changes, before moved declarations are placed in their targets.</summary>
    internal sealed class Prepared(DocumentScan scan)
    {
        public DocumentScan Scan { get; } = scan;
        public List<TextChange> Changes { get; } = [];
        public List<TextSpan> Bodies { get; } = [];
        public SortedSet<string> Usings { get; } = new(StringComparer.Ordinal);

        /// <summary>Declarations that leave: key, their text with their own changes made, and their indentation.</summary>
        public List<(string Key, string Text, string Indentation)> MovedOut { get; } = [];
    }

    /// <summary>The document's new text, or null when nothing changes; the number of changes made.</summary>
    public (string? Text, int Changes) Edit(DocumentScan scan)
    {
        (string? text, List<TextChange> changes) = Finish(Prepare(scan), new Dictionary<string, List<(string Text, string Indentation)>>());
        return (text, changes.Count);
    }

    public Prepared Prepare(DocumentScan scan)
    {
        var prepared = new Prepared(scan);
        List<TextChange> changes = prepared.Changes;
        List<TextSpan> bodies = prepared.Bodies;
        SortedSet<string> usings = prepared.Usings;
        var movedOut = new List<(TextSpan Span, string Key)>();
        var stayingNames = new HashSet<TextSpan>();

        // Namespace declarations whose types all move
        var moved = new Dictionary<int, string>();
        foreach ((int start, TextSpan nameSpan, string name, List<string> types) in scan.NamespaceDeclarations)
        {
            if (types.Count > 0 && types.All(plan.Namespaces.ContainsKey) && types.Select(t => plan.Namespaces[t]).Distinct().Count() == 1)
            {
                string target = plan.Namespaces[types[0]];
                moved[start] = target;
                changes.Add(new TextChange(nameSpan, target));
                usings.Add(name);
            }
        }

        // Where a type named on its own needs a using directive, and where adding one would make something ambiguous
        var qualifyIn = new HashSet<string>(StringComparer.Ordinal);
        foreach (Occurrence occurrence in scan.Occurrences)
        {
            if (occurrence.Kind == OccurrenceKind.TypeUnqualified && plan.NameOf(occurrence.Key) is not null
                && plan.Namespaces.TryGetValue(occurrence.Key, out string? target) && !occurrence.Ambiguous
                && !Visible(target, moved.GetValueOrDefault(occurrence.NamespaceDeclaration, occurrence.Namespace)))
            {
                if (_newNamesByNamespace[target].Overlaps(scan.TypeNames))
                {
                    qualifyIn.Add(target);
                }
                else
                {
                    usings.Add(target);
                }
            }
        }

        foreach (string target in qualifyIn)
        {
            usings.Remove(target);
        }

        foreach (Occurrence occurrence in scan.Occurrences)
        {
            if (occurrence.Kind == OccurrenceKind.Captured)
            {
                changes.Add(new TextChange(occurrence.Span, occurrence.Qualified!));
                continue;
            }

            if (plan.NameOf(occurrence.Key) is not { } newName)
            {
                continue;
            }

            bool converts = plan.Converts(occurrence.Key);
            switch (occurrence.Kind)
            {
                case OccurrenceKind.Name:
                case OccurrenceKind.MethodGroup:
                    changes.Add(new TextChange(occurrence.Span, occurrence.Qualified ?? newName));
                    break;
                case OccurrenceKind.Invoked when converts && occurrence.Body.Start > 0:
                    changes.Add(new TextChange(occurrence.Body, "_ = "));
                    changes.Add(new TextChange(occurrence.Span, newName));
                    changes.Add(new TextChange(occurrence.Extra, ""));
                    break;
                case OccurrenceKind.Invoked:
                case OccurrenceKind.Cref:
                case OccurrenceKind.DeclaredExpression:
                    changes.Add(new TextChange(occurrence.Span, newName));
                    if (converts && occurrence.Extra.Length > 0)
                    {
                        changes.Add(new TextChange(occurrence.Extra, ""));
                    }

                    break;
                case OccurrenceKind.DeclaredAbstract:
                    changes.Add(new TextChange(occurrence.Span, newName));
                    if (converts)
                    {
                        changes.Add(new TextChange(occurrence.Extra, " { get; }"));
                    }

                    break;
                case OccurrenceKind.DeclaredBlock:
                    changes.Add(new TextChange(occurrence.Span, newName));
                    if (converts)
                    {
                        changes.Add(new TextChange(occurrence.Extra, ""));
                        bodies.Add(occurrence.Body);
                    }

                    break;
                case OccurrenceKind.TypeQualified:
                    changes.Add(new TextChange(occurrence.Span, newName));
                    string qualifier = plan.Namespaces[occurrence.Key];
                    changes.Add(new TextChange(occurrence.Extra, occurrence.GlobalQualifier ? "global::" + qualifier : qualifier));
                    break;
                case OccurrenceKind.TypeUnqualified:
                    string? @namespace = plan.Namespaces.GetValueOrDefault(occurrence.Key);
                    // Qualified where the new name would mean something else, even in its own namespace
                    bool qualify = @namespace is not null && (occurrence.Ambiguous || (qualifyIn.Contains(@namespace)
                                   && !Visible(@namespace, moved.GetValueOrDefault(occurrence.NamespaceDeclaration, occurrence.Namespace))));
                    changes.Add(new TextChange(occurrence.Span, qualify ? $"{(occurrence.InInterpolation ? "" : "global::")}{@namespace}.{newName}" : newName));
                    break;
                case OccurrenceKind.AccessorName:
                    changes.Add(new TextChange(occurrence.Span, "\"" + newName + "\""));
                    break;
                case OccurrenceKind.Merged:
                    changes.Add(new TextChange(occurrence.Span, occurrence.Target!));
                    break;
                case OccurrenceKind.MovedQualified:
                    changes.Add(new TextChange(occurrence.Extra, occurrence.Target!));
                    changes.Add(new TextChange(occurrence.Span, newName));
                    break;
                case OccurrenceKind.MovedSimple:
                    changes.Add(new TextChange(occurrence.Span, occurrence.Target + "." + newName));
                    break;
                case OccurrenceKind.MovedDeclaration:
                    changes.Add(new TextChange(occurrence.Span, newName));
                    movedOut.Add((occurrence.Extra, occurrence.Key));
                    if (plan.MoveStays.ContainsKey(occurrence.Key))
                    {
                        stayingNames.Add(occurrence.Span);
                    }

                    break;
            }

            if (occurrence.NeedsUsing is { } needed)
            {
                usings.Add(needed);
            }
        }

        // Declarations that leave: their own changes are made in their text, and the span is removed; a lower layer's
        // code stays, under its own name, and the target gets a copy. Texts first, then the edits, as one declaration's
        // changes must not be lost to another's
        foreach ((TextSpan span, string key) in movedOut)
        {
            var inner = changes.Where(c => span.Contains(c.Span)).ToList();
            string text = SourceText.From(scan.Text.ToString(span))
                .WithChanges(inner.Select(c => new TextChange(new TextSpan(c.Span.Start - span.Start, c.Span.Length), c.NewText!))).ToString();
            prepared.MovedOut.Add((key, text, Indentation(scan.Text, scan.Text.Lines.GetLineFromPosition(span.Start).Start)));
        }

        changes.RemoveAll(c => stayingNames.Contains(c.Span));
        foreach ((TextSpan span, string key) in movedOut.Where(m => !plan.MoveStays.ContainsKey(m.Key)))
        {
            changes.RemoveAll(c => span.Contains(c.Span));
            changes.Add(new TextChange(span, ""));
        }

        return prepared;
    }

    /// <summary>
    /// The moved declarations by target type: one per new name, the defining one (not a forwarder) kept, made public, a
    /// field made a get-only property, indented for the target. None where the target already has the name.
    /// </summary>
    public Dictionary<string, List<(string Text, string Indentation)>> PlaceMoves(IEnumerable<Prepared> prepared, Loaded loaded, List<string> report)
    {
        var byTarget = new Dictionary<string, SortedDictionary<string, List<(string Key, string Text, string Indentation)>>>(StringComparer.Ordinal);
        foreach (Prepared p in prepared)
        {
            foreach (var moved in p.MovedOut)
            {
                string target = Keys.Of(plan.Moves[moved.Key])!;
                string name = plan.NameOf(moved.Key)!;
                if (!byTarget.TryGetValue(target, out var names))
                {
                    byTarget[target] = names = new(StringComparer.Ordinal);
                }

                if (!names.TryGetValue(name, out var list))
                {
                    names[name] = list = [];
                }

                list.Add(moved);
            }
        }

        var insertions = new Dictionary<string, List<(string Text, string Indentation)>>(StringComparer.Ordinal);
        foreach ((string target, var names) in byTarget)
        {
            INamedTypeSymbol type = (INamedTypeSymbol)loaded.Find(target)!;
            var texts = new List<(string Text, string Indentation)>();
            foreach ((string name, var list) in names)
            {
                static bool Defines(string text) => Regex.IsMatch(text, @"=\s*new\s*(DiagnosticCode)?\s*\(");
                if (type.GetMembers(name).Any())
                {
                    report.Add($"{type.ToDisplayString()}.{name}: already declared; {list.Count} declaration(s) dropped: {string.Join(", ", list.Select(m => m.Key))}");
                    continue;
                }

                var defining = list.Where(m => Defines(m.Text)).OrderBy(m => plan.MoveStays.ContainsKey(m.Key) ? 1 : 0).ToList();
                var kept = defining.FirstOrDefault();
                if (kept.Text is null)
                {
                    kept = list[0];
                    report.Add($"{type.ToDisplayString()}.{name}: no defining declaration among {string.Join(", ", list.Select(m => m.Key))}; kept the first");
                }

                var initializers = defining.Select(m => Regex.Match(m.Text, @"new\s*(DiagnosticCode)?\s*\(\s*(""[^""]*"")").Groups[2].Value).Distinct().ToList();
                if (initializers.Count > 1)
                {
                    report.Add($"{type.ToDisplayString()}.{name}: CONFLICT, the merged declarations define {string.Join(" and ", initializers)}");
                }

                if (list.Count > 1)
                {
                    report.Add($"{type.ToDisplayString()}.{name}: one of {list.Count} declarations kept ({kept.Key}); dropped {string.Join(", ", list.Where(m => m.Key != kept.Key).Select(m => m.Key))}");
                }

                texts.Add((Publicize(kept.Text, name), kept.Indentation));
            }

            insertions[target] = texts;
        }

        return insertions;
    }

    /// <summary>A moved declaration as a public get-only property.</summary>
    private static string Publicize(string text, string name)
    {
        string result = Regex.Replace(text, @"^(?<indent>[ \t]*)(?:(?:public|internal|private|protected)\s+)+(?<rest>static\s)", "${indent}public ${rest}", RegexOptions.Multiline);
        result = Regex.Replace(result, @"public static readonly DiagnosticCode (?<name>\w+)\s*=", "public static DiagnosticCode ${name} { get; } =");
        return result;
    }

    public (string? Text, List<TextChange> Changes) Finish(Prepared prepared, IReadOnlyDictionary<string, List<(string Text, string Indentation)>> insertions)
    {
        DocumentScan scan = prepared.Scan;
        string newline = scan.Text.ToString().Contains("\r\n", StringComparison.Ordinal) ? "\r\n" : "\n";
        var changes = new List<TextChange>(prepared.Changes);
        List<TextSpan> bodies = prepared.Bodies;
        SortedSet<string> usings = prepared.Usings;

        foreach ((string key, int closeBrace, string indentation) in scan.MoveTargets)
        {
            if (!insertions.TryGetValue(key, out List<(string Text, string Indentation)>? pieces))
            {
                continue;
            }

            var text = new StringBuilder();
            bool empty = scan.Text.ToString(TextSpan.FromBounds(Math.Max(0, closeBrace - 200), closeBrace)).TrimEnd().EndsWith('{');
            foreach ((string pieceText, string from) in pieces)
            {
                if (!empty || text.Length > 0)
                {
                    text.Append(newline);
                }

                foreach (string line in pieceText.TrimEnd('\r', '\n').Split('\n'))
                {
                    string trimmed = line.TrimEnd('\r');
                    text.Append(trimmed.StartsWith(from, StringComparison.Ordinal) ? indentation + trimmed[from.Length..] : trimmed).Append(newline);
                }
            }

            changes.Add(new TextChange(new TextSpan(closeBrace, 0), text.ToString()));
        }

        foreach (string @namespace in usings)
        {
            if (scan.Usings.Any(u => u.Name == @namespace))
            {
                continue;
            }

            (TextSpan Span, string? Name) next = scan.Usings.FirstOrDefault(u => u.Name is not null && string.CompareOrdinal(u.Name, @namespace) > 0);
            if (next.Name is not null)
            {
                changes.Add(new TextChange(new TextSpan(next.Span.Start, 0), $"using {@namespace};{newline}"));
            }
            else if (scan.Usings.Count > 0)
            {
                // After the last plain using, or before the first static or alias one
                int last = scan.Usings.FindLastIndex(u => u.Name is not null);
                changes.Add(last >= 0
                    ? new TextChange(new TextSpan(scan.Usings[last].Span.End, 0), $"{newline}using {@namespace};")
                    : new TextChange(new TextSpan(scan.Usings[0].Span.Start, 0), $"using {@namespace};{newline}"));
            }
            else
            {
                changes.Add(new TextChange(new TextSpan(scan.FirstTokenStart, 0), $"using {@namespace};{newline}{newline}"));
            }
        }

        if (changes.Count == 0)
        {
            return (null, []);
        }

        // A method body that becomes a getter: its own changes first, then it is wrapped and re-indented
        foreach (TextSpan body in bodies)
        {
            var inner = changes.Where(c => body.Contains(c.Span)).ToList();
            changes.RemoveAll(c => body.Contains(c.Span));
            string text = SourceText.From(scan.Text.ToString(body))
                .WithChanges(inner.Select(c => new TextChange(new TextSpan(c.Span.Start - body.Start, c.Span.Length), c.NewText!))).ToString();
            changes.Add(new TextChange(body, Getter(text, Indentation(scan.Text, body.Start), newline)));
        }

        var ordered = changes.Distinct().OrderBy(c => c.Span.Start).ThenBy(c => c.Span.Length).ToList();
        for (int i = 1; i < ordered.Count; i++)
        {
            if (ordered[i].Span.Start < ordered[i - 1].Span.End)
            {
                throw new InvalidOperationException($"{scan.Path}: overlapping changes at {ordered[i - 1].Span} and {ordered[i].Span}");
            }
        }

        return (scan.Text.WithChanges(ordered).ToString(), ordered);
    }

    private static bool Visible(string @namespace, string from)
        => from == @namespace || from.StartsWith(@namespace + ".", StringComparison.Ordinal);

    private static string Indentation(SourceText text, int position)
    {
        TextLine line = text.Lines.GetLineFromPosition(position);
        string content = text.ToString(line.Span);
        return content[..(content.Length - content.TrimStart().Length)];
    }

    /// <summary><c>{ body }</c> to <c>{ get { body } }</c>, the body indented one level further.</summary>
    private static string Getter(string block, string indentation, string newline)
    {
        string[] lines = block.Split(newline);
        var text = new StringBuilder();
        text.Append('{').Append(newline).Append(indentation).Append("    get").Append(newline).Append(indentation).Append("    ").Append(lines[0]);
        for (int i = 1; i < lines.Length; i++)
        {
            text.Append(newline);
            if (lines[i].Length > 0)
            {
                text.Append("    ").Append(lines[i]);
            }
        }

        return text.Append(newline).Append(indentation).Append('}').ToString();
    }

    /// <summary>MSBuild's Using items (global usings and their aliases) naming renamed types: the one place outside C#.</summary>
    public int EditMsBuild(string path, IReadOnlyDictionary<string, string> fullNames, IReadOnlyDictionary<string, string> aliases, bool dryRun)
    {
        string text = File.ReadAllText(path);
        int count = 0;
        string edited = Regex.Replace(text, @"<Using\s+Include=""(?<include>[^""]*)""(?<rest>[^>]*)>", match =>
        {
            string include = match.Groups["include"].Value;
            string rest = match.Groups["rest"].Value;
            string head = Regex.Match(include, @"^[\w.]+").Value;
            if (fullNames.TryGetValue(head, out string? newHead))
            {
                include = newHead + include[head.Length..];
            }

            rest = Regex.Replace(rest, @"Alias=""(?<alias>[^""]*)""",
                a => aliases.TryGetValue(a.Groups["alias"].Value, out string? newAlias) ? $"Alias=\"{newAlias}\"" : a.Value);
            string result = $"<Using Include=\"{include}\"{rest}>";
            if (result != match.Value)
            {
                count++;
            }

            return result;
        });

        if (count > 0 && !dryRun)
        {
            File.WriteAllText(path, edited, Program.EncodingOf(path));
        }

        return count;
    }
}
