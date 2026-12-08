// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using System.Text;

namespace Kerf.Tests.Shared;

/// <summary>
/// The public name map, <c>docs/name-map/public.tsv</c> (rename spec part E, unit R1): one row per public Kerf name -
/// <c>kerf</c>, <c>occt</c>, <c>build123d</c>, <c>kind</c>, <c>note</c> - kept current by <c>NameMapTests</c> in each layer:
/// every public type, member, enum member and diagnostic has a row, no row names what isn't public, and a diagnostic's
/// row holds its string. <c>KERF_API_UPDATE=1</c> adds the missing rows (<c>to fill</c>) and removes the stale ones, for
/// the layer the test covers.
/// </summary>
public static class NameMapRules
{
    public const string Header = "kerf\tocct\tbuild123d\tkind\tnote";

    public static string MapPath() => Path.Combine(ApiSurface.RepositoryRoot(), "docs", "name-map", "public.tsv");

    /// <summary>The public names of the assemblies, with their kind and, for a diagnostic, its string.</summary>
    public static SortedDictionary<string, (string Kind, string? Code)> Names(IEnumerable<Assembly> assemblies)
    {
        var names = new SortedDictionary<string, (string, string?)>(StringComparer.Ordinal);
        foreach (Type type in assemblies.SelectMany(a => a.GetExportedTypes()))
        {
            if (!ApiSurface.IsPublicNamespace(type.Namespace) || type.Name.Contains('<') || type.Name.Contains('$'))
            {
                continue;
            }

            string typeName = TypeName(type);
            names[typeName] = (type.IsEnum ? "enum" : "type", null);
            if (type.IsEnum)
            {
                foreach (string member in Enum.GetNames(type))
                {
                    names[typeName + "." + member] = ("enum-member", null);
                }

                continue;
            }

            const BindingFlags all = BindingFlags.Public | BindingFlags.Instance | BindingFlags.Static | BindingFlags.DeclaredOnly;
            foreach (MemberInfo member in type.GetMembers(all))
            {
                string? name = member switch
                {
                    ConstructorInfo or Type => null,
                    MethodInfo { IsSpecialName: true } method when method.Name.StartsWith("get_", StringComparison.Ordinal)
                                                                    && method.IsStatic && type.IsAbstract && type.IsSealed => method.Name[4..],
                    MethodInfo { IsSpecialName: true } => null,
                    _ => member.Name,
                };
                if (name is null || name.Contains('<') || name.Contains('$'))
                {
                    continue;
                }

                if (member is PropertyInfo { PropertyType: var t } property && t == typeof(DiagnosticCode) && property.GetMethod?.IsStatic == true)
                {
                    names[typeName + "." + name] = ("diagnostic", ((DiagnosticCode)property.GetValue(null)!).Value);
                }
                else
                {
                    names.TryAdd(typeName + "." + name, ("member", null));
                }
            }
        }

        return names;
    }

    private static string TypeName(Type type)
    {
        string name = type.Name;
        int tick = name.IndexOf('`');
        if (tick >= 0)
        {
            name = name[..tick];
        }

        return type.DeclaringType is { } outer ? TypeName(outer) + "." + name : type.Namespace + "." + name;
    }

    /// <summary>Which layer a row belongs to, by its name.</summary>
    public static string Layer(string kerf) => kerf.StartsWith("Kerf.Modeling", StringComparison.Ordinal) ? "modeling"
        : kerf.StartsWith("Kerf.Sketching", StringComparison.Ordinal) ? "sketching"
        : "kernel";

    /// <summary>
    /// What differs between the map's rows of a layer and its public names, one line each; with <paramref name="update"/>
    /// the map is rewritten for that layer (rows added with <c>to fill</c>, stale rows removed, strings refreshed).
    /// </summary>
    public static List<string> Compare(IEnumerable<Assembly> assemblies, string layer, bool update)
    {
        SortedDictionary<string, (string Kind, string? Code)> names = Names(assemblies);
        string path = MapPath();
        var rows = new List<string[]>();
        if (File.Exists(path))
        {
            foreach (string line in File.ReadLines(path).Skip(1))
            {
                if (line.Length > 0)
                {
                    string[] cells = line.Split('\t');
                    rows.Add([.. cells, .. Enumerable.Repeat("", Math.Max(0, 5 - cells.Length))]);
                }
            }
        }

        var problems = new List<string>();
        var kept = new List<string[]>();
        var seen = new HashSet<string>(StringComparer.Ordinal);
        foreach (string[] row in rows)
        {
            if (Layer(row[0]) != layer)
            {
                kept.Add(row);
                continue;
            }

            if (!names.TryGetValue(row[0], out var name) || !seen.Add(row[0]))
            {
                problems.Add($"stale: {row[0]} is in the map but not public (or listed twice)");
                continue;
            }

            if (name.Code is { } code && !row[4].Contains("code " + code, StringComparison.Ordinal))
            {
                problems.Add($"string: {row[0]} is {code}, which its row doesn't say");
                row[4] = string.Join("; ", new[] { "code " + code }.Concat(row[4].Split("; ").Where(n => n.Length > 0 && !n.StartsWith("code ", StringComparison.Ordinal))));
            }

            row[3] = name.Kind;
            kept.Add(row);
        }

        foreach ((string kerf, (string kind, string? code)) in names)
        {
            if (!seen.Contains(kerf))
            {
                problems.Add($"missing: {kerf} ({kind}) has no row");
                kept.Add([kerf, "", "", kind, code is null ? "to fill" : $"code {code}; to fill"]);
            }
        }

        if (update && problems.Count > 0)
        {
            var text = new StringBuilder(Header).Append('\n');
            foreach (string[] row in kept.OrderBy(r => r[0], StringComparer.Ordinal))
            {
                text.Append(string.Join('\t', row.Take(5))).Append('\n');
            }

            Directory.CreateDirectory(Path.GetDirectoryName(path)!);
            File.WriteAllText(path, text.ToString());
            return [];
        }

        return problems;
    }
}
