// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using System.Text;
using System.Text.RegularExpressions;

namespace Kerf.Tests.Shared;

/// <summary>
/// The rules of the diagnostic codes (rename spec A.3, unit R1): one holder per area, the string its prefix and the
/// property's name in kebab case, each string defined once, and no code made from a literal outside a holder but for a
/// lower layer's own copy of a holder's code (owner's ruling of 7 December 2026), which must keep the holder's string.
/// </summary>
public static class DiagnosticCodeRules
{
    /// <summary>Each holder's prefix. <c>DiagnosticCode</c> itself holds the general codes.</summary>
    public static readonly IReadOnlyDictionary<string, string> Prefixes = new Dictionary<string, string>(StringComparer.Ordinal)
    {
        ["Kerf.DiagnosticCode"] = "kerf",
        ["Kerf.Geometry.GeometryDiagnostics"] = "geometry",
        ["Kerf.Construction.ConstructionDiagnostics"] = "construction",
        ["Kerf.Booleans.BooleanDiagnostics"] = "boolean",
        ["Kerf.Meshing.MeshDiagnostics"] = "mesh",
        ["Kerf.Exchange.ExchangeDiagnostics"] = "exchange",
        ["Kerf.Fillets.FilletDiagnostics"] = "fillet",
        ["Kerf.Offsets.OffsetDiagnostics"] = "offset",
        ["Kerf.Features.FeatureDiagnostics"] = "feature",
        ["Kerf.Healing.HealingDiagnostics"] = "healing",
        ["Kerf.Measurement.MeasurementDiagnostics"] = "measurement",
        ["Kerf.Fonts.FontDiagnostics"] = "font",
        ["Kerf.Drawing.DrawingDiagnostics"] = "drawing",
        ["Kerf.Modeling.ModelingDiagnostics"] = "modeling",
        ["Kerf.Sketching.SketchingDiagnostics"] = "sketching",
    };

    /// <summary>
    /// The codes a lower layer keeps for itself, as a private copy of a holder's code it can't see (the holder sits in its
    /// namespace's assembly, above): file and member. Each must keep its holder's string.
    /// </summary>
    public static readonly IReadOnlySet<(string File, string Member)> LowerLayerCopies = new HashSet<(string, string)>
    {
        ("kernel/src/Kerf.Kernel.Foundation/Results/BoxFallbacks.cs", "Code"),
        ("kernel/src/Kerf.Kernel.Foundation/Results/InexactFits.cs", "Code"),
        ("kernel/src/Kerf.Kernel.Foundation/Results/LengthPastEndException.cs", "Code"),
        ("kernel/src/Kerf.Kernel.Foundation/Geometry/ShapeBox.cs", "UnknownCode"),
        ("kernel/src/Kerf.Kernel.Foundation/Geometry/ShapeBox.cs", "MeasuredCode"),
        ("kernel/src/Kerf.Kernel.ModelingData/GProp/NarrowSpan.cs", "AccuracyUnconfirmed"),
        ("kernel/src/Kerf.Kernel.ModelingAlgorithms/Meshing/MeshAnalysis.cs", "NotFinite"),
        ("kernel/src/Kerf.Kernel.ModelingAlgorithms/Meshing/MeshAnalysis.cs", "OutOfRange"),
        ("kernel/src/Kerf.Kernel.ModelingAlgorithms/Meshing/TriangleMesh.cs", "Malformed"),
        ("kernel/src/Kerf.Kernel.ModelingAlgorithms/Meshing/TriangleMesh.cs", "NotFinite"),
        ("kernel/src/Kerf.Kernel.ModelingAlgorithms/Meshing/TriangleMesh.cs", "OutOfRange"),
        ("kernel/src/Kerf.Kernel.ModelingAlgorithms/Meshing/TriangleMesh.cs", "TrianglesDropped"),
    };

    /// <summary>The kebab case of a property's name, as the strings are made: <c>Curves3DIncomplete</c> to <c>curves-3d-incomplete</c>.</summary>
    public static string Kebab(string name)
    {
        string s = Regex.Replace(name, "([23])D", "-$1d-");
        s = Regex.Replace(s, "(?<=[a-z0-9])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])", "-").ToLowerInvariant();
        return Regex.Replace(s, "-+", "-").Trim('-');
    }

    /// <summary>Every public static <c>DiagnosticCode</c> property of the assemblies, by its type's full name.</summary>
    public static IEnumerable<(string Type, string Property, string Value)> Codes(IEnumerable<Assembly> assemblies)
    {
        foreach (Type type in assemblies.SelectMany(a => a.GetExportedTypes()))
        {
            foreach (PropertyInfo property in type.GetProperties(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly))
            {
                if (property.PropertyType == typeof(DiagnosticCode))
                {
                    yield return (type.FullName!, property.Name, ((DiagnosticCode)property.GetValue(null)!).Value);
                }
            }
        }
    }

    /// <summary>What breaks the rules among the assemblies' public codes, one line each; empty when none does.</summary>
    public static List<string> PublicProblems(IEnumerable<Assembly> assemblies)
    {
        var problems = new List<string>();
        var seen = new Dictionary<string, string>(StringComparer.Ordinal);
        foreach ((string type, string property, string value) in Codes(assemblies))
        {
            if (!Prefixes.TryGetValue(type, out string? prefix))
            {
                problems.Add($"{type}.{property} ({value}) isn't on its area's holder");
                continue;
            }

            string expected = prefix + "." + Kebab(property);
            if (value != expected)
            {
                problems.Add($"{type}.{property} is {value}, not {expected}");
            }

            if (seen.TryGetValue(value, out string? other))
            {
                problems.Add($"{value} is defined twice: {other} and {type}.{property}");
            }
            else
            {
                seen[value] = $"{type}.{property}";
            }
        }

        return problems;
    }

    /// <summary>The documents that list the codes, from the repository's root: the kernel's, and Kerf.Sketching's own.</summary>
    public static readonly IReadOnlyList<string> Documents = ["kernel/docs/api/diagnostics.md", "sketching/docs/diagnostics.md"];

    /// <summary>
    /// Codes documented other than by an entry of their own, for a reason: <c>sketching.suspected-conflict</c> in the
    /// not-converged row it is part of, and the kernel's expected failures that no public member lets out, in the
    /// <c>Diagnostic.Whose</c> table.
    /// </summary>
    public static readonly IReadOnlySet<string> DocumentedElsewhere = new HashSet<string>(StringComparer.Ordinal)
    {
        "sketching.suspected-conflict",
        "measurement.accuracy-unconfirmed",
        "geometry.conversion-inexact",
        "measurement.classification-unknown",
        "measurement.length-past-end",
    };

    // A run of backticked codes at the start of a text: `a.b`, `c.d`
    private static readonly Regex LeadingCodes = new(@"^\s*`([a-z][a-z0-9-]*(?:\.[a-z0-9-]+)+)`(?:\s*,\s*`([a-z][a-z0-9-]*(?:\.[a-z0-9-]+)+)`)*");

    /// <summary>
    /// The codes the documents give an entry: those at the start of a table row's first cell (a comma list counts), at the
    /// start of a paragraph, or at the start of the code column (the second cell) of Kerf.Sketching's table.
    /// </summary>
    public static HashSet<string> DocumentedCodes(string repositoryRoot)
    {
        var codes = new HashSet<string>(StringComparer.Ordinal);
        void Take(string text)
        {
            Match m = LeadingCodes.Match(text);
            if (!m.Success)
            {
                return;
            }

            codes.Add(m.Groups[1].Value);
            foreach (Capture c in m.Groups[2].Captures)
            {
                codes.Add(c.Value);
            }
        }

        foreach (string document in Documents)
        {
            string[] lines = File.ReadAllLines(Path.Combine(repositoryRoot, document), Encoding.UTF8);
            bool sketching = document.StartsWith("sketching/", StringComparison.Ordinal);
            for (int i = 0; i < lines.Length; i++)
            {
                string line = lines[i];
                if (line.StartsWith('|'))
                {
                    string[] cells = line.Split('|');
                    if (cells.Length > 2)
                    {
                        Take(cells[1]);
                        if (sketching)
                        {
                            Take(cells[2]);
                        }
                    }
                }
                else if (i == 0 || lines[i - 1].Trim().Length == 0)
                {
                    Take(line);
                }
            }
        }

        return codes;
    }

    /// <summary>
    /// The assemblies' public codes that have no entry in <see cref="Documents"/> (<see cref="DocumentedCodes"/>) and aren't
    /// <see cref="DocumentedElsewhere"/>, one line each; empty when each has one. 80 codes had none before 0.13.0.
    /// </summary>
    public static List<string> UndocumentedCodes(IEnumerable<Assembly> assemblies, string repositoryRoot)
    {
        HashSet<string> documented = DocumentedCodes(repositoryRoot);
        return [.. Codes(assemblies)
            .Where(c => !documented.Contains(c.Value) && !DocumentedElsewhere.Contains(c.Value))
            .Select(c => $"{c.Value} ({c.Type}.{c.Property}) has no entry in {string.Join(" or ", Documents)}")];
    }

    /// <summary>
    /// String literals shaped as a code of an area (<see cref="Prefixes"/>' areas: <c>"boolean.self-interfering-shape"</c>)
    /// in the sources under the given folders, comments and XML documentation included, that have no entry in
    /// <see cref="Documents"/>: codes made from a literal (the glTF reader's warnings) and examples alike. One line each.
    /// </summary>
    public static List<string> UndocumentedLiterals(string repositoryRoot, IEnumerable<string> folders)
    {
        HashSet<string> documented = DocumentedCodes(repositoryRoot);
        string areas = string.Join("|", Prefixes.Values);
        var literal = new Regex($@"""((?:{areas})\.[a-z0-9-]+(?:\.[a-z0-9-]+)*)""");
        var problems = new List<string>();
        foreach (string folder in folders)
        {
            foreach (string path in Directory.EnumerateFiles(Path.Combine(repositoryRoot, folder), "*.cs", SearchOption.AllDirectories))
            {
                string relative = Path.GetRelativePath(repositoryRoot, path).Replace('\\', '/');
                if (relative.Contains("/obj/", StringComparison.Ordinal) || relative.Contains("/bin/", StringComparison.Ordinal))
                {
                    continue;
                }

                foreach (Match match in literal.Matches(File.ReadAllText(path, Encoding.UTF8)))
                {
                    string code = match.Groups[1].Value;
                    if (!documented.Contains(code) && !DocumentedElsewhere.Contains(code))
                    {
                        problems.Add($"{relative}: \"{code}\" has no entry in {string.Join(" or ", Documents)}");
                    }
                }
            }
        }

        return problems;
    }

    /// <summary>
    /// Codes made from a literal outside the holders' files, under the given folders: those not on the list of a lower
    /// layer's copies, and copies whose string no holder has.
    /// </summary>
    public static List<string> SourceProblems(string repositoryRoot, IEnumerable<string> folders, IReadOnlySet<string> holderStrings)
    {
        var problems = new List<string>();
        var declaration = new Regex(@"DiagnosticCode\s+(\w+)\s*(?:\{\s*get;\s*\}\s*)?=\s*new\s*(?:DiagnosticCode)?\s*\(\s*""([^""]*)""\s*\)");
        var literal = new Regex(@"new\s+DiagnosticCode\s*\(\s*""([^""]*)""\s*\)");
        foreach (string folder in folders)
        {
            foreach (string path in Directory.EnumerateFiles(Path.Combine(repositoryRoot, folder), "*.cs", SearchOption.AllDirectories))
            {
                string relative = Path.GetRelativePath(repositoryRoot, path).Replace('\\', '/');
                if (relative.Contains("/obj/", StringComparison.Ordinal) || relative.Contains("/bin/", StringComparison.Ordinal))
                {
                    continue;
                }

                string text = File.ReadAllText(path, Encoding.UTF8);
                bool holder = Prefixes.Keys.Any(h => Regex.IsMatch(text, $@"static\s+(?:partial\s+)?class\s+{h[(h.LastIndexOf('.') + 1)..]}\b"))
                              || relative.EndsWith("/Results/Diagnostic.cs", StringComparison.Ordinal)
                              || relative.EndsWith("/DiagnosticCode.cs", StringComparison.Ordinal);
                if (holder)
                {
                    continue;
                }

                foreach (Match match in declaration.Matches(text))
                {
                    if (!LowerLayerCopies.Contains((relative, match.Groups[1].Value)))
                    {
                        problems.Add($"{relative}: {match.Groups[1].Value} = {match.Groups[2].Value}, a code outside its holder");
                    }
                    else if (!holderStrings.Contains(match.Groups[2].Value))
                    {
                        problems.Add($"{relative}: {match.Groups[1].Value} = {match.Groups[2].Value}, a lower layer's copy no holder has");
                    }
                }

                foreach (Match match in literal.Matches(text))
                {
                    problems.Add($"{relative}: new DiagnosticCode(\"{match.Groups[1].Value}\"), a code outside its holder");
                }
            }
        }

        return problems;
    }
}
