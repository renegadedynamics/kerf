// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
//
// kerf-rename: renames to .NET conventions from a reviewed name map. See README.md.
//
//   kerf-rename draft --solution Kerf.slnx --assembly Kerf.Kernel.Foundation [--package gp ...] --seed seed.map --out draft.map
//                     [--engine-namespace Kerf.Engine]
//   kerf-rename apply --solution Kerf.slnx --assembly Kerf.Kernel.Foundation [--package gp ...] --map reviewed.map
//                     [--report report.txt] [--applied applied.map] [--rename-files] [--dry-run] [-p:Name=Value ...]
//   kerf-rename wrap-angles --solution Kerf.slnx --table angles.tsv [--internal-callers <assembly> ...] [--renames 0.11.0.tsv] [--report report.txt]
//                     [--dry-run]: the call sites of members whose angles become Kerf.Geometry.Angle (unit ANG; AngleWrapper)
//   kerf-rename rewrite-twins --solution Kerf.slnx --table 0.11.0-twins.tsv [--only-project <name>...] [--skip-project <name>...]
//                     [--report report.txt] [--dry-run]: types merged into
//                     survivors with other constructors and members, every site rewritten from a table (unit R2; TwinRewriter)
//   kerf-rename strip-casts --solution Kerf.slnx [--report report.txt] [--dry-run]: the casts round a typed shape's Moved/Located that
//                     are identity conversions since the kernel's typed shapes return their own type (unit D3; CastStripper)

using System.Diagnostics;
using System.Text;
using Microsoft.CodeAnalysis;

namespace Kerf.Tools.Rename;

internal static class Program
{
    public static async Task<int> Main(string[] args)
    {
        if (args.Length == 0 || args[0] is not ("draft" or "apply" or "apply-tsv" or "wrap-angles" or "rewrite-twins" or "strip-casts"))
        {
            Console.Error.WriteLine("usage: kerf-rename draft|apply --solution <sln> | --project <csproj>... --assembly <name>... [--package <prefix>...] ...");
            return 2;
        }

        var options = new Dictionary<string, List<string>>(StringComparer.Ordinal);
        var properties = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase) { ["Configuration"] = "Release" };
        for (int i = 1; i < args.Length; i++)
        {
            if (args[i].StartsWith("-p:", StringComparison.Ordinal))
            {
                string[] pair = args[i][3..].Split('=', 2);
                properties[pair[0]] = pair[1];
            }
            else if (args[i] is "--dry-run" or "--rename-files" or "--verify")
            {
                options[args[i]] = [];
            }
            else if (args[i].StartsWith("--", StringComparison.Ordinal) && i + 1 < args.Length)
            {
                if (!options.TryGetValue(args[i], out List<string>? values))
                {
                    options[args[i]] = values = [];
                }

                values.Add(args[++i]);
            }
            else
            {
                Console.Error.WriteLine("unexpected argument: " + args[i]);
                return 2;
            }
        }

        List<string> Get(string name) => options.GetValueOrDefault(name) ?? [];
        string? One(string name) => Get(name).LastOrDefault();

        List<string> inputs = [.. Get("--solution"), .. Get("--project")];
        if (args[0] == "wrap-angles")
        {
            string table = One("--table") ?? throw new ArgumentException("--table is required");
            Loaded angles = await Loaded.OpenAsync([.. inputs.Select(Path.GetFullPath)], properties, Console.Out);
            return await AngleWrapper.RunAsync(angles, table, Get("--internal-callers"), options.ContainsKey("--dry-run"), One("--report"), Console.Out, One("--renames"));
        }

        if (args[0] == "rewrite-twins")
        {
            string table = One("--table") ?? throw new ArgumentException("--table is required");
            Loaded twins = await Loaded.OpenAsync([.. inputs.Select(Path.GetFullPath)], properties, Console.Out);
            // --only-project / --skip-project: the documents of those projects alone, or of all but those (unit D3: a table
            // for Kerf.Modeling's own code, another for the rest)
            List<string> only = Get("--only-project"), skip = Get("--skip-project");
            if (only.Count > 0 || skip.Count > 0)
            {
                twins = new Loaded
                {
                    Solution = twins.Solution, Compilations = twins.Compilations, Workspace = twins.Workspace,
                    Documents = [.. twins.Documents.Where(d => (only.Count == 0 || only.Contains(d.Project.Name)) && !skip.Contains(d.Project.Name))],
                };
            }

            return await TwinRewriter.RunAsync(twins, table, options.ContainsKey("--dry-run"), One("--report"), Console.Out);
        }

        if (args[0] == "strip-casts")
        {
            Loaded typed = await Loaded.OpenAsync([.. inputs.Select(Path.GetFullPath)], properties, Console.Out);
            return await CastStripper.RunAsync(typed, options.ContainsKey("--dry-run"), One("--report"), Console.Out);
        }

        if (inputs.Count == 0 || Get("--assembly").Count == 0)
        {
            Console.Error.WriteLine("--solution (or --project) and --assembly are required");
            return 2;
        }

        var scope = new Scope(Get("--assembly"), Get("--package"));
        TextWriter log = Console.Out;
        var clock = Stopwatch.StartNew();
        Loaded loaded = await Loaded.OpenAsync([.. inputs.Select(Path.GetFullPath)], properties, log);

        if (args[0] == "draft")
        {
            NameMap seed = One("--seed") is { } seedPath ? NameMap.Load(seedPath) : new NameMap();
            Drafter.Draft(loaded, scope, seed, One("--out") ?? "draft.map", One("--engine-namespace"), log);
            return 0;
        }

        string mapPath;
        NameMap map;
        if (args[0] == "apply-tsv")
        {
            // The release form: resolve its rows to ids against the loaded code, write the map, then apply it
            string tsvPath = One("--tsv") ?? throw new ArgumentException("--tsv is required");
            var resolution = new StringBuilder();
            map = TsvMap.Resolve(loaded, TsvMap.Read(tsvPath), Get("--overload"), resolution);
            mapPath = One("--map") ?? Path.ChangeExtension(tsvPath, ".map");
            map.Save(mapPath, [$"kerf-rename map resolved from {Path.GetFileName(tsvPath)}"]);
            string resolutionPath = Path.ChangeExtension(mapPath, ".resolution.txt");
            File.WriteAllText(resolutionPath, resolution.ToString());
            log.WriteLine($"Resolved {tsvPath} to {mapPath}; {resolution.ToString().Split('\n')[0].Trim()} ({resolutionPath})");
        }
        else
        {
            mapPath = One("--map") ?? throw new ArgumentException("--map is required");
            map = NameMap.Load(mapPath);
        }

        return await ApplyAsync(loaded, map, scope, mapPath, One("--report"), One("--applied"), options.ContainsKey("--dry-run"),
            options.ContainsKey("--rename-files"), options.ContainsKey("--verify"), inputs, clock, log, Get("--calls-omitting"));
    }

    private static async Task<int> ApplyAsync(Loaded loaded, NameMap map, Scope scope, string mapPath, string? reportPath, string? appliedPath,
        bool dryRun, bool renameFiles, bool verify, List<string> inputs, Stopwatch clock, TextWriter log, List<string> omitting)
    {
        Plan plan = Planner.Build(loaded, map, scope, log);
        var scanner = new Scanner(plan, map, scope);
        var scans = new DocumentScan[loaded.Documents.Count];
        TimeSpan planned = clock.Elapsed;
        await Parallel.ForEachAsync(Enumerable.Range(0, loaded.Documents.Count), async (i, ct) =>
        {
            scans[i] = await scanner.ScanAsync(loaded.Documents[i], ct);
        });
        log.WriteLine($"Scanned {scans.Length} documents in {(clock.Elapsed - planned).TotalSeconds:F1} s");

        // Methods that can't become properties after all: used as delegates, or declared in a way the tool can't convert
        foreach (Occurrence occurrence in scans.SelectMany(s => s.Occurrences))
        {
            if (occurrence.Blocker is { } blocker && plan.Converts(occurrence.Key))
            {
                plan.Cancel(occurrence.Key, blocker);
            }
        }

        // Edits: each document's changes, then the moved declarations placed in their targets
        var editor = new Editor(plan);
        int files = 0, changes = 0;
        var renamedFiles = new List<(string From, string To)>();
        var generated = new SortedDictionary<string, int>(StringComparer.Ordinal);
        List<Editor.Prepared> prepared = [.. scans.Select(editor.Prepare)];
        var moveReport = new List<string>();
        var insertions = editor.PlaceMoves(prepared, loaded, moveReport);
        foreach (string line in moveReport)
        {
            plan.Notices.Add("move: " + line);
        }

        var edits = new Dictionary<string, (string NewText, List<Microsoft.CodeAnalysis.Text.TextChange> Changes)>(StringComparer.OrdinalIgnoreCase);
        foreach (Editor.Prepared document in prepared)
        {
            DocumentScan scan = document.Scan;
            (string? text, List<Microsoft.CodeAnalysis.Text.TextChange> made) = editor.Finish(document, insertions);
            int count = made.Count;
            if (text is null)
            {
                continue;
            }

            edits[scan.Path] = (text, made);
            if (Environment.GetEnvironmentVariable("KERF_RENAME_DUMP") is { Length: > 0 } dump && scan.Path.Contains(dump, StringComparison.OrdinalIgnoreCase)
                && reportPath is not null)
            {
                File.WriteAllText(Path.Combine(Path.GetDirectoryName(reportPath)!, Path.GetFileName(scan.Path) + ".after"), text);
            }
            files++;
            changes += count;
            if (scan.Path.EndsWith(".g.cs", StringComparison.OrdinalIgnoreCase) || scan.Text.ToString(new Microsoft.CodeAnalysis.Text.TextSpan(0, Math.Min(400, scan.Text.Length))).Contains("<auto-generated", StringComparison.Ordinal))
            {
                generated[Path.GetDirectoryName(scan.Path)!] = generated.GetValueOrDefault(Path.GetDirectoryName(scan.Path)!) + 1;
            }
            if (!dryRun)
            {
                File.WriteAllText(scan.Path, text, EncodingOf(scan.Path));
            }

            if (renameFiles && NewFileName(scan, plan) is { } newPath)
            {
                renamedFiles.Add((scan.Path, newPath));
            }
        }

        string? verification = verify ? await Verifier.RunAsync(loaded, plan, edits, log) : null;
        foreach (string omitted in omitting)
        {
            // Type.Member(parameter): the call sites that leave the parameter to its default, bound before the renames
            int paren = omitted.IndexOf('(');
            (string typeName, string memberName) = TsvMap.SplitLast(omitted[..paren]);
            INamedTypeSymbol? type = Planner.FindType(loaded, typeName);
            var members = type is null ? [] : type.GetMembers(memberName).Concat(type.GetTypeMembers().Where(t => t.IsExtension).SelectMany(t => t.GetMembers(memberName))).ToList();
            verification += Environment.NewLine + await DefaultedCalls.FindAsync(loaded, members, omitted[(paren + 1)..^1], log);
        }

        foreach ((string folder, int count) in generated)
        {
            plan.Notices.Add($"{folder}: {count} generated files edited; their generator still writes the old names");
        }

        // MSBuild's Using items
        var fullNames = new Dictionary<string, string>(StringComparer.Ordinal);
        foreach ((string key, Category category) in plan.Categories)
        {
            if (category == Category.Type && plan.NameOf(key) is { } newName && loaded.Find(key) is INamedTypeSymbol type)
            {
                string @namespace = plan.Namespaces.GetValueOrDefault(key) ?? type.ContainingNamespace.ToDisplayString();
                fullNames[type.ContainingNamespace.ToDisplayString() + "." + type.Name] = @namespace + "." + newName;
            }
        }

        var aliases = map.Aliases.Where(a => plan.NameOf("A:" + a.Key) is not null).ToDictionary(a => a.Key, a => a.Value, StringComparer.Ordinal);
        int msbuild = 0;
        foreach (string root in inputs.Select(i => Path.GetDirectoryName(Path.GetFullPath(i))!).Distinct())
        {
            foreach (string path in Directory.EnumerateFiles(root, "*.*", SearchOption.AllDirectories)
                         .Where(p => (p.EndsWith(".props", StringComparison.OrdinalIgnoreCase) || p.EndsWith(".targets", StringComparison.OrdinalIgnoreCase)
                                      || p.EndsWith(".csproj", StringComparison.OrdinalIgnoreCase)) && !Loaded.IsGenerated(p)
                                     && !p.Contains(Path.DirectorySeparatorChar + "bin" + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase)))
            {
                msbuild += editor.EditMsBuild(path, fullNames, aliases, dryRun);
            }
        }

        if (!dryRun)
        {
            foreach ((string from, string to) in renamedFiles)
            {
                File.Move(from, to);
            }
        }

        log.WriteLine($"{(dryRun ? "Would change" : "Changed")} {files} files ({changes} edits, {msbuild} MSBuild Using items, {renamedFiles.Count} files renamed) in {clock.Elapsed.TotalSeconds:F1} s");
        WriteReport(reportPath, plan, scans, map, mapPath, scope, files, changes, msbuild, renamedFiles, clock.Elapsed, inputs[0], log, verification);

        if (appliedPath is not null)
        {
            foreach ((string key, string reason) in plan.Cancelled)
            {
                if (!key.StartsWith("L:", StringComparison.Ordinal) && !key.StartsWith("A:", StringComparison.Ordinal))
                {
                    map.Keep.Add(key);
                    map.Notes["keep " + key] = reason;
                }
            }

            map.Save(appliedPath,
            [
                $"kerf-rename map as applied to {string.Join(", ", scope.Assemblies)}"
                    + (scope.Packages.Count > 0 ? " (packages " + string.Join(", ", scope.Packages) + ")" : "") + $", from {Path.GetFileName(mapPath)}",
                "The keep entries are the renames the tool dropped, with the reason: apply this map, not the reviewed one, to other repositories.",
            ]);
        }

        return 0;
    }

    private static string? NewFileName(DocumentScan scan, Plan plan)
    {
        string stem = Path.GetFileNameWithoutExtension(scan.Path);
        foreach (Occurrence occurrence in scan.Occurrences)
        {
            if (occurrence.Kind == OccurrenceKind.Name && plan.Categories.GetValueOrDefault(occurrence.Key) == Category.Type
                && scan.Text.ToString(occurrence.Span) == stem && plan.NameOf(occurrence.Key) is { } newName
                && occurrence.Key.Split('`')[0].EndsWith("." + stem, StringComparison.Ordinal))
            {
                string target = Path.Combine(Path.GetDirectoryName(scan.Path)!, newName + ".cs");
                return File.Exists(target) ? null : target;
            }
        }

        return null;
    }

    private static void WriteReport(string? path, Plan plan, DocumentScan[] scans, NameMap map, string mapPath, Scope scope, int files, int changes,
        int msbuild, List<(string From, string To)> renamedFiles, TimeSpan elapsed, string inputRoot, TextWriter log, string? verification)
    {
        var report = new StringBuilder();
        report.AppendLine($"kerf-rename apply: {string.Join(", ", scope.Assemblies)}"
                          + (scope.Packages.Count > 0 ? " (packages " + string.Join(", ", scope.Packages) + ")" : "") + $" with {mapPath}");
        report.AppendLine($"{files} files changed, {changes} edits, {msbuild} MSBuild Using items, {renamedFiles.Count} files renamed, {elapsed.TotalSeconds:F1} s");
        report.AppendLine();
        report.AppendLine("Renamed, by kind (symbols, then edits):");
        var edits = scans.SelectMany(s => s.Occurrences).Where(o => plan.Names.ContainsKey(o.Key))
            .GroupBy(o => plan.Categories.GetValueOrDefault(o.Key)).ToDictionary(g => g.Key, g => g.Count());
        foreach (var group in plan.Names.Keys.GroupBy(k => plan.Categories.GetValueOrDefault(k)).OrderBy(g => g.Key))
        {
            report.AppendLine($"  {group.Key,-10} {group.Count(),7} {edits.GetValueOrDefault(group.Key),9}");
        }

        report.AppendLine($"  Converted to properties: {plan.Conversions.Keys.Count(plan.Converts)}");
        report.AppendLine();
        report.AppendLine($"Not renamed ({plan.Cancelled.Count}): collisions and blockers, not guessed");
        foreach (var group in plan.Cancelled.GroupBy(c => Kind(c.Key)).OrderBy(g => g.Key, StringComparer.Ordinal))
        {
            report.AppendLine($"  {group.Key}: {group.Count()}");
        }

        foreach ((string key, string reason) in plan.Cancelled.OrderBy(c => c.Key, StringComparer.Ordinal))
        {
            report.AppendLine($"  {key}: {reason}");
        }

        report.AppendLine();
        report.AppendLine($"Notices ({plan.Notices.Count}): seen, not changed");
        foreach (string notice in plan.Notices.Order(StringComparer.Ordinal))
        {
            report.AppendLine("  " + notice);
        }

        if (renamedFiles.Count > 0)
        {
            report.AppendLine();
            report.AppendLine("Files renamed:");
            foreach ((string from, string to) in renamedFiles)
            {
                report.AppendLine($"  {from} -> {Path.GetFileName(to)}");
            }
        }

        if (verification is not null)
        {
            report.AppendLine();
            report.Append(verification);
        }

        // Paths relative to the solution's folder
        string root = Path.GetDirectoryName(Path.GetFullPath(inputRoot))! + Path.DirectorySeparatorChar;
        report.Replace(root, "");
        if (path is not null)
        {
            File.WriteAllText(path, report.ToString());
            log.WriteLine("Report: " + path);
        }
        else
        {
            log.Write(report.ToString());
        }
    }

    private static string Kind(string key) => key.StartsWith("L:", StringComparison.Ordinal) ? "locals and lambda parameters"
        : key.Contains('#') ? "parameters"
        : key[..1] switch { "T" => "types", "F" => "fields", "M" => "methods", "P" => "properties", _ => "other" };

    /// <summary>A file's encoding as found: UTF-8 with a byte order mark only if it had one.</summary>
    public static Encoding EncodingOf(string path)
    {
        Span<byte> head = stackalloc byte[3];
        using FileStream stream = File.OpenRead(path);
        int read = stream.Read(head);
        return read == 3 && head[0] == 0xEF && head[1] == 0xBB && head[2] == 0xBF ? new UTF8Encoding(true) : new UTF8Encoding(false);
    }
}
