// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;

namespace Kerf.Tests.Shared;

/// <summary>
/// The areas an assembly's source is divided into and their order, read from a text file, and the check that its types use
/// each other only as the order allows (decision 72001; kernel/docs/areas.md explains it and how to change the map).
/// </summary>
/// <remarks>
/// The map: <c>area Name</c> starts an area, lowest first; an area may use itself and the areas above it in the file. The
/// lines under it claim source: <c>folders</c> (of the project's top level), <c>files</c> (names, wherever they are; a
/// <c>*</c> stands for anything) and <c>types</c>. A type's own line counts before its file's, and a file's before its
/// folder's. <c>may use only</c> narrows what an area may use. <c>#</c> starts a comment.
/// </remarks>
internal sealed class AreaMap
{
    private const string Page = "kernel/docs/areas.md";

    private sealed record Area(string Name, int Rank)
    {
        public HashSet<string>? Only { get; set; }

        public bool MayUse(Area used) => used == this || (used.Rank < Rank && Only?.Contains(used.Name) != false);
    }

    private sealed class Claim(Area area, string kind, string written, int line)
    {
        public Area Area => area;

        public string Kind => kind;

        public string Written => written;

        public int Line => line;

        public bool Used { get; set; }
    }

    private readonly string _path;
    private readonly List<Area> _areas = [];
    private readonly List<Claim> _claims = [];
    private readonly List<string> _problems = [];
    private string _advice = "";
    private readonly Dictionary<string, Area> _of = new(StringComparer.Ordinal);
    private readonly HashSet<string> _generated = new(StringComparer.Ordinal); // types only a source generator wrote

    private AreaMap(string path, string text)
    {
        _path = path;
        foreach ((string line, int number) in Lines(text))
        {
            ReadLine(line, number);
        }

        foreach (Area area in _areas)
        {
            foreach (string name in (area.Only ?? []).Where(n => !_areas.Any(a => a.Name == n && a.Rank < area.Rank)))
            {
                throw new FormatException($"{path}: '{area.Name}' may use only '{name}', which isn't an area above it");
            }
        }

        foreach (IGrouping<(string, string), Claim> twice in _claims.GroupBy(c => (c.Kind, c.Written)).Where(g => g.Count() > 1))
        {
            throw new FormatException($"{path}: '{twice.Key.Item2}' is listed twice, on lines {string.Join(" and ", twice.Select(c => c.Line))}. Keep one");
        }
    }

    /// <summary>What a check found: what is wrong, one message each, and the figures of the assembly.</summary>
    /// <param name="Problems">Empty when the assembly keeps to the map.</param>
    /// <param name="Types">How many types each area has, in the areas' order.</param>
    /// <param name="Wrong">Every link against the order, listed or not, with the areas it joins.</param>
    /// <param name="Advice">What to do about a new wrong link; empty when there is none.</param>
    public sealed record Result(
        IReadOnlyList<string> Problems, IReadOnlyList<(string Area, int Types)> Types, IReadOnlyList<(string From, string To, string FromArea, string ToArea)> Wrong,
        string Advice)
    {
        /// <summary>The problems as one message for whoever runs the test.</summary>
        public string Report => $"{Problems.Count} thing(s) to put right. What the areas are and how to change the map: {Page}\n\n{string.Join("\n\n", Problems)}\n\n{Advice}\n";
    }

    /// <summary>Checks an assembly built in this repository against its map and its list of wrong links.</summary>
    /// <param name="assembly">The path of the .dll, its .pdb beside it.</param>
    /// <param name="mapPath">The map, from the repository's root.</param>
    /// <param name="listPath">The list of today's wrong links, from the repository's root.</param>
    public static Result Check(string assembly, string mapPath, string listPath)
    {
        string root = ApiSurface.RepositoryRoot();
        AssemblyLinks links = AssemblyLinks.Read(assembly);
        return Check(Path.GetFileNameWithoutExtension(assembly), links.Files, links.Links,
            mapPath, File.ReadAllText(Path.Combine(root, mapPath)), listPath, File.ReadAllText(Path.Combine(root, listPath)));
    }

    /// <summary>The check itself, on what was read.</summary>
    public static Result Check(string project, IReadOnlyDictionary<string, SortedSet<string>> files, IReadOnlyCollection<AssemblyLinks.Link> links,
        string mapPath, string map, string listPath, string list)
    {
        var areas = new AreaMap(mapPath, map);
        var names = new TypeNames(files.Keys);
        areas.Assign(project, files, names);
        List<(string From, string To, string FromArea, string ToArea)> wrong = areas.CheckLinks(files, links, names, listPath, list);
        return new Result(areas._problems, [.. areas._areas.Select(a => (a.Name, areas._of.Values.Count(v => v == a)))], wrong, areas._advice);
    }

    // The lines that say something, their comments taken off
    private static IEnumerable<(string Text, int Number)> Lines(string text) =>
        text.Split('\n').Select((l, i) => (l.Split('#')[0].Trim(), i + 1)).Where(l => l.Item1.Length > 0);

    private void ReadLine(string line, int number)
    {
        if (line.StartsWith("area ", StringComparison.Ordinal))
        {
            string name = line[5..].Trim();
            if (_areas.Any(a => a.Name == name))
            {
                throw new FormatException($"{_path}, line {number}: the area '{name}' is already above");
            }

            _areas.Add(new Area(name, _areas.Count));
            return;
        }

        string[] parts = line.Split(':', 2);
        if (_areas.Count == 0 || parts.Length < 2)
        {
            throw new FormatException($"{_path}, line {number}: expected 'area Name', or under one 'folders:', 'files:', 'types:' or 'may use only:', not '{line}'");
        }

        Area area = _areas[^1];
        switch (parts[0])
        {
            case "folders" or "files" or "types":
                _claims.AddRange(parts[1].Split(' ', StringSplitOptions.RemoveEmptyEntries).Select(w => new Claim(area, parts[0], w, number)));
                break;
            case "may use only":
                area.Only = [.. parts[1].Split(',', StringSplitOptions.TrimEntries | StringSplitOptions.RemoveEmptyEntries)];
                break;
            default:
                throw new FormatException($"{_path}, line {number}: '{parts[0]}' isn't one of folders, files, types and may use only");
        }
    }

    // ---- Which area each type is in ----

    private void Assign(string project, IReadOnlyDictionary<string, SortedSet<string>> files, TypeNames names)
    {
        var claimed = new Dictionary<string, Claim>(StringComparer.Ordinal);
        foreach (Claim claim in _claims.Where(c => c.Kind == "types"))
        {
            string? type = names.Find(claim.Written, out string? why);
            if (type is null)
            {
                _problems.Add($"{_path}, line {claim.Line}: the type '{claim.Written}' {why}.");
            }
            else if (!claimed.TryAdd(type, claim))
            {
                _problems.Add($"{_path}, line {claim.Line}: the type '{claim.Written}' is already claimed on line {claimed[type].Line}. Keep one.");
            }
        }

        var unclaimed = new SortedDictionary<string, List<string>>(StringComparer.Ordinal);
        foreach ((string type, SortedSet<string> all) in files)
        {
            // What a source generator adds to a type goes where the type's own files are
            string[] paths = [.. all.Where(p => !IsGenerated(project, p))];
            if (paths.Length == 0 && !claimed.ContainsKey(type))
            {
                _generated.Add(type);
                continue;
            }

            var found = new Dictionary<string, Claim>(StringComparer.Ordinal);
            foreach (string path in paths)
            {
                if (Claimant(project, path) is { } claim)
                {
                    found.Add(path, claim);
                }
                else if (!claimed.ContainsKey(type))
                {
                    unclaimed.TryAdd(path, []);
                    unclaimed[path].Add(names.Short(type));
                }
            }

            if (claimed.TryGetValue(type, out Claim? own))
            {
                _of[type] = own.Area;
            }
            else if (found.Values.Select(c => c.Area).Distinct().Count() > 1)
            {
                _problems.Add($"The type {names.Short(type)} is written in files of different areas:\n"
                    + string.Concat(found.Select(f => $"    {FromRoot(f.Key)}: {f.Value.Area.Name}\n"))
                    + $"  Choose the area it belongs to, and add its name to that area's 'types:' line in {_path}.");
            }
            else if (found.Count > 0)
            {
                _of[type] = found.Values.First().Area;
            }
        }

        foreach ((string path, List<string> types) in unclaimed)
        {
            _problems.Add($"No area claims {FromRoot(path)} (it holds {string.Join(", ", types)}).\n"
                + $"  Choose the area it belongs to ({Page} says what each is for), and add its folder to that area's 'folders:' line\n"
                + $"  or its name to the 'files:' line, whichever the map uses there, in {_path}.");
        }

        foreach (Claim claim in _claims.Where(c => c.Kind != "types" && !c.Used))
        {
            _problems.Add($"{_path}, line {claim.Line}: no type is in the {claim.Kind[..^1]} '{claim.Written}' any more. Delete the name from the line, or put the new one if it was renamed.");
        }
    }

    // A source generator's files are under obj, or have no full path at all
    private static bool IsGenerated(string project, string path) =>
        path.Contains($"/{project}/obj/", StringComparison.Ordinal) || !(path.StartsWith('/') || path.Contains(":/", StringComparison.Ordinal));

    // The line that claims a file: by its name if one does, otherwise by its folder. Every line that matches is marked used
    private Claim? Claimant(string project, string path)
    {
        string name = Path.GetFileNameWithoutExtension(path);
        int at = path.LastIndexOf($"/{project}/", StringComparison.Ordinal);
        string[] below = at < 0 ? [] : path[(at + project.Length + 2)..].Split('/');
        string folder = below.Length > 1 ? below[0] : "";

        Claim[] byName = [.. _claims.Where(c => c.Kind == "files" && Matches(c.Written, name))];
        Claim? byFolder = _claims.FirstOrDefault(c => c.Kind == "folders" && c.Written == folder);
        foreach (Claim claim in byName)
        {
            claim.Used = true;
        }

        if (byFolder is not null)
        {
            byFolder.Used = true;
        }

        if (byName.Select(c => c.Area).Distinct().Count() > 1)
        {
            string problem = $"{_path}: the file name '{name}' matches '{byName[0].Written}' on line {byName[0].Line} and '{byName[1].Written}' on line {byName[1].Line}, in different areas. Make one of them narrower.";
            if (!_problems.Contains(problem))
            {
                _problems.Add(problem);
            }
        }

        return byName.FirstOrDefault() ?? byFolder;
    }

    private static bool Matches(string pattern, string name) =>
        pattern.EndsWith('*') ? name.StartsWith(pattern[..^1], StringComparison.Ordinal) : pattern == name;

    // ---- Which links are wrong ----

    private List<(string From, string To, string FromArea, string ToArea)> CheckLinks(IReadOnlyDictionary<string, SortedSet<string>> files,
        IReadOnlyCollection<AssemblyLinks.Link> links, TypeNames names, string listPath, string list)
    {
        var wrong = links.Where(l => _of.ContainsKey(l.From) && _of.ContainsKey(l.To) && !_of[l.From].MayUse(_of[l.To]))
            .GroupBy(l => (l.From, l.To)).ToDictionary(g => g.Key, g => g.Select(l => l.Where).Distinct().Order(StringComparer.Ordinal).ToArray());

        var listed = new HashSet<(string, string)>();
        foreach ((string line, int number) in Lines(list))
        {
            string[] ends = line.Split("->", StringSplitOptions.TrimEntries);
            if (ends.Length != 2)
            {
                throw new FormatException($"{listPath}, line {number}: expected 'User -> Used', not '{line}'");
            }

            string? from = names.Find(ends[0], out string? why), to = names.Find(ends[1], out string? whyTo);
            if (from is null || to is null)
            {
                _problems.Add($"{listPath}, line {number}: '{line}' names a type that isn't as written: '{(from is null ? ends[0] : ends[1])}' {why ?? whyTo}.");
            }
            else if (!listed.Add((from, to)))
            {
                _problems.Add($"{listPath}, line {number}: '{line}' is listed twice. Delete this line.");
            }
            else if (!wrong.ContainsKey((from, to)))
            {
                _problems.Add($"{listPath}, line {number}: '{line}' is no longer a wrong link. Good: delete this line, so that it can't come back unseen.");
            }
        }

        foreach (var made in links.Where(l => _generated.Contains(l.From) && _of.ContainsKey(l.To)).GroupBy(l => l.From).OrderBy(g => g.Key, StringComparer.Ordinal))
        {
            _problems.Add($"The type {names.Short(made.Key)} is written by a source generator, so no file of yours says which area it is in, and it uses {names.Short(made.First().To)} ({_of[made.First().To].Name}).\n"
                + $"  Add its name to the 'types:' line of the area whose code it was generated for, in {_path}.");
        }

        foreach (((string from, string to), string[] uses) in wrong.Where(w => !listed.Contains(w.Key)).OrderBy(w => w.Key.From, StringComparer.Ordinal).ThenBy(w => w.Key.To, StringComparer.Ordinal))
        {
            Area user = _of[from], used = _of[to];
            var message = new StringBuilder($"{names.Short(from)} ({user.Name}) uses {names.Short(to)} ({used.Name}), and {user.Name} may not use {used.Name}.\n");
            foreach (string use in uses.Take(5))
            {
                message.Append($"    {use}\n");
            }

            message.Append(uses.Length > 5 ? $"    and {uses.Length - 5} more\n" : "")
                .Append($"  {names.Short(from)} is in {Shown(files[from])}\n")
                .Append($"  {names.Short(to)} is in {Shown(files[to])}\n")
                .Append($"  {MayUse(user)}");
            _problems.Add(message.ToString());
        }

        if (wrong.Keys.Any(w => !listed.Contains(w)))
        {
            _advice = $"To put a wrong link right, change the code and not the list of today's wrong links ({listPath}), which only gets shorter:\n"
                + "  - move the method down, to where both types may use it; or\n"
                + "  - pass in what is needed: a value, a delegate, or an interface that the lower area defines; or\n"
                + "  - move the caller up.\n"
                + $"  If a type is counted in the wrong area, change the map ({_path}).\n"
                + "  If you only renamed a type that the list names, change its name in the list.";
        }

        return [.. wrong.Keys.Select(w => (names.Short(w.From), names.Short(w.To), _of[w.From].Name, _of[w.To].Name)).Order()];
    }

    // A type's files for a message: the shortest name of them, from the repository's root
    private static string Shown(SortedSet<string> paths) =>
        FromRoot(paths.MinBy(p => p.Length)!) + (paths.Count > 1 ? $" and {paths.Count - 1} more file(s)" : "");

    private static string FromRoot(string path)
    {
        int src = path.LastIndexOf("/src/", StringComparison.Ordinal);
        return src > 0 ? path[(path.LastIndexOf('/', src - 1) + 1)..] : path;
    }

    private string MayUse(Area area)
    {
        string[] allowed = [.. _areas.Where(a => a != area && area.MayUse(a)).Select(a => a.Name)];
        return allowed.Length == 0 ? $"{area.Name} may use no other area." : $"{area.Name} may use: {string.Join(", ", allowed)}.";
    }

    /// <summary>The types' names as the files write them: the bare name where only one type has it, otherwise the full one.</summary>
    private sealed class TypeNames(IEnumerable<string> types)
    {
        private readonly ILookup<string, string> _bare = types.ToLookup(Bare, StringComparer.Ordinal);

        private static string Bare(string type) => type[(type.LastIndexOf('.') + 1)..];

        public string Short(string type) => _bare[Bare(type)].Count() == 1 ? Bare(type) : type;

        public string? Find(string written, out string? why)
        {
            string[] named = [.. _bare[Bare(written)].Where(t => t == written || !written.Contains('.'))];
            why = named.Length switch
            {
                0 => "is no longer in the assembly. Delete it, or put its new name if it was renamed",
                1 => null,
                _ => $"could be any of {string.Join(", ", named)}. Write the full name",
            };
            return named.Length == 1 ? named[0] : null;
        }
    }
}
