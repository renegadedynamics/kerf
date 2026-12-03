// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text.RegularExpressions;
using Kerf.Tests.Shared;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A box is opened one way (decision 12701): <c>Box.Open</c> or <c>Box2d.Open</c>, with a reason, a fallback reported as
/// <c>measurement.box-fallback</c> as it is made. A box that is the whole space went unsaid twice, made by a bare
/// <c>SetWhole</c> where a bound couldn't be proved, so the bare setters are gone, and this test holds the source to it: no
/// file but the boxes' own sets a box's open sides; within them only <c>Open</c>, a join of two boxes (which carries
/// openness already reasoned) and a half-line (a direction, unbounded by its nature) do; and a box opened for any reason but
/// a fallback is opened in a file listed here with what it bounds, so a new fallback can't pass for exact.
/// </summary>
public partial class BoxOpeningSourceTests
{
    private static readonly string Root = ApiSurface.RepositoryRoot();

    // The files that may open a box as exact (what they bound reaches infinity) or as everything (a region, not a shape),
    // and what they bound
    private static readonly Dictionary<string, string> Unbounded = new(StringComparer.Ordinal)
    {
        ["kernel/src/Kerf.Kernel.ModelingData/BndLib/BndLib.cs"] = "infinite lines, conics' ranges and surfaces' ranges",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/InfiniteHelpers.cs"] = "infinite parameter ranges",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/PlaneBounds.cs"] = "a plane's infinite range",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/ParabolaBounds.cs"] = "a parabola's infinite range",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/Parabola2dBounds.cs"] = "a parabola's infinite range",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/HyperbolaBounds.cs"] = "a hyperbola's infinite range",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/Hyperbola2dBounds.cs"] = "a hyperbola's infinite range",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/OffsetCurveBounds.cs"] = "an offset of an infinite curve",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/SurfaceOfExtrusionBounds.cs"] = "an extrusion's infinite range",
        ["kernel/src/Kerf.Kernel.ModelingData/GeomBndLib/SurfaceOfRevolutionBounds.cs"] = "a revolution of an infinite curve",
        ["kernel/src/Kerf.Kernel.ModelingAlgorithms/Intf/PolygonTool.cs"] = "a conic over a whole domain",
    };

    private static readonly Dictionary<string, string> Everything = new(StringComparer.Ordinal)
    {
        ["kernel/src/Kerf.Kernel.ModelingAlgorithms/BOPAlgo/BuilderSolid.cs"] = "a hole's region",
        ["kernel/src/Kerf.Kernel.ModelingAlgorithms/BOPAlgo/BuilderTools.cs"] = "an inverted solid's region",
        ["kernel/src/Kerf.Kernel.ModelingAlgorithms/BOPDS/DS.cs"] = "an open or inverted solid's region",
        ["kernel/src/Kerf.Kernel.ModelingAlgorithms/IntSurf/LineOn2S.cs"] = "a line's box not kept",
    };

    // The boxes' own files, and the methods in them that may set open sides
    private static readonly string[] BoxFiles = ["kernel/src/Kerf.Kernel.Foundation/Bnd/Box.cs", "kernel/src/Kerf.Kernel.Foundation/Bnd/Box2d.cs"];

    private static readonly string[] Setters =
    [
        "internal void Open(BoxSides sides, BoxOpening because)", "internal void Add(in Box other)", "internal void Add(in Box2d other)",
        "internal void Add(in Direction3D d)", "internal void Add(in Direction2D d)",
    ];

    [GeneratedRegex(@"\b(SetWhole|Open[XYZ]m(in|ax))\(\)")]
    private static partial Regex BareSetter();

    [GeneratedRegex(@"\b(MadeWhole|Opened)\(")]
    private static partial Regex Primitive();

    [GeneratedRegex(@"BoxOpening\.(Unbounded|Everything)\b")]
    private static partial Regex NotFallback();

    // A member's first line: four spaces in, not a comment, brace or attribute
    [GeneratedRegex(@"^    (?![/{}\[ ])\S.*\(")]
    private static partial Regex Member();

    private static IEnumerable<(string Path, string[] Lines)> Sources() =>
        new[] { "kernel/src", "modeling/src" }
            .SelectMany(d => Directory.EnumerateFiles(Path.Combine(Root, d), "*.cs", SearchOption.AllDirectories))
            .Where(p => !p.Contains($"{Path.DirectorySeparatorChar}obj{Path.DirectorySeparatorChar}", StringComparison.Ordinal)
                && !p.Contains($"{Path.DirectorySeparatorChar}bin{Path.DirectorySeparatorChar}", StringComparison.Ordinal))
            .Select(p => (Path.GetRelativePath(Root, p).Replace(Path.DirectorySeparatorChar, '/'), File.ReadAllLines(p)));

    [Fact]
    public void A_box_is_opened_only_by_Open_with_a_reason()
    {
        var wrong = new List<string>();
        foreach (var (path, lines) in Sources())
        {
            bool boxFile = BoxFiles.Contains(path);
            for (int i = 0; i < lines.Length; i++)
            {
                string line = lines[i];
                if (line.TrimStart().StartsWith("//", StringComparison.Ordinal))
                {
                    continue;
                }
                if (BareSetter().IsMatch(line))
                {
                    wrong.Add($"{path}:{i + 1}: a bare setter, where Open with a reason is the one way: {line.Trim()}");
                }
                if (boxFile && Primitive().IsMatch(line) && !line.Contains("private void", StringComparison.Ordinal))
                {
                    // The member the call is in
                    string member = Enumerable.Range(0, i + 1).Select(k => lines[i - k]).FirstOrDefault(l => Member().IsMatch(l))?.Trim() ?? "";
                    if (!Setters.Any(s => member.Contains(s, StringComparison.Ordinal)))
                    {
                        wrong.Add($"{path}:{i + 1}: open sides set in {member}, which isn't Open, a join or a half-line");
                    }
                }
                else if (!boxFile && Primitive().IsMatch(line) && line.Contains("Box", StringComparison.Ordinal))
                {
                    wrong.Add($"{path}:{i + 1}: a box's primitive outside the box: {line.Trim()}");
                }
                if (NotFallback().Match(line) is { Success: true } m && !path.EndsWith("Bnd/BoxOpening.cs", StringComparison.Ordinal)
                    && !(m.Groups[1].Value == "Unbounded" ? Unbounded : Everything).ContainsKey(path))
                {
                    wrong.Add($"{path}:{i + 1}: a box opened as {m.Groups[1].Value} in a file not listed as bounding that: is it a fallback, which must say why? {line.Trim()}");
                }
            }
        }
        Assert.True(wrong.Count == 0, string.Join("\n", wrong));
    }

    /// <summary>The files listed still open a box so, so the lists don't keep a file that no longer needs them.</summary>
    [Fact]
    public void Every_file_listed_opens_a_box_so()
    {
        var sources = Sources().ToDictionary(s => s.Path, s => string.Join("\n", s.Lines), StringComparer.Ordinal);
        string[] stale =
        [
            .. Unbounded.Keys.Where(p => !sources.TryGetValue(p, out string? text) || !text.Contains("BoxOpening.Unbounded", StringComparison.Ordinal)),
            .. Everything.Keys.Where(p => !sources.TryGetValue(p, out string? text) || !text.Contains("BoxOpening.Everything", StringComparison.Ordinal)),
        ];
        Assert.True(stale.Length == 0, "Listed, but no longer opening a box so: " + string.Join("; ", stale));
    }
}
