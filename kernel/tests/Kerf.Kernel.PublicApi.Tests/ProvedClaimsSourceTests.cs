// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text.RegularExpressions;
using Kerf.Tests.Shared;
using Xunit.Abstractions;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The review rule of decision 99303 (the certificates design's C8.5): a figure the code calls <c>FigureBasis.Proved</c>
/// names the routine that proves it, in a comment <c>Proof: Routine</c> (or <c>Type.Routine</c>) on the claim's line or in
/// the 15 lines above it, and the routine is there in the source. A claim is <c>FigureBasis.Proved</c> given as a value
/// (constructing a figure, returned, assigned); a comparison (<c>is</c>, <c>==</c>, <c>!=</c>, <c>or</c>) or a switch arm's
/// pattern reads a basis and claims nothing. How the proof covers rounding is the pull request's to say (its template).
/// </summary>
public partial class ProvedClaimsSourceTests(ITestOutputHelper output)
{
    private static readonly string Root = ApiSurface.RepositoryRoot();

    // How far above a claim its comment may be: a statement's initializer runs over a few lines
    private const int Window = 15;

    [GeneratedRegex(@"FigureBasis\.Proved\b")]
    private static partial Regex Token();

    // Under "using static …FigureBasis;", Proved alone: not a member of something else (AssuranceClass.Proved, x.Proved)
    [GeneratedRegex(@"(?<![\w.])Proved\b")]
    private static partial Regex BareToken();

    [GeneratedRegex(@"^\s*using\s+static\s+(global::)?(Kerf\.)?FigureBasis\s*;")]
    private static partial Regex UsingStatic();

    // Reading a basis, not claiming one: compared, or a pattern
    [GeneratedRegex(@"(\bis|\bor|\band|\bnot|\bcase|==|!=)\s*(\(\s*)?$")]
    private static partial Regex ReadBefore();

    // A pattern goes on with "=>", "when", "or" or "and" (a switch arm, a property pattern); a ternary's ":" goes on with
    // its other branch, and "case X:" is read before (the review's F3)
    [GeneratedRegex(@"^\s*(=>|when\b|or\b|and\b)")]
    private static partial Regex PatternAfter();

    [GeneratedRegex(@"//.*\bProof:\s*([A-Z][A-Za-z0-9_]*(?:\.[A-Z][A-Za-z0-9_]*)*)")]
    private static partial Regex ProofComment();

    private static IEnumerable<(string Path, string[] Lines)> Sources() =>
        new[] { "kernel/src", "modeling/src", "sketching/src" }
            .Where(d => Directory.Exists(Path.Combine(Root, d)))
            .SelectMany(d => Directory.EnumerateFiles(Path.Combine(Root, d), "*.cs", SearchOption.AllDirectories))
            .Where(p => !p.Contains($"{Path.DirectorySeparatorChar}obj{Path.DirectorySeparatorChar}", StringComparison.Ordinal)
                && !p.Contains($"{Path.DirectorySeparatorChar}bin{Path.DirectorySeparatorChar}", StringComparison.Ordinal))
            .Select(p => (Path.GetRelativePath(Root, p).Replace(Path.DirectorySeparatorChar, '/'), File.ReadAllLines(p)));

    // A line's code, its comment taken off (a "//" in a string is rare enough in these files to ignore)
    private static string Code(string line)
    {
        int comment = line.IndexOf("//", StringComparison.Ordinal);
        return comment < 0 ? line : line[..comment];
    }

    /// <summary>
    /// The claims of <paramref name="lines"/> that don't name a routine <paramref name="isRoutine"/> knows: each as its line
    /// (1-based) and what is wrong.
    /// </summary>
    internal static List<(int Line, string Why)> Unnamed(string[] lines, Func<string, bool> isRoutine)
    {
        var found = new List<(int, string)>();
        bool bare = lines.Any(l => UsingStatic().IsMatch(l));
        for (int i = 0; i < lines.Length; i++)
        {
            string code = Code(lines[i]);
            foreach (Match m in Claims(code, bare))
            {
                if (ReadBefore().IsMatch(code[..m.Index]) || PatternAfter().IsMatch(code[(m.Index + m.Length)..]))
                {
                    continue;
                }

                string? named = null;
                for (int j = i; j >= Math.Max(0, i - Window) && named is null; j--)
                {
                    if (ProofComment().Match(lines[j]) is { Success: true } proof)
                    {
                        named = proof.Groups[1].Value;
                    }
                }

                if (named is null)
                {
                    found.Add((i + 1, "no comment \"Proof: Routine\" names its proof"));
                }
                else if (!named.Split('.').All(isRoutine))
                {
                    found.Add((i + 1, $"names {named}, which isn't in the source"));
                }
            }
        }

        return found;
    }

    // The tokens of a line that name the basis Proved: FigureBasis.Proved, and Proved alone under "using static FigureBasis"
    private static IEnumerable<Match> Claims(string code, bool bare) =>
        bare ? Token().Matches(code).Concat(BareToken().Matches(code)) : Token().Matches(code);

    [Fact]
    public void Every_Proved_figure_in_the_source_names_its_proof_routine()
    {
        List<(string Path, string[] Lines)> sources = [.. Sources()];
        // The names in the source's code (not its comments): a routine named must be one of them
        var names = new HashSet<string>(StringComparer.Ordinal);
        foreach ((_, string[] lines) in sources)
        {
            foreach (string line in lines)
            {
                foreach (Match word in WordPattern().Matches(Code(line)))
                {
                    names.Add(word.Value);
                }
            }
        }

        int claims = 0;
        var wrong = new List<string>();
        foreach ((string path, string[] lines) in sources)
        {
            bool bare = lines.Any(l => UsingStatic().IsMatch(l));
            claims += lines.Count(l => Claims(Code(l), bare).Any(m => !ReadBefore().IsMatch(Code(l)[..m.Index])
                                                                       && !PatternAfter().IsMatch(Code(l)[(m.Index + m.Length)..])));
            wrong.AddRange(Unnamed(lines, names.Contains).Select(u => $"{path}:{u.Line}: {u.Why}"));
        }

        output.WriteLine($"{claims} claims of FigureBasis.Proved");
        Assert.True(wrong.Count == 0, "FigureBasis.Proved claimed without its proof routine named (decision 99303):\n" + string.Join("\n", wrong));
        // Not vacuous: the edge proof's and the loft's curvature bound's claims are there
        Assert.True(claims >= 2, $"only {claims} claims found");
    }

    [GeneratedRegex(@"\b[A-Z][A-Za-z0-9_]*\b")]
    private static partial Regex WordPattern();

    [Fact]
    public void The_rule_refuses_an_unnamed_or_unknown_proof_and_reads_comparisons_as_no_claim()
    {
        static bool Known(string name) => name is "CurveOnSurfaceProof" or "Of";
        // refused: no comment; a routine not in the source; a comment too far above
        Assert.Single(Unnamed(["var f = new Figure(b, FigureBasis.Proved);"], Known));
        Assert.Contains("isn't in the source", Unnamed(["// Proof: NoSuchRoutine", "var f = new Figure(b, FigureBasis.Proved);"], Known).Single().Why,
                        StringComparison.Ordinal);
        Assert.Single(Unnamed(["// Proof: CurveOnSurfaceProof.Of", .. Enumerable.Repeat("x();", Window + 1), "return FigureBasis.Proved;"], Known));
        // accepted: named above or on the line, with its type
        Assert.Empty(Unnamed(["// Proof: CurveOnSurfaceProof.Of (Taylor models)", "var f = new Figure(b, FigureBasis.Proved);"], Known));
        Assert.Empty(Unnamed(["var f = new Figure(b, FigureBasis.Proved); // Proof: CurveOnSurfaceProof"], Known));
        // a ternary's branches are claims, either side (the review's F3); "case X:" isn't
        Assert.Single(Unnamed(["var b = ok ? FigureBasis.Proved : FigureBasis.Measured;"], Known));
        Assert.Single(Unnamed(["var b = ok ? FigureBasis.Measured : FigureBasis.Proved;"], Known));
        Assert.Empty(Unnamed(["switch (b) { case FigureBasis.Proved: break; }"], Known));
        // under "using static FigureBasis", Proved alone is a claim; another type's Proved isn't
        Assert.Single(Unnamed(["using static Kerf.FigureBasis;", "var f = new Figure(b, Proved);"], Known));
        Assert.Empty(Unnamed(["using static Kerf.FigureBasis;", "// Proof: CurveOnSurfaceProof", "var f = new Figure(b, Proved);"], Known));
        Assert.Empty(Unnamed(["var c = AssuranceClass.Proved;", "var f = new Figure(b, Proved);"], Known));
        // no claim: compared, a pattern, a doc comment
        Assert.Empty(Unnamed(["if (f.Basis is FigureBasis.Proved or FigureBasis.Exact) { }", "bool p = f.Basis == FigureBasis.Proved;",
                              "x = b switch { FigureBasis.Proved => 1, _ => 0 };", "/// <see cref=\"FigureBasis.Proved\"/>",
                              "n = e.Count(x => x.Basis != FigureBasis.Proved);", "if (f.Basis is FigureBasis.Exact or FigureBasis.Proved) { }"], Known));
    }
}
