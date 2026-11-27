// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text.RegularExpressions;
using Kerf.Tests.Shared;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Every public boundary of the kernel, where an operation turns the engine's failures into its result, opens a scope for
/// approximations kept past their tolerance (<c>InexactFits.Watched</c>, decision 11306), so a report deep in the engine
/// always reaches one, and becomes the result's warning; a report outside every scope is a programming error and throws.
/// A boundary is found as the kernel writes them: a <c>catch</c> filtered on the engine's failures whose handler returns a
/// failed <c>Result</c>. Each is in a method that opens the scope, or in one called from inside it.
/// </summary>
public partial class InexactFitBoundaryTests
{
    [GeneratedRegex(@"catch \(Exception \w+\) when \(.*(Refusal\.IsFailure|IsCaughtFailure|IsKernelFailure)")]
    private static partial Regex FailureCatch();

    [GeneratedRegex(@"return\s+Result(<[^;]*?>)?\.Failure\(")]
    private static partial Regex FailedResult();

    [GeneratedRegex(@"^\s*(public|internal|private|protected)\b[^=;]*?\b(\w+)\s*(<[^>]*>)?\(")]
    private static partial Regex Declaration();

    [Fact]
    public void Every_boundary_that_turns_failures_into_a_result_is_watched_for_inexact_fits()
    {
        string root = Path.Combine(ApiSurface.RepositoryRoot(), "kernel", "src");
        char separator = Path.DirectorySeparatorChar;
        var unwatched = new List<string>();
        int boundaries = 0;
        foreach (string file in Directory.EnumerateFiles(root, "*.cs", SearchOption.AllDirectories)
                     .Where(f => !f.Contains($"{separator}bin{separator}", StringComparison.Ordinal)
                                 && !f.Contains($"{separator}obj{separator}", StringComparison.Ordinal))
                     .Order(StringComparer.Ordinal))
        {
            // Lines split on either ending, as a checkout on Windows has \r\n
            string text = File.ReadAllText(file);
            string[] lines = text.Split('\n').Select(l => l.TrimEnd('\r')).ToArray();
            for (int i = 0; i < lines.Length; i++)
            {
                if (!FailureCatch().IsMatch(lines[i]) || !FailedResult().IsMatch(string.Join('\n', lines.Skip(i + 1).Take(6))))
                {
                    continue;
                }

                boundaries++;
                int start = i;
                while (start >= 0 && !Declaration().IsMatch(lines[start]))
                {
                    start--;
                }
                string name = start >= 0 ? Declaration().Match(lines[start]).Groups[2].Value : "";
                bool watched = (start >= 0 && string.Join('\n', lines[start..i]).Contains("InexactFits.Watch", StringComparison.Ordinal))
                               || text.Contains($"InexactFits.Watched(() => {name}(", StringComparison.Ordinal)
                               || text.Contains($"InexactFits.Watched({name})", StringComparison.Ordinal);
                if (!watched)
                {
                    unwatched.Add($"{Path.GetRelativePath(root, file)}:{i + 1} ({name})");
                }
            }
        }

        Assert.True(boundaries >= 10, $"only {boundaries} boundaries found: the pattern no longer matches how they're written");
        Assert.True(unwatched.Count == 0, "Not watched for inexact fits: " + string.Join(", ", unwatched));
    }
}
