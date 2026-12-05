// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Security.Cryptography;
using System.Text;
using Xunit.Abstractions;

/// <summary>
/// Differences from native OCCT's recordings that Kerf makes on purpose, written down exactly (decision 5006). The
/// recordings were made on Windows x64 with native OCCT, which can't be run again; where a later decision of Kerf's moved
/// a result away from native's, the test lists each difference it now meets by a hash of its whole text (the row's own
/// words, in a comment beside it), with the cause. Every difference met must be one listed, and every one listed must be
/// met: a new difference, a changed one or one gone fails, naming it and its hash to write down.
/// </summary>
internal static class KnownDifferences
{
    /// <summary>The hash a difference is listed by: the first 16 hex digits of SHA-256 of its text, line ends as LF.</summary>
    // KERF_KNOWN_WRITE=1: every difference met is written out whole (MET), to write the words beside each hash
    private static readonly bool s_write = Environment.GetEnvironmentVariable("KERF_KNOWN_WRITE") == "1";

    public static string Hash(string theDifference)
        => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(theDifference.Replace("\r\n", "\n", StringComparison.Ordinal))))[..16];

    /// <summary>
    /// Checks <paramref name="theDifferences"/> against <paramref name="theKnown"/> (hash to cause): fails on any not
    /// listed, and on any listed not met.
    /// </summary>
    public static void Check(ITestOutputHelper? theOutput, IEnumerable<string> theDifferences, IReadOnlyDictionary<string, string> theKnown)
        => Check(theOutput, theDifferences, theKnown, static _ => true);

    /// <summary>
    /// As <see cref="Check(ITestOutputHelper?, IEnumerable{string}, IReadOnlyDictionary{string, string})"/>, for one of
    /// several runs that share a list: only the known differences whose words <paramref name="theScope"/> takes must be met.
    /// </summary>
    public static void Check(ITestOutputHelper? theOutput, IEnumerable<string> theDifferences, IReadOnlyDictionary<string, string> theKnown,
                             Func<string, bool> theScope)
    {
        var aMet = new HashSet<string>(StringComparer.Ordinal);
        var aNew = new List<string>();
        foreach (string aDifference in theDifferences)
        {
            string aHash = Hash(aDifference);
            if (theKnown.ContainsKey(aHash))
            {
                aMet.Add(aHash);
                if (s_write)
                {
                    theOutput?.WriteLine($"MET [{aHash}] {aDifference.Replace("\r\n", "\n", StringComparison.Ordinal).Replace("\n", "\\n", StringComparison.Ordinal)}");
                }
            }
            else
            {
                aNew.Add($"[{aHash}] {aDifference}");
            }
        }

        string[] aGone = [.. theKnown.Keys.Where(k => !aMet.Contains(k) && theScope(theKnown[k])).Select(k => $"[{k}] {theKnown[k]}")];
        theOutput?.WriteLine($"known differences met: {aMet.Count} of {theKnown.Count}");
        foreach (string aLine in aNew)
        {
            theOutput?.WriteLine("NEW " + aLine);
        }

        foreach (string aLine in aGone)
        {
            theOutput?.WriteLine("GONE " + aLine);
        }

        Assert.True(aNew.Count == 0 && aGone.Length == 0,
                    $"{aNew.Count} differences not known, {aGone.Length} known not met: " + string.Join("; ", aNew.Concat(aGone).Take(6)));
    }
}
