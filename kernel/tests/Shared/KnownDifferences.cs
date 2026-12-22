// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Security.Cryptography;
using System.Text;
using Xunit.Abstractions;

/// <summary>
/// Differences from native OCCT's recordings that Kerf makes on purpose, written down exactly (decision 2994). The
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
    /// listed, on any listed not met, and on any met another number of times than listed. A difference is listed once by
    /// its hash, or <c>N</c> times by its hash and <c>*N</c> (<c>"0123456789ABCDEF*2"</c>), so a row that comes twice, or
    /// stops coming twice, shows.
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
        // each listed hash with the number of times it is to be met
        var aListed = new Dictionary<string, (int Times, string Key)>(StringComparer.Ordinal);
        foreach (string aKey in theKnown.Keys)
        {
            int aStar = aKey.IndexOf('*', StringComparison.Ordinal);
            aListed.Add(aStar < 0 ? aKey : aKey[..aStar],
                        (aStar < 0 ? 1 : int.Parse(aKey[(aStar + 1)..], System.Globalization.CultureInfo.InvariantCulture), aKey));
        }
        var aMet = new Dictionary<string, int>(StringComparer.Ordinal);
        var aNew = new List<string>();
        foreach (string aDifference in theDifferences)
        {
            string aHash = Hash(aDifference);
            if (aListed.ContainsKey(aHash))
            {
                aMet[aHash] = aMet.GetValueOrDefault(aHash) + 1;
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

        string[] aGone = [.. aListed.Where(l => !aMet.ContainsKey(l.Key) && theScope(theKnown[l.Value.Key])).Select(l => $"[{l.Key}] {theKnown[l.Value.Key]}")];
        string[] aCounted = [.. aMet.Where(m => m.Value != aListed[m.Key].Times)
                                    .Select(m => $"[{m.Key}] met {m.Value} times, listed {aListed[m.Key].Times}: {theKnown[aListed[m.Key].Key]}")];
        theOutput?.WriteLine($"known differences met: {aMet.Count} of {theKnown.Count}");
        foreach (string aLine in aNew)
        {
            theOutput?.WriteLine("NEW " + aLine);
        }

        foreach (string aLine in aGone)
        {
            theOutput?.WriteLine("GONE " + aLine);
        }

        foreach (string aLine in aCounted)
        {
            theOutput?.WriteLine("COUNT " + aLine);
        }

        Assert.True(aNew.Count == 0 && aGone.Length == 0 && aCounted.Length == 0,
                    $"{aNew.Count} differences not known, {aGone.Length} known not met, {aCounted.Length} met another number of times than listed: "
                    + string.Join("; ", aNew.Concat(aGone).Concat(aCounted).Take(6)));
    }
}
