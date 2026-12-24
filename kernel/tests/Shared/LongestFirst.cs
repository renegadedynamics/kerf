// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Xunit;
using Xunit.Abstractions;

namespace Kerf.Tests.Shared;

/// <summary>
/// Starts the longest test classes first in a full run (decision 71002), so that a long one isn't started last and left
/// running alone. Only the order: every class still runs. The times are those of <c>kernel/tools/merge/test-times.tsv</c>,
/// which <c>full-run.sh</c> names in <c>KERF_TEST_TIMES</c>; without it, as in any other run, xUnit's own order stands.
/// </summary>
public sealed class LongestFirst : ITestCollectionOrderer
{
    private const string OfClass = "Test collection for ";

    public IEnumerable<ITestCollection> OrderTestCollections(IEnumerable<ITestCollection> testCollections)
    {
        if (Environment.GetEnvironmentVariable("KERF_TEST_TIMES") is not { Length: > 0 } path)
        {
            return testCollections;
        }

        var seconds = new Dictionary<string, double>(StringComparer.Ordinal);
        foreach (string[] fields in File.ReadLines(path).Where(l => !l.StartsWith('#')).Select(l => l.Split('\t')).Where(f => f.Length == 3))
        {
            seconds[OfClass + fields[1]] = double.Parse(fields[2], System.Globalization.CultureInfo.InvariantCulture);
        }

        return testCollections.OrderByDescending(c => seconds.GetValueOrDefault(c.DisplayName));
    }
}
