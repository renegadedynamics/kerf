// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using Kerf.Kernel.Tests;
using Kerf.Topology;

namespace Kerf.Kernel.Reliability.Tests;

/// <summary>
/// The corpus audit gate (decision 99301) on the reliability tests' successful results: each result's edges given their
/// figures (<see cref="AssuranceGate"/>) once per test process, an understatement not in <c>assurance-understated.tsv</c>
/// failing the test that made it. The case is the test's name and what it made: <c>reliability/&lt;test&gt;/&lt;result&gt;</c>.
/// </summary>
internal static class Gate
{
    private static readonly ConcurrentDictionary<string, Lazy<string?>> s_audited = new(StringComparer.Ordinal);

    /// <summary>The result, its audit passed (made once a process for each case; <c>KERF_ASSURANCE_GATE=0</c> skips it).</summary>
    /// <param name="theResult">The result.</param>
    /// <param name="theCase">The case: the test's name and what it made.</param>
    /// <param name="theOperation">The operation that made it.</param>
    /// <param name="theTime">The time the operation took, where the audit's is to be bounded by it (the corpus's allowance,
    /// <see cref="AssuranceGate.AllowanceShare"/>); null for a full audit.</param>
    public static Shape Audited(Shape theResult, string theCase, string theOperation, TimeSpan? theTime = null)
    {
        if (!AssuranceGate.IsOn)
        {
            return theResult;
        }

        string? aFailure = s_audited.GetOrAdd(theCase, _ => new Lazy<string?>(() =>
        {
            AssuranceGate.Audit anAudit = null!;
            anAudit = new AssuranceGate.Audit("reliability/" + theCase, theTime is { } aTime ? () => aTime + anAudit.Time : null,
                                              AssuranceGate.RowsOf("reliability/" + theCase));
            anAudit.Observe(theOperation, "result", theResult);
            return AssuranceGate.Failure(anAudit);
        })).Value;
        Assert.True(aFailure is null, "The assurance gate: " + aFailure);
        return theResult;
    }
}
