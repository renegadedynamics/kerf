// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Xunit;

namespace Kerf.Tests.Shared;

/// <summary>
/// A test that only times things (decision 71003): it asks nothing of a result that another test doesn't, and its figures
/// mean little on a machine running the suites, so it is skipped, and says so, but in the quiet run before a release,
/// <c>kernel/tools/timing-tests.sh</c>. That finds it by <c>[Trait("Category", "Timing")]</c>, which goes beside this. A
/// test that also guards a result, or that something ends at all, is a plain fact.
/// </summary>
internal sealed class TimingFactAttribute : FactAttribute
{
    public TimingFactAttribute() => Skip = TimingRun.Skip;
}

/// <summary>As <see cref="TimingFactAttribute"/>, for a theory.</summary>
internal sealed class TimingTheoryAttribute : TheoryAttribute
{
    public TimingTheoryAttribute() => Skip = TimingRun.Skip;
}

internal static class TimingRun
{
    public static string? Skip => Environment.GetEnvironmentVariable("KERF_TIMINGS") == "1"
        ? null : "It only times things: kernel/tools/timing-tests.sh runs it, before a release";
}
