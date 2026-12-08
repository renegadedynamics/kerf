// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;

namespace Kerf.Sketching.Tests.Immutability;

/// <summary>
/// This layer's rows of the public name map, docs/name-map/public.tsv, are its public names (rename spec E.4, unit R1).
/// Update with <c>KERF_API_UPDATE=1</c>, running this test.
/// </summary>
public class NameMapTests
{
    [Fact]
    public void The_name_map_lists_every_public_name()
    {
        List<string> problems = NameMapRules.Compare(PublicApiBaselineTests.Assemblies(), "sketching",
            Environment.GetEnvironmentVariable("KERF_API_UPDATE") == "1");
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems.Take(200)));
    }
}
