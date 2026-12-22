// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;

namespace Kerf.Sketching.Tests.Immutability;

/// <summary>This layer's diagnostic codes follow the rename spec's A.3 (unit R1), as the kernel's do.</summary>
public class DiagnosticCodeNamingTests
{
    [Fact]
    public void Every_public_code_is_on_its_holder_and_named_by_it()
    {
        List<string> problems = DiagnosticCodeRules.PublicProblems([typeof(Kerf.Sketching.ConstrainedSketch).Assembly]);
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    [Fact]
    public void No_code_is_made_from_a_literal_outside_a_holder()
    {
        var strings = DiagnosticCodeRules.Codes([typeof(Kerf.Sketching.ConstrainedSketch).Assembly]).Select(c => c.Value).ToHashSet(StringComparer.Ordinal);
        List<string> problems = DiagnosticCodeRules.SourceProblems(ApiSurface.RepositoryRoot(), ["sketching/src"], strings);
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }
}
