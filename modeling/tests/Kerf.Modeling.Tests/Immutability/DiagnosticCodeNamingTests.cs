// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;

namespace Kerf.Modeling.Tests.Immutability;

/// <summary>This layer's diagnostic codes follow the rename spec's A.3 (unit R1), as the kernel's do.</summary>
public class DiagnosticCodeNamingTests
{
    [Fact]
    public void Every_public_code_is_on_its_holder_and_named_by_it()
    {
        List<string> problems = DiagnosticCodeRules.PublicProblems([typeof(Kerf.Modeling.Part).Assembly]);
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    // Each code has an entry in kernel/docs/api/diagnostics.md or sketching/docs/diagnostics.md, which the kerf-cad
    // skill bundles: 80 codes had none before 0.13.0
    [Fact]
    public void Every_public_code_is_documented()
    {
        List<string> problems = DiagnosticCodeRules.UndocumentedCodes([typeof(Kerf.Modeling.Part).Assembly], ApiSurface.RepositoryRoot());
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    // Every code-shaped literal in the sources, a code made from a literal or an example in a comment, has an entry too
    [Fact]
    public void Every_code_literal_is_documented()
    {
        List<string> problems = DiagnosticCodeRules.UndocumentedLiterals(ApiSurface.RepositoryRoot(), ["modeling/src"]);
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    [Fact]
    public void No_code_is_made_from_a_literal_outside_a_holder()
    {
        var strings = DiagnosticCodeRules.Codes([typeof(Kerf.Modeling.Part).Assembly]).Select(c => c.Value).ToHashSet(StringComparer.Ordinal);
        List<string> problems = DiagnosticCodeRules.SourceProblems(ApiSurface.RepositoryRoot(), ["modeling/src"], strings);
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }
}
