// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The kernel's diagnostic codes follow the rename spec's A.3 (unit R1): each on its area's holder, its string the holder's
/// prefix and its name in kebab case, each defined once; and none made from a literal outside a holder but for a lower
/// layer's own copy of a holder's code.
/// </summary>
public class DiagnosticCodeNamingTests
{
    [Fact]
    public void Every_public_code_is_on_its_holder_and_named_by_it()
    {
        List<string> problems = DiagnosticCodeRules.PublicProblems(PublicApiBaselineTests.Assemblies());
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    // Each code has an entry in kernel/docs/api/diagnostics.md or sketching/docs/diagnostics.md, which the kerf-cad
    // skill bundles: 80 codes had none before 0.13.0
    [Fact]
    public void Every_public_code_is_documented()
    {
        List<string> problems = DiagnosticCodeRules.UndocumentedCodes(PublicApiBaselineTests.Assemblies(), ApiSurface.RepositoryRoot());
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    // Every code-shaped literal in the sources, a code made from a literal or an example in a comment, has an entry too
    [Fact]
    public void Every_code_literal_is_documented()
    {
        List<string> problems = DiagnosticCodeRules.UndocumentedLiterals(ApiSurface.RepositoryRoot(), ["kernel/src"]);
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    [Fact]
    public void No_code_is_made_from_a_literal_outside_a_holder()
    {
        var strings = DiagnosticCodeRules.Codes(PublicApiBaselineTests.Assemblies()).Select(c => c.Value).ToHashSet(StringComparer.Ordinal);
        List<string> problems = DiagnosticCodeRules.SourceProblems(ApiSurface.RepositoryRoot(), ["kernel/src"], strings);
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    [Theory]
    [InlineData("Curves3DIncomplete", "curves-3d-incomplete")]
    [InlineData("RetriedWithInputsSwapped", "retried-with-inputs-swapped")]
    [InlineData("C0Geometry", "c0-geometry")]
    [InlineData("RadiusChangesAtACorner", "radius-changes-at-a-corner")]
    public void Kebab_case_is_made_as_the_spec_says(string name, string kebab) => Assert.Equal(kebab, DiagnosticCodeRules.Kebab(name));
}
