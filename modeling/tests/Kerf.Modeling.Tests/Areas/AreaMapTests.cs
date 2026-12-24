// Copyright (c) 2026 The Kerf Contributors. Apache 2.0 (see LICENSE).

using Kerf.Tests.Shared;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Areas;

/// <summary>
/// Kerf.Modeling keeps to the areas of <c>Modeling.areas.txt</c> and their order, but for the links listed in
/// <c>Modeling.wrong-links.txt</c>, which only gets shorter (decision 72001; kernel/docs/areas.md).
/// </summary>
public class AreaMapTests(ITestOutputHelper output)
{
    private const string Folder = "modeling/tests/Kerf.Modeling.Tests/Areas/";

    [Fact]
    public void Kerf_Modeling_keeps_to_its_areas()
    {
        AreaMap.Result found = AreaMap.Check(typeof(ModelShape).Assembly.Location, Folder + "Modeling.areas.txt", Folder + "Modeling.wrong-links.txt");
        foreach ((string area, int types) in found.Types)
        {
            output.WriteLine($"{types,5} types in {area}");
        }

        output.WriteLine($"{found.Wrong.Count} wrong links today");
        Assert.True(found.Problems.Count == 0, found.Report);
    }
}
