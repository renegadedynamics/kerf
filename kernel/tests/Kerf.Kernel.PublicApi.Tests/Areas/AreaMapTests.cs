// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;
using Xunit.Abstractions;

namespace Kerf.Kernel.PublicApi.Tests.Areas;

/// <summary>
/// Kerf.Kernel.ModelingAlgorithms keeps to the areas of <c>ModelingAlgorithms.areas.txt</c> and their order, but for the
/// links listed in <c>ModelingAlgorithms.wrong-links.txt</c>, which only gets shorter (decision 72001;
/// kernel/docs/areas.md). Kerf.Modeling's own test is in its suite.
/// </summary>
public class AreaMapTests(ITestOutputHelper output)
{
    private const string Folder = "kernel/tests/Kerf.Kernel.PublicApi.Tests/Areas/";

    [Fact]
    public void ModelingAlgorithms_keeps_to_its_areas()
    {
        AreaMap.Result found = AreaMap.Check(typeof(Kerf.Construction.Sweeps).Assembly.Location, Folder + "ModelingAlgorithms.areas.txt", Folder + "ModelingAlgorithms.wrong-links.txt");
        foreach ((string area, int types) in found.Types)
        {
            output.WriteLine($"{types,5} types in {area}");
        }

        output.WriteLine($"{found.Wrong.Count} wrong links today");
        Assert.True(found.Problems.Count == 0, found.Report);
    }
}
