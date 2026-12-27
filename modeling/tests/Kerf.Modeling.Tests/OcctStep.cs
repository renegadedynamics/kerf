namespace Kerf.Modeling.Tests;

/// <summary>OCCT's STEP test files, which <c>kernel/tools/get-occt-testdata.ps1</c> fetches.</summary>
internal static class OcctStep
{
    /// <summary>The path of one of them, whether or not it is there.</summary>
    internal static string File(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !Directory.Exists(Path.Combine(dir.FullName, "kernel")))
            dir = dir.Parent;
        return Path.Combine(dir?.FullName ?? "", "kernel", ".deps", "occt-testdata", "opencascade-dataset-7.9.0", "step", name);
    }
}

/// <summary>A fact skipped, and saying why, where one of OCCT's STEP test files hasn't been fetched.</summary>
internal sealed class OcctStepFactAttribute : FactAttribute
{
    public OcctStepFactAttribute(string file)
    {
        if (!System.IO.File.Exists(OcctStep.File(file)))
            Skip = $"OCCT's {file} isn't here; kernel/tools/get-occt-testdata.ps1 fetches it";
    }
}
