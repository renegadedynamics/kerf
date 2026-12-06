// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics.CodeAnalysis;

/// <summary>
/// OCCT's source and test dataset found where the tests run, not where they were built (decision 5003). The build records
/// <c>OcctSourceDir</c> and <c>OcctTestDataDir</c> in each test assembly as paths in the checkout that built it, under its
/// <c>kernel/.deps</c>; a build moved to another folder (a worktree moved after building) read a folder that no longer
/// existed, and hundreds of tests failed for want of their data, or found no cases at all. A recorded path in a
/// <c>.deps</c> folder is now read in the <c>.deps</c> folder of the checkout the test assembly runs in, found by walking up
/// from it; a path given elsewhere (<c>-p:OcctSourceDir=…</c> outside any <c>.deps</c>) is kept as given.
/// </summary>
internal static class OcctDeps
{
    // The .deps folder holding OCCT's source above the running test assembly, or null
    private static readonly string? Here = Find();

    private static string? Find()
    {
        for (DirectoryInfo? folder = new(AppContext.BaseDirectory); folder is not null; folder = folder.Parent)
        {
            string deps = Path.Combine(folder.FullName, ".deps");
            if (Directory.Exists(Path.Combine(deps, "occt-src")))
            {
                return deps;
            }
        }

        return null;
    }

    /// <summary>The recorded path read in this checkout's <c>.deps</c> folder, if it was in one; otherwise as recorded.</summary>
    [return: NotNullIfNotNull(nameof(recorded))]
    internal static string? InThisCheckout(this string? recorded)
    {
        if (recorded is null || Here is null)
        {
            return recorded;
        }

        string normal = recorded.Replace('\\', '/');
        int at = normal.LastIndexOf("/.deps/", StringComparison.Ordinal);
        return at < 0 ? recorded : Path.Combine(Here, normal[(at + "/.deps/".Length)..]);
    }
}
