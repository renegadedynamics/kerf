// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;

namespace Kerf.Kernel.Oracle.Tests;

public class SnapshotFilesTests
{
    /// <summary>
    /// Every snapshot of known items embedded from Recorded/Snapshots (decision 5006) is named after a test of this project
    /// (its class and method, and a row's name after it), so a snapshot left behind by a test renamed or removed fails
    /// instead of lying unread. A snapshot of a test that runs but lists no known items fails in that test (the tape's
    /// end), and one holding an item no longer known fails there too.
    /// </summary>
    [Fact]
    public void Every_snapshot_is_named_after_a_test_of_this_project()
    {
        Assembly anAssembly = typeof(SnapshotFilesTests).Assembly;
        string[] aTests = [.. anAssembly.GetTypes()
                                        .SelectMany(t => t.GetMethods(BindingFlags.Instance | BindingFlags.Static | BindingFlags.Public | BindingFlags.DeclaredOnly)
                                                          .Where(m => m.GetCustomAttributes<FactAttribute>(true).Any())
                                                          .Select(m => OcctNative.Tape.SnapshotName(t.Name, m.Name)))];
        string[] aSnapshots = [.. anAssembly.GetManifestResourceNames()
                                            .Where(n => n.StartsWith(OcctNative.Tape.SnapshotResourcePrefix, StringComparison.Ordinal)
                                                        && n.EndsWith(".txt", StringComparison.Ordinal))
                                            .Select(n => n[OcctNative.Tape.SnapshotResourcePrefix.Length..^".txt".Length])];
        Assert.NotEmpty(aSnapshots);
        // a theory's row is named after its method with "[row]", which the file name writes as "_row_"
        string[] anOrphans = [.. aSnapshots.Where(s => !aTests.Any(t => s == t || s.StartsWith(t + "_", StringComparison.Ordinal)))
                                           .Order(StringComparer.Ordinal)];
        Assert.True(anOrphans.Length == 0, "Snapshots of no test of this project, to delete: " + string.Join(", ", anOrphans));
    }
}
