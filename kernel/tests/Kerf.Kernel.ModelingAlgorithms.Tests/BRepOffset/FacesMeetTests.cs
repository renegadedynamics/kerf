// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Construction;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// <c>offset.faces-meet</c>'s place among what the kernel reported, and its search's obedience to cancellation (Swarf's request
/// 14, the review of decision 2908).
/// </summary>
public class FacesMeetTests
{
    private static readonly Diagnostic Meet = Diagnostic.Error(OffsetDiagnostics.FacesMeet, "Two faces meet.");

    [Fact]
    public void It_goes_first_only_ahead_of_a_failure_that_says_nothing_was_made()
    {
        // "it made no shape", not done or an unknown error: offset.failed, which says less than this does
        var none = Diagnostic.Error(OffsetDiagnostics.Failed, "The offset couldn't be built: it made no shape.");
        Assert.Equal([Meet, none], OffsetOperations.FacesMeetPlaced(Meet, [none]).ToArray());
        // Kerf's own check that what was made isn't valid, as for a result found wrong
        var invalid = Diagnostic.Error(DiagnosticCode.InvalidResult, "The offset's result isn't valid.");
        Assert.Equal([Meet, invalid], OffsetOperations.FacesMeetPlaced(Meet, [invalid]).ToArray());
        // It went ahead of whatever the kernel reported; a status that says more, as an edge that couldn't be trimmed, stays first
        var trim = Diagnostic.Error(new DiagnosticCode("offset.cannot-trim-edges"), "The offset's edges couldn't be trimmed.");
        Assert.Equal([trim, Meet], OffsetOperations.FacesMeetPlaced(Meet, [trim]).ToArray());
        var warning = Diagnostic.Warning(new DiagnosticCode("offset.join-changed"), "Mitred.");
        Assert.Equal([warning, trim, Meet], OffsetOperations.FacesMeetPlaced(Meet, [warning, trim]).ToArray());
        Assert.Equal([Meet, warning, none], OffsetOperations.FacesMeetPlaced(Meet, [warning, none]).ToArray());
        Assert.Equal([Meet], OffsetOperations.FacesMeetPlaced(Meet, ImmutableArray<Diagnostic>.Empty).ToArray());
    }

    [Fact]
    public void Its_search_obeys_cancellation()
    {
        // It compares every pair of planar faces, which on a part of many faces is real work: a cancelled token stops it
        Solid box = Solid.Box(40, 30, 20).Value;
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        Assert.ThrowsAny<OperationCanceledException>(() => OffsetLimits.FacesMeet(box, [], -11, "The offset", false, cancelled.Token));
        // And the one in force, for an operation given none
        using (Cancellation.Use(cancelled.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => OffsetLimits.FacesMeet(box, [], -11, "The offset", false, default));
            Assert.ThrowsAny<OperationCanceledException>(() => box.Offset(-11));
        }
        Assert.NotNull(OffsetLimits.FacesMeet(box, [], -11, "The offset", false, default));
    }
}
