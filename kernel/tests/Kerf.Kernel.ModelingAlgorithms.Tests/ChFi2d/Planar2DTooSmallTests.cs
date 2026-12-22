// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.ChFi2d;

/// <summary>Which failures of a 2D fillet or chamfer may be taken as a size too small (decision 2884, round 4).</summary>
public class Planar2DTooSmallTests
{
    [Fact]
    public void A_fault_is_never_taken_as_a_size_too_small()
    {
        // kerf.engine-fault is an exception that isn't OCCT's, a bug in the port: a larger size happening to build would hide
        // it behind "a radius of … was shown to build there"
        Assert.False(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("kerf.engine-fault"), "the engine failed")));
        Assert.False(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.null-object"), "the engine failed")));
        Assert.False(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.out-of-range"), "the engine failed")));

        // OCCT's own failures to build what it was asked may be, where a larger size is then shown to build
        Assert.True(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.not-done"), "command not done")));
        Assert.True(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.construction-error"), "the geometry can't be constructed")));
        Assert.True(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("kerf.invalid-result"), "isn't valid")));
        Assert.True(FilletOperations.Small(Diagnostic.Error(FilletDiagnostics.TooSmall, "an edge under the tolerance")));
        Assert.False(FilletOperations.Small(Diagnostic.Error(FilletDiagnostics.LeavesSliver, "a sliver of an edge")));
    }

    [Fact]
    public void A_fault_in_the_builder_is_said_to_be_one_and_its_details_follow()
    {
        // Round 8: OCCT's own failures say nothing of why, so neither does the message; a fault, a bug in the port, does,
        // so the message says it is one and the fault's own diagnostic follows the plain one
        var fault = Diagnostic.Error(new DiagnosticCode("kerf.engine-fault"), "System.NullReferenceException: Object reference not set to an instance of an object.");
        var faulted = FilletOperations.PlainFailure(fault, "a fillet of radius 2", true, null, null);
        Assert.Equal(2, faulted.Length);
        Assert.Equal(FilletDiagnostics.Failed, faulted[0].Code);
        Assert.Equal("A fillet of radius 2 couldn't be built: the kernel's 2D fillet and chamfer builder failed through a fault in the kernel (a bug); its details follow.",
                     faulted[0].Message);
        Assert.Same(fault, faulted[1]);

        var notDone = Diagnostic.Error(new DiagnosticCode("engine.not-done"), "the algorithm couldn't complete: command not done");
        var plain = Assert.Single(FilletOperations.PlainFailure(notDone, "a chamfer of 1", false, null, 4));
        Assert.Equal("A chamfer of 1 couldn't be built: the kernel's 2D fillet and chamfer builder failed without saying why. No larger chamfer tried there, up "
                     + "to 4 times as large, built either.", plain.Message);
        Assert.DoesNotContain("not done", plain.Message, StringComparison.Ordinal);
    }

    private static Face Polygon(params Point3D[] points) => Face.FromWire(Wire.Polygon(points, closed: true).Value).Value;

    [Fact]
    public void A_fault_met_trying_a_larger_size_follows_the_asked_sizes_own_failure()
    {
        // Round 9: a radius of 1e-9 on a square's corner fails in OCCT's builder ("command not done"); made to meet a fault
        // when a larger size is tried, the failure is the asked size's own, then the notice of what was being tried, then
        // the fault, never the fault put down to the size asked
        Face square = Polygon(new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0));
        Vertex corner = square.AllVertices().First(static v => v.Point.DistanceTo(new Point3D(10, 0, 0)) < 1e-9);
        FilletOperations.BuildProbe.Value = size => { if (size > 1e-9) throw new NullReferenceException("a bug planted by the test"); };
        try
        {
            Result<ShapeWithHistory<Face>> made = square.Fillet2D([corner], 1e-9);
            ImmutableArray<Diagnostic> all = made.Diagnostics;
            Assert.Equal(3, all.Length);
            Assert.Equal(FilletDiagnostics.Failed, all[0].Code);
            Assert.Equal("A fillet of radius 1E-09 couldn't be built at the corner at (10, 0, 0): the kernel's 2D fillet and chamfer builder failed there "
                         + "without saying why.", all[0].Message);
            Assert.Equal(FilletDiagnostics.InterruptedByFault, all[1].Code);
            Assert.Equal("While trying a larger size (a fillet of radius 1E-07) at the corner at (10, 0, 0), the kernel met a fault (a bug); its details "
                         + "follow.", all[1].Message);
            Assert.True(all[1].Shapes[0].IsSame(corner));
            Assert.Equal(new DiagnosticCode("kerf.engine-fault"), all[2].Code);
            Assert.Contains("a bug planted by the test", all[2].Message, StringComparison.Ordinal);
        }
        finally
        {
            FilletOperations.BuildProbe.Value = null;
        }
    }

    [Fact]
    public void A_fault_reading_a_face_for_a_sliver_is_reported_not_taken_as_no_gap()
    {
        // Round 9: the reading of an invalid face for a sliver caught a bug in the port as no gap; now the failure as it was
        // is followed by the notice and the fault
        Face rectangle = Polygon(new(0, 0, 0), new(10, 0, 0), new(10, 2, 0), new(0, 2, 0));
        Vertex[] right = [.. rectangle.AllVertices().Where(static v => v.Point.X > 5)];
        FilletOperations.GapProbe.Value = () => throw new NullReferenceException("a bug planted by the test");
        try
        {
            Result<ShapeWithHistory<Face>> made = rectangle.Fillet2D(right, 0.99999999);
            Assert.True(made.TryGetInvalid(out _));
            ImmutableArray<Diagnostic> all = made.Diagnostics;
            Assert.Equal(new DiagnosticCode("kerf.invalid-result"), all[0].Code);
            Diagnostic notice = Assert.Single(all, static d => d.Message.StartsWith("While reading the face it made for a sliver", StringComparison.Ordinal));
            Assert.Equal(FilletDiagnostics.InterruptedByFault, notice.Code);
            Assert.Contains(all, static d => d.Code.Value == "kerf.engine-fault" && d.Message.Contains("a bug planted by the test", StringComparison.Ordinal));
        }
        finally
        {
            FilletOperations.GapProbe.Value = null;
        }
        // Unplanted, the same fillet is the sliver it is
        Assert.Equal(FilletDiagnostics.LeavesSliver, rectangle.Fillet2D(right, 0.99999999).Error!.Code);
    }

    [Fact]
    public void Where_the_size_asked_named_no_corner_its_own_failure_names_none()
    {
        // Round 10: the asked build failing in OCCT with no corner named, then a fault while each corner is built alone to
        // find the one at fault: the asked size's failure names no corner (nothing showed one), and only the notice names
        // the corner that was being built alone when the fault came. A fault is counted once: the notice has its own code
        Face square = Polygon(new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0));
        Vertex first = square.AllVertices().First(static v => v.Point.DistanceTo(new Point3D(10, 0, 0)) < 1e-9);
        Vertex second = square.AllVertices().First(static v => v.Point.DistanceTo(new Point3D(10, 10, 0)) < 1e-9);
        int calls = 0;
        FilletOperations.BuildProbe.Value = _ =>
        {
            if (calls++ == 0)
            {
                throw new Kerf.Engine.Foundation.ConstructionErrorException("planted by the test");
            }
            throw new NullReferenceException("a bug planted by the test");
        };
        try
        {
            ImmutableArray<Diagnostic> all = square.Fillet2D([first, second], 1).Diagnostics;
            Assert.Equal(3, all.Length);
            Assert.Equal(FilletDiagnostics.Failed, all[0].Code);
            Assert.Empty(all[0].Shapes);
            Assert.Equal("A fillet of radius 1 couldn't be built: the kernel's 2D fillet and chamfer builder failed without saying why.", all[0].Message);
            Assert.Equal(FilletDiagnostics.InterruptedByFault, all[1].Code);
            Assert.Equal("While building the corner at (10, 0, 0) alone at the size asked, the kernel met a fault (a bug); its details follow.", all[1].Message);
            Assert.True(all[1].Shapes[0].IsSame(first));
            Assert.Single(all, static d => d.Code.Value == "kerf.engine-fault");
            Assert.Contains("a bug planted by the test", all[2].Message, StringComparison.Ordinal);
        }
        finally
        {
            FilletOperations.BuildProbe.Value = null;
        }
    }

    [Fact]
    public void The_kernels_one_list_of_bug_kinds_includes_an_argument_out_of_range()
    {
        // Round 10: round 2's crash in the wire fillet threw ArgumentOutOfRangeException; both layers take it as a bug from
        // the kernel's one list
        Assert.True(Kerf.Engine.Foundation.FailureDiagnostics.IsBug(new ArgumentOutOfRangeException("index")));
        Assert.True(Kerf.Engine.Foundation.FailureDiagnostics.IsBug(new NullReferenceException()));
        Assert.False(Kerf.Engine.Foundation.FailureDiagnostics.IsBug(new Kerf.Engine.Foundation.ConstructionErrorException("OCCT's own")));
        Assert.False(Kerf.Engine.Foundation.FailureDiagnostics.IsBug(new InvalidOperationException()));
    }
}
