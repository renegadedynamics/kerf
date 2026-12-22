// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision 97403: a fault inside the classifier makes the public classification UNKNOWN with a warning naming it
/// (<c>measurement.classification-failed</c>), never the exception; cancellation and the caller's misuse still throw.
/// </summary>
public class ClassificationFailedTests
{
    private static Shape Box() => Solid.Box(10, 10, 10).Value.Shape;

    [Fact]
    public void A_fault_inside_the_classifier_is_unknown_with_a_warning_naming_it()
    {
        Shape box = Box();
        SClassifier.t_failForTest = true;
        Result<Containment> state;
        try
        {
            state = box.ClassifyPoint(new Point3D(5, 5, 5));
        }
        finally
        {
            SClassifier.t_failForTest = false;
        }

        Assert.True(state.IsSuccess);
        Assert.Equal(Containment.Unknown, state.Value);
        Diagnostic warning = Assert.Single(state.Diagnostics, d => d.Code == MeasurementDiagnostics.ClassificationFailed);
        Assert.Equal("measurement.classification-failed", warning.Code.Value);
        Assert.False(warning.IsError);
        // The exception's type and message, and where it was thrown
        Assert.Contains("InvalidOperationException", warning.Message, StringComparison.Ordinal);
        Assert.Contains("Forced by the test switch", warning.Message, StringComparison.Ordinal);
        Assert.Contains("SClassifier.PerformByRay", warning.Message, StringComparison.Ordinal);
        Assert.Contains("(5, 5, 5)", warning.Message, StringComparison.Ordinal);
        // Solid.Classify is the same
        SClassifier.t_failForTest = true;
        try
        {
            Result<Containment> solid = Solid.Box(10, 10, 10).Value.Shape.Classify(new Point3D(5, 5, 5));
            Assert.Equal(Containment.Unknown, solid.Value);
            Assert.Contains(solid.Diagnostics, d => d.Code == MeasurementDiagnostics.ClassificationFailed);
        }
        finally
        {
            SClassifier.t_failForTest = false;
        }

        // And with the switch off, the same classifier (kept for the frozen box) answers again, with no warning
        Result<Containment> after = box.ClassifyPoint(new Point3D(5, 5, 5));
        Assert.Equal(Containment.In, after.Value);
        Assert.DoesNotContain(after.Diagnostics, d => d.Code == MeasurementDiagnostics.ClassificationFailed);
    }

    [Fact]
    public void Cancellation_and_the_callers_misuse_still_throw()
    {
        Shape box = Box();
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        using (Cancellation.Use(cancelled.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => box.ClassifyPoint(new Point3D(5, 5, 5)));
        }
        Assert.ThrowsAny<ArgumentException>(() => box.ClassifyPoint(new Point3D(5, 1e300, 5)));
        Assert.ThrowsAny<ArgumentException>(() => box.ClassifyPoint(new Point3D(5, 5, 5), double.NaN));
        Assert.Equal(Containment.In, box.ClassifyPoint(new Point3D(5, 5, 5)).Value);
    }
}
