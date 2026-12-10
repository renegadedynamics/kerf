namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;
using Ops = Kerf.Modeling.Operations;

/// <summary>
/// Decision 2977: a box that is the whole space where its face is finite is never silent. A rational patch continued past
/// its knots through a zero of its weight is bounded by nothing finite, so its face's box is the whole space; <c>Bounds()</c>
/// fails with <c>measurement.box-unknown</c>, saying the kernel's <c>measurement.box-fallback</c> reason (decision 60006; it
/// gave the whole space and raised the warning before unit ERR), and <c>BoundingBox</c>, which would build a solid from it,
/// fails with <c>modeling.box-not-finite</c> rather than build one 2e100 across.
/// </summary>
public class BoxFallbackWarningTests
{
    private const string Code = "measurement.box-fallback";

    // The kernel's box sweep's "rational bspline, past u high" (ValidFaceBoxSweepTests): a rational B-spline patch's face
    // whose pcurves run past its u knots, where the patch continued meets a zero of its weight, written as BREP (its edges
    // carry pcurves past the knots, which no public constructor makes)
    private static Shape PastAZeroWeight()
    {
        using Stream stream = typeof(BoxFallbackWarningTests).Assembly.GetManifestResourceStream("Topology.Issues.past-a-zero-weight.brep")!;
        return Importers.ImportBrep(stream).Value;
    }

    [Fact]
    public void A_whole_box_is_a_failure_saying_why()
    {
        Shape face = PastAZeroWeight();
        foreach (bool optimal in new[] { false, true })
        {
            Result<BoundingBox> box = new Sketch(face).Bounds(optimal);
            Assert.True(box.IsFailure, $"optimal {optimal}: the box is given");
            Assert.Equal("measurement.box-unknown", box.Error!.Code.Value);
            Assert.Contains("a zero of its weight", box.Error.Message, StringComparison.Ordinal);
            Assert.Equal(Code, face.CheckedBox(optimal).Reason!.Code.Value);
        }
    }

    // A valid shape whose box fell back to the whole space: a failure with a code, not misuse
    [Fact]
    public void A_box_solid_isnt_built_from_a_whole_box()
    {
        Shape face = PastAZeroWeight();
        Result<ModelShape> box = Ops.BoundingBox(face);
        Assert.True(box.IsFailure);
        Diagnostic error = Assert.Single(box.Diagnostics);
        Assert.Equal(ModelingDiagnostics.BoxNotFinite, error.Code);
        Assert.Contains("fell back to the whole space", error.Message);
    }
}
