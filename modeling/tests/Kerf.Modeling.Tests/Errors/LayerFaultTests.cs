using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Layers;

namespace Kerf.Modeling.Tests.Errors;

/// <summary>
/// Review 1 of the Swarf diagnostics lane: a layer's broken invariant is Kerf's bug (decision 91062), a default limit is
/// the caller's, and infos alone are never made a failure with no error (decision 91055).
/// </summary>
public class LayerFaultTests
{
    [Fact]
    public void A_layers_broken_invariant_is_Kerfs_bug_and_NET_own_unreachable_is_not_Kerfs()
    {
        Assert.Equal(Whose.Bug, Diagnostic.Whose(new LayerFaultException("No shape is of kind 99.")));
        Assert.Equal(Whose.Bug, Diagnostic.Whose(new AggregateException(new LayerFaultException("x"))));
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new UnreachableException("x")));
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new InvalidOperationException("x")));
        Assert.IsAssignableFrom<InvalidOperationException>(new LayerFaultException());
    }

    [Fact]
    public void A_default_limit_is_the_callers_not_a_null_reference()
    {
        Edge line = ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value;
        var trim = Assert.ThrowsAny<ArgumentException>(() => line.TrimToOther(default(CurveExtent)));
        Assert.Equal(Whose.Caller, Diagnostic.Whose(trim));
        Assert.Contains("holds no limit", trim.Message);
        var polar = Assert.ThrowsAny<ArgumentException>(() => new PolarLine(Point3D.Origin, default(CurveExtent), Angle.FromDegrees(30)).Length);
        Assert.Equal(Whose.Caller, Diagnostic.Whose(polar));
    }

    [Fact]
    public void Infos_alone_are_said_as_a_bug_not_made_a_failure_with_no_error()
    {
        var info = Diagnostic.Info(DiagnosticCode.EngineFault, "only a note");
        var e = Assert.Throws<LayerFaultException>(() => WarningLog.NotCarried(info));
        Assert.Equal(Whose.Bug, Diagnostic.Whose(e));
    }
}
