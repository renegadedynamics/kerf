using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Layers;
using Kerf.Measurement;
using Kerf.Topology;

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
        // the arcs check it before their build too, so it is the caller's there as well (review 2, S4)
        Func<object>[] arcs =
        [
            () => new CenterArc(Point3D.Origin, 1, Angle.FromDegrees(0), default(CurveExtent)).Length,
            () => new EllipticalCenterArc(Point3D.Origin, 2, 1, Angle.FromDegrees(0), default(CurveExtent)).Length,
            () => new ParabolicCenterArc(Point3D.Origin, 1, Angle.FromDegrees(10), default(CurveExtent)).Length,
            () => new HyperbolicCenterArc(Point3D.Origin, 2, 1, Angle.FromDegrees(10), default(CurveExtent)).Length,
            () => new TangentRadiusArc(Point3D.Origin, new Vector3D(1, 0, 0), 1, default(CurveExtent)).Length,
        ];
        foreach (var arc in arcs)
        {
            var e = Assert.ThrowsAny<ArgumentException>(arc);
            Assert.Equal(Whose.Caller, Diagnostic.Whose(e));
            Assert.Equal("arcExtent", e.ParamName);
        }
    }

    [Fact]
    public void The_callers_null_curve_and_NaN_tolerance_are_the_callers_not_Kerfs_bug()
    {
        // Review 2's B1: both reach a check review 1 marked as Kerf's fault, through a public member given the caller's value
        Edge line = ShapeFactory.Line(Point3D.Origin, new Point3D(10, 0, 0)).Value;
        Assert.Equal(Whose.Caller, Diagnostic.Whose(Assert.ThrowsAny<ArgumentNullException>(() => line.AsCurve().ContinuityWith(null!, 0, 0))));
        Face square = ShapeFactory.FromPlane(new Plane3D(Point3D.Origin, new Direction3D(0, 0, 1)),
            ShapeFactory.Polygon([Point3D.Origin, new Point3D(5, 0, 0), new Point3D(5, 5, 0), new Point3D(0, 5, 0)], closed: true).Value).Value;
        Assert.Equal(Whose.Caller, Diagnostic.Whose(Assert.ThrowsAny<ArgumentException>(() => square.IsOnFace(Point3D.Origin, double.NaN))));
        Assert.Equal(Whose.Caller, Diagnostic.Whose(Assert.ThrowsAny<ArgumentException>(() => square.IsInside(Point3D.Origin, double.NaN))));
        Assert.Equal(Whose.Caller, Diagnostic.Whose(Assert.ThrowsAny<ArgumentException>(() => square.ClassifyPoint(Point3D.Origin, double.NaN))));
    }

    [Fact]
    public void A_curve_of_loose_edges_is_filleted_as_the_wire_they_join_into_not_an_index_exception()
    {
        // Review 2's N3: a curve made of loose edges has no wire, and the edit read wires[0] of none
        var corner = new Polyline(Point3D.Origin, new Point3D(1, 0, 0), new Point3D(1, 1, 0));
        var loose = new Curve(corner.Edges());
        var filleted = Kerf.Modeling.Operations.Fillet(loose, loose.Vertices().ToList(), 0.1);
        Assert.True(filleted.IsSuccess, string.Join(" | ", filleted.Diagnostics));
        Assert.Equal(3, filleted.Value.Edges().Count);
        Assert.Equal(3, loose.Fillet2D(loose.Vertices().ToList(), 0.1).Edges().Count);
    }

    [Fact]
    public void Infos_alone_are_said_as_a_bug_not_made_a_failure_with_no_error()
    {
        var info = Diagnostic.Info(DiagnosticCode.EngineFault, "only a note");
        var e = Assert.Throws<LayerFaultException>(() => WarningLog.NotCarried(info));
        Assert.Equal(Whose.Bug, Diagnostic.Whose(e));
    }
}
