// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Lane KMU: the curve on a plane of an edge placed with a scale is read at the edge's own parameter. A placed copy of a
/// line (or a parabola) runs at the placement's scale times its parameter, and OCCT's <c>BRep_Tool::CurveOnPlane</c> returned
/// the copy's projection with the edge's range, so the curve on the plane ran away from the edge (bug26330's thrusections:
/// a cap's edge 1.26e-3 long, 1.26e-3 off at its end, stated 1e-7). The internal forms keep such placements (decision 2452:
/// Draw-lite and data read by it).
/// </summary>
public class CurveOnPlaneScaledTests
{
    // The edge's points placed one by one, as BRepAdaptor reads them, against the curve on the plane read at the same parameter
    private static double Largest(Curve3D curve, double first, double last, Transform3D placement, PlaneSurface plane)
    {
        var builder = new BrepBuilder();
        Edge edge = new();
        builder.MakeEdge(ref edge, curve, 1e-7);
        builder.Range(edge, first, last);
        edge.Location(new Placement(placement));

        Curve2D? onPlane = Tool.CurveOnPlane(edge, plane, new Placement(), out double f, out double l);
        Assert.NotNull(onPlane);
        Assert.Equal(first, f);
        Assert.Equal(last, l);
        double largest = 0;
        for (int i = 0; i <= 200; i++)
        {
            double t = first + ((last - first) * i / 200);
            Point2D uv = onPlane.Evaluate(t);
            largest = Math.Max(largest, curve.Evaluate(t).Transformed(placement).DistanceTo(plane.Evaluate(uv.X, uv.Y)));
        }

        return largest;
    }

    private static readonly PlaneSurface Plane = new(new CoordinateSystem(new Point3D(0, 2, 0), new Direction3D(0, 1, 0)));

    [Theory]
    [InlineData(0.5)]
    [InlineData(2.0)]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void A_scaled_line_is_read_at_the_edges_parameter(double scale)
    {
        // bug26330's trailing edge, placed by a scale about a point so that it lands in the plane y = 2
        var line = new LineCurve3D(new Line3D(new Point3D(1, 0, 0.00126), new Direction3D(0, 0, -1)));
        Transform3D placement = Transform3D.Scale(new Point3D(0, 2 / (1 - scale), 0), scale);
        Assert.Equal(2.0, new Point3D(1, 0, 0).Transformed(placement).Y, 9);
        Assert.True(Largest(line, 0, 0.00252, placement, Plane) <= 1e-12 * Math.Max(1, scale));
    }

    [Fact]
    public void A_scaled_parabola_is_read_at_the_edges_parameter()
    {
        var parabola = new ParabolaCurve3D(new Frame3D(new Point3D(3, 0, 1), new Direction3D(0, 1, 0), new Direction3D(1, 0, 0)), 0.7);
        Transform3D placement = Transform3D.Scale(new Point3D(0, 4, 0), 0.5);
        Assert.True(Largest(parabola, -2, 3, placement, Plane) <= 1e-9);
    }

    [Fact]
    public void A_scaled_circle_and_a_rigid_placement_are_as_before()
    {
        // A circle's parameter is its angle whatever the scale; a placement without a scale moves no parameter: both took
        // OCCT's path before and still do (the projection of the copy, at the edge's range)
        var circle = new CircleCurve3D(new Frame3D(new Point3D(3, 0, 1), new Direction3D(0, 1, 0), new Direction3D(1, 0, 0)), 2);
        Assert.True(Largest(circle, 0.3, 4, Transform3D.Scale(new Point3D(0, 4, 0), 0.5), Plane) <= 1e-12);
        Transform3D rigid = Transform3D.Translation(new Vector3D(0, 2, 0));
        var line = new LineCurve3D(new Line3D(new Point3D(1, 0, 3), new Direction3D(0.6, 0, -0.8)));
        Assert.True(Largest(line, -1, 5, rigid, Plane) <= 1e-12);
    }

    [Fact]
    public void A_rigid_placement_whose_scale_is_one_but_for_rounding_keeps_the_line()
    {
        // A rotation composed of many steps can carry a scale factor of 1 ± a few ulps; the curve on the plane stays OCCT's
        // line (a B-spline in its place moved offset/wire_closed_inside_0_005/I2's offset)
        Transform3D rigid = Transform3D.Translation(new Vector3D(0, 2, 0)).WithScaleFactor(1.0 + 4.4e-16);
        Assert.NotEqual(1.0, rigid.ScaleFactor);
        var builder = new BrepBuilder();
        Edge edge = new();
        builder.MakeEdge(ref edge, new LineCurve3D(new Line3D(new Point3D(1, 0, 3), new Direction3D(0.6, 0, -0.8))), 1e-7);
        builder.Range(edge, 0.5, 5);
        edge.Location(new Placement(rigid));
        Assert.IsType<LineCurve2D>(Tool.CurveOnPlane(edge, Plane, new Placement(), out _, out _));
    }
}
