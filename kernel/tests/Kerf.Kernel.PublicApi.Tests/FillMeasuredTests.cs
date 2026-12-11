// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// <see cref="Surfaces.Fill"/> measures its face against what was asked (decision 87001): a tangency missed fails, a
/// boundary strayed from past the 3D tolerance warns. OCCT returned both as done.
/// </summary>
public class FillMeasuredTests
{
    internal static Edge Spline(params Point3D[] points) =>
        ShapeFactory.FromCurve(GeometryOperations.Interpolate(points).Value).Value;

    // The top face's edges of a solid, each with the side face it bounds, and the faces but the top
    internal static (Edge[] Edges, Face[] Sides, Face[] Others) Top(Solid solid)
    {
        Face[] faces = [.. solid.AllFaces()];
        Face top = faces.MaxBy(f => f.AllVertices().Min(v => v.Point.Z));
        Face[] rest = [.. faces.Where(f => !f.IsSame(top))];
        Edge[] edges = [.. top.AllEdges().Where(e => !e.IsSeam(top))];
        Face[] sides = [.. edges.Select(e => rest.First(f => f.AllEdges().Any(x => x.IsSame(e))))];
        return (edges, sides, rest);
    }

    [Fact]
    public void A_tangency_the_plate_cant_make_fails_naming_the_edge_and_the_angle()
    {
        // A plate is a graph over its average plane: it can't meet a cylinder's side square to it. OCCT said done, 90° off
        var (edges, sides, _) = Top(Solid.Cylinder(5, 10).Value);
        var result = Surfaces.Fill([.. edges.Select((e, i) => new FillConstraint(e, Continuity.G1) { AdjacentFace = sides[i] })]);
        Assert.False(result.IsSuccess);
        Assert.Equal(ConstructionDiagnostics.FillNotTangent, result.Error!.Code);
        Assert.True(result.Error.TryGetValue("angle", out double angle));
        Assert.Equal(90, angle, 1);
        Assert.True(result.Error.TryGetValue("edge", out double edge));
        Assert.Equal(1, edge);
        Assert.True(result.TryGetInvalid(out _));
    }

    [Fact]
    public void A_tangency_made_is_a_success()
    {
        // A cone frustum's top, its side at 45°: the plate meets it within 1e-4°
        var (edges, sides, _) = Top(Solid.Cone(10, 5, 5).Value);
        var result = Surfaces.Fill([.. edges.Select((e, i) => new FillConstraint(e, Continuity.G1) { AdjacentFace = sides[i] })]);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.DoesNotContain(result.Diagnostics, d => d.Code == ConstructionDiagnostics.FillNotTangent);
    }

    [Fact]
    public void A_boundary_strayed_from_past_the_3D_tolerance_is_a_warning_with_the_figure()
    {
        // Five splines round a star: the plate strays about 1e-3 from one, ten times its 1e-4
        Point3D[] corners = [.. Enumerable.Range(0, 5).Select(i => new Point3D(10 * Math.Cos(2 * Math.PI * i / 5), 10 * Math.Sin(2 * Math.PI * i / 5), i % 2 * 3))];
        Edge[] edges = [.. Enumerable.Range(0, 5).Select(i =>
        {
            Point3D a = corners[i], b = corners[(i + 1) % 5];
            return Spline(a, new Point3D((a.X + b.X) * 0.55, (a.Y + b.Y) * 0.55, (a.Z + b.Z) / 2 + 1), b);
        })];
        var result = Surfaces.Fill([.. edges.Select(e => new FillConstraint(e))]);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Diagnostic warning = Assert.Single(result.Diagnostics, d => d.Code == ConstructionDiagnostics.FillInexact);
        Assert.True(warning.TryGetValue("largest", out double largest));
        Assert.InRange(largest, 1e-4, 1e-2);
        Assert.True(warning.TryGetValue("tolerance", out double tolerance));
        Assert.Equal(1e-4, tolerance);
        // The edge's tolerance covers the figure: that is what was raised
        Assert.True(result.Value.Shape.AllEdges().Max(e => e.Tolerance) >= largest * 0.9);
    }

    [Fact]
    public void An_exact_boundary_says_nothing()
    {
        Wire square = ConstructionTests.Square(10);
        var result = Surfaces.Fill([.. square.AllEdges().Select(e => new FillConstraint(e))]);
        Assert.True(result.IsSuccess);
        Assert.Empty(result.Diagnostics);
    }
}
