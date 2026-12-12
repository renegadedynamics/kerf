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
        Assert.True(warning.TryGetValue("deviation", out double largest));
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

/// <summary><see cref="Surfaces.Coons"/>: the Coons patch of two, three or four sides, its boundary exact (decision 87002).</summary>
public class CoonsTests
{
    // The farthest a side's points are from the edge it generated (projected onto that edge's curve)
    private static double Farthest(Edge side, Edge made)
    {
        Assert.True(side.TryGetCurve(out Curve3D? c, out Interval r));
        Assert.True(made.TryGetCurve(out Curve3D? m, out Interval mr));
        double farthest = 0;
        for (int i = 0; i <= 40; i++)
        {
            Point3D p = c!.Evaluate(r.At(i / 40.0));
            double nearest = Math.Min(p.DistanceTo(m!.Evaluate(mr.Minimum)), p.DistanceTo(m.Evaluate(mr.Maximum)));
            foreach (CurvePoint foot in m.Project(p))
                if (mr.Contains(foot.Parameter, 1e-9))
                    nearest = Math.Min(nearest, foot.Distance);
            farthest = Math.Max(farthest, nearest);
        }
        return farthest;
    }

    [Fact]
    public void Four_sides_any_way_round_give_a_patch_on_them_exactly()
    {
        Edge[] sides =
        [
            FillMeasuredTests.Spline(new(0, 0, 0), new(5, -1, 2), new(10, 0, 0)),
            FillMeasuredTests.Spline(new(10, 10, 0), new(11, 5, 3), new(10, 0, 0)),   // reversed
            FillMeasuredTests.Spline(new(10, 10, 0), new(5, 11, 2), new(0, 10, 0)),
            FillMeasuredTests.Spline(new(0, 0, 0), new(-1, 5, 3), new(0, 10, 0)),      // reversed
        ];
        var patch = Surfaces.Coons(sides).Value;
        Assert.Equal(4, patch.Shape.AllEdges().Length);
        foreach (Edge side in sides)
        {
            Edge made = (Edge)Assert.Single(patch.History.Generated(side));
            Assert.InRange(Farthest(side, made), 0, 1e-12);
        }
        Assert.True(patch.Shape.Validate().IsValid);
    }

    [Fact]
    public void Four_lines_in_a_plane_give_a_flat_patch_of_their_area()
    {
        Wire square = ConstructionTests.Square(10);
        var patch = Surfaces.Coons([.. square.AllEdges()]).Value.Shape;
        Assert.Equal(100, patch.IntegrateArea().Value, 9);
        Assert.Equal(0, patch.AllVertices().Max(v => Math.Abs(v.Point.Z)), 12);
    }

    [Fact]
    public void Three_sides_collapse_the_corner_the_last_meets_the_first_at()
    {
        Edge[] sides =
        [
            FillMeasuredTests.Spline(new(0, 0, 0), new(5, -1, 2), new(10, 0, 0)),
            FillMeasuredTests.Spline(new(10, 0, 0), new(8, 5, 2), new(5, 9, 0)),
            FillMeasuredTests.Spline(new(5, 9, 0), new(2, 5, 2), new(0, 0, 0)),
        ];
        Face patch = Surfaces.Coons(sides).Value.Shape;
        Edge collapsed = Assert.Single(patch.AllEdges(), e => e.IsDegenerate);
        Assert.Equal(0, collapsed.FirstVertex.Point.DistanceTo(new Point3D(0, 0, 0)), 12);
        Assert.True(patch.Validate().IsValid);
    }

    [Fact]
    public void Two_sides_give_the_ruled_patch_between_them()
    {
        Edge a = ShapeFactory.Arc(new Circle3D(new Frame3D(new Point3D(5, 0, 0), Direction3D.UnitZ), 5), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value;
        Edge b = FillMeasuredTests.Spline(new(10, 0, 0), new(5, -3, 2), new(0, 0, 0));
        Face patch = Surfaces.Coons([a, b]).Value.Shape;
        Assert.Equal(2, patch.AllEdges().Count(e => e.IsDegenerate));
        Assert.True(patch.Validate().IsValid);
    }

    [Fact]
    public void Sides_that_dont_meet_fail_with_the_gap()
    {
        Edge[] sides =
        [
            ShapeFactory.Line(new(0, 0, 0), new(10, 0, 0)).Value, ShapeFactory.Line(new(10, 0, 1e-6), new(10, 10, 0)).Value,
            ShapeFactory.Line(new(10, 10, 0), new(0, 10, 0)).Value, ShapeFactory.Line(new(0, 10, 0), new(0, 0, 0)).Value,
        ];
        var result = Surfaces.Coons(sides);
        Assert.Equal(ConstructionDiagnostics.FillFailed, result.Error!.Code);
        Assert.True(result.Error.TryGetValue("gap", out double gap));
        Assert.Equal(1e-6, gap, 12);
        KernelAssert.Throws<ArgumentException>(() => Surfaces.Coons([sides[0]]));
        KernelAssert.Throws<ArgumentException>(() => Surfaces.Coons([.. sides, sides[0]]));
    }
}
