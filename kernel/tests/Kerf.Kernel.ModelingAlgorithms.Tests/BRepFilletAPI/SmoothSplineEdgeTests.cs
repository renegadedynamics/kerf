// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets;
using Kerf.Engine.Healing;
using Kerf.Engine.Foundation;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Decision 83402: which way an edge bends, and whether its faces are tangent, asked on every knot span of a surface whose
/// degree makes it smooth at its knots, where the adaptor's one interval of CN gave a few samples to the whole of it.
/// </summary>
public class SmoothSplineEdgeTests
{
    // A strip of the plane z = 0 and, across the edge y = 0, a ruled spline face of the degree given with as many spans along
    // the edge, which rises to height, but for three poles of it that rise to odd
    private static (Shape Shell, Edge Edge, Face One, Face Other) Shell(int degree, double height, double odd, int spans = 200)
    {
        int count = spans + degree, at = (int)(count * 0.317);
        var poles = new NCollection_Array2<Point3D>(1, count, 1, 2);
        for (int i = 1; i <= count; i++)
        {
            double x = 20 * Enumerable.Range(0, degree).Sum(j => Math.Clamp(i + j - degree, 0, spans)) / (double)(degree * spans);
            poles[i, 1] = new Point3D(x, 0, 0);
            poles[i, 2] = new Point3D(x, 1, i >= at && i < at + 3 ? odd : height);
        }
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => 20.0 * i / spans)];
        int[] multiplicities = [.. knots.Select((_, i) => i == 0 || i == spans ? degree + 1 : 1)];
        var ruled = new BSplineSurface(poles, NCollection_Array1<double>.From(knots), NCollection_Array1<double>.From([0.0, 1.0]),
                                       NCollection_Array1<int>.From(multiplicities), NCollection_Array1<int>.From([2, 2]), degree, 1);
        var sewing = new Sewing(1.0e-6);
        sewing.Add(new MakeFace(new PlaneSurface(Point3D.Origin, new Direction3D(0, 0, 1)), 0, 20, -1, 0, 1e-7).Face());
        sewing.Add(new MakeFace(ruled, 0, 20, 0, 1, 1e-7).Face());
        sewing.Perform();
        Shape shell = sewing.SewedShape();
        Face[] faces = [.. shell.AllFaces()];
        Assert.Equal(2, faces.Length);
        Edge edge = faces[0].AllEdges().Single(e => faces[1].AllEdges().Any(o => o.IsSame(e)));
        return (shell, edge, faces[0], faces[1]);
    }

    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(7)]
    public void An_edge_that_bends_back_over_a_few_spans_has_no_one_way(int degree)
    {
        var plain = Shell(degree, 0.3, 0.3);
        int way = FilletLimits.Turn(new FilletLimits.Neighbours(plain.Shell), plain.Edge);
        Assert.NotEqual(0, way);
        var other = Shell(degree, -0.3, -0.3);
        Assert.Equal(-way, FilletLimits.Turn(new FilletLimits.Neighbours(other.Shell), other.Edge));
        var both = Shell(degree, 0.3, -1.5);
        Assert.Equal(0, FilletLimits.Turn(new FilletLimits.Neighbours(both.Shell), both.Edge));
    }

    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(7)]
    public void Faces_that_part_over_a_few_spans_are_not_tangent(int degree)
    {
        var flat = Shell(degree, 0, 0, 1000);
        Assert.True(ChFi3d.IsTangentFaces(flat.Edge, flat.One, flat.Other));
        Assert.True(ChFi3d.IsTangentFacesWithin(flat.Edge, flat.One, flat.Other, 1e-3));
        var bent = Shell(degree, 0, 0.5, 1000);
        Assert.False(ChFi3d.IsTangentFacesWithin(bent.Edge, bent.One, bent.Other, 1e-3));
    }
}
