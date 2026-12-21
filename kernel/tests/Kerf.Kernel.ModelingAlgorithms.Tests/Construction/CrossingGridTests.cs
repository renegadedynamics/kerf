// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// Lane SCX, review 1 (L1; decision 99401, placeholder): the crossing check's grid closes on itself across a face's seam,
/// found by the seam's edge, not by the grid's first and last samples meeting: with 51 samples or more across the closed
/// direction those never met within the hundredth of a step asked, so the seam's cells counted as far apart.
/// </summary>
public class CrossingGridTests
{
    // A closed wavy section: 24 points alternating radius 3 and 2, interpolated periodically, at height z
    private static Wire Wavy(double z)
    {
        Point3D[] points = [.. Enumerable.Range(0, 24).Select(i =>
        {
            double t = i * Math.PI / 12, r = i % 2 == 0 ? 3 : 2;
            return new Point3D(r * Math.Cos(t), r * Math.Sin(t), z);
        })];
        BSplineCurve3D curve = BSplineCurve3D.Interpolate(points, new InterpolationOptions { Periodic = true }).Value;
        return Wire.FromEdges([Edge.FromCurve(curve).Value]).Value;
    }

    [Fact]
    public void A_face_closed_around_many_samples_is_closed_in_its_grid()
    {
        Shape loft = Sweeps.Loft([Wavy(0), Wavy(5), Wavy(10)]).Value.Shape;
        var sides = new List<(bool ClosedU, bool ClosedV, int SamplesU, int SamplesV)>();
        for (Explorer faces = new(loft, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            if (Tool.Surface(face, out _) is BSplineSurface)
            {
                sides.Add(SurfaceFolds.CrossingGrid(face));
            }
        }

        var side = Assert.Single(sides);
        // The wavy section turns its normal through far more than 50 × 15° around: 51 samples or more that way
        Assert.True(side.ClosedU ? side.SamplesU >= 51 : side.SamplesV >= 51, $"samples {side.SamplesU} × {side.SamplesV}");
        Assert.True(side.ClosedU ^ side.ClosedV, $"closed u {side.ClosedU}, v {side.ClosedV}");
    }
}
