// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Intersection.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// IntTools_FaceFace on a face long against the other's size (OCCT #1671; decision 33301): a thread's flank swept along 17
/// turns of a helix against the rod's cylinder of radius 3.
/// </summary>
public class FaceFaceOnLongFacesTests
{
    // The ridge of #1671's rod at its phase 11 (ThreadedRodTests builds the whole rod): a trapezoid swept by the Frenet
    // frame along a left-hand helix of pitch 3.3 on the cylinder of radius 3, about the x axis from x = 71.459
    private static Shape Ridge(out double turns)
    {
        const double pitch = 3.3, start = 71.459;
        double rootHalf = pitch / 4, crestHalf = rootHalf - 0.5 * Math.Tan(15 * Math.PI / 180), slant = 0.05 * Math.Tan(15 * Math.PI / 180);
        turns = (129.25 - 0.3 - start - rootHalf) / pitch;
        var cylinder = new CylindricalSurface(new CoordinateSystem(new Point3D(start, 0, 0), Direction3D.UnitX, Direction3D.UnitZ), 3);
        var line = new LineCurve2D(new Point2D(0, 0), new Direction2D(-2 * Math.PI, pitch));
        double norm = Math.Sqrt(4 * Math.PI * Math.PI + pitch * pitch);
        Edge helix = (Edge)Edge.FromCurve(line, cylinder, new Interval(0, turns * norm), computeCurve3D: false).Value
                                .WithCurves3D(1e-7, Continuity.C1, 14, 200).Value.Shape;
        Wire profile = Wire.Polygon([new Point3D(start - rootHalf - slant, 0, 2.95), new Point3D(start + rootHalf + slant, 0, 2.95),
                                     new Point3D(start + crestHalf, 0, 3.5), new Point3D(start - crestHalf, 0, 3.5)], closed: true).Value;
        return Sweeps.Sweep(profile, Wire.FromEdges([helix]).Value,
                            new SweepOptions { Frame = SweepFrame.Frenet, Tolerance = 1e-5, TryOtherFrames = false }).Value.Shape;
    }

    // Each flank crosses the cylinder along the helix, a line a turn. Walked at OCCT's step, a thousandth of the flank's
    // range, its points were 0.33 apart, and the lines approximated through them were up to 1.1e-4 off the faces. At a
    // twentieth of the radius a step they are within 2.2e-7, and as long.
    [Fact]
    public void A_flank_along_many_turns_meets_its_cylinder_within_a_small_tolerance()
    {
        Shape ridge = Ridge(out double turns);
        Shape core = Solid.Cylinder(3, 62.25, new Frame3D(new Point3D(67, 0, 0), Direction3D.UnitX, Direction3D.UnitZ)).Value.Shape;
        Face wall = core.AllFaces().Single(f => f.TryGetSurface(out Surface? s) && s is CylindricalSurface);
        Face[] flanks = [.. ridge.AllFaces().Where(f => f.TryGetSurface(out Surface? s) && s is BSplineSurface)];
        double helixTurn = Math.Sqrt(Math.Pow(2 * Math.PI * 3, 2) + 3.3 * 3.3);
        int crossed = 0;
        foreach (Face flank in flanks)
        {
            var ff = new FaceFace();
            ff.Perform(wall, flank);
            Assert.True(ff.IsDone);
            var lines = ff.Lines();
            if (lines.Length() == 0)
            {
                continue;
            }
            crossed++;
            double length = 0;
            for (int i = 1; i <= lines.Length(); i++)
            {
                Assert.True(lines.Value(i).Tolerance() < 1e-6, $"a line of tolerance {lines.Value(i).Tolerance():E2}");
                Curve3D curve = lines.Value(i).Curve()!;
                Point3D previous = curve.Value(curve.FirstParameter);
                for (int k = 1; k <= 2000; k++)
                {
                    Point3D next = curve.Value(curve.FirstParameter + (curve.LastParameter - curve.FirstParameter) * k / 2000);
                    length += previous.DistanceTo(next);
                    previous = next;
                }
            }
            Assert.Equal(turns * helixTurn, length, 0.2);
        }
        Assert.Equal(2, crossed);
    }
}
