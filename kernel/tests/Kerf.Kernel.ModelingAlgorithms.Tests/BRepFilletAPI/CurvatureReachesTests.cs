// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>What a curvature-continuous round takes for clear by the kernel's distance (decision 195404).</summary>
public class CurvatureReachesTests
{
    /// <summary>
    /// A narrow finger of a flat face trimmed by a spline, and a small block that rests on the middle of it: the kernel's distance can take the finger's foot not to be in the face, with
    /// nothing said (0.271 for a point 0.048 off this finger), and believed here it tells the two apart. So nothing trimmed by a spline is told clear by it; a face trimmed by lines still is.
    /// </summary>
    [Fact]
    public void The_distance_is_not_believed_for_a_face_trimmed_by_a_spline()
    {
        const double tall = 60, middle = 0.1371, foot = 0.02, length = 2, d = foot / 4, x = 12 + 0.3 * length, z = tall * middle, half = 0.01;
        double[] knots = [0, middle - 2 * d, middle - d, middle, middle + d, middle + 2 * d, 1];
        int[] times = [4, 1, 1, 1, 1, 1, 4];
        double[] flat = [.. knots.SelectMany((k, i) => Enumerable.Repeat(k, times[i]))];
        Point3D[] poles = [.. Enumerable.Range(0, 9).Select(i => (flat[i + 1] + flat[i + 2] + flat[i + 3]) / 3)
            .Select(at => new Point3D(Math.Abs(at - middle) < d / 4 ? 12 + 1.5 * length : 12, 0, tall * at))];
        Point3D low = new(12, 0, 0), high = new(12, 0, tall), farHigh = new(0, 0, tall), farLow = new(0, 0, 0);
        Face Trimmed(Edge side) => Face.FromWire(Wire.FromEdges([side, Edge.Line(high, farHigh).Value, Edge.Line(farHigh, farLow).Value, Edge.Line(farLow, low).Value]).Value).Value;
        Shape Block(double from, double gap) => Primitives.Box(new Point3D(from - half, -gap - 2 * half, z - half), new Point3D(from + half, -gap, z + half)).Value.Shape;

        Assert.True(FilletLimits.Reaches(Block(x, 0), Trimmed(Edge.FromCurve(new BSplineCurve3D(poles, knots, times, 3)).Value)));

        // Trimmed by lines it is asked, and believed
        Face plain = Trimmed(Edge.Line(low, high).Value);
        Assert.True(FilletLimits.Reaches(Block(11, 0), plain));
        Assert.False(FilletLimits.Reaches(Block(11, 0.048), plain));
    }
}
