// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision kidx-1: each <c>Perform</c> of a face's intersector clears its flag of a line found parallel, where OCCT left it
/// from an earlier curve whenever a call returned early, and the solid classifier cleared every face's before each point.
/// Every point of the sweep is classified the same both ways, by the same route.
/// </summary>
public class ParallelFlagTests(ITestOutputHelper output)
{
    public static IEnumerable<object[]> Cases() => ClassifierSweep.Names();

    [Theory]
    [MemberData(nameof(Cases))]
    public void Every_point_is_classified_as_with_the_flag_carried_over(string name)
    {
        Shape shape = ClassifierSweep.Shape(name);
        ClassifierSweep.Report report;
        try
        {
            report = ClassifierSweep.Compare(shape, carried => CurveSurfaceIntersector.s_parallelCarriedOver = !carried);
        }
        finally
        {
            CurveSurfaceIntersector.s_parallelCarriedOver = false;
        }
        output.WriteLine($"{name}: {report.Points} points, {report.On} on, {report.Retried} retried, {report.Fallback} past every line, {report.Unknown} unknown; carried over {report.SecondsA:F2} s, cleared {report.SecondsB:F2} s");
        Assert.True(report.Differences.Count == 0, string.Join("\n", report.Differences));
    }

    [Fact]
    public void A_line_that_crosses_the_face_leaves_no_flag_from_a_parallel_line_before()
    {
        // A face of a box, a line in its plane (found parallel), then a line through it: OCCT kept the first line's flag
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        Face face = ShapeCasts.Face(new Explorer(box, ShapeType.Face).Current());
        Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        Surface surface = Kerf.Engine.Topology.Brep.Tool.Surface(face)!;
        surface.D1((u0 + u1) / 2, (v0 + v1) / 2, out Point3D middle, out Vector3D du, out Vector3D dv);
        var inPlane = new Line3D(middle.Translated(du.Normalized() * -20), new Direction3D(du));
        var through = new Line3D(middle.Translated(du.Crossed(dv).Normalized() * -5), new Direction3D(du.Crossed(dv)));

        foreach (bool carried in new[] { false, true })
        {
            CurveSurfaceIntersector.s_parallelCarriedOver = carried;
            try
            {
                var intersector = new CurveSurfaceIntersector(face, 1e-7);
                intersector.Perform(inPlane, -100, 100);
                Assert.Equal(0, intersector.PntCount);
                Assert.True(intersector.IsParallel);
                intersector.Perform(through, -100, 100);
                Assert.Equal(1, intersector.PntCount);
                Assert.Equal(carried, intersector.IsParallel);
            }
            finally
            {
                CurveSurfaceIntersector.s_parallelCarriedOver = false;
            }
        }
    }

    /// <summary>
    /// The offset check's crossings (OffsetReach.Crossings) keep one intersector a face across lines. Under the old handling a
    /// line in a face's plane left its flag set, so a later line through that face had its crossing there unclear, and the
    /// ray went unjudged; now the crossing is judged (decision kidx-1, a deliberate change of answer in the offset check).
    /// </summary>
    [Fact]
    public void An_offset_checks_line_through_a_face_is_judged_after_a_line_in_its_plane()
    {
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        // The bottom face lies in z = 0: a line along x in that plane, then a line up through the face's middle
        var inPlane = new Line3D(new Point3D(-5, 5, 0), new Direction3D(1, 0, 0));
        var through = new Line3D(new Point3D(5, 5, -5), new Direction3D(0, 0, 1));
        foreach (bool carried in new[] { false, true })
        {
            CurveSurfaceIntersector.s_parallelCarriedOver = carried;
            try
            {
                var crossings = new Kerf.Offsets.OffsetReach.Crossings(box, 1e-7);
                Assert.True(crossings.Along(inPlane, -20, 20));
                Assert.True(crossings.Along(through, -20, 20));
                Kerf.Offsets.OffsetReach.Hit bottom = Assert.Single(crossings.Hits, h => Math.Abs(h.W - 5) < 1e-9);
                Assert.True(bottom.Enters);
                // Judged now; unclear, so the ray unjudged, under the old handling
                Assert.Equal(!carried, bottom.Clear);
            }
            finally
            {
                CurveSurfaceIntersector.s_parallelCarriedOver = false;
            }
        }
    }
}
