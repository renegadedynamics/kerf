// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// A point on a cone's axis below its apex (decision 2796): every line the explorer offered from it ran through the apex's
/// vertex, each was given up as faulty, and the classifier, running out of lines, read the point as OUT at any tolerance.
/// Lines in fixed directions decide it now; with none clean the point is undecided, never OUT.
/// </summary>
public class ConeAxisTests
{
    [Theory]
    [InlineData(0.05)]
    [InlineData(0.0015)]
    [InlineData(1e-4)]
    [InlineData(0.6)]
    public void A_point_on_the_axis_below_the_apex_is_inside(double depth)
    {
        Shape cone = Primitives.Cone(4, 0, 6).Value.Shape;
        foreach (double tolerance in new[] { 1e-3, 1e-7 })
        {
            var classifier = new SolidClassifier(cone);
            classifier.Perform(new Point3D(0, 0, 6 - depth), tolerance);
            // On within the tolerance of the side, which is the depth times the sine of the half angle (4 / √52) away
            Assert.Equal(depth * 4 / Math.Sqrt(52) > tolerance ? Containment.In : Containment.On, classifier.StateOrUnknown());
        }
    }

    [Fact]
    public void Points_on_the_axis_above_the_apex_or_below_the_base_are_outside()
    {
        Shape cone = Primitives.Cone(4, 0, 6).Value.Shape;
        var classifier = new SolidClassifier(cone);
        foreach (double z in new[] { 6.01, 7, -0.01, -1 })
        {
            classifier.Perform(new Point3D(0, 0, z), 1e-7);
            Assert.Equal(Containment.Out, classifier.StateOrUnknown());
        }
    }

    // The review of 97901: moved along x past 1024 (where the quadrics' coefficients are made in a local system), the point
    // 8.3e-4 from the side at tolerance 1e-3 read IN; 512 away it read IN before any of that. Wherever the cone is, the
    // point within the tolerance of its side is ON, and further in IN
    [Theory]
    [InlineData(512.0)]
    [InlineData(1000.0)]
    [InlineData(1025.0)]
    [InlineData(2048.0)]
    [InlineData(4096.0)]
    [InlineData(1048576.0)]
    [InlineData(1e6)]
    [InlineData(1e8)]
    public void A_point_on_the_axis_below_the_apex_is_as_at_the_origin_wherever_the_cone_is(double o)
    {
        Shape cone = Primitives.Cone(4, 0, 6).Value.Shape.Transformed(Transform3D.Translation(new Vector3D(o, 0, 0)), copyGeometry: true).Value.Shape;
        foreach (double depth in new[] { 0.05, 0.0015, 1e-4, 0.6 })
        {
            foreach (double tolerance in new[] { 1e-3, 1e-7 })
            {
                var classifier = new SolidClassifier(cone);
                classifier.Perform(new Point3D(o, 0, 6 - depth), tolerance);
                Assert.True((depth * 4 / Math.Sqrt(52) > tolerance ? Containment.In : Containment.On) == classifier.StateOrUnknown(),
                            $"o {o}, depth {depth}, tolerance {tolerance}: {classifier.StateOrUnknown()}");
            }
        }
    }
}
