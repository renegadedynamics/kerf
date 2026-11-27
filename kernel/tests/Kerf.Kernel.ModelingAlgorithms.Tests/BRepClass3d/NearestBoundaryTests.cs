// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// The classifier's last way to decide a point (decision 11307): where no line through it can be read (each through an
/// edge before it crosses a face), by the boundary nearest it and the outward pseudo-normal there, a face's normal, the sum
/// at an edge, the angle-weighted sum at a vertex. Both sides, near faces, convex and concave edges, and vertices.
/// </summary>
public class NearestBoundaryTests
{
    private const int On = 2, In = 3, Out = 4;

    private static Shape Box() => Primitives.Box(10, 10, 10).Value.Shape;

    // A box of 10 with a box of 5 cut from its corner at the top: its edges along (5, 5, z) and the like are concave
    private static Shape Notched()
    {
        Shape notch = Primitives.Box(6, 6, 6, new Frame3D(new Point3D(5, 5, 5), Direction3D.UnitZ)).Value.Shape;
        return BooleanOperations.Cut([Box()], [notch]).Value.Shape;
    }

    [Theory]
    // Nearest a face's inside
    [InlineData(5, 5, 5, In)]
    [InlineData(5, 5, -0.5, Out)]
    // Nearest a convex edge, from outside; inside, a point that near is nearest a face
    [InlineData(10.5, 10.5, 5, Out)]
    [InlineData(9.9, 9.8, 5, In)]
    // Nearest a vertex, from outside
    [InlineData(10.5, 10.5, 10.5, Out)]
    [InlineData(-1, -2, -3, Out)]
    // On a face
    [InlineData(5, 5, 10, On)]
    public void A_box_is_decided_by_its_nearest_boundary(double x, double y, double z, int expected) =>
        Assert.Equal(expected, SClassifier.ByNearestBoundary(Box(), new Point3D(x, y, z), 1e-7));

    [Theory]
    // Inside, nearest the concave edge along (5, 5, z) above z = 5: the sum of its faces' outward normals points away
    [InlineData(4.8, 4.8, 7.5, In)]
    // Inside, nearest the concave corner at (5, 5, 5)
    [InlineData(4.8, 4.8, 4.8, In)]
    // Outside, in the notch, nearest one of its faces
    [InlineData(7, 7, 7, Out)]
    [InlineData(5.2, 5.2, 7.5, Out)]
    public void A_notched_box_is_decided_at_its_concave_edges_and_corner(double x, double y, double z, int expected) =>
        Assert.Equal(expected, SClassifier.ByNearestBoundary(Notched(), new Point3D(x, y, z), 1e-7));

    [Theory]
    // A cone's curved side, its base, its apex
    [InlineData(0, 0, 5.5, In)]
    [InlineData(3, 0, 3, Out)]
    [InlineData(0, 0, 6.5, Out)]
    [InlineData(1, 0, 1, In)]
    public void A_cone_is_decided_by_its_nearest_boundary(double x, double y, double z, int expected) =>
        Assert.Equal(expected, SClassifier.ByNearestBoundary(Primitives.Cone(4, 0, 6).Value.Shape, new Point3D(x, y, z), 1e-7));

    [Fact]
    public void Its_answers_agree_with_the_classifier_where_lines_decide()
    {
        // Points on a grid through the notched box and round it: wherever the ray classifier decides, so does this
        Shape solid = Notched();
        var classifier = new SolidClassifier(solid);
        int checkedPoints = 0;
        for (double x = -1.3; x <= 11.5; x += 1.7)
        {
            for (double y = -0.9; y <= 11.5; y += 1.9)
            {
                for (double z = -1.1; z <= 11.5; z += 2.3)
                {
                    var p = new Point3D(x, y, z);
                    classifier.Perform(p, 1e-7);
                    Containment state = classifier.StateOrUnknown();
                    if (state is not (Containment.In or Containment.Out))
                    {
                        continue;
                    }
                    Assert.Equal(state == Containment.In ? In : Out, SClassifier.ByNearestBoundary(solid, p, 1e-7));
                    checkedPoints++;
                }
            }
        }
        Assert.True(checkedPoints > 300);
    }

    // The review of f7c483590: the winding number's mesh, a quarter of the point's distance from the boundary, grew as the
    // square of the size over the distance: 15.5 s and 722 MB for a point 3e-5 above a cone's apex, 151 s by an hourglass's
    // waist. A point that near is undecided at once; one a little further is decided by a mesh within the budget
    [Theory]
    [InlineData("cone", 3e-5)]
    [InlineData("cone", 1.7e-5)]
    [InlineData("hourglass", 2.2e-5)]
    public void A_point_very_near_where_no_normal_is_is_decided_or_undecided_within_a_budget(string name, double offset)
    {
        Shape solid = name == "cone"
            ? Primitives.Cone(4, 0, 6).Value.Shape
            : BooleanOperations.Fuse([Primitives.Cone(4, 0, 6).Value.Shape], [Primitives.Cone(0, 4, 6, new Frame3D(new Point3D(0, 0, 6), Direction3D.UnitZ)).Value.Shape]).Value.Shape;
        // Measured by what it allocates, not by the clock: 722 MB before
        long before = GC.GetAllocatedBytesForCurrentThread();
        int state = SClassifier.ByNearestBoundary(solid, new Point3D(offset, 0, 6 + (name == "cone" ? offset : 0)), 1e-7);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.True(allocated < 50_000_000, $"{allocated} bytes");
        Assert.True(state is 4 or 5, $"{state}");
    }

    // The review's bitten sphere: a point 3.9e-6 outside the sphere by its seam, where the sphere face's search put its foot
    // on the cut's edge, 1.43e-5 away; read IN by that edge's pseudo-normal. The edge's check of the foot leaves it OUT or
    // undecided, never IN
    [Fact]
    public void A_nearest_point_found_in_error_doesnt_decide()
    {
        Shape bitten = BooleanOperations.Cut([Primitives.Sphere(4).Value.Shape], [Primitives.Box(5, 5, 5).Value.Shape]).Value.Shape;
        int state = SClassifier.ByNearestBoundary(bitten, new Point3D(4.0000038907086735, -1.3784297707158712E-05, 2.032688256199527E-05), 1e-7);
        Assert.True(state is Out or 5, $"{state}");
    }
}
