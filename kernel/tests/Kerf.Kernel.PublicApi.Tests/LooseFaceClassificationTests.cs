// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A point on a face no shell holds (decision 89201): <c>IsOnFace</c> and <c>ClassifyPoint</c> read its distance from the
/// face against the tolerance asked. OCCT's solid classifier walks only shells' faces, so before 0.12 a point more than 1e-12
/// off a loose face was off it, whatever the tolerance.
/// </summary>
public class LooseFaceClassificationTests
{
    private static Solid Cylinder() => Primitives.Cylinder(10, 20).Value.Shape;

    private static Face Side(Solid solid) =>
        solid.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s.Kind == SurfaceKind.Cylinder);

    private static Point3D Off(double by) => new((10 + by) * Math.Cos(0.7), (10 + by) * Math.Sin(0.7), 3);

    [Fact]
    public void A_point_a_billionth_off_a_cylindrical_face_is_on_it_at_any_tolerance_past_that()
    {
        Face side = Side(Cylinder());
        foreach (double tolerance in new[] { 1e-7, 1e-6, 1e-3 })
        {
            Assert.True(side.IsOnFace(Off(1e-9), tolerance).Value);
            Assert.True(side.IsOnFace(Off(-1e-9), tolerance).Value);
            Assert.Equal(Containment.On, side.ClassifyPoint(Off(1e-9), tolerance).Value);
        }

        // Off it by more than the tolerance: off, and outside a face, which bounds nothing
        Assert.False(side.IsOnFace(Off(1e-5), 1e-6).Value);
        Assert.Equal(Containment.Out, side.ClassifyPoint(Off(1e-5), 1e-6).Value);
        Assert.Equal(Containment.Out, side.ClassifyPoint(Off(-1e-5), 1e-6).Value);
    }

    [Fact]
    public void A_flat_face_takes_the_tolerance_asked_and_its_hole_is_off_it()
    {
        Solid box = Primitives.Box(10, 10, 10).Value.Shape;
        Solid hole = Primitives.Cylinder(2, 20, new Frame3D(new Point3D(5, 5, -5), Direction3D.UnitZ)).Value.Shape;
        Shape holed = box.Cut(hole).Value.Shape;
        Face top = holed.AllFaces().Where(f => f.TryGetSurface(out Surface? s) && s.Kind == SurfaceKind.Plane)
                        .OrderBy(f => f.CenterOfArea().Value.Z).Last();

        Assert.True(top.IsOnFace(new Point3D(1, 2, 10 + 1e-9), 1e-7).Value);
        Assert.True(top.IsOnFace(new Point3D(1, 2, 10 + 5e-3), 1e-2).Value);
        Assert.False(top.IsOnFace(new Point3D(1, 2, 10 + 5e-3), 1e-3).Value);
        // In the hole, a millimetre from its rim: off; within the tolerance of the rim, beside it: on
        Assert.False(top.IsOnFace(new Point3D(5, 5, 10), 1e-6).Value);
        Assert.False(top.IsOnFace(new Point3D(5, 6, 10), 1e-6).Value);
        Assert.True(top.IsOnFace(new Point3D(5, 7 - 5e-7, 10), 1e-6).Value);
        Assert.False(top.IsOnFace(new Point3D(5, 7 - 5e-6, 10), 1e-6).Value);
    }

    [Fact]
    public void A_point_just_across_a_seam_is_on_the_face()
    {
        Face side = Side(Cylinder());
        foreach (double angle in new[] { 1e-8, -1e-8, 3e-8, -3e-8, 1e-6, -1e-6 })
        {
            double r = 10 + 5e-8;
            Assert.True(side.IsOnFace(new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 2), 1e-7).Value);
        }
    }

    [Fact]
    public void A_compound_s_loose_face_is_tested_beside_its_solid_and_a_solid_or_shell_is_as_before()
    {
        Solid cylinder = Cylinder();
        Face side = Side(cylinder);
        Face away = Side(Primitives.Cylinder(10, 20, new Frame3D(new Point3D(100, 0, 0), Direction3D.UnitZ)).Value.Shape);
        Compound both = Compound.Create([cylinder, away]);
        Point3D nearAway = new(100 + (10 + 1e-9) * Math.Cos(0.7), (10 + 1e-9) * Math.Sin(0.7), 3);

        Assert.True(both.IsOnFace(nearAway, 1e-6).Value);
        Assert.Equal(Containment.On, both.ClassifyPoint(nearAway, 1e-6).Value);
        Assert.True(both.IsOnFace(Off(1e-9), 1e-6).Value);
        Assert.Equal(Containment.In, both.ClassifyPoint(new Point3D(0, 0, 3), 1e-6).Value);
        Assert.Equal(Containment.Out, both.ClassifyPoint(new Point3D(50, 0, 3), 1e-6).Value);

        // The solid and a shell of the face: the classifier's, as before
        Assert.True(cylinder.IsOnFace(Off(1e-9)).Value);
        Assert.Equal(Containment.In, cylinder.ClassifyPoint(Off(-1e-3)).Value);
        Assert.True(Shell.Create([side]).IsOnFace(Off(1e-9)).Value);
    }

    [Fact]
    public void An_infinite_tolerance_holds_every_point_a_negative_one_none_and_a_NaN_one_is_refused()
    {
        Face side = Side(Cylinder());
        Assert.True(side.IsOnFace(new Point3D(1e6, -3, 2), double.PositiveInfinity).Value);
        Assert.False(side.IsOnFace(Off(1e-9), -1).Value);
        // Still on within an edge's own tolerance of it: a point of the top rim
        Assert.True(side.IsOnFace(new Point3D(10 * Math.Cos(0.7), 10 * Math.Sin(0.7), 20), -1).Value);
        Assert.ThrowsAny<ArgumentException>(() => side.IsOnFace(Off(1e-9), double.NaN));
    }
}
