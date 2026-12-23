// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The volume check keeps a frozen shape's volume with its TShape (unit 12Y), in the TShape's own frame (decision 3020): what it
/// gives back must be the bits a fresh integration of the TShape at no placement gives, signed by the orientation, for any
/// rigid placement; a placement with a scale or a mirror is measured as placed. Whoever measures a shape at no placement with
/// the default options reads and keeps the same figure (perf finding 5a).
/// </summary>
public class BooleanVolumeKeptTests
{
    private static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    private static Shape Moved(Shape shape, double x, double y, double z) =>
        shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, z))));

    private static Shape Placed(Shape shape, Transform3D transform) => shape.MovedAsPlacement(new Placement(transform));

    private static long Bits(double value) => BitConverter.DoubleToInt64Bits(value);

    // What the check takes for the shape, nothing kept: the TShape at no placement, forward, integrated now, signed; or, for a
    // placement with a scale or a mirror, the shape as placed
    private static double Fresh(Shape shape)
    {
        if (shape.Placement.Transform.ScaleFactor == 1.0 && shape.Orientation is Orientation.Forward or Orientation.Reversed)
        {
            double home = FreshAsPlaced(shape.Located(new Placement()).Oriented(Orientation.Forward));
            return shape.Orientation == Orientation.Reversed ? -home : home;
        }
        return FreshAsPlaced(shape);
    }

    // Integrated now, as placed, never read from the table
    private static double FreshAsPlaced(Shape shape) => MeasureOperations.IntegratedVolume(shape, Measured);

    private static void Same(Shape shape)
    {
        double fresh = Fresh(shape);
        // The first measures and keeps it, or reads what was kept, and the second reads it back
        Assert.Equal(Bits(fresh), Bits(BooleanVolumes.VolumeOf(shape)));
        Assert.Equal(Bits(fresh), Bits(BooleanVolumes.VolumeOf(shape)));
    }

    // A B-spline solid, whose volume is integrated adaptively and confirmed, as the perf repros' are
    private static Shape Spline(Shape shape) => TestShapes.Frozen(new Kerf.Engine.Construction.Api.NurbsConvert(shape).Shape());

    [Fact]
    public void A_chain_of_cuts_reads_back_the_bits_it_measured()
    {
        Shape plate = Solid.Box(60, 40, 6).Value.Shape;
        Same(plate);
        for (int i = 0; i < 6; i++)
        {
            Shape hole = Moved(Solid.Cylinder(2.5 + i * 0.25, 10).Value.Shape, 6 + 9 * i, 12 + 2 * i, -2);
            Shape cut = plate.Cut(hole).Value.Shape;
            // The check measured the cut, and the next one measures it again as its object
            Same(cut);
            Same(hole);
            plate = cut;
        }
    }

    [Fact]
    public void Moved_and_turned_copies_read_the_figure_of_their_own_frame()
    {
        Shape torus = Spline(Primitives.Torus(6, 1.5).Value.Shape);
        double home = Fresh(torus);
        int measured = KeptVolumes.s_measured;
        Transform3D[] motions =
        [
            new Transform3D().WithTranslation(new Vector3D(3, 0, 0)),
            new Transform3D().WithTranslation(new Vector3D(1e3, -17.734, 7.5)),
            new Transform3D().WithRotation(new Axis3D(Point3D.Origin, Direction3D.UnitZ), Math.PI / 2),
            new Transform3D().WithRotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(1, 1, 0)), 0.576) * new Transform3D().WithTranslation(new Vector3D(0, 0, 40)),
            new Transform3D().WithRotation(new Axis3D(Point3D.Origin, Direction3D.UnitX), 33 * Math.PI / 180),
        ];
        foreach (Transform3D motion in motions)
        {
            Shape moved = Placed(torus, motion);
            Assert.Equal(Bits(home), Bits(BooleanVolumes.VolumeOf(moved)));
            Assert.Equal(Bits(-home), Bits(BooleanVolumes.VolumeOf(moved.Reversed())));
        }
        Assert.Equal(Bits(home), Bits(BooleanVolumes.VolumeOf(torus)));
        Assert.Equal(Bits(-home), Bits(BooleanVolumes.VolumeOf(torus.Reversed())));
        // Measured once, at home, for every copy
        Assert.Equal(1, KeptVolumes.s_measured - measured);
        // As placed, the integration differs from home's by its rounding at most: the figure kept is a volume of the copy
        foreach (Transform3D motion in motions)
        {
            Assert.Equal(home, FreshAsPlaced(Placed(torus, motion)), 1e-12 * Math.Abs(home));
        }
    }

    // A placement with a scale is refused (Shape.Moved), so a mirror is the placement that isn't a motion
    [Fact]
    public void Mirrored_copies_are_measured_as_placed()
    {
        Shape cylinder = Spline(Primitives.Cylinder(3, 7).Value.Shape);
        double home = Fresh(cylinder);
        Shape mirrored = Placed(cylinder, new Transform3D().WithMirror(new Frame3D(new Point3D(5, 0, 0), Direction3D.UnitX)));
        Shape turned = Placed(cylinder, new Transform3D().WithMirror(new Axis3D(new Point3D(0, 1, 0), Direction3D.UnitY)));
        Assert.Equal(-1.0, mirrored.Placement.Transform.ScaleFactor);
        Assert.Equal(Bits(home), Bits(BooleanVolumes.VolumeOf(cylinder)));
        int measured = KeptVolumes.s_measured;
        foreach (Shape placed in new[] { mirrored, mirrored.Reversed(), mirrored, turned })
        {
            double fresh = FreshAsPlaced(placed);
            Assert.Equal(Bits(fresh), Bits(BooleanVolumes.VolumeOf(placed)));
            Assert.Equal(Bits(fresh), Bits(BooleanVolumes.VolumeOf(placed)));
        }
        // Each mirrored placement measured once and kept as placed, as before; a half turn about an axis, which the transform
        // may hold as a motion, reads the home figure
        Assert.Equal(turned.Placement.Transform.ScaleFactor == 1.0 ? 2 : 3, KeptVolumes.s_measured - measured);
    }

    [Fact]
    public void A_shape_made_from_another_or_not_frozen_is_measured_for_itself()
    {
        Shape box = Spline(Primitives.Box(10, 7, 4).Value.Shape);
        double before = BooleanVolumes.VolumeOf(box);
        // A Boolean of it is another TShape, measured for itself
        Shape cut = box.Cut(Primitives.Cylinder(2, 10).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(5, 3.5, -2))))).Value.Shape;
        Assert.NotEqual(Bits(before), Bits(BooleanVolumes.VolumeOf(cut)));
        Assert.Equal(Bits(Fresh(cut)), Bits(BooleanVolumes.VolumeOf(cut)));
        // One not frozen, which an algorithm may still change, is never kept
        Shape open = TestCopies.ExactCopyForWrite(box, out _);
        Assert.False(TestCopies.HoldsFrozen(open));
        int measured = KeptVolumes.s_measured, read = KeptVolumes.s_read;
        Assert.Equal(Bits(Fresh(open)), Bits(BooleanVolumes.VolumeOf(open)));
        Assert.Equal(Bits(Fresh(open)), Bits(open.IntegrateVolume(Measured).Value));
        Assert.Equal(measured, KeptVolumes.s_measured);
        Assert.Equal(read, KeptVolumes.s_read);
    }

    [Fact]
    public void Measuring_a_shape_at_home_reads_and_keeps_what_the_check_does()
    {
        Shape sphere = Spline(Primitives.Sphere(5).Value.Shape);
        double fresh = FreshAsPlaced(sphere);
        int measured = KeptVolumes.s_measured, read = KeptVolumes.s_read;
        // The public measure keeps it, the check reads it, and the public measure reads it again
        Assert.Equal(Bits(fresh), Bits(sphere.IntegrateVolume(Measured).Value));
        Assert.Equal(Bits(fresh), Bits(BooleanVolumes.VolumeOf(sphere)));
        Assert.Equal(Bits(fresh), Bits(sphere.IntegrateVolume().Value));
        Assert.Equal(1, KeptVolumes.s_measured - measured);
        Assert.Equal(2, KeptVolumes.s_read - read);
        // Other options, threads asked for, and a shape placed or reversed, are integrated as they are
        Assert.Equal(Bits(fresh), Bits(sphere.IntegrateVolume(Measured with { ParallelVolumes = true }).Value));
        Assert.Equal(Bits(FreshAsPlaced(sphere.Reversed())), Bits(sphere.Reversed().IntegrateVolume(Measured).Value));
        Shape up = Moved(sphere, 0, 0, 3);
        Assert.Equal(Bits(FreshAsPlaced(up)), Bits(up.IntegrateVolume(Measured).Value));
        _ = sphere.IntegrateVolume(new MassOptions { Tolerance = 1e-7 }).Value;
        Assert.Equal(1, KeptVolumes.s_measured - measured);
        Assert.Equal(2, KeptVolumes.s_read - read);
    }

    [Fact]
    public void Threads_measuring_copies_at_once_get_the_same_bits()
    {
        Shape torus = Spline(Primitives.Torus(8, 2).Value.Shape);
        double fresh = Fresh(torus);
        var figures = new double[64];
        Parallel.For(0, figures.Length, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i =>
        {
            Shape copy = Placed(torus, new Transform3D().WithRotation(new Axis3D(Point3D.Origin, Direction3D.UnitZ), 0.1 * i)
                                       * new Transform3D().WithTranslation(new Vector3D(i, -i, 2 * i)));
            figures[i] = BooleanVolumes.VolumeOf(i % 2 == 0 ? copy : copy.Reversed()) * (i % 2 == 0 ? 1 : -1);
        });
        Assert.All(figures, figure => Assert.Equal(Bits(fresh), Bits(figure)));
    }

    // A figure whose integration kept a fit past its tolerance is that call's, with its warning, and isn't kept: whoever asks
    // again measures it again, and is warned too (decision 3010); one whose integration warned of nothing is kept
    [Fact]
    public void A_figure_whose_integration_kept_an_inexact_fit_is_not_kept()
    {
        Shape box = Primitives.Box(4, 5, 6).Value.Shape;
        Assert.True(box.TShape() is { IsFrozen: true });
        static double Inexact(Shape s, MassOptions? o)
        {
            InexactFits.Report(1, 0.1, "a test's fit");
            return 120;
        }

        for (int i = 0; i < 2; i++)
        {
            int measured = KeptVolumes.s_measured, read = KeptVolumes.s_read;
            using InexactFits.Scope fits = InexactFits.Watch();
            Assert.Equal(120, KeptVolumes.AtHome(box, KeptVolumes.Options, Inexact));
            Assert.Equal(1, KeptVolumes.s_measured - measured);
            Assert.Equal(0, KeptVolumes.s_read - read);
            Assert.Equal(1, fits.Recorded.Count);
        }

        using (InexactFits.Scope quiet = InexactFits.Watch())
        {
            int measured = KeptVolumes.s_measured;
            Assert.Equal(120, KeptVolumes.AtHome(box, KeptVolumes.Options, static (_, _) => 120));
            Assert.Equal(120, KeptVolumes.AtHome(box, KeptVolumes.Options, Inexact));
            Assert.Equal(1, KeptVolumes.s_measured - measured);
            Assert.Equal(0, quiet.Recorded.Count);
        }
    }
}
