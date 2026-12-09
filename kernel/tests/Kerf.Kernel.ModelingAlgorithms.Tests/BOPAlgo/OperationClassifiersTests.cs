// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// One operation's Boolean checks hand each other their faces' work inside the operation's scope (<see cref="BooleanChecks"/>,
/// decision 56201, placeholder): a check takes what the one before it put back, the verdicts are those without the scope, and
/// nothing is held once the scope ends. Work that reported, or that another thread's or another setting's check would make
/// differently, is never handed on.
/// </summary>
public class OperationClassifiersTests
{
    private static readonly BooleanOptions Unchecked = new() { CheckResult = false, Simplify = false };

    private static Shape Moved(Shape shape, double x, double y, double z) =>
        shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, z))));

    // A plate with holes and a boss, and what three pins cut from it leave: the result keeps most of the plate's faces (the
    // shapes of CheckClassifiersTests)
    private static (Shape Plate, Shape[] Pins, Shape Result) Cut()
    {
        Shape plate = Solid.Box(40, 30, 6).Value.Shape;
        for (int i = 0; i < 4; i++)
        {
            plate = plate.Cut(Moved(Solid.Cylinder(2, 10).Value.Shape, 6 + 9 * i, 8, -2)).Value.Shape;
        }
        plate = plate.Fuse(Moved(Solid.Cylinder(5, 6).Value.Shape, 20, 20, 6)).Value.Shape;
        Shape[] pins = [Moved(Solid.Cylinder(1.5, 20).Value.Shape, 8, 22, -5), Moved(Solid.Cylinder(1.5, 20).Value.Shape, 32, 22, -5),
                        Moved(Solid.Sphere(3).Value.Shape, 20, 20, 12)];
        Shape result = BooleanOperations.Cut([plate], pins, Unchecked).Value.Shape;
        return (plate, pins, result);
    }

    // A plate and a pocket flush with its top, whose check asks 2D classifiers of faces (CheckClassifiersTests' second case)
    private static (Shape Plate, Shape Pocket, Shape Result) Pocket()
    {
        Shape plate = Solid.Box(40, 30, 6).Value.Shape;
        Shape pocket = Moved(Solid.Box(10, 8, 3).Value.Shape, 5, 5, 3);
        return (plate, pocket, BooleanOperations.Cut([plate], [pocket], Unchecked).Value.Shape);
    }

    private static void Reset()
    {
        FaceIntersectors.s_made = FaceIntersectors.s_shared = FaceIntersectors.s_taken = 0;
        BooleanVolumes.FaceClassifiers.s_made = BooleanVolumes.FaceClassifiers.s_shared = BooleanVolumes.FaceClassifiers.s_taken = 0;
    }

    [Fact]
    public void A_check_in_a_scope_takes_what_the_one_before_it_built_and_says_the_same()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        (Shape blank, Shape pocket, Shape pocketed) = Pocket();
        Assert.True(plate.TShape() is { IsFrozen: true } && result.TShape() is { IsFrozen: true }, "the shapes are frozen");
        string? alone = BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message;
        string? aloneFlush = BooleanVolumes.Check(BooleanKind.Cut, [blank], [pocket], pocketed)?.Message;

        using (BooleanChecks.Share())
        {
            Reset();
            Assert.Equal(alone, BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message);
            int made = FaceIntersectors.s_made;
            Assert.True(made > 0 && FaceIntersectors.s_taken == 0, $"made {made}, taken {FaceIntersectors.s_taken}");

            // The same check again: every face's intersector is the first one's
            Reset();
            Assert.Equal(alone, BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message);
            Assert.Equal(0, FaceIntersectors.s_made);
            Assert.Equal(made, FaceIntersectors.s_taken);

            // And the 2D classifiers: the flush pocket's check asks them, then again
            Reset();
            Assert.Equal(aloneFlush, BooleanVolumes.Check(BooleanKind.Cut, [blank], [pocket], pocketed)?.Message);
            int made2D = BooleanVolumes.FaceClassifiers.s_made;
            Assert.True(made2D > 0, "no 2D classifier was made");
            Reset();
            Assert.Equal(aloneFlush, BooleanVolumes.Check(BooleanKind.Cut, [blank], [pocket], pocketed)?.Message);
            Assert.Equal(0, BooleanVolumes.FaceClassifiers.s_made);
            Assert.Equal(made2D, BooleanVolumes.FaceClassifiers.s_taken);
        }
    }

    [Fact]
    public void Outside_a_scope_a_check_takes_nothing()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        Assert.Null(BooleanChecks.ForACheck());
        Reset();
        BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
        int made = FaceIntersectors.s_made;
        Reset();
        BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
        Assert.Equal(made, FaceIntersectors.s_made);
        Assert.Equal(0, FaceIntersectors.s_taken);
        Assert.Equal(0, BooleanVolumes.FaceClassifiers.s_taken);
    }

    [Fact]
    public void Nothing_is_held_once_the_scope_ends()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        CheckWork work;
        using (BooleanChecks.Share())
        {
            work = BooleanChecks.ForACheck()!;
            Assert.NotNull(work);
            BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
            Assert.True(work.Held.Intersectors > 0, "the check put nothing back");
        }
        Assert.True(work.IsClosed);
        Assert.Equal((0, 0), work.Held);
        Assert.Null(BooleanChecks.ForACheck());

        // A check after it takes nothing, and puts nothing back in the scope that ended
        Reset();
        BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
        Assert.Equal(0, FaceIntersectors.s_taken);
        work.Keep(new FaceIntersectors(work).Keepable, new BooleanVolumes.FaceClassifiers().Keepable);
        Assert.Equal((0, 0), work.Held);
    }

    [Fact]
    public void A_scope_opened_inside_another_is_part_of_it_and_ends_with_it()
    {
        using BooleanChecks.Scope outer = BooleanChecks.Share();
        CheckWork work = BooleanChecks.ForACheck()!;
        using (BooleanChecks.Share())
        {
            Assert.Same(work, BooleanChecks.ForACheck());
        }
        Assert.Same(work, BooleanChecks.ForACheck());
        Assert.False(work.IsClosed);
        outer.Dispose();
        Assert.True(work.IsClosed);
        Assert.Null(BooleanChecks.ForACheck());
    }

    [Fact]
    public void A_scope_is_its_threads_and_ends_wherever_it_is_disposed()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        BooleanChecks.Scope scope = BooleanChecks.Share();
        CheckWork work = BooleanChecks.ForACheck()!;
        BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);

        // Another thread is outside it: its check takes nothing and makes its own
        int taken = -1;
        var other = new Thread(() =>
        {
            Assert.Null(BooleanChecks.ForACheck());
            Reset();
            BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
            taken = FaceIntersectors.s_taken;
        });
        other.Start();
        other.Join();
        Assert.Equal(0, taken);

        // Disposed on another thread, it drops everything at once, and this thread is out of it and can open another
        var disposer = new Thread(() => scope.Dispose());
        disposer.Start();
        disposer.Join();
        Assert.True(work.IsClosed);
        Assert.Equal((0, 0), work.Held);
        Assert.Null(BooleanChecks.ForACheck());
        using (BooleanChecks.Share())
        {
            Assert.NotNull(BooleanChecks.ForACheck());
            Assert.NotSame(work, BooleanChecks.ForACheck());
        }
    }

    [Fact]
    public void Work_made_while_something_was_reported_is_not_handed_on_and_the_next_check_reports_it_again()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        // Every face's box falls back to the whole space when its intersector first works it out, which is reported
        // (decision 2977); the face index asks every face's box, so the check's lines read them
        SolidExplorer.s_indexFrom = 1;
        CurveSurfaceIntersector.s_boxUnknown = _ => true;
        try
        {
            string? alone;
            int reportedAlone;
            using (BoxFallbacks.Scope boxes = BoxFallbacks.Watch())
            {
                alone = BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message;
                reportedAlone = boxes.Recorded.Count;
            }
            Assert.True(reportedAlone > 0, "no box fell back");

            using (BooleanChecks.Share())
            {
                CheckWork work = BooleanChecks.ForACheck()!;
                for (int i = 0; i < 2; i++)
                {
                    using BoxFallbacks.Scope boxes = BoxFallbacks.Watch();
                    Reset();
                    Assert.Equal(alone, BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message);
                    // Each check reports what a check alone reports: none was given work that reported
                    Assert.Equal(reportedAlone, boxes.Recorded.Count);
                    Assert.Equal(0, FaceIntersectors.s_taken);
                    Assert.Equal((0, 0), work.Held);
                }
            }
        }
        finally
        {
            CurveSurfaceIntersector.s_boxUnknown = null;
            SolidExplorer.s_indexFrom = 0;
        }
    }

    [Fact]
    public void A_check_under_other_settings_takes_nothing()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        var key = new ContextKey<int>("OperationClassifiersTests.Setting", 0);
        using (BooleanChecks.Share())
        {
            BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
            using (OperationContext.Begin(key, 1))
            {
                Assert.Null(BooleanChecks.ForACheck());
                Reset();
                BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
                Assert.Equal(0, FaceIntersectors.s_taken);
            }
            // Back under the settings the work was made under, it's taken
            Reset();
            BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
            Assert.True(FaceIntersectors.s_taken > 0, "nothing was taken");
        }
    }

    [Fact]
    public void Work_of_a_face_that_isnt_frozen_is_not_handed_on()
    {
        (Shape plate, _, _) = Cut();
        Face frozen = plate.AllFaces()[0];
        var builder = new BrepBuilder();
        Face loose = new();
        builder.MakeFace(ref loose, Tool.Surface(frozen)!, Precision.Confusion());
        Assert.False(loose.TShape()!.IsFrozen);
        Assert.False(CheckWork.Keepable(loose));
        Assert.True(CheckWork.Keepable(frozen));

        using (BooleanChecks.Share())
        {
            CheckWork work = BooleanChecks.ForACheck()!;
            var set = new FaceIntersectors(work);
            set.Of(loose);
            set.Of(frozen);
            var classifiers = new BooleanVolumes.FaceClassifiers(work);
            classifiers.Of(loose);
            work.Keep(set.Keepable, classifiers.Keepable);
            Assert.Equal((1, 0), work.Held);
            Assert.Null(work.Take(loose));
            Assert.NotNull(work.Take(frozen));
            Assert.Equal((0, 0), work.Held);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Verdicts_in_a_scope_are_those_outside_it_in_any_order(bool backwards)
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        (Shape blank, Shape pocket, Shape pocketed) = Pocket();
        // Right results, and wrong ones: the plate itself for its cut, the pocket's blank for its cut, the plate for a common
        (BooleanKind Rule, Shape[] Arguments, Shape[] Tools, Shape Result)[] checks =
        [
            (BooleanKind.Cut, [plate], pins, result),
            (BooleanKind.Cut, [plate], pins, plate),
            (BooleanKind.Cut, [blank], [pocket], pocketed),
            (BooleanKind.Cut, [blank], [pocket], blank),
            (BooleanKind.Intersect, [plate], [pins[2]], plate),
            (BooleanKind.Cut, [plate], [pins[0]], result),
        ];
        if (backwards)
        {
            Array.Reverse(checks);
        }
        string?[] alone = [.. checks.Select(c => BooleanVolumes.Check(c.Rule, c.Arguments, c.Tools, c.Result)?.Message)];
        Assert.Contains(alone, m => m is null);
        Assert.Contains(alone, m => m is not null);
        using (BooleanChecks.Share())
        {
            Reset();
            for (int round = 0; round < 2; round++)
            {
                Assert.Equal(alone, checks.Select(c => BooleanVolumes.Check(c.Rule, c.Arguments, c.Tools, c.Result)?.Message));
            }
            Assert.True(FaceIntersectors.s_taken > 0, "nothing was taken");
        }
    }
}
