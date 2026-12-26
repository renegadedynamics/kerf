// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The tests of what one check hands the next, run with nothing beside them: whether a check hands its work on is read from
/// the whole process's count of reports (<c>ScopeReports</c>, decision 3125), so a test elsewhere that reports meanwhile (a
/// box with no finite bound, a fit past its tolerance) rightly stops the hand-on these tests ask for.
/// </summary>
[CollectionDefinition(Name, DisableParallelization = true)]
public sealed class CountsReports
{
    public const string Name = "Work handed on where nothing reported";
}

/// <summary>
/// One operation's Boolean checks hand each other their faces' work inside the operation's scope (<see cref="BooleanChecks"/>,
/// decision 3124): a check takes what the one before it put back, the verdicts are those without the scope, and
/// nothing is held once the scope ends. Work that reported, or that another thread's or another setting's check would make
/// differently, is never handed on.
/// </summary>
[Collection(CountsReports.Name)]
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

        using (BooleanChecks.Use())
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
        using (BooleanChecks.Use())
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
        using BooleanChecks.Scope outer = BooleanChecks.Use();
        CheckWork work = BooleanChecks.ForACheck()!;
        using (BooleanChecks.Use())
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
    public void A_scope_flows_into_tasks_and_threads_started_in_it_and_ends_wherever_it_is_disposed()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        BooleanChecks.Scope scope = BooleanChecks.Use();
        CheckWork work = BooleanChecks.ForACheck()!;
        BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);

        // A thread started inside it is in it: its check takes what this one put back
        int taken = -1;
        CheckWork? seen = null;
        var inside = new Thread(() =>
        {
            seen = BooleanChecks.ForACheck();
            Reset();
            BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
            taken = FaceIntersectors.s_taken;
        });
        inside.Start();
        inside.Join();
        Assert.Same(work, seen);
        Assert.True(taken > 0, "the thread took nothing");

        // One whose flow didn't start inside it is outside it, and makes its own
        Thread outside;
        using (ExecutionContext.SuppressFlow())
        {
            outside = new Thread(() =>
            {
                seen = BooleanChecks.ForACheck();
                Reset();
                BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result);
                taken = FaceIntersectors.s_taken;
            });
            outside.Start();
        }
        outside.Join();
        Assert.Null(seen);
        Assert.Equal(0, taken);

        // Disposed on another thread, it ends everywhere and drops everything at once, and this flow can open another
        var disposer = new Thread(() => scope.Dispose());
        disposer.Start();
        disposer.Join();
        Assert.True(work.IsClosed);
        Assert.Equal((0, 0), work.Held);
        Assert.Null(BooleanChecks.ForACheck());
        using (BooleanChecks.Use())
        {
            Assert.NotNull(BooleanChecks.ForACheck());
            Assert.NotSame(work, BooleanChecks.ForACheck());
        }
    }

    // A rebuild's steps, as a client's would be: the checked Booleans, one after another on the same shapes, and what each
    // gives written out whole (the BREP text, every diagnostic), with each check's verdict
    private static string Rebuild(Shape plate, Shape[] pins, Shape result)
    {
        var text = new StringBuilder();
        void Write(Result<ShapeWithHistory<Shape>> made)
        {
            foreach (Diagnostic diagnostic in made.Diagnostics)
            {
                text.Append(diagnostic.Code).Append(": ").AppendLine(diagnostic.Message);
            }
            if (made.IsSuccess)
            {
                using var writer = new StringWriter();
                BrepTools.Write(made.Value.Shape, writer);
                text.AppendLine(writer.ToString());
            }
        }
        Write(BooleanOperations.Cut([plate], pins));
        Write(BooleanOperations.Cut([plate], pins));
        Write(BooleanOperations.Cut([plate], [pins[0], pins[1]]));
        text.AppendLine(BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message ?? "right");
        text.AppendLine(BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, plate)?.Message ?? "right");
        return text.ToString();
    }

    [Fact]
    public async Task Work_opened_round_an_awaited_task_is_reused_inside_it_and_the_results_are_those_without_a_scope()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        string alone = Rebuild(plate, pins, result);

        // As Swarf's evaluator does: a scope round the rebuild, whose steps run in tasks it awaits
        using (BooleanChecks.Use())
        {
            CheckWork work = BooleanChecks.ForACheck()!;
            (string shared, int taken, CheckWork? seen) = await Task.Run(() =>
            {
                Reset();
                string text = Rebuild(plate, pins, result);
                return (text, FaceIntersectors.s_taken + BooleanVolumes.FaceClassifiers.s_taken, BooleanChecks.ForACheck());
            });
            Assert.Same(work, seen);
            Assert.True(taken > 0, "the task took nothing");
            Assert.Equal(alone, shared);

            // After the await, wherever it resumed, the scope is still the one opened, and its work the task's last check's
            Assert.Same(work, BooleanChecks.ForACheck());
            Assert.True(work.Held.Intersectors > 0, "the task's checks put nothing back");
        }
        Assert.Null(BooleanChecks.ForACheck());
    }

    [Fact]
    public void Work_made_under_a_working_overlay_is_not_handed_on()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        Face frozen = plate.AllFaces()[0];
        Assert.True(CheckWork.Keepable(frozen));
        using (BooleanChecks.Use())
        {
            CheckWork work = BooleanChecks.ForACheck()!;
            var set = new FaceIntersectors(work);
            var classifiers = new BooleanVolumes.FaceClassifiers(work);
            // An overlay opened and closed within a check: what's made under it isn't kept, though the check starts and ends
            // outside one
            using (WorkingOverlay.Begin(plate))
            {
                Assert.False(CheckWork.Keepable(frozen));
                set.Of(frozen);
                classifiers.Of(frozen);
            }
            Assert.True(work.Fits());
            work.Keep(set.Keepable, classifiers.Keepable);
            Assert.Equal((0, 0), work.Held);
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

            using (BooleanChecks.Use())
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
    public void A_report_made_elsewhere_while_a_check_runs_stops_its_hand_on_and_changes_no_verdict()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        string? alone = BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message;
        using (BooleanChecks.Use())
        {
            CheckWork work = BooleanChecks.ForACheck()!;
            // The count is the process's (decision 3125): another thread reports once, while the check asks a face's box (the
            // hook only says when; no box is made unknown)
            int asked = 0;
            SolidExplorer.s_indexFrom = 1;
            CurveSurfaceIntersector.s_boxUnknown = _ =>
            {
                if (asked++ == 0)
                {
                    var elsewhere = new Thread(ScopeReports.Made);
                    elsewhere.Start();
                    elsewhere.Join();
                }
                return false;
            };
            try
            {
                Reset();
                Assert.Equal(alone, BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message);
            }
            finally
            {
                CurveSurfaceIntersector.s_boxUnknown = null;
                SolidExplorer.s_indexFrom = 0;
            }
            Assert.True(asked > 0, "no box was asked for");
            Assert.True(FaceIntersectors.s_made > 0, "the check made nothing");
            Assert.Equal((0, 0), work.Held);

            // With nothing reporting, the next check makes its own and hands it on
            Reset();
            Assert.Equal(alone, BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message);
            int made = FaceIntersectors.s_made;
            Assert.True(made > 0 && FaceIntersectors.s_taken == 0, $"made {made}, taken {FaceIntersectors.s_taken}");
            Reset();
            Assert.Equal(alone, BooleanVolumes.Check(BooleanKind.Cut, [plate], pins, result)?.Message);
            Assert.Equal((0, made), (FaceIntersectors.s_made, FaceIntersectors.s_taken));
        }
    }

    [Fact]
    public void A_check_under_other_settings_takes_nothing()
    {
        (Shape plate, Shape[] pins, Shape result) = Cut();
        var key = new ContextKey<int>("OperationClassifiersTests.Setting", 0);
        using (BooleanChecks.Use())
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

        using (BooleanChecks.Use())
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
        using (BooleanChecks.Use())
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
