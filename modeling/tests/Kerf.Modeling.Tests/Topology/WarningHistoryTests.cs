using System.Runtime.CompilerServices;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// An object's warnings as the tree of the steps that made it (<see cref="WarningHistory"/>, decision 3032): its own step's,
/// then its inputs' records, each step once, flattened earlier first by <see cref="ModelShape.Warnings"/>; linked by record,
/// never by input object.
/// </summary>
public class WarningHistoryTests
{
    private static readonly DiagnosticCode Step = new("test.step");

    // A step that takes in its input (reads its shape), warns naming a face of it, and makes a part of it moved along
    private static Part Next(Part input, int n) =>
        Failures.Try(() =>
        {
            Shape shape = input.Shape;
            WarningLog.Raise(Diagnostic.Warning(Step, $"step {n}").WithShapes(shape.Faces()[0]));
            return new Part(shape.Moved(Placement.Translation(1, 0, 0)));
        }).Value;

    // A step that warns of nothing
    private static Part Quiet(Part input) =>
        Failures.Try(() => new Part(input.Shape.Moved(Placement.Translation(0, 1, 0)))).Value;

    [Fact]
    public void A_chains_warnings_are_each_steps_once_earlier_first()
    {
        Part part = new Box(1, 1, 1);
        for (int n = 1; n <= 5; n++)
            part = Next(part, n);
        Assert.Equal(["step 1", "step 2", "step 3", "step 4", "step 5"], part.Warnings.Select(d => d.Message));
        Assert.Equal(["step 5"], part.WarningHistory.Own.Select(d => d.Message));
        Assert.Equal(["step 4"], Assert.Single(part.WarningHistory.Inputs).Own.Select(d => d.Message));
    }

    [Fact]
    public void A_step_that_warns_of_nothing_owns_nothing_and_carries_its_inputs_history()
    {
        // Its own warnings are none, as its result's are: the input's stay the input's (the owner's Q8), so a caller listing
        // each step's own repeats nothing
        Part warned = Next(new Box(1, 1, 1), 1);
        Part moved = Quiet(warned);
        Assert.Empty(moved.WarningHistory.Own);
        Assert.Same(warned.WarningHistory, Assert.Single(moved.WarningHistory.Inputs));
        Assert.Equal<Diagnostic>(warned.Warnings, moved.Warnings);
        // Quiet steps in a row don't nest: each is one record over the step that warned
        Part again = Quiet(Quiet(moved));
        Assert.Empty(again.WarningHistory.Own);
        Assert.Same(warned.WarningHistory, Assert.Single(again.WarningHistory.Inputs));
        // A chain that never warned stores nothing
        Assert.Same(WarningHistory.None, Quiet(new Box(1, 1, 1)).WarningHistory);
        Assert.Empty(new Box(1, 1, 1).Warnings);
    }

    [Fact]
    public void An_operator_or_constructor_owns_none_of_its_inputs_warnings()
    {
        // Review 2's N2: the operators and shorthands make their object in its constructor's step, whose own warnings are
        // the step's alone; a quiet Boolean of a warned part owns nothing, and carries the part's as its input's (a move is a
        // copy, which keeps the part's history as it is)
        Part warned = Next(new Box(1, 1, 1), 1);
        foreach (var (name, made) in new (string, ModelShape)[]
                 {
                     ("joined", warned + new Box(1, 1, 1).Moved(Placement.Translation(0.5, 0, 0))),
                     ("cut", warned - new Box(0.2, 0.2, 5)),
                     ("scaled", warned.Scaled(2)),
                 })
        {
            Assert.True(made.WarningHistory.Own.IsEmpty, $"{name}: owns {string.Join(", ", made.WarningHistory.Own)}");
            Assert.Equal<Diagnostic>(warned.Warnings, made.Warnings);
        }
        // An object's constructor that takes another in, its own step outermost: a slot round a warned line owns nothing
        var line = Failures.Try<Curve>(() =>
        {
            WarningLog.Raise(Step, "the line's");
            return new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0));
        }).Value;
        var slot = new SlotCurve(line, 2);
        Assert.True(slot.WarningHistory.Own.IsEmpty, $"the slot owns {string.Join(", ", slot.WarningHistory.Own)}");
        Assert.Equal<Diagnostic>(line.Warnings, slot.Warnings);
    }

    [Fact]
    public void A_step_two_inputs_share_is_flattened_once()
    {
        // A diamond: two parts made from one warned part, joined. The shared step's warning is once in the flattened list,
        // and the tree has it under each
        Part root = Next(new Box(1, 1, 1), 0);
        Part left = Next(root, 1), right = Next(root, 2);
        Part joined = left + right;
        Assert.Equal(["step 0", "step 1", "step 2"], joined.Warnings.Select(d => d.Message));
        Assert.Equal(2, joined.WarningHistory.Inputs.Length);
        Assert.All(joined.WarningHistory.Inputs, i => Assert.Same(root.WarningHistory, Assert.Single(i.Inputs)));
    }

    [Fact]
    public void A_result_and_its_object_agree()
    {
        Part root = Next(new Box(1, 1, 1), 0);
        var made = Failures.Try(() =>
        {
            Shape shape = root.Shape;
            WarningLog.Raise(Step, "mine");
            return new Part(shape);
        });
        Assert.Equal<Diagnostic>(made.Diagnostics, made.Value.WarningHistory.Own);
        Assert.Equal(["step 0", "mine"], made.Value.Warnings.Select(d => d.Message));
    }

    [Fact]
    public void A_copy_keeps_its_warnings_and_equality_ignores_them()
    {
        Part warned = Next(new Box(1, 1, 1), 1);
        Assert.Equal(["step 1"], warned.Moved(Placement.Translation(0, 0, 5)).Warnings.Select(d => d.Message));
        Assert.Equal(["step 1"], Operations.Scale(warned, 2).Warnings.Select(d => d.Message));
        Assert.Equal(["step 1"], Operations.Mirror(warned, Frame3D.XZ).Warnings.Select(d => d.Message));
        Assert.Equal(warned, warned.WithWarnings(null));
    }

    // The tree links records, never input objects: an input no longer held is collected while what was made from it lives
    [Fact]
    public void An_input_object_isnt_kept_alive_by_what_was_made_from_it()
    {
        var (made, input) = MadeFromAnInput();
        for (int i = 0; i < 3 && input.IsAlive; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }
        Assert.False(input.IsAlive);
        Assert.Equal(["step 1", "step 2"], made.Warnings.Select(d => d.Message));
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Part Made, WeakReference Input) MadeFromAnInput()
    {
        Part input = Next(new Box(1, 1, 1), 1);
        return (Next(input, 2), new WeakReference(input));
    }

    // Swarf's request 78, decision 91056: a carried warning is the same Diagnostic instance on every object that carries it,
    // and on the result of the step that raised it, so a caller may tell "the same warning" by reference
    [Fact]
    public void A_carried_warning_is_the_same_instance_on_every_object()
    {
        Result<Part> made = Failures.Try(() =>
        {
            Shape shape = new Box(1, 1, 1).Shape;
            WarningLog.Raise(Diagnostic.Warning(Step, "the first").WithShapes(shape.Faces()[0]));
            return new Part(shape);
        });
        Diagnostic first = Assert.Single(made.Diagnostics);
        Part warned = made.Value;
        Assert.Same(first, Assert.Single(warned.WarningHistory.Own));
        Assert.Same(first, Assert.Single(warned.Warnings));
        // Through quiet steps, operators, shorthands, a Boolean and an operation inside another step
        Part nested = Failures.Try(() => Quiet(warned)).Value;
        foreach (var (name, later) in new (string, ModelShape)[]
                 {
                     ("quiet", Quiet(warned)),
                     ("quiet twice", Quiet(Quiet(warned))),
                     ("joined", warned + new Box(1, 1, 1).Moved(Placement.Translation(0.5, 0, 0))),
                     ("cut", warned - new Box(0.2, 0.2, 5)),
                     ("scaled", warned.Scaled(2)),
                     ("moved", warned.Moved(Placement.Translation(3, 0, 0))),
                     ("nested", nested),
                     ("after a later warning", Next(warned, 2)),
                 })
            Assert.True(ReferenceEquals(first, Assert.Single(later.Warnings, d => d.Message == "the first")), name);
        // A later step that raises one alike raises its own, a new instance: that step's warning, not a copy of the first
        Part again = Failures.Try(() =>
        {
            Shape shape = warned.Shape;
            WarningLog.Raise(Diagnostic.Warning(Step, "the first").WithShapes(shape.Faces()[0]));
            return new Part(shape);
        }).Value;
        Assert.NotSame(first, Assert.Single(again.WarningHistory.Own));
    }

    // Decision 91055: an info needs no attention, so with no step to carry it it is never thrown, as a warning is (3031);
    // where a step runs it is carried as a warning is
    [Fact]
    public void An_info_with_nowhere_to_go_is_not_thrown_but_a_warning_beside_it_is()
    {
        var info = Diagnostic.Info(Step, "worth knowing");
        WarningLog.Raise(info);
        Assert.Equal(7, Failures.Uncarried(() => { WarningLog.Raise(info); return 7; }));
        // Beside a warning, the warning alone is thrown, as an error
        var thrown = Assert.Throws<ModelingException>(() => Failures.Uncarried(() =>
        {
            WarningLog.Raise(info);
            WarningLog.Raise(Step, "needs attention");
            return 7;
        }));
        Assert.Equal(["needs attention"], thrown.Diagnostics.Select(d => d.Message));
        Assert.All(thrown.Diagnostics, d => Assert.Equal(Severity.Error, d.Severity));
        // Carried by a step, as itself
        Result<Part> made = Failures.Try(() => { WarningLog.Raise(info); return new Part(new Box(1, 1, 1)); });
        Assert.Same(info, Assert.Single(made.Diagnostics));
        Assert.Same(info, Assert.Single(made.Value.Warnings));
        Assert.Equal(Severity.Info, made.Value.Warnings[0].Severity);
    }
}

/// <summary>
/// The bytes an object's history keeps alive, measured for the PR across the whole process's heap: so it runs alone, as
/// another test's allocations would move the figure (merging 0.11's integration, it failed beside them).
/// </summary>
[Collection(WarningHistoryMeasured.Name)]
public class WarningHistoryMeasureTests(ITestOutputHelper output)
{
    private static readonly DiagnosticCode Step = new("test.step");

    // Measured for the PR: the bytes a 200-step chain's history keeps alive in its last object, each step warning of one
    // face of its input (as a Boolean's warnings name sub-shapes), against the same object without it
    [Fact]
    public void A_200_step_chains_history_is_measured()
    {
        Chain(naming: true);   // warmed: the kernel's caches and the JIT's code are out of the figure
        long named = Retained(naming: true), bare = Retained(naming: false);
        output.WriteLine($"200 steps: {named} bytes retained by the history ({named / 200} a step) with each warning naming a face of its input; {bare} ({bare / 200} a step) the records alone");
        Assert.True(named > bare && bare > 0);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Part Chain(bool naming)
    {
        Part part = new Box(1, 1, 1);
        for (int n = 1; n <= 200; n++)
            part = Made(part, n, naming);
        Assert.Equal(200, part.Warnings.Length);
        return part;
    }

    // A step as a Boolean is: a new solid of its own, whose warning names a face of its input, or names nothing. (A moved
    // input would measure the kernel's locations instead, as each face of a shape moved n times carries n of them)
    private static Part Made(Part input, int n, bool naming) =>
        Failures.Try(() =>
        {
            Shape shape = input.Shape;   // read, as a Boolean reads its inputs: the step's input
            var warning = Diagnostic.Warning(Step, $"step {n}");
            WarningLog.Raise(naming ? warning.WithShapes(shape.Faces()[0]) : warning);
            return new Part(new Box(1, 1, 1 + n).Shape);
        }).Value;

    // The last object with its history held, less the same object without it once the history is let go: what the history
    // alone keeps alive, its records and the sub-shapes they name. Twenty chains at once, so the figure stands clear of the
    // collector's own slack
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static long Retained(bool naming)
    {
        const int chains = 20;
        var held = new Part[chains];
        for (int c = 0; c < chains; c++)
            held[c] = Chain(naming);
        long with = GC.GetTotalMemory(forceFullCollection: true);
        for (int c = 0; c < chains; c++)
            held[c] = (Part)held[c].WithWarnings(null);
        long without = GC.GetTotalMemory(forceFullCollection: true);
        Assert.All(held, bare => Assert.Empty(bare.Warnings));
        GC.KeepAlive(held);
        return (with - without) / chains;
    }
}

/// <summary>The tests that measure the process's heap, run alone.</summary>
[CollectionDefinition(Name, DisableParallelization = true)]
public sealed class WarningHistoryMeasured
{
    public const string Name = "Warning history measured";
}
