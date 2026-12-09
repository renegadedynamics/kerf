using System.Runtime.CompilerServices;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// An object's warnings as the tree of the steps that made it (<see cref="WarningHistory"/>, decision 60002): its own step's,
/// then its inputs' records, each step once, flattened earlier first by <see cref="ModelShape.Warnings"/>; linked by record,
/// never by input object.
/// </summary>
public class WarningHistoryTests(ITestOutputHelper output)
{
    private static readonly DiagnosticCode Step = new("test.step");

    // A step that takes in its input (reads its shape), warns naming a face of it, and makes a part of it moved along
    private static Part Next(Part input, int n) =>
        Failures.TryWarned(null, () =>
        {
            Shape shape = input.Shape;
            WarningLog.Raise(Diagnostic.Warning(Step, $"step {n}").WithShapes(shape.Faces()[0]));
            return new Part(shape.Moved(Placement.Translation(1, 0, 0)));
        }).Value;

    // A step that warns of nothing
    private static Part Quiet(Part input) =>
        Failures.TryWarned(null, () => new Part(input.Shape.Moved(Placement.Translation(0, 1, 0)))).Value;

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
    public void A_step_that_warns_of_nothing_carries_its_inputs_history_as_it_is()
    {
        Part warned = Next(new Box(1, 1, 1), 1);
        Part moved = Quiet(warned);
        Assert.Same(warned.WarningHistory, moved.WarningHistory);
        Assert.Same(WarningHistory.None, Quiet(new Box(1, 1, 1)).WarningHistory);
        Assert.Empty(new Box(1, 1, 1).Warnings);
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
        var made = Failures.TryWarned(null, () =>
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
        Assert.Equal(["step 1"], Operations.Mirror(warned).Warnings.Select(d => d.Message));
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

    // Measured for the PR: the bytes a 200-step chain's history keeps alive in its last object, each step warning of one
    // face of its input (as a Boolean's warnings name sub-shapes), against the same object without it
    [Fact]
    public void A_200_step_chains_history_is_measured()
    {
        long without = Retained(withHistory: false), with = Retained(withHistory: true);
        output.WriteLine($"200 steps: {with - without} bytes retained by the history ({(with - without) / 200} a step)");
        Assert.True(with > without);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static long Retained(bool withHistory)
    {
        Part part = new Box(1, 1, 1);
        for (int n = 1; n <= 200; n++)
            part = Next(part, n);
        if (!withHistory)
            part = (Part)part.WithWarnings(null);
        Assert.Equal(withHistory ? 200 : 0, part.Warnings.Length);
        long bytes = GC.GetTotalMemory(forceFullCollection: true);
        GC.KeepAlive(part);
        return bytes;
    }
}
