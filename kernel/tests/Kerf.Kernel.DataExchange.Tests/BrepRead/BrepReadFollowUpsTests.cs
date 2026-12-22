// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using Kerf.Exchange;
using Kerf.Topology;

namespace Kerf.Kernel.DataExchange.Tests.BrepRead;

/// <summary>
/// The BREP read's follow-ups for Swarf's FreeCAD reader (decisions 2687 to 2691): the sub-shapes a table of shapes lists
/// are counted as it is read and refused past <see cref="ReadLimits.MaxSubShapes"/>, with Cancel heard inside one entry;
/// a budget shared between reads bounds them together and says what each counted; a scaled root is said; nothing is
/// written to the console.
/// </summary>
public class BrepReadFollowUpsTests
{
    private static Result<Shape> Read(string text, ReadLimits? limits = null, BrepBudget? budget = null)
        => Brep.Read(new MemoryStream(HostileBrep.Bytes(text)), limits, budget);

    private static Result<Shape> Read(byte[] data, ReadLimits? limits = null, BrepBudget? budget = null)
        => Brep.Read(new MemoryStream(data), limits, budget);

    private static long Value(Diagnostic diagnostic, string name)
    {
        Assert.True(diagnostic.TryGetValue(name, out double value), name);
        return (long)value;
    }

    // What a read counts, learnt through a budget that bounds nothing
    private static (long Items, long Steps, long SubShapes) Counted(byte[] data, ReadLimits? limits = null)
    {
        var budget = new BrepBudget(long.MaxValue, long.MaxValue, long.MaxValue);
        Read(data, limits, budget);
        return (budget.PlacementItemsUsed, budget.TraversalStepsUsed, budget.SubShapesUsed);
    }

    // ---- The sub-shapes a table lists (decision 2687) ----

    [Fact]
    public void A_box_lists_its_sub_shapes_once_each_and_reads_at_that_limit_in_text_and_binary()
    {
        // The box: a solid listing its shell, the shell its 6 faces, each face its wire, each wire its 4 edges, and each of
        // the 12 edges its 2 vertices; counted from the table, every name in every entry, in text and in binary alike
        string box = HostileBrep.Box();
        byte[] binary = HostileBrep.Binary(box);
        long listed = Counted(HostileBrep.Bytes(box)).SubShapes;
        Assert.Equal(1 + 6 + 6 + 24 + (12 * 2), listed);
        Assert.Equal(listed, Counted(binary).SubShapes);

        foreach (byte[] data in new[] { HostileBrep.Bytes(box), binary })
        {
            Assert.True(Read(data, new ReadLimits { MaxSubShapes = listed }).IsSuccess);
            Result<Shape> refused = Read(data, new ReadLimits { MaxSubShapes = listed - 1 });
            Assert.Equal("exchange.limit-exceeded", refused.Error!.Code.Value);
            Assert.Equal(listed, Value(refused.Error, "count"));
            Assert.Equal(listed - 1, Value(refused.Error, "limit"));
            Assert.Contains("(ReadLimits.MaxSubShapes)", refused.Error.Message, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void A_shell_naming_one_face_a_million_times_is_refused_as_its_names_pass_the_limit_before_it_holds_them()
    {
        // Swarf's FreeCAD round 8: a shell naming one face 20,000,000 times (683 KB zipped) held 4 GB before the read's walk
        // was refused; each name is built as it is read, about 7 bytes of text each. Refused now as the names pass the
        // limit, having built no more than the limit
        string wide = HostileBrep.Wide(1_000_000);
        byte[] text = HostileBrep.Bytes(wide);
        byte[] binary = HostileBrep.Binary(HostileBrep.Wide(200_000));
        foreach (byte[] data in new[] { text, binary })
        {
            long allocated = GC.GetAllocatedBytesForCurrentThread();
            Result<Shape> refused = Read(data, new ReadLimits { MaxSubShapes = 100_000 });
            // the text decoded (2 bytes a character) and what 100,000 names allocate as they are read, far less than the
            // million names built
            Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - allocated, 0, (2L * data.Length) + 100_000_000);
            Assert.Equal("exchange.limit-exceeded", refused.Error!.Code.Value);
            Assert.Equal(100_001, Value(refused.Error, "count"));
            Assert.Equal(100_000, Value(refused.Error, "limit"));
        }

        // within the default it is read
        Assert.True(Read(text).IsSuccess);
    }

    [Fact]
    public void Names_in_an_entry_the_root_doesnt_use_are_counted_as_they_are_built()
    {
        // A shell the root doesn't use, naming the box's first face 50,000 times: built all the same
        string box = HostileBrep.Box();
        int faceRef = HostileBrep.Count(box) - HostileBrep.First(box, "Fa") + 2;
        string orphan = "Sh\n\n0101100\n" + string.Concat(Enumerable.Repeat($"+{faceRef} 0 ", 50_000)) + "*";
        string text = HostileBrep.Appended(box, [orphan]);
        Result<Shape> refused = Read(text, new ReadLimits { MaxSubShapes = 40_000 });
        Assert.Equal("exchange.limit-exceeded", refused.Error!.Code.Value);
        Assert.True(Read(text, new ReadLimits { MaxSubShapes = 50_000 + 61 }).IsSuccess);
    }

    [Theory]
    [InlineData('x', false)]
    [InlineData('I', false)]
    [InlineData('#', false)]
    [InlineData('i', true)]
    [InlineData('e', true)]
    [InlineData('-', true)]
    public void A_reference_whose_orientation_isnt_OCCTs_is_refused_as_binary_refuses_it(char orientation, bool reads)
    {
        // Swarf's FreeCAD review 8: "x25 0" read as a forward reference without a word; OCCT writes only + - i e
        // (decision 2692)
        string box = HostileBrep.Box();
        string text = HostileBrep.Root(box, orientation + "1 0");
        Result<Shape> read = Read(text);
        Assert.Equal(reads, read.IsSuccess);
        if (!reads)
        {
            Assert.Equal("exchange.malformed", read.Error!.Code.Value);
            Assert.Contains($"no orientation '{orientation}'", read.Error.Message, StringComparison.Ordinal);
        }
    }

    // ---- A budget shared between reads (decision 2688) ----

    [Fact]
    public void A_budget_reports_what_each_read_counted_exactly_as_the_limits_count_it()
    {
        // Twenty placed boxes in version-1 data, so each count is charged: their placements, the walks, the names
        string text = HostileBrep.V1(HostileBrep.Walk(20, 3));
        byte[] data = HostileBrep.Bytes(text);
        (long items, long steps, long subShapes) = Counted(data);
        Assert.True(items > 0 && steps > 0 && subShapes > 0);

        // Each figure is the least limit the read passes: the limit one less refuses it
        Assert.True(Read(data, new ReadLimits { MaxPlacementItems = items, MaxTraversalSteps = steps, MaxSubShapes = subShapes }).IsSuccess);
        Assert.False(Read(data, new ReadLimits { MaxPlacementItems = items - 1 }).IsSuccess);
        Assert.False(Read(data, new ReadLimits { MaxTraversalSteps = steps - 1 }).IsSuccess);
        Assert.False(Read(data, new ReadLimits { MaxSubShapes = subShapes - 1 }).IsSuccess);
    }

    [Fact]
    public void Reads_sharing_a_budget_are_bounded_together_and_the_one_past_it_is_told_from_its_own_limit()
    {
        byte[] box = HostileBrep.Bytes(HostileBrep.Box());
        long listed = Counted(box).SubShapes;
        var budget = new BrepBudget(1_000_000, 1_000_000, (2 * listed) + 10);

        Assert.True(Read(box, budget: budget).IsSuccess);
        Assert.True(Read(box, budget: budget).IsSuccess);
        Assert.Equal(2 * listed, budget.SubShapesUsed);
        Assert.Equal(10, budget.SubShapes);
        Assert.Null(budget.Exceeded);

        // the third passes what is left of the budget, not its own limit: said so, with what was left as its limit
        Result<Shape> third = Read(box, budget: budget);
        Assert.Equal("exchange.limit-exceeded", third.Error!.Code.Value);
        Assert.Equal(10, Value(third.Error, "limit"));
        Assert.Contains("left of the budget the read shares with others (BrepBudget.SubShapes)", third.Error.Message, StringComparison.Ordinal);
        Assert.Equal(BrepCountKind.SubShapes, budget.Exceeded);
        Assert.Equal(0, budget.SubShapes);

        // a read past its own limit, with the budget to spare, leaves Exceeded null
        var roomy = new BrepBudget(long.MaxValue, long.MaxValue, long.MaxValue);
        Result<Shape> own = Read(box, new ReadLimits { MaxSubShapes = 5 }, roomy);
        Assert.Contains("(ReadLimits.MaxSubShapes)", own.Error!.Message, StringComparison.Ordinal);
        Assert.Null(roomy.Exceeded);
        // the refused name isn't built, nor charged (decision 2688)
        Assert.Equal(5, roomy.SubShapesUsed);
    }

    [Fact]
    public void A_read_refused_by_its_own_limit_charges_the_budget_only_the_work_it_did()
    {
        // Review 1's SHOULD: a walk refused by its own limit of 1,000,000 charged a shared budget of 200,000,000 the
        // 62,080,180 steps it counted and never walked; three such files emptied it, and good shapes after were refused
        // as past the budget. The refused charge isn't kept now: the budget pays only for work done, at most the limit
        byte[] walk = HostileBrep.Bytes(HostileBrep.Walk(2_000, 20));
        byte[] box = HostileBrep.Bytes(HostileBrep.Box());
        long boxSteps = Counted(box).Steps;
        // room for the box and what five own-limit refusals may charge at most, far below what they counted (62 million
        // steps each at review 1's size)
        var budget = new BrepBudget(long.MaxValue, boxSteps + (5 * 100_000L), long.MaxValue);
        for (int i = 0; i < 5; i++)
        {
            Result<Shape> refused = Read(walk, new ReadLimits { MaxTraversalSteps = 100_000 }, budget);
            Assert.Equal("exchange.limit-exceeded", refused.Error!.Code.Value);
            Assert.Contains("(ReadLimits.MaxTraversalSteps)", refused.Error.Message, StringComparison.Ordinal);
            Assert.True(Value(refused.Error, "count") > 100_000);
            Assert.Null(budget.Exceeded);
        }

        long used = budget.TraversalStepsUsed;
        Assert.InRange(used, 0, 5 * 100_000L);
        Assert.True(Read(box, budget: budget).IsSuccess);
        Assert.Equal(used + boxSteps, budget.TraversalStepsUsed);

        // so too the table's items: refused at its own limit, the budget charged what was made before, at most the limit
        var items = new BrepBudget(long.MaxValue, long.MaxValue, long.MaxValue);
        Result<Shape> table = Read(HostileBrep.Bytes(HostileBrep.Table610(2_000)), new ReadLimits(), items);
        Assert.Equal("exchange.limit-exceeded", table.Error!.Code.Value);
        Assert.InRange(items.PlacementItemsUsed, 1, ReadLimits.Default.MaxPlacementItems);
    }

    [Fact]
    public void A_budget_bounds_a_document_of_placements_in_one_read_of_each_shape()
    {
        // Swarf read each shape up to 14 times, doubling a guessed limit, to measure what its placements cost: now one
        // budget of placement items bounds the shapes together, each read once
        byte[] table = HostileBrep.Bytes(HostileBrep.Table610(0));
        long items = Counted(table).Items;
        var budget = new BrepBudget((3 * items) - 1, long.MaxValue, long.MaxValue);
        Assert.True(Read(table, budget: budget).IsSuccess);
        Assert.True(Read(table, budget: budget).IsSuccess);
        Result<Shape> third = Read(table, budget: budget);
        Assert.Equal(BrepCountKind.PlacementItems, budget.Exceeded);
        Assert.Contains("(BrepBudget.PlacementItems)", third.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public async Task A_budget_is_charged_by_one_read_at_a_time()
    {
        // A read waiting on its stream holds the budget; another read given it is refused, rather than both spend what is
        // left
        var budget = new BrepBudget(long.MaxValue, long.MaxValue, long.MaxValue);
        using var gate = new ManualResetEventSlim();
        var waiting = new WaitingStream(HostileBrep.Bytes(HostileBrep.Box()), gate);
        Task<Result<Shape>> first = Task.Run(() => Brep.Read(waiting, null, budget));
        Assert.True(waiting.Started.Wait(TimeSpan.FromSeconds(30)));
        Assert.Throws<InvalidOperationException>(() => Read(HostileBrep.Box(), budget: budget));
        gate.Set();
        Assert.True((await first).IsSuccess);
        Assert.True(Read(HostileBrep.Box(), budget: budget).IsSuccess);
    }

    [Fact]
    public void A_cancelled_read_charges_its_budget_what_it_counted()
    {
        var budget = new BrepBudget(long.MaxValue, long.MaxValue, long.MaxValue);
        using var cancel = new CancellationTokenSource();
        cancel.Cancel();
        Assert.ThrowsAny<OperationCanceledException>(() => Brep.Read(new MemoryStream(HostileBrep.Bytes(HostileBrep.Box())), null, budget, cancel.Token));
        Assert.Equal(0, budget.SubShapesUsed);
        Assert.True(Read(HostileBrep.Box(), budget: budget).IsSuccess);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new BrepBudget(-1, 0, 0));
    }

    // ---- A scaled root (decision 2691) ----

    [Fact]
    public void A_scaled_root_is_read_with_a_warning_giving_its_scale()
    {
        Result<Shape> scaled = Read(HostileBrep.RootPlaced(2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0));
        Assert.True(scaled.IsSuccess);
        Diagnostic warning = Assert.Single(scaled.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.RootScaled, warning.Code);
        Assert.Equal("exchange.root-scaled", warning.Code.Value);
        Assert.True(warning.TryGetValue("scale", out double scale));
        Assert.Equal(2.0, scale);

        // a turn and a move, or a mirror, aren't scales: no warning
        Assert.Empty(Read(HostileBrep.RootPlaced(0, -1, 0, 5, 1, 0, 0, 0, 0, 0, 1, 0)).Diagnostics);
        Assert.Empty(Read(HostileBrep.RootPlaced(-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0)).Diagnostics);
        Assert.Empty(Read(HostileBrep.Box()).Diagnostics);
    }

    [Fact]
    public void A_scaled_root_refused_for_its_copy_gives_its_scale()
    {
        // Told from any other refusal past a limit by its scale (Swarf told it by passing MaxExpandedShapes 0)
        Result<Shape> refused = Read(HostileBrep.RootPlaced(2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0), new ReadLimits { MaxExpandedShapes = 0 });
        Assert.Equal("exchange.limit-exceeded", refused.Error!.Code.Value);
        Assert.True(refused.Error.TryGetValue("scale", out double scale));
        Assert.Equal(2.0, scale);
    }

    // ---- Nothing written to the console (decision 2690) ----

    [Theory]
    [InlineData("geometry")]
    [InlineData("table")]
    public void What_OCCTs_reader_writes_to_the_console_is_said_in_the_failure(string what)
    {
        // A file of OCCT's Draw holding geometry alone (36 of OCCT's data), and a table of shapes misnamed: each printed
        // "File was not written with this version of the topology" or "Not a TShape table" to standard output. A line
        // goes to the read in progress or, outside one, to the console, never both (BrepReadBudget.Say), so the line in
        // the failure is a line kept from the console; checked without swapping the process's console, as other tests
        // run alongside (review 1's N6)
        string text = what == "geometry"
            ? "DBRep_DrawableShape\n\nCurve 1\n"
            : HostileBrep.Box().Replace("TShapes", "TShapez", StringComparison.Ordinal);
        string expected = what == "geometry" ? "\"File was not written with this version of the topology\"" : "\"Not a TShape table\"";
        Result<Shape> read = Read(text);
        Assert.Equal("exchange.malformed", read.Error!.Code.Value);
        Assert.Contains(expected, read.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_line_said_in_a_read_is_kept_by_it_and_not_written()
    {
        using (Kerf.Engine.Foundation.OperationContext.Scope scope = Kerf.Engine.Exchange.Brep.BrepReadBudget.Enter(10, 10))
        {
            Kerf.Engine.Exchange.Brep.BrepReadBudget.Say("Not a surface table");
            Assert.Equal(["Not a surface table"], Kerf.Engine.Exchange.Brep.BrepReadBudget.Current!.Notes);
        }

        Assert.Null(Kerf.Engine.Exchange.Brep.BrepReadBudget.Current);
    }

    // A stream whose first read waits for the gate
    private sealed class WaitingStream(byte[] data, ManualResetEventSlim gate) : MemoryStream(data)
    {
        public ManualResetEventSlim Started { get; } = new();

        public override int Read(byte[] buffer, int offset, int count)
        {
            Started.Set();
            gate.Wait();
            return base.Read(buffer, offset, count);
        }

        public override int Read(Span<byte> buffer)
        {
            Started.Set();
            gate.Wait();
            return base.Read(buffer);
        }
    }
}
