// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using System.Text;
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Topology;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// A STEP read bounds and can stop its own work (Swarf's request 70, decisions 2885 to 2890): data a few kilobytes long
/// that places a shared assembly in a shared assembly many deep, however it is spelt, is refused before anything is
/// expanded; copies made to give a mapped item a scale are counted before they are made; Cancel is heard throughout; and
/// damaged attribute records are passed over and said, never thrown.
/// </summary>
public class StepReadLimitsTests
{
    private static Result<ModelNode> Read(string step, ReadLimits? limits = null, CancellationToken cancellationToken = default)
        => Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(step)), new StepReadOptions { Limits = limits ?? ReadLimits.Default },
                     cancellationToken: cancellationToken);

    private static long Value(Diagnostic diagnostic, string name)
    {
        Assert.True(diagnostic.TryGetValue(name, out double value), name);
        return (long)value;
    }

    private static int Solids(Shape shape)
    {
        int solids = 0;
        foreach (Solid _ in shape.SubShapes<Solid>())
        {
            solids++;
        }

        return solids;
    }

    // Every node of the model, each shared one at every place it is placed
    private static long Walk(ModelNode model)
    {
        long nodes = 0;
        var stack = new Stack<ModelNode>([model]);
        while (stack.TryPop(out ModelNode? node))
        {
            nodes++;
            foreach (ModelNode child in node.Children)
            {
                stack.Push(child);
            }
        }

        return nodes;
    }

    public static TheoryData<string> Spellings => ["long", "short", "short occurrence", "short placing", "simple relationship", "padded",
        "MAPPED_ITEM", "TEMPLATE_INSTANCE", "ANNOTATION_TEXT", "CAMERA_IMAGE", "CAMERA_IMAGE_3D_WITH_SCALE", "CAMERA_USAGE", "mapped padded"];

    private static string Spelt(string spelling, params int[] fans) => spelling switch
    {
        "long" => HostileStep.Assembly(HostileStep.Names.Long, false, fans),
        "short" => HostileStep.Assembly(HostileStep.Names.Short, false, fans),
        "short occurrence" => HostileStep.Assembly(HostileStep.Names.Long with { Occurrence = "NAUO" }, false, fans),
        "short placing" => HostileStep.Assembly(HostileStep.Names.Long with { Placing = "CDSR" }, false, fans),
        "simple relationship" => HostileStep.Assembly(HostileStep.Names.Long, true, fans),
        "padded" => HostileStep.Padded(HostileStep.Assembly(HostileStep.Names.Long, false, fans), 20),
        "CAMERA_USAGE" => HostileStep.Mapped("MAPPED_ITEM", "CAMERA_USAGE", 1.0, fans),
        "mapped padded" => HostileStep.Padded(HostileStep.Mapped("MAPPED_ITEM", "REPRESENTATION_MAP", 1.0, fans), 20),
        _ => HostileStep.Mapped(spelling, "REPRESENTATION_MAP", 1.0, fans),
    };

    [Theory]
    [MemberData(nameof(Spellings))]
    public void A_shared_assembly_read_whole_below_the_limit_has_every_placing(string spelling)
    {
        Result<ModelNode> read = Read(Spelt(spelling, 10, 10, 10));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(HostileStep.Nodes(10, 10, 10), Walk(read.Value));
    }

    [Theory]
    [MemberData(nameof(Spellings))]
    public void A_shared_assembly_past_the_node_limit_is_refused_before_it_is_expanded_however_it_is_spelt(string spelling)
    {
        string step = Spelt(spelling, 10, 10, 10, 10, 10, 10, 10);
        long allocated = GC.GetAllocatedBytesForCurrentThread();
        var time = Stopwatch.StartNew();

        Result<ModelNode> read = Read(step);

        // Before: 11,111,111 nodes built, 6 s and 4 GB (assemblies) or 154 s and 14 GB (mapped items); now a few
        // megabytes. The time is a ceiling for a loaded machine, the allocation the measure
        Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - allocated, 0, 150_000_000);
        Assert.InRange(time.Elapsed.TotalSeconds, 0, 30);
        Assert.False(read.IsSuccess);
        Assert.Equal("exchange.limit-exceeded", read.Error!.Code.Value);
        Assert.Equal(HostileStep.Nodes(10, 10, 10, 10, 10, 10, 10), Value(read.Error, "count"));
        Assert.Contains("ReadLimits.MaxNodes", read.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Roots_given_one_shared_representation_read_it_once()
    {
        // Five more products given the representation of 111,111 mapped boxes: each root's shape was encoded again, a
        // walk of every place each sub-shape is used (6 s and 3.5 GB); now the encoding of the first is kept (decision 2891)
        long allocated = GC.GetAllocatedBytesForCurrentThread();

        Result<ModelNode> read = Read(HostileStep.MappedForProducts(5, 10, 10, 10, 10, 10));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(HostileStep.Nodes(10, 10, 10, 10, 10), Walk(read.Value));
        Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - allocated, 0, 300_000_000);
    }

    [Fact]
    public void A_model_at_the_node_limit_is_read_and_one_node_more_is_refused()
    {
        string step = HostileStep.Assembly(HostileStep.Names.Long, false, 10, 10, 10);
        long nodes = HostileStep.Nodes(10, 10, 10);

        Result<ModelNode> at = Read(step, new ReadLimits { MaxNodes = (int)nodes });
        Result<ModelNode> past = Read(step, new ReadLimits { MaxNodes = (int)nodes - 1 });

        Assert.True(at.IsSuccess, at.Error?.Message);
        Assert.Equal(nodes, Walk(at.Value));
        Assert.False(past.IsSuccess);
        Assert.Equal(nodes, Value(past.Error!, "count"));
        Assert.Equal(nodes - 1, Value(past.Error!, "limit"));
    }

    [Fact]
    public void A_shared_instance_is_one_node_held_wherever_it_is_placed()
    {
        Result<ModelNode> read = Read(HostileStep.Assembly(HostileStep.Names.Long, false, 3, 2));

        ModelNode root = read.Value;
        Assert.Equal(2, root.Children.Length);
        // The two placings of the level below hold the same three nodes, as the data shares them
        Assert.Equal(3, root.Children[0].Children.Length);
        for (int i = 0; i < 3; i++)
        {
            Assert.Same(root.Children[0].Children[i], root.Children[1].Children[i]);
        }
        Assert.NotEqual(root.Children[0].Placement, root.Children[1].Placement);
    }

    [Fact]
    public void Assemblies_nested_past_64_are_refused_as_before_and_64_are_read()
    {
        Result<ModelNode> deep = Read(HostileStep.Assembly(HostileStep.Names.Long, false, [.. Enumerable.Repeat(1, 65)]));
        Result<ModelNode> deepest = Read(HostileStep.Assembly(HostileStep.Names.Long, false, [.. Enumerable.Repeat(1, 64)]));

        Assert.False(deep.IsSuccess);
        Assert.Equal("exchange.limit-exceeded", deep.Error!.Code.Value);
        Assert.Contains("nested more than 64 deep", deep.Error.Message, StringComparison.Ordinal);
        Assert.True(deepest.IsSuccess, deepest.Error?.Message);
        Assert.Equal(65, Walk(deepest.Value));
    }

    [Fact]
    public void Copies_made_for_a_scale_are_counted_before_they_are_made_and_refused_past_the_limit()
    {
        string step = HostileStep.Mapped("MAPPED_ITEM", "REPRESENTATION_MAP", 1.01, 10, 10);

        // The total the read charges, found as the refusals give it: each says the sub-shapes counted up to the copy
        // that passed the limit, so a limit of that count passes that copy
        long limit = 0;
        Result<ModelNode> read;
        while (!(read = Read(step, new ReadLimits { MaxExpandedShapes = limit })).IsSuccess)
        {
            Assert.Equal("exchange.limit-exceeded", read.Error!.Code.Value);
            Assert.Contains("ReadLimits.MaxExpandedShapes", read.Error.Message, StringComparison.Ordinal);
            long count = Value(read.Error, "count");
            Assert.True(count > limit);
            limit = count;
        }

        // 10 copies of the box, then 10 of the ten: 110 boxes' sub-shapes, each counted at every place it is used
        Assert.Equal(100, Solids(read.Value.ToShape().Value));
        Result<ModelNode> past = Read(step, new ReadLimits { MaxExpandedShapes = limit - 1 });
        Assert.False(past.IsSuccess);
        Assert.Equal(limit, Value(past.Error!, "count"));
    }

    [Fact]
    public void Copies_of_copies_past_the_default_limit_are_refused_at_a_cost_bounded_by_it()
    {
        // Before: 20 s, 7.5 GB allocated and 2.8 GB at the peak, one part of 100,000 boxes
        long allocated = GC.GetAllocatedBytesForCurrentThread();

        Result<ModelNode> read = Read(HostileStep.Mapped("MAPPED_ITEM", "REPRESENTATION_MAP", 1.01, 10, 10, 10, 10, 10));

        Assert.False(read.IsSuccess);
        Assert.Equal("exchange.limit-exceeded", read.Error!.Code.Value);
        Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - allocated, 0, 2_000_000_000);
    }

    [Theory]
    [InlineData("assemblies 10 wide 8 deep")]
    [InlineData("mapped items 10 wide 8 deep")]
    [InlineData("assemblies 10 wide 63 deep")]
    [InlineData("diamond 40 deep")]
    [InlineData("beside a box")]
    [InlineData("a scaled part placed 100,000 times")]
    public void Data_past_the_engines_walk_guard_is_refused_whole_with_the_count_never_read_in_part(string kind)
    {
        // Kerf's guard on a compound's walk (decision 1857) was caught per entity: the root went missing and the read said
        // "Nothing was read or written", or, for the scaled part, gave one node of 2 KB as read with a vague warning. In a
        // read it refuses the whole read now (decision 2892), with what it counted and its limit
        string step = kind switch
        {
            "assemblies 10 wide 8 deep" => HostileStep.Assembly(HostileStep.Names.Long, false, [.. Enumerable.Repeat(10, 8)]),
            "mapped items 10 wide 8 deep" => HostileStep.Mapped("MAPPED_ITEM", "REPRESENTATION_MAP", 1.0, [.. Enumerable.Repeat(10, 8)]),
            "assemblies 10 wide 63 deep" => HostileStep.Assembly(HostileStep.Names.Long, false, [.. Enumerable.Repeat(10, 63)]),
            "diamond 40 deep" => HostileStep.Diamond(40),
            "beside a box" => HostileStep.BesideABox([.. Enumerable.Repeat(10, 8)]),
            _ => HostileStep.ScaledPartPlaced(3, 10, 10, 10, 10, 10),
        };

        Result<ModelNode> read = Read(step);

        Assert.False(read.IsSuccess, "read as a model");
        Assert.Equal("exchange.limit-exceeded", read.Error!.Code.Value);
        Assert.Equal(100_000_000, Value(read.Error, "limit"));
        Assert.True(Value(read.Error, "count") > 100_000_000);
        Assert.Contains("a limit no option raises", read.Error.Message, StringComparison.Ordinal);
        Assert.DoesNotContain(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped");
    }

    [Fact]
    public void Shapes_nested_in_compounds_past_64_are_refused_whole_and_64_are_read()
    {
        // Kerf's guard on a compound's nesting (decision 1854) was caught per entity: the part went missing and the read
        // gave an empty model as read, with a vague warning. In a read it refuses the whole read now (decision 2892)
        Result<ModelNode> deep = Read(HostileStep.Spine(65));
        Result<ModelNode> deepest = Read(HostileStep.Spine(64));

        Assert.False(deep.IsSuccess, "read as a model");
        Assert.Equal("exchange.limit-exceeded", deep.Error!.Code.Value);
        Assert.Equal(65, Value(deep.Error, "count"));
        Assert.Equal(64, Value(deep.Error, "limit"));
        Assert.Contains("compounds 65 deep", deep.Error.Message, StringComparison.Ordinal);
        Assert.True(deepest.IsSuccess, deepest.Error?.Message);
        Assert.Equal(65, Solids(deepest.Value.ToShape().Value));
    }

    [Fact]
    public void A_single_scaled_copy_refused_for_the_encoding_of_its_regularity_says_so()
    {
        // One copy is charged twice: as the copy, and as the walk that encodes its edges' regularity into another copy
        // (decision 2891). With the limit at the first charge, the copy is made and the encoding refused, in its own words
        string step = HostileStep.ScaledCopy(10, 10);
        Result<ModelNode> none = Read(step, new ReadLimits { MaxExpandedShapes = 0 });
        Assert.Contains("copied as geometry", none.Error!.Message, StringComparison.Ordinal);
        long copy = Value(none.Error, "count");

        Result<ModelNode> read = Read(step, new ReadLimits { MaxExpandedShapes = copy });

        Assert.False(read.IsSuccess);
        Assert.Equal(2 * copy, Value(read.Error!, "count"));
        Assert.Contains("to encode the regularity of a shared shape's edges into a copy of it", read.Error!.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("a piece of it", read.Error.Message, StringComparison.Ordinal);
        Assert.True(Read(step, new ReadLimits { MaxExpandedShapes = 2 * copy }).IsSuccess);
    }

    [Fact]
    public void Held_shapes_answer_as_OCCTs_map_of_every_sub_shape_at_every_place()
    {
        // OCCT maps every sub-shape of each item's result, at every place it is used, to ask whether a later result is
        // already held; HeldShapes answers without the walk, building the map only where a result is below an earlier
        // one (decision 2886). Results and pieces of them, at their own places and elsewhere, asked of both
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        Placement Along(double x) => new(Kerf.Geometry.Transform3D.Translation(new Kerf.Geometry.Vector3D(x, 0, 0)));
        // A placement is compared as the kernel compares it, by the placement made, so each is made once
        Shape box30 = box.Moved(Along(30)), box300 = box.Moved(Along(300));
        Shape pair = Compound.Create([box, box30]);
        Shape pair100 = pair.Moved(Along(100));
        Shape face = box.SubShapes<Face>().First();
        Shape[] results = [pair100, box300, pair100, box, box30, face, pair, face.Moved(Along(5)), box300];
        var held = new Kerf.Engine.Exchange.Step.HeldShapes();
        var occt = new Kerf.Engine.Collections.IndexedSet<Shape>(Kerf.Engine.Topology.ShapeHasher.Instance);
        var taken = new List<bool>();
        foreach (Shape result in results)
        {
            bool inOcct = occt.Contains(result);
            Assert.Equal(inOcct, held.Contains(result));
            taken.Add(!inOcct);
            if (!inOcct)
            {
                occt.Add(result);
                Kerf.Engine.Topology.Exploration.MapShapes(result, occt, false, false);
                held.Add(result);
            }
        }

        // The pair at 100 is taken once, and the box at 300; the box at the origin and at 30 are pieces of the pair (its
        // sub-shapes as they are, not placed at 100), as is the box's face; the pair at the origin is not, nor a face elsewhere
        Assert.Equal([true, true, false, false, false, false, true, true, false], taken);
    }

    [Fact]
    public void A_read_cancelled_before_it_starts_throws()
    {
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();

        Assert.ThrowsAny<OperationCanceledException>(() => Read(HostileStep.Assembly(HostileStep.Names.Long, false, 10), cancellationToken: cancelled.Token));
    }

    [Theory]
    [InlineData(20)]
    [InlineData(150)]
    [InlineData(400)]
    [InlineData(900)]
    public void A_read_making_copies_hears_Cancel_soon_after_it_is_asked(int afterMilliseconds)
    {
        // About 2 s of copies (scaled-4 of the review: 10,000 boxes), with the expansion's limit raised past them
        string step = HostileStep.Mapped("MAPPED_ITEM", "REPRESENTATION_MAP", 1.01, 10, 10, 10, 10);
        using var cancel = new CancellationTokenSource();
        var time = Stopwatch.StartNew();
        long asked = -1;
        using var timer = new Timer(_ => { Interlocked.Exchange(ref asked, time.ElapsedMilliseconds); cancel.Cancel(); }, null, afterMilliseconds, Timeout.Infinite);

        try
        {
            Read(step, new ReadLimits { MaxExpandedShapes = 100_000_000 }, cancel.Token);
            // Read whole before the Cancel was asked: only a very fast machine; nothing to judge
            Assert.Equal(-1, Interlocked.Read(ref asked));
        }
        catch (OperationCanceledException)
        {
            // Heard within milliseconds on a quiet machine (decision 2890); a generous ceiling for a loaded one
            Assert.InRange(time.ElapsedMilliseconds - Interlocked.Read(ref asked), 0, 3_000);
        }
    }

    [Fact]
    public void A_read_hears_Cancel_asked_part_way_through()
    {
        // A token cancelled from a progress report, on the reading thread, stops the read there
        string step = HostileStep.Assembly(HostileStep.Names.Long, false, 10, 10, 10, 10);
        using var cancel = new CancellationTokenSource();
        var progress = new Progress(cancel);

        Assert.ThrowsAny<OperationCanceledException>(() =>
            Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(step)), progress: progress, cancellationToken: cancel.Token));
    }

    // Cancels at the first report past half way, synchronously, on the reading thread
    private sealed class Progress(CancellationTokenSource cancel) : IProgress<double>
    {
        public void Report(double value)
        {
            if (value > 0.5)
            {
                cancel.Cancel();
            }
        }
    }

    // A box written by Kerf with a colour, then damaged: a reference made to point at a record of the wrong kind, which
    // the parser leaves null. Each threw a NullReferenceException in the read's colours or validation properties before
    private static string Damaged(string damage)
    {
        var stream = new MemoryStream();
        Assert.True(Step.Write(ModelNode.Part(Solid.Box(10, 10, 10).Value.Shape, "box", new Color(1, 0.5, 0)), stream).IsSuccess);
        string step = Encoding.ASCII.GetString(stream.ToArray());
        int Number(string record) => int.Parse(System.Text.RegularExpressions.Regex.Match(step, $@"#(\d+) = {System.Text.RegularExpressions.Regex.Escape(record)}").Groups[1].Value,
                                               System.Globalization.CultureInfo.InvariantCulture);
        int colour = Number("COLOUR_RGB(");
        string Pointed(string record) => System.Text.RegularExpressions.Regex.Replace(step, $@"({System.Text.RegularExpressions.Regex.Escape(record)}[^;]*?)#\d+",
                                                                                     m => $"{m.Groups[1].Value}#{colour}", System.Text.RegularExpressions.RegexOptions.None, TimeSpan.FromSeconds(5));
        if (damage.StartsWith("props", StringComparison.Ordinal))
        {
            int definitionShape = Number("PRODUCT_DEFINITION_SHAPE(");
            int solid = Number("MANIFOLD_SOLID_BREP(");
            int product = Number("PRODUCT(");
            int unit = Number("( LENGTH_UNIT()");
            string context = System.Text.RegularExpressions.Regex.Match(step, @"ADVANCED_BREP_SHAPE_REPRESENTATION\('',\(#\d+,#\d+\),(#\d+)\)").Groups[1].Value;
            string props = $"""
                #900 = SHAPE_ASPECT('','',#{definitionShape},.F.);
                #901 = PROPERTY_DEFINITION('geometric validation property','volume',#900);
                #902 = PROPERTY_DEFINITION_REPRESENTATION(#901,{(damage == "props representation" ? $"#{product}" : "#903")});
                #903 = REPRESENTATION('volume measure',(#904),{context});
                #904 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.),#{unit});
                #905 = PROPERTY_DEFINITION('','',#900);
                #906 = SHAPE_DEFINITION_REPRESENTATION(#905,#907);
                #907 = SHAPE_REPRESENTATION('',(#{(damage == "props item" ? product : solid)}),{context});

                """;
            int end = step.LastIndexOf("ENDSEC;", StringComparison.Ordinal);
            return step[..end] + props.Replace("\r\n", "\n", StringComparison.Ordinal) + step[end..];
        }

        return Pointed(damage);
    }

    [Theory]
    [InlineData("SURFACE_STYLE_USAGE(")]
    [InlineData("SURFACE_SIDE_STYLE(")]
    [InlineData("props item")]
    [InlineData("props representation")]
    public void A_damaged_attribute_record_is_passed_over_and_said_and_the_shape_is_read(string damage)
    {
        Result<ModelNode> read = Read(Damaged(damage));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(1, Solids(read.Value.ToShape().Value));
        Assert.Contains(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped");
    }

    [Fact]
    public void A_damaged_record_of_an_external_file_is_named_by_its_number_in_that_file_and_the_file_in_neutral_words()
    {
        // An external file's records are numbered in it, and the file read knows none of them: named as the main file's,
        // each was #0 (review 1, S4). Read alone, the damaged box names its records by their numbers
        string damaged = Damaged("SURFACE_STYLE_USAGE(");
        string alone = Assert.Single(Read(damaged).Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
        string[] numbers = [.. System.Text.RegularExpressions.Regex.Matches(alone[..alone.IndexOf(". ", StringComparison.Ordinal)], @"#\d+").Select(m => m.Value)];
        Assert.NotEmpty(numbers);
        string folder = Path.Combine(Path.GetTempPath(), "kerf-step70-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(folder);
        try
        {
            // An assembly whose two parts are external files, one of them replaced by the damaged box
            var document = new Kerf.Engine.Exchange.Documents.ExchangeDocument();
            var assembly = document.NewShape();
            document.SetName(assembly, "asm");
            var partA = document.AddShape(Solid.Box(10, 10, 10).Value.Shape, false);
            document.SetName(partA, "partA");
            var partB = document.AddShape(Solid.Box(20, 20, 20).Value.Shape, false);
            document.SetName(partB, "partB");
            document.AddComponent(assembly, partA, new Placement());
            document.AddComponent(assembly, partB, new Placement());
            var writer = new Kerf.Engine.Exchange.Step.Caf.CafWriter();
            Assert.True(writer.Transfer(document, Kerf.Engine.Exchange.Step.ModelType.AsIs, ""));
            string main = Path.Combine(folder, "main.stp");
            Assert.Equal(Kerf.Engine.Exchange.Framework.Selection.ReturnStatus.RetDone, writer.Write(main));
            Assert.True(File.Exists(Path.Combine(folder, "partA.stp")));
            File.WriteAllText(Path.Combine(folder, "partA.stp"), damaged);

            Result<ModelNode> read = Step.Read(main, new StepReadOptions { ReadExternalReferences = true });

            Assert.True(read.IsSuccess, read.Error?.Message);
            string skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
            Assert.Contains(numbers, n => skipped.Contains($"{n} of partA.stp", StringComparison.Ordinal));
            Assert.DoesNotContain("#0", skipped, StringComparison.Ordinal);
            // A sound file meeting a fault of Kerf's own fails the same way, so the words allow both (review 1, N1)
            Assert.Contains("is likely missing or of the wrong kind", skipped, StringComparison.Ordinal);
            Assert.Contains("a fault of Kerf's own is possible too", skipped, StringComparison.Ordinal);
        }
        finally
        {
            Directory.Delete(folder, true);
        }
    }

    [Fact]
    public void A_sound_validation_property_is_read_without_a_warning()
    {
        Result<ModelNode> read = Read(Damaged("props sound"));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.DoesNotContain(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped");
    }
}
