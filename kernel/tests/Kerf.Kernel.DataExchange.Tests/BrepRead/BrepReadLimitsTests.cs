// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Exchange.Brep;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.DataExchange.Tests.BrepRead;

/// <summary>
/// A BREP read bounds and can stop its own work (Swarf's request 70, its BREP part; decisions 2693 to 2698): the items its
/// table of placements makes, the walks its listings multiply, an edge's curves and version-1 faces, and a scaled root's
/// copy are counted before the work and refused past their limits; Cancel is heard in each; a scale the geometry can't take
/// and a placement that isn't rigid are coded failures, never thrown or squared up. Each hostile file is a review's.
/// </summary>
public class BrepReadLimitsTests
{
    private static Result<Shape> Read(byte[] data, ReadLimits? limits = null, CancellationToken cancellationToken = default)
        => Brep.Read(new MemoryStream(data), limits, cancellationToken);

    private static Result<Shape> Read(string text, ReadLimits? limits = null, CancellationToken cancellationToken = default)
        => Read(HostileBrep.Bytes(text), limits, cancellationToken);

    private static long Value(Diagnostic diagnostic, string name)
    {
        Assert.True(diagnostic.TryGetValue(name, out double value), name);
        return (long)value;
    }

    // Refused past `limit`, with little allocated. The allocation is the measure, not the time, which a loaded machine
    // stretches: each walk refused allocates as it goes (a placement composed is a new node), so one that ran on before
    // its refusal would pass the bound, and the count past the limit says the refusal came from the charge, before the work
    private static Diagnostic Refused(Func<Result<Shape>> read, string limit, long maxAllocated = 200_000_000)
    {
        long allocated = GC.GetAllocatedBytesForCurrentThread();
        Result<Shape> result = read();
        Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - allocated, 0, maxAllocated);
        Assert.False(result.IsSuccess);
        Assert.Equal("exchange.limit-exceeded", result.Error!.Code.Value);
        Assert.Contains($"(ReadLimits.{limit})", result.Error.Message, StringComparison.Ordinal);
        Assert.True(Value(result.Error, "count") > Value(result.Error, "limit"));
        return result.Error;
    }

    // ---- The table of placements (decision 2693) ----

    [Theory]
    [InlineData(2_000)]
    [InlineData(50_000)]
    public void A_table_of_placements_making_millions_of_items_is_refused_before_it_holds_them(int lines)
    {
        // Review 6's 610: 50,000 lines (953 KB) held 8 GB and ran out at a 6 GB heap; refused now at two million items,
        // having made them (about 180 MB, which the limit allows)
        Diagnostic text = Refused(() => Read(HostileBrep.Table610(lines)), "MaxPlacementItems", 400_000_000);
        Diagnostic binary = Refused(() => Read(HostileBrep.BinaryTable610(lines)), "MaxPlacementItems", 400_000_000);

        Assert.Equal(2_000_000, Value(text, "limit"));
        Assert.Equal(Value(text, "count"), Value(binary, "count"));
    }

    [Fact]
    public void A_table_at_its_limit_is_read_and_one_item_less_refuses_it()
    {
        // 1,000 elementary moves and a chain of 999: the items each makes and numbers, counted exactly as charged
        string table = HostileBrep.Table610(0);
        Result<Shape> counted = Read(table, new ReadLimits { MaxPlacementItems = 0 });
        long items = 1000 + 1000;
        Assert.Equal(1, Value(counted.Error!, "count"));

        // the chain: its 999 products of one item with the chain so far, then its numbering, 999 items
        items += (999 * 1000 / 2) + 999;
        Assert.True(Read(table, new ReadLimits { MaxPlacementItems = items }).IsSuccess);
        Assert.Equal(items, Value(Read(table, new ReadLimits { MaxPlacementItems = items - 1 }).Error!, "count"));
    }

    [Fact]
    public void Powers_of_a_chain_are_counted_as_they_are_made()
    {
        // A chain of two moves to the power 500 makes 1,000 items a line (ProductMemo keeps it linear), and numbers them
        Assert.True(Read(HostileBrep.Powered(100)).IsSuccess);
        Diagnostic refused = Refused(() => Read(HostileBrep.Powered(1_000)), "MaxPlacementItems");
        Assert.Contains("table of placements", refused.Message, StringComparison.Ordinal);
    }

    // ---- An item's power (decision 2699) ----

    [Theory]
    [InlineData(1_000)]
    [InlineData(1_001)]
    [InlineData(1_000_000)]
    public void A_shape_moved_many_times_by_one_placement_is_read_back_as_Kerf_wrote_it(int moves)
    {
        // Review 2's S1: a shape moved 1,001 times by the same placement holds one item to the power 1,001, which Kerf's
        // own writer writes (as OCCT's does) and round 2's bound refused. Read back alike, text and binary, whatever the power
        Shape shape = Primitives.Box(10, 10, 10).Value.Shape;
        var move = new Placement(Transform3D.Translation(new Vector3D(1, 0, 0)));
        for (int i = 0; i < moves; i++)
        {
            shape = shape.Moved(move);
        }

        Assert.Equal(moves, shape.Placement.FirstPower());
        foreach (bool binary in new[] { false, true })
        {
            var options = new BrepWriteOptions { Binary = binary };
            var written = new MemoryStream();
            Assert.True(Brep.Write(shape, written, options).IsSuccess);
            Result<Shape> read = Read(written.ToArray());
            Assert.True(read.IsSuccess, read.Error?.Message);
            Assert.Equal(moves, read.Value.Placement.FirstPower());
            Assert.Equal(shape.Placement.Transform.TranslationPart, read.Value.Placement.Transform.TranslationPart);
            var again = new MemoryStream();
            Assert.True(Brep.Write(read.Value, again, options).IsSuccess);
            Assert.Equal(written.ToArray(), again.ToArray());
        }
    }

    [Theory]
    [InlineData(2_200)]
    [InlineData(2_600)]
    public void Items_to_large_powers_are_counted_by_their_bits_and_refused_by_the_walks_count(int copies)
    {
        // Review 1's M1, walkpow: 22 KB at 2,200 copies read for 35 to 48 s within every default limit, each item
        // composed working out its turn to the power 2^30 + 1 in 31 rounds, which the counts took as one. Counted by the
        // power's bits now, the table that makes its chain of 700 (each product copying the chain so far, every item of it
        // a power worked out again) is past its limit already, text and binary alike
        string text = HostileBrep.WalkPower(copies, (1 << 30) + 1);
        Diagnostic table = Refused(() => Read(text), "MaxPlacementItems");
        Assert.Equal(Value(table, "count"), Value(Refused(() => Read(HostileBrep.Binary(text)), "MaxPlacementItems"), "count"));

        // And with the table's limit raised, the walk is refused before it starts
        var tableRaised = new ReadLimits { MaxPlacementItems = long.MaxValue };
        Diagnostic walk = Refused(() => Read(text, tableRaised), "MaxTraversalSteps");
        Diagnostic binary = Refused(() => Read(HostileBrep.Binary(text), tableRaised), "MaxTraversalSteps");
        Assert.Contains("check every sub-shape's placement for a scale", walk.Message, StringComparison.Ordinal);
        Assert.Equal(Value(walk, "count"), Value(binary, "count"));

        // The check's steps: each of the chain's 700 items weighs 31 where a power of one weighs 1
        Assert.InRange(CheckSteps(text), 25 * CheckSteps(HostileBrep.WalkPower(copies, 1)), 32 * CheckSteps(HostileBrep.WalkPower(copies, 1)));
    }

    // The steps decision 2694's check for a scale is charged, read unbounded through the engine's reader
    private static long CheckSteps(string text)
    {
        BrepTools.Read(out Shape shape, new StringReader(text));
        using OperationContext.Scope scope = BrepReadBudget.Enter(long.MaxValue, long.MaxValue);
        return BrepReadBudget.Current!.ExplorationSteps(shape.Located(new Placement()), [ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face, ShapeKind.Solid]).Steps;
    }

    [Fact]
    public void Powers_are_read_whatever_their_size_and_refused_only_past_what_an_item_holds()
    {
        // Round 2 refused past 1,000 either way; any power an item holds is read now
        foreach (int power in new[] { 1_000, -1_000, 1_001, -1_001, 1_000_000, int.MaxValue, -int.MaxValue })
        {
            Assert.True(Read(HostileBrep.WalkPower(10, power, chain: 20)).IsSuccess, power.ToString(CultureInfo.InvariantCulture));
        }

        Assert.True(Read(HostileBrep.Binary(HostileBrep.WalkPower(10, 1_001, chain: 20))).IsSuccess);

        // A datum meeting itself adds the powers: two factors of 600 make one item to the power 1,200
        string box = HostileBrep.Root(HostileBrep.Box(), "+1 2");
        Result<Shape> merged = Read(HostileBrep.WithLocations(box, [HostileBrep.Move(1), HostileBrep.P([(1, 600), (1, 600)])]));
        Assert.Equal(1_200, merged.Value.Placement.FirstPower());

        // An item raised again multiplies the powers, worked out in 64 bits: past the 2^31 - 1 an item holds it is refused
        // before it is made, where the engine would wrap it in 32 bits without a word
        box = HostileBrep.Root(HostileBrep.Box(), "+1 3");
        Result<Shape> twice = Read(HostileBrep.WithLocations(box, [HostileBrep.Move(1), HostileBrep.P([(1, 1_000)]), HostileBrep.P([(2, 2)])]));
        Assert.Equal(2_000, twice.Value.Placement.FirstPower());
        Result<Shape> wide = Read(HostileBrep.WithLocations(box, [HostileBrep.Move(1), HostileBrep.P([(1, 1_000)]), HostileBrep.P([(2, int.MaxValue)])]));
        Assert.Equal("exchange.malformed", wide.Error!.Code.Value);
        Assert.Equal(3, Value(wide.Error, "placement"));
        Assert.Equal(1_000L * int.MaxValue, Value(wide.Error, "power"));
        Assert.Contains("to the power 2147483647000", wide.Error.Message, StringComparison.Ordinal);
        Result<Shape> least = Read(HostileBrep.WithLocations(HostileBrep.Root(HostileBrep.Box(), "+1 2"), [HostileBrep.Move(1), HostileBrep.P([(1, int.MinValue)])]));
        Assert.Equal(int.MinValue, Value(least.Error!, "power"));

        // And where a datum meets itself past it: int.MaxValue and one
        Result<Shape> sum = Read(HostileBrep.WithLocations(HostileBrep.Root(HostileBrep.Box(), "+1 2"), [HostileBrep.Move(1), HostileBrep.P([(1, int.MaxValue), (1, 1)])]));
        Assert.Equal(2, Value(sum.Error!, "placement"));
        Assert.Equal(1L + int.MaxValue, Value(sum.Error!, "power"));
        Result<Shape> other = Read(HostileBrep.WithLocations(HostileBrep.Root(HostileBrep.Box(), "+1 2"), [HostileBrep.Move(1), HostileBrep.P([(1, 1), (1, int.MaxValue)])]));
        Assert.Equal(1L + int.MaxValue, Value(other.Error!, "power"));
    }

    [Fact]
    public void A_placement_refuses_a_power_past_what_an_item_holds_rather_than_wrap_it()
    {
        // OCCT multiplies and adds an item's powers in 32 bits and wraps past them; Kerf refuses, as a public type's guard,
        // holding the engine's overflow, and a placement of several items to int.MinValue no longer recurses for ever
        var move = new Placement(Transform3D.Translation(new Vector3D(1, 0, 0)));
        Placement most = move.Power(int.MaxValue);
        Assert.Equal(int.MaxValue, most.FirstPower());
        Assert.NotNull(PowerOverflowException.In(KernelAssert.Throws<ArgumentException>(() => most.Power(2))));
        Assert.Equal(1L + int.MaxValue, PowerOverflowException.In(KernelAssert.Throws<ArgumentException>(() => most.Multiplied(move)))!.Power);
        Placement two = move.Multiplied(new Placement(Transform3D.Translation(new Vector3D(0, 1, 0))));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => two.Power(int.MinValue));
    }

    [Fact]
    public void A_placement_to_the_least_power_is_refused_alike_on_one_item_and_several_with_the_power_as_asked()
    {
        // Review 3's N1: one item threw the argument exception and several the range exception, which said 2147483648 for
        // the −2147483648 asked; both now give the range exception holding the overflow, with the power asked
        var move = new Placement(Transform3D.Translation(new Vector3D(1, 0, 0)));
        Placement two = move.Multiplied(new Placement(Transform3D.Translation(new Vector3D(0, 1, 0))));
        foreach (Placement placement in new[] { move, two })
        {
            ArgumentOutOfRangeException refused = KernelAssert.Throws<ArgumentOutOfRangeException>(() => placement.Power(int.MinValue));
            Assert.Equal(int.MinValue, PowerOverflowException.In(refused)!.Power);
            Assert.Contains("to the power -2147483648,", refused.Message, StringComparison.Ordinal);
            Assert.True(Kerf.Engine.Foundation.Refusal.IsFailure(refused));
            Assert.False(Kerf.Engine.Foundation.FailureDiagnostics.IsBug(refused));
            // The caller's, as every argument the kernel refuses is (decisions 3034 and 91052)
            Assert.Equal(Whose.Caller, Diagnostic.Whose(refused));
        }

        // One past it is held, and inverts; the identity to it is the identity, a right answer, as before
        Assert.Equal(-int.MaxValue, move.Power(-int.MaxValue).FirstPower());
        Assert.True(new Placement().Power(int.MinValue).IsIdentity);
    }

    [Theory]
    [InlineData(2.0)]
    [InlineData(0.5)]
    public void A_scale_raised_past_what_a_number_holds_is_refused_at_the_root_and_below_it(double factor)
    {
        // Review 1's infscale: a scale of 2 (or a half) to the power 2,000, infinite (or zero). Round 2 refused it for the
        // power; read now, at the root it can't be made part of the geometry, and below it it is a scale Kerf doesn't
        // take, said without a value where it isn't a number a value holds (it threw out of the read)
        string[] locations = [HostileBrep.M(factor, 0, 0, 0, 0, factor, 0, 0, 0, 0, factor, 0), HostileBrep.P([(1, 2_000)])];
        Result<Shape> root = Read(HostileBrep.Root(HostileBrep.WithLocations(HostileBrep.Box(), locations), "+1 2"));
        Result<Shape> below = Read(HostileBrep.ShellPlacedBy(locations, 2));
        Assert.Equal("exchange.malformed", root.Error!.Code.Value);
        Assert.Equal("exchange.malformed", below.Error!.Code.Value);
        Assert.Contains("with a scale", below.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_root_scale_made_tiny_by_a_product_of_scales_is_refused_as_composed_not_only_as_a_power()
    {
        // Review 3's N2: two entries each scaled by 1e-60 pass decision 2698's test, as each one's cube, 1e-180, is normal,
        // but their product's cube, 1e-360, is zero; the words name composing, which a power or a product does
        string[] locations =
        [
            HostileBrep.M(1e-60, 0, 0, 0, 0, 1e-60, 0, 0, 0, 0, 1e-60, 0),
            HostileBrep.M(1e-60, 0, 0, 0, 0, 1e-60, 0, 0, 0, 0, 1e-60, 0),
            HostileBrep.P([(1, 1), (2, 1)]),
        ];
        Result<Shape> root = Read(HostileBrep.Root(HostileBrep.WithLocations(HostileBrep.Box(), locations), "+1 3"));
        Assert.Equal("exchange.malformed", root.Error!.Code.Value);
        Assert.Contains("made by composing scaling placements", root.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void The_walks_own_composition_at_64_levels_is_counted_by_the_powers_it_makes()
    {
        // Review 2's nested composition: 64 compounds, every reference placed by one of 64 entries A^(k − j), so each place
        // composes one item whose power is its path's sum, up to 64k. Each such composition is charged the bits of the
        // most the powers along the way can reach, so the count grows with the powers' bits as the work does
        long small = CheckSteps(HostileBrep.Nested(64, 4, 64)), large = CheckSteps(HostileBrep.Nested(64, 4, 1 << 24));
        Assert.InRange(large, 3 * small, 32 * small);

        // Read, the deepest place holding one item to the power its path adds up to
        string nested = HostileBrep.Nested(64, 4, 1 << 24);
        Result<Shape> read = Read(nested);
        Assert.True(read.IsSuccess, read.Error?.Message);
        long deepest = 0;
        for (var vertices = new Explorer(read.Value, ShapeKind.Vertex); vertices.More(); vertices.Next())
        {
            deepest = Math.Max(deepest, Math.Abs((long)vertices.Current().Placement.FirstPower()));
        }

        Assert.InRange(deepest, 64L * ((1 << 24) - 63), 72L << 24);
        Assert.Equal("exchange.limit-exceeded", Read(nested, new ReadLimits { MaxTraversalSteps = large - 1 }).Error!.Code.Value);
        Assert.True(Read(nested, new ReadLimits { MaxTraversalSteps = large + 100_000 }).IsSuccess);

        // At the default limit, review 2's widest (2^16 paths, a level of 11), at powers its count reaches fastest: refused
        // before the walk, with little allocated, where it walked for 22 s at round 2's bound
        Refused(() => Read(HostileBrep.Nested(64, 16, 1 << 24)), "MaxTraversalSteps", 20_000_000);

        // Past what an item holds, the walk refuses its composition rather than wrap it: 64 levels of about 2^26 pass 2^31
        Result<Shape> past = Read(HostileBrep.Nested(64, 4, 1 << 26), new ReadLimits { MaxTraversalSteps = long.MaxValue });
        Assert.Equal("exchange.malformed", past.Error!.Code.Value);
        Assert.True(Value(past.Error, "power") > int.MaxValue);
        Assert.Contains("compose an item to the power", past.Error.Message, StringComparison.Ordinal);
    }

    // ---- The walks (decision 2694) ----

    [Fact]
    public void Placements_composed_along_the_check_for_a_scale_are_counted_before_it()
    {
        // Review 7's M1: 20,000 copies of a box, every sub-shape placed by a chain of 700 (794 KB). The check walked every
        // place composing each chain, deaf to Cancel: 117 s; refused now before the walk
        string walk = HostileBrep.Walk(20_000, 700);
        Diagnostic text = Refused(() => Read(walk), "MaxTraversalSteps");
        Diagnostic binary = Refused(() => Read(HostileBrep.Binary(walk)), "MaxTraversalSteps");

        Assert.Contains("check every sub-shape's placement for a scale", text.Message, StringComparison.Ordinal);
        Assert.Equal(Value(text, "count"), Value(binary, "count"));
    }

    [Fact]
    public void Twenty_thousand_placed_boxes_moved_once_or_twice_are_read()
    {
        Result<Shape> twice = Read(HostileBrep.Walk(20_000, 2));
        Assert.True(twice.IsSuccess, twice.Error?.Message);
        Assert.Equal(20_000, twice.Value.AllSolids().Length);
        Assert.True(Read(HostileBrep.Walk(2_000, 1)).IsSuccess);
    }

    [Fact]
    public void Shapes_listed_many_times_at_each_level_are_refused_before_the_walk()
    {
        // A wire listing an edge 1,000 times in a face listing it 1,000 times, and so up: 10^12 places from 23 KB, which the
        // check walked for ever; 30 times each is read
        Diagnostic text = Refused(() => Read(HostileBrep.Listed(1_000)), "MaxTraversalSteps");
        Assert.True(Value(text, "count") > 1_000_000_000_000);
        Assert.True(Read(HostileBrep.Listed(30)).IsSuccess);
        Refused(() => Read(HostileBrep.Binary(HostileBrep.Listed(100))), "MaxTraversalSteps");
    }

    [Fact]
    public void The_count_of_the_check_is_the_explorers_steps()
    {
        // A box: for vertices the explorer passes the shell, 6 faces, 6 wires, 24 edge uses and 48 vertex uses; for edges
        // all but the vertices; for faces the shell and the faces; for solids the root itself. Its copy holds 86 places
        Shape box = Kerf.Construction.Primitives.Box(1, 2, 3).Value.Shape;
        using OperationContext.Scope scope = BrepReadBudget.Enter(long.MaxValue, long.MaxValue);
        (long steps, long uses) = BrepReadBudget.Current!.ExplorationSteps(box, [ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face, ShapeKind.Solid]);
        Assert.Equal(85 + 37 + 7 + 1, steps);
        Assert.Equal(86, uses);

        // Two placed copies in a compound: each copy at its place, and each placement of one item composed there
        Shape pair = Compound.Create([box.Moved(Kerf.Geometry.Transform3D.Translation(new Kerf.Geometry.Vector3D(5, 0, 0))),
                                      box.Moved(Kerf.Geometry.Transform3D.Translation(new Kerf.Geometry.Vector3D(9, 0, 0)))]);
        (long pairSteps, long pairUses) = BrepReadBudget.Current!.ExplorationSteps(pair, [ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face, ShapeKind.Solid]);
        Assert.Equal((2 * 2 * 4) + (2 * (85 + 37 + 7)), pairSteps);
        Assert.Equal(1 + (2 * 86), pairUses);
    }

    [Fact]
    public void Curves_added_to_one_edge_are_counted_as_each_is_compared()
    {
        // Builder 8's: R curves on R planes cost R squared over two comparisons (100,000 took 14 s); and on one plane at
        // placements of 1,000 items that differ only at their far ends, each comparison reads them all
        Assert.True(Read(HostileBrep.Curves(3_000, longPlacements: false)).IsSuccess);
        Diagnostic many = Refused(() => Read(HostileBrep.Curves(30_000, longPlacements: false)), "MaxTraversalSteps");
        Assert.Contains("add each curve of an edge", many.Message, StringComparison.Ordinal);
        Refused(() => Read(HostileBrep.Binary(HostileBrep.Curves(3_000, longPlacements: false)), new ReadLimits { MaxTraversalSteps = 1_000_000 }), "MaxTraversalSteps");

        // 300 curves on 300 planes compare cheaply; on one plane at long placements each comparison reads 1,000 items, and
        // is charged so: the same limit reads the one and refuses the other
        var limit = new ReadLimits { MaxTraversalSteps = 10_000_000 };
        Assert.True(Read(HostileBrep.Curves(300, longPlacements: false), limit).IsSuccess);
        Diagnostic longOnes = Refused(() => Read(HostileBrep.Curves(300, longPlacements: true), limit), "MaxTraversalSteps");
        Assert.Contains("add each curve of an edge", longOnes.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Version_one_faces_are_counted_before_they_are_finished_used_or_not()
    {
        // Builder 8's: a face the root doesn't use, its wire listing an edge 20,000 times and it listing the wire 20,000
        // times (217 KB): finished all the same in version-1 data, 12 s deaf to Cancel; version 3 doesn't finish faces
        Diagnostic v1 = Refused(() => Read(HostileBrep.OrphanFace(20_000, 20_000, v1: true)), "MaxTraversalSteps");
        Assert.Contains("finish the faces of version-1 data", v1.Message, StringComparison.Ordinal);
        Assert.True(Read(HostileBrep.OrphanFace(20_000, 20_000, v1: false)).IsSuccess);
        Assert.True(Read(HostileBrep.OrphanFace(3_000, 3_000, v1: true)).IsSuccess);

        // Binary version 1 finishes its faces too: a face used beside the box
        Diagnostic binary = Refused(() => Read(HostileBrep.Binary(HostileBrep.UsedFace(20_000, 20_000), version1: true)), "MaxTraversalSteps");
        Assert.Contains("finish the faces of version-1 data", binary.Message, StringComparison.Ordinal);
    }

    // ---- The scaled root's copy (decision 2695) ----

    [Fact]
    public void A_scaled_root_over_a_million_placed_boxes_is_refused_before_its_copy()
    {
        // A copy holding a million boxes apart: 5.7 s and 4.2 GB allocated, 3.6 GB at the peak, from 4 KB
        Diagnostic refused = Refused(() => Read(HostileBrep.ScaledCopies(3)), "MaxExpandedShapes");
        Assert.Equal(1 + 100 + 10_000 + (1_000_000 * 86L), Value(refused, "count"));

        Result<Shape> tenThousand = Read(HostileBrep.ScaledCopies(2));
        Assert.True(tenThousand.IsSuccess, tenThousand.Error?.Message);
        Assert.Equal(10_000 * 8000.0, tenThousand.Value.IntegrateVolume().Value, 3);
    }

    // ---- Failures, never thrown (decision 2697) ----

    [Theory]
    [InlineData(1e100)]
    [InlineData(1e300)]
    public void A_root_scaled_past_what_the_geometry_holds_is_a_failure_not_an_exception(double scale)
    {
        // Review 6: 1e100 threw DomainErrorException out of the Result
        Result<Shape> read = Read(HostileBrep.RootPlaced(scale, 0, 0, 0, 0, scale, 0, 0, 0, 0, scale, 0));
        Assert.False(read.IsSuccess);
        Assert.Equal("exchange.malformed", read.Error!.Code.Value);
        Assert.Contains("scale", read.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_root_scaled_small_or_moved_far_is_read_as_before()
    {
        Assert.True(Read(HostileBrep.RootPlaced(1e-100, 0, 0, 0, 0, 1e-100, 0, 0, 0, 0, 1e-100, 0)).IsSuccess);
        Assert.True(Read(HostileBrep.RootPlaced(1, 0, 0, 1e120, 0, 1, 0, 0, 0, 0, 1, 0)).IsSuccess);
        Assert.True(Read(HostileBrep.RootPlaced(2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0)).IsSuccess);
    }

    [Fact]
    public void Compounds_nested_too_deep_are_refused_as_past_a_limit()
    {
        // The engine's guard (decision 1854) in a read refuses the read with its limit, as STEP's does (decision 2892):
        // said as malformed before, which a well-formed file isn't
        string box = HostileBrep.Box();
        // each compound holds the one before it, the first the box; references count from the end of the table
        var compounds = Enumerable.Range(0, 70).Select(i => $"Co\n\n1100000\n+{71 - i} 0 *").ToList();
        Result<Shape> read = Read(HostileBrep.Appended(box, compounds, "+1 0"));
        Assert.Equal("exchange.limit-exceeded", read.Error!.Code.Value);
        Assert.Equal(64, Value(read.Error, "limit"));
    }

    // ---- Placements that aren't rigid (decision 2698) ----

    [Theory]
    [InlineData(8, false)]
    [InlineData(9, true)]
    [InlineData(10, true)]
    [InlineData(12, true)]
    [InlineData(15, true)]
    public void A_turn_is_judged_alike_at_the_root_and_below_it_however_many_digits_it_is_written_to(int digits, bool reads)
    {
        // Review 1's S1: below the root a turn written to fewer than about fourteen digits was refused as "a scale"; now
        // one tolerance holds at every level. This turn departs by 1e-8 at 8 digits, 5.8e-10 at 9 and 5.2e-11 at 10
        double[] turn = HostileBrep.TurnWritten(digits);
        foreach ((string where, string text) in new[] { ("root", HostileBrep.RootPlaced(turn)), ("below", HostileBrep.ShellPlaced(turn)) })
        {
            Result<Shape> read = Read(text);
            if (!reads)
            {
                Assert.Equal("exchange.malformed", read.Error!.Code.Value);
                Assert.Contains("isn't rigid", read.Error.Message, StringComparison.Ordinal);
                Assert.Equal(1, Value(read.Error, "placement"));
                continue;
            }

            Assert.True(read.IsSuccess, $"{digits} digits, {where}: {read.Error?.Message}");
            Assert.Equal(1_000, read.Value.IntegrateVolume().Value, 6);

            // Squared up to the turn as it was read: no placement holds a scale the kernel's operations would refuse
            for (var faces = new Explorer(read.Value, ShapeKind.Face); faces.More(); faces.Next())
            {
                Assert.InRange(Math.Abs(Math.Abs(faces.Current().Placement.Transform.ScaleFactor) - 1.0), 0, 1e-14);
            }
        }
    }

    [Fact]
    public void Below_the_root_a_scale_a_little_off_one_is_refused_as_a_scale_that_may_be_a_turn_written_short()
    {
        // Rigid but for a uniform scale past the tolerance: a real scale more often than a turn written short, whose
        // rounding seldom lengthens every column alike (review 2's N1), so said as the scale it is, and that it may be
        // such a turn; a scale of 2 is said as the scale alone
        double k = 1 + 5e-9;
        Result<Shape> near = Read(HostileBrep.ShellPlaced(k, 0, 0, 0, 0, k, 0, 0, 0, 0, k, 0));
        Assert.Equal("exchange.malformed", near.Error!.Code.Value);
        Assert.Contains("with a scale of 1.000000005,", near.Error.Message, StringComparison.Ordinal);
        Assert.Contains("may also be a turn written to fewer than ten significant digits", near.Error.Message, StringComparison.Ordinal);
        Assert.True(near.Error.TryGetValue("scale", out double scale));
        Assert.Equal(k, scale, 15);

        Result<Shape> two = Read(HostileBrep.ShellPlaced(2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0));
        Assert.Contains("with a scale of 2,", two.Error!.Message, StringComparison.Ordinal);

        // At the root the same placement is a scale made part of the geometry, as before
        Result<Shape> root = Read(HostileBrep.RootPlaced(k, 0, 0, 0, 0, k, 0, 0, 0, 0, k, 0));
        Assert.True(root.IsSuccess, root.Error?.Message);
    }

    public static TheoryData<string, double[]> NotRigid => new()
    {
        { "shear y += x", [1, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1, 0] },
        { "shear x += y", [1, 1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0] },
        { "uneven 2, 1, 0.5", [2, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0.5, 0] },
        { "uneven 2, 1, 1", [2, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0] },
        { "shear 1e-6", [1, 0, 0, 0, 1e-6, 1, 0, 0, 0, 0, 1, 0] },
        { "a turn to 6 digits", [0.866025, -0.5, 0, 0, 0.5, 0.866025, 0, 0, 0, 0, 1, 0] },
        // fuzzing found it: a departure past what a double holds threw out of the Result as the value was given
        { "columns 1e300 and 1e-300 long", [1e300, 0, 0, 0, 0, 1e-300, 0, 0, 0, 0, 1, 0] },
    };

    [Theory]
    [MemberData(nameof(NotRigid))]
    public void A_placement_that_isnt_rigid_is_refused_at_the_root_and_below_it(string name, double[] matrix)
    {
        // Review 6's S1: squared up without a word, a shear turned the box 45 degrees
        foreach (string text in new[] { HostileBrep.RootPlaced(matrix), HostileBrep.ShellPlaced(matrix) })
        {
            Result<Shape> read = Read(text);
            Assert.False(read.IsSuccess, name);
            Assert.Equal("exchange.malformed", read.Error!.Code.Value);
            Assert.Equal(1, Value(read.Error, "placement"));
            Assert.Contains("isn't rigid", read.Error.Message, StringComparison.Ordinal);
        }
    }

    public static TheoryData<string, double[]> Rigid => new()
    {
        { "a turn to 15 digits", [0.866025403784439, -0.5, 0, 0, 0.5, 0.866025403784439, 0, 0, 0, 0, 1, 0] },
        { "a mirror", [-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0] },
        { "a shear of 1e-10", [1, 0, 0, 0, 1e-10, 1, 0, 0, 0, 0, 1, 0] },
        { "a turn scaled by 25.4", [25.4 * 0.866025403784439, -25.4 * 0.5, 0, 3, 25.4 * 0.5, 25.4 * 0.866025403784439, 0, 4, 0, 0, 25.4, 5] },
    };

    [Theory]
    [MemberData(nameof(Rigid))]
    public void A_rigid_placement_or_a_similarity_is_read_at_the_root(string name, double[] matrix)
    {
        Result<Shape> read = Read(HostileBrep.RootPlaced(matrix));
        Assert.True(read.IsSuccess, $"{name}: {read.Error?.Message}");
    }

    [Fact]
    public void A_placement_that_isnt_rigid_in_binary_data_is_refused()
    {
        // Binary data holds the matrix as it was given; written by the engine's own writer from a squared-up shape it
        // would be rigid, so the table is written here: the shear replaces the box's placement
        byte[] data = HostileBrep.BinaryTable610(0);
        int at = data.AsSpan().IndexOf("Locations 1001\n"u8) + "Locations 1001\n"u8.Length + 1;
        System.Buffers.Binary.BinaryPrimitives.WriteDoubleLittleEndian(data.AsSpan(at + (4 * 8)), 1.0);
        Result<Shape> read = Read(data);
        Assert.Equal("exchange.malformed", read.Error!.Code.Value);
        Assert.Equal(1, Value(read.Error, "placement"));
    }

    // ---- Cancel (decision 2696) ----

    public static TheoryData<string, int> Walks => new()
    {
        { "table", 50 }, { "table", 300 },
        { "check", 50 }, { "check", 400 }, { "check", 1_500 },
        { "listed", 50 }, { "listed", 600 },
        { "curves", 50 }, { "curves", 500 },
        { "face", 50 }, { "face", 700 },
        { "walkpow", 50 }, { "walkpow", 1_500 },
        { "walkpow-binary", 50 }, { "walkpow-binary", 1_500 },
        { "nested", 50 }, { "nested", 1_500 },
        { "wide", 50 }, { "wide", 300 }, { "wide", 1_000 },
    };

    // Each walk made long by raising its limits far past the data, so Cancel lands in it
    private static (byte[] Data, ReadLimits Limits) Long(string walk) => walk switch
    {
        "table" => (HostileBrep.Bytes(HostileBrep.Table610(5_000)), new ReadLimits { MaxPlacementItems = long.MaxValue }),
        "check" => (HostileBrep.Bytes(HostileBrep.Walk(3_000, 700)), new ReadLimits { MaxTraversalSteps = long.MaxValue }),
        "listed" => (HostileBrep.Bytes(HostileBrep.Listed(300)), new ReadLimits { MaxTraversalSteps = long.MaxValue }),
        "curves" => (HostileBrep.Bytes(HostileBrep.Curves(40_000, longPlacements: false)), new ReadLimits { MaxTraversalSteps = long.MaxValue }),
        "face" => (HostileBrep.Bytes(HostileBrep.OrphanFace(20_000, 20_000, v1: true)), new ReadLimits { MaxTraversalSteps = long.MaxValue }),
        // review 1's walkpow at the power 2^30 + 1, 31 rounds an item, deaf for minutes before
        "walkpow" => (HostileBrep.Bytes(HostileBrep.WalkPower(3_000, (1 << 30) + 1)), new ReadLimits { MaxTraversalSteps = long.MaxValue, MaxPlacementItems = long.MaxValue }),
        "walkpow-binary" => (HostileBrep.Binary(HostileBrep.WalkPower(3_000, (1 << 30) + 1)), new ReadLimits { MaxTraversalSteps = long.MaxValue, MaxPlacementItems = long.MaxValue }),
        // review 2's composition at 64 levels, each place an item to a power of up to about 2^30
        "nested" => (HostileBrep.Bytes(HostileBrep.Nested(64, 16, 1 << 24)), new ReadLimits { MaxTraversalSteps = long.MaxValue }),
        // Swarf's FreeCAD round 8: one entry of the table, a shell naming one face 4,000,000 times, read whole and deaf to
        // Cancel for up to 2.2 s; heard within the entry now, and in the walks after it (decision 2689)
        "wide" => (HostileBrep.Bytes(HostileBrep.Wide(4_000_000)), new ReadLimits()),
        _ => throw new ArgumentOutOfRangeException(nameof(walk)),
    };

    [Theory]
    [MemberData(nameof(Walks))]
    public void Each_walk_hears_Cancel_soon_after_it_is_asked(string walk, int afterMilliseconds)
    {
        // Each of these took seconds to minutes, and each but the table's ignored Cancel. Heard within tens of
        // milliseconds on this PC under load; a loaded machine can hold the reading thread off for longer now and then,
        // so a read that stops late is tried again, twice: a walk deaf to Cancel runs on for seconds every time. A read
        // that went on past the Cancel and then finished, rather than throwing, didn't hear it, however soon it ended
        // (review 2's N3: the table, read whole in about 1.2 s, could finish inside the time allowed): only a Cancel asked
        // within the last moments of a read may be met by its end
        (byte[] data, ReadLimits limits) = Long(walk);
        (long latency, bool heard) = (long.MaxValue, false);
        for (int attempt = 0; attempt < 3 && !Heard(latency, heard); attempt++)
        {
            (latency, heard) = CancelLatency(data, limits, afterMilliseconds);
        }

        Assert.True(Heard(latency, heard), FormattableString.Invariant($"stopped {latency} ms after Cancel was asked, {(heard ? "hearing it" : "finishing without it")}"));
    }

    private static bool Heard(long latency, bool heard) => latency <= (heard ? 1_000 : 50);

    // How long after Cancel was asked the read stopped, and whether by hearing it or by finishing; negative where it
    // finished before the Cancel was asked (nothing left to hear). The time is taken as the read stops, before the ask is
    // looked at, so a Cancel asked as the read finishes can't fail it (review 1's N1)
    private static (long Latency, bool Heard) CancelLatency(byte[] data, ReadLimits limits, int afterMilliseconds)
    {
        using var cancel = new CancellationTokenSource();
        var time = Stopwatch.StartNew();
        long asked = long.MaxValue;
        using var timer = new Timer(_ =>
        {
            Interlocked.Exchange(ref asked, time.ElapsedMilliseconds);
            try
            {
                cancel.Cancel();
            }
            catch (ObjectDisposedException)
            {
                // the read and its token finished first
            }
        }, null, afterMilliseconds, Timeout.Infinite);

        bool heard = false;
        try
        {
            Read(data, limits, cancel.Token);
        }
        catch (OperationCanceledException)
        {
            heard = true;
        }

        long stopped = time.ElapsedMilliseconds;
        timer.Change(Timeout.Infinite, Timeout.Infinite);
        long when = Interlocked.Read(ref asked);
        return (when == long.MaxValue ? -1 : stopped - when, heard);
    }

    [Fact]
    public void A_read_cancelled_before_it_starts_throws()
    {
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        Assert.ThrowsAny<OperationCanceledException>(() => Read(HostileBrep.Box(), cancellationToken: cancelled.Token));
    }

    // ---- Real data (decisions 2693 to 2698 change nothing it reads) ----

    public static TheoryData<string> LargestReal =>
    [
        "bug28402_hugeassembly.brep", "bug30511_hugeassembly0.brep", "bug29502_split_faces.brep", "buc60753.brep", "bug26701_crash_tbb.brep",
        "bug24867_pump.brep", "bug27845_shape.brep",
    ];

    [Theory]
    [MemberData(nameof(LargestReal))]
    public void OCCTs_largest_real_counts_read_with_each_limit_at_a_fifth_of_its_default(string file)
    {
        // The files of OCCT's data that charge each count most (the whole corpus measured: the most placement items 67,591,
        // the most walk steps 17,684,602; the most sub-shapes listed 9,723, bug27845_shape.brep, decision 2687): read alike
        // with every limit at a fifth, so the defaults keep a margin of five
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "brep", file);
        if (!File.Exists(path))
        {
            // OCCT's test data (kernel/.deps) isn't fetched everywhere: the corpus runs where it is
            return;
        }

        byte[] data = File.ReadAllBytes(path);
        ReadLimits fifth = new()
        {
            MaxPlacementItems = ReadLimits.Default.MaxPlacementItems / 5, MaxTraversalSteps = ReadLimits.Default.MaxTraversalSteps / 5,
            MaxSubShapes = ReadLimits.Default.MaxSubShapes / 5,
        };

        Result<Shape> limited = Read(data, fifth);
        Result<Shape> unlimited = Read(data, new ReadLimits { MaxPlacementItems = long.MaxValue, MaxTraversalSteps = long.MaxValue, MaxSubShapes = long.MaxValue });

        Assert.True(limited.IsSuccess, limited.Error?.Message);
        var a = new MemoryStream();
        var b = new MemoryStream();
        Brep.Write(limited.Value, a);
        Brep.Write(unlimited.Value, b);
        Assert.Equal(b.ToArray(), a.ToArray());
    }
}
