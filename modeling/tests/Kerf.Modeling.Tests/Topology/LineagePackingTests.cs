// How a lineage keeps where each sub-shape was first (decision 32718): a key as one number where it fits, and the keys of a
// sub-shape kept apart packed a number each, falling back to the whole keys where one doesn't fit. Every key must come back
// exactly as it went in, whichever way it was kept. The packers are private to Lineage, so they are reached by reflection.
using System.Collections.Immutable;
using System.Reflection;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class LineagePackingTests
{
    private const BindingFlags All = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.Instance;
    private static readonly Type Packer = typeof(Lineage).GetNestedType("KeyPacker", All)!;
    private static readonly Type Apart = typeof(Lineage).GetNestedType("KeysApart", All)!;
    private static readonly Type Bits = typeof(Lineage).GetNestedType("BornBits", All)!;

    // The sets kept apart, packed against the ancestors as Lineage.Of packs them, and each set read back
    private static List<ImmutableArray<SubKey>> RoundTrip(ImmutableArray<HistoryStep> ancestors, List<ImmutableArray<SubKey>> sets)
    {
        var packer = Activator.CreateInstance(Packer, All, null, [ancestors], null)!;
        var apart = Apart.GetMethod("Of", All)!.Invoke(null, [sets, packer])!;
        var paths = (CopyPath[]?)Packer.GetProperty("Paths", All)!.GetValue(packer);
        var at = Apart.GetMethod("At", All)!;
        Assert.Equal(sets.Count, (int)Apart.GetProperty("Count", All)!.GetValue(apart)!);
        Assert.ThrowsAny<TargetInvocationException>(() => at.Invoke(apart, [sets.Count, ancestors, paths]));
        return [.. Enumerable.Range(0, sets.Count).Select(k => (ImmutableArray<SubKey>)at.Invoke(apart, [k, ancestors, paths])!)];
    }

    private static void SameKeys(List<ImmutableArray<SubKey>> sets, List<ImmutableArray<SubKey>> back)
    {
        for (int k = 0; k < sets.Count; k++)
            Assert.True(sets[k].SequenceEqual(back[k]), $"set {k}: {string.Join(", ", sets[k])} came back as {string.Join(", ", back[k])}");
    }

    [Fact]
    public void KeysThatDontFitANumberComeBackWhole()
    {
        // A key whose index is past the 20 bits a number keeps (2^20), and one whose step isn't among the lineage's
        // ancestors, can't be packed, so their sets are kept whole; the sets beside them, packed, come back the same
        var a = new HistoryStep("A");
        var b = new HistoryStep("B");
        var stranger = new HistoryStep("C");
        ImmutableArray<HistoryStep> ancestors = [a, b];
        var moved = CopyPath.Then(null, Mark.Moved(ancestors));
        var movedTwice = CopyPath.Then(moved, Mark.Moved(ancestors));
        var sets = new List<ImmutableArray<SubKey>>
        {
            ImmutableArray.Create(new SubKey(a, 0), new SubKey(b, 5, moved)),
            ImmutableArray.Create(new SubKey(a, 1), new SubKey(stranger, 2)),
            ImmutableArray.Create(new SubKey(a, 1 << 20), new SubKey(b, 3)),
            ImmutableArray.Create(new SubKey(b, (1 << 20) - 1, movedTwice), new SubKey(a, 7, moved), new SubKey(a, 7)),
            ImmutableArray.Create(new SubKey(a, 0)),
        };
        SameKeys(sets, RoundTrip(ancestors, sets));
    }

    [Fact]
    public void KeysWhosePathAndStepDontFitANumberComeBackWhole()
    {
        // With 1000 ancestors, a key's step and path together count past 2047 from its third path on (2 × 1000 + its
        // step's place), so it can't be one number; its set is kept whole, and the others still packed
        var ancestors = Enumerable.Range(0, 1000).Select(i => new HistoryStep("S" + i)).ToImmutableArray();
        var paths = Enumerable.Range(0, 4).Select(_ => CopyPath.Then(null, Mark.Moved(ancestors))).ToArray();
        var sets = new List<ImmutableArray<SubKey>>
        {
            ImmutableArray.Create(new SubKey(ancestors[999], 1, paths[0]), new SubKey(ancestors[5], 2, paths[1])),
            ImmutableArray.Create(new SubKey(ancestors[999], 1, paths[2]), new SubKey(ancestors[5], 2, paths[3])),
            ImmutableArray.Create(new SubKey(ancestors[47], 9), new SubKey(ancestors[48], 10, paths[0])),
        };
        SameKeys(sets, RoundTrip(ancestors, sets));
    }

    [Fact]
    public void BornBitsGiveBackEveryCodeTheyWereGiven()
    {
        // Where each sub-shape was first: BornHere (−1), the kth set kept apart (−2 − k), or a packed key (its step's place
        // and path, shifted past its 20 bits of index), as many bits each as the largest needs
        foreach (var born in new[]
        {
            new[] { -1, -2, -3, -4, (3 << 20) | 17, 0, -1, (2047 << 20) | ((1 << 20) - 1), -5 },
            [-2],
            [-1, -1],
            [0, 1, 2, -2],
            [.. Enumerable.Range(0, 300).Select(i => i % 3 == 0 ? -2 - i / 3 : (i << 20) | i)],
        })
        {
            var bits = Bits.GetMethod("Of", All)!.Invoke(null, [born])!;
            int apart = born.Where(v => v <= -2).Select(v => -1 - v).DefaultIfEmpty(0).Max();
            var at = Bits.GetMethod("At", All)!;
            for (int i = 0; i < born.Length; i++)
                Assert.Equal(born[i], (int)at.Invoke(bits, [i, apart])!);
        }
    }
}
