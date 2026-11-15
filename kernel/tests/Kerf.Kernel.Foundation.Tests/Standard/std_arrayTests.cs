// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using System.Runtime.CompilerServices;
using Kerf.Engine.Foundation.Std;

namespace Kerf.Kernel.Foundation.Tests.Standard;

// The std::array types keep their elements in plain fields and reach them through a span over the first, which holds
// only if the fields are laid out in order with no gap. These tests set each field by reflection and read it back
// through the indexer, for element types with and without references.
public class std_arrayTests
{
    private struct Mixed
    {
        public string? Name;
        public double Value;
        public bool Flag;
    }

    [Fact]
    public void Fields_are_laid_out_in_order_with_no_gap()
    {
        CheckLayout<Array2<double>, double>(2, i => i + 0.5);
        CheckLayout<Array3<int>, int>(3, i => i + 1);
        CheckLayout<Array3<bool>, bool>(3, i => i % 2 == 1);
        CheckLayout<Array4<float>, float>(4, i => i * 2f);
        CheckLayout<Array5<double>, double>(5, i => -i);
        CheckLayout<Array8<int>, int>(8, i => i * 7);
        CheckLayout<Array9<double>, double>(9, i => i * 0.25);
        CheckLayout<Array16<double>, double>(16, i => i * 3.0);
        CheckLayout<Array20<double>, double>(20, i => 1.0 / (i + 1));
        CheckLayout<Array3<string>, string>(3, i => "s" + i);
        CheckLayout<Array20<string>, string>(20, i => "s" + i);
        CheckLayout<Array4<Mixed>, Mixed>(4, i => new Mixed { Name = "m" + i, Value = i, Flag = i == 2 });
        CheckLayout<Array20<System.Numerics.Complex>, System.Numerics.Complex>(20, i => new System.Numerics.Complex(i, -i));
    }

    [Fact]
    public void Indexer_At_and_spans_read_and_write_the_same_elements()
    {
        var a = Array3<double>.Of(1, 2, 3);
        Assert.Equal(3, a.Length);
        a[1] = 20;
        a.At(2) = 30;
        a.AsSpan()[0] = 10;
        Assert.Equal([10.0, 20.0, 30.0], a.AsReadOnlySpan().ToArray());
        Assert.Equal(20.0, a[1]);

        var copy = a;
        copy[0] = -1;
        Assert.Equal(10.0, a[0]);
    }

    [Fact]
    public void A_nested_array_is_written_in_place_through_At()
    {
        Array4<Array4<double>> m = default;
        m.At(2)[3] = 5;
        m.At(0).At(1) = 7;
        Assert.Equal(5.0, m[2][3]);
        Assert.Equal(7.0, m[0][1]);
    }

    [Fact]
    public void An_index_out_of_range_throws()
    {
        var a = new Array2<int>(1, 2);
        Assert.Throws<IndexOutOfRangeException>(() => a[2]);
        Assert.Throws<IndexOutOfRangeException>(() => a[-1]);
        Assert.Throws<IndexOutOfRangeException>(() => { a.At(2) = 0; });
        Array20<double> b = default;
        Assert.Throws<IndexOutOfRangeException>(() => { b[20] = 1; });
    }

    private static void CheckLayout<TArray, T>(int count, Func<int, T> value) where TArray : struct
    {
        Assert.Equal(count * Unsafe.SizeOf<T>(), Unsafe.SizeOf<TArray>());
        object boxed = default(TArray);
        for (int i = 0; i < count; i++)
        {
            FieldInfo field = typeof(TArray).GetField("_e" + i, BindingFlags.NonPublic | BindingFlags.Instance)!;
            field.SetValue(boxed, value(i));
        }
        var array = (TArray)boxed;
        PropertyInfo indexer = typeof(TArray).GetProperty("Item")!;
        for (int i = 0; i < count; i++)
        {
            Assert.Equal(value(i), (T)indexer.GetValue(array, [i])!);
        }
    }
}
