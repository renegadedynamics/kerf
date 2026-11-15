// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace Kerf.Engine.Foundation.Std;

// C++'s std::array<T, N>, which OCCT uses for small fixed-size values inside result structs, vectors and matrices.
// These are values, copied as a whole like std::array, indexed from 0 with a range check (IndexOutOfRangeException).
//
// They keep their elements in plain fields, not in an [InlineArray]: Mono's WebAssembly AOT compiler describes a value
// type to its interpreter and shared-generic wrappers by its declared fields, so an [InlineArray] of doubles shrinks to
// its first element there and a call passing one fails with "function signature mismatch" (decision 30201). The fields
// are laid out in order with no gap, being of one type, so a span over the first covers them all (std_arrayTests checks
// the layout).
//
// The arrays of up to four elements index their fields directly, by a switch the JIT folds away for a constant index,
// so a small vector isn't forced into memory; the larger ones index through the span.
//
// The indexer reads anywhere and writes only to a variable that can be written: a write through an `in` parameter or a
// readonly field doesn't compile. At(i) gives a writable reference, for `a.At(i)[j] = x` on a nested array and for
// passing an element by ref; it isn't readonly, so analyzer KERF0001 rejects it on a value that can't be written.

#pragma warning disable CS0169, CS0414, IDE0044, IDE0051, IDE0052 // the larger arrays reach the fields after the first through the span

/// <summary>C++'s <c>std::array&lt;T, 2&gt;</c>: two values held inline, indexed from 0.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Array2<T>
{
    private T _e0, _e1;

    /// <summary>The array of the given values, as C++'s brace initialisation <c>{a, b}</c>.</summary>
    public Array2(T a, T b)
    {
        _e0 = a;
        _e1 = b;
    }

    /// <summary>Builds the array from its values, as C++'s brace initialisation <c>{a, b}</c>.</summary>
    public static Array2<T> Of(T a, T b) => new(a, b);

    public readonly int Length => 2;

    /// <summary>The element at <paramref name="index"/>; set only on a variable that can be written.</summary>
    public T this[int index]
    {
        readonly get => index switch { 0 => _e0, 1 => _e1, _ => OutOfRange() };
        set
        {
            switch (index)
            {
                case 0: _e0 = value; break;
                case 1: _e1 = value; break;
                default: OutOfRange(); break;
            }
        }
    }

    /// <summary>A writable reference to the element at <paramref name="index"/>.</summary>
    [UnscopedRef]
    public ref T At(int index) => ref MemoryMarshal.CreateSpan(ref _e0, 2)[index];

    /// <summary>The elements, for writing.</summary>
    [UnscopedRef]
    public Span<T> AsSpan() => MemoryMarshal.CreateSpan(ref _e0, 2);

    /// <summary>The elements, for reading.</summary>
    [UnscopedRef]
    public readonly ReadOnlySpan<T> AsReadOnlySpan() => MemoryMarshal.CreateReadOnlySpan(in _e0, 2);

    [DoesNotReturn]
    private static T OutOfRange() => throw new IndexOutOfRangeException();
}

/// <summary>C++'s <c>std::array&lt;T, 3&gt;</c>: three values held inline, indexed from 0.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Array3<T>
{
    private T _e0, _e1, _e2;

    /// <summary>The array of the given values, as C++'s brace initialisation <c>{a, b, c}</c>.</summary>
    public Array3(T a, T b, T c)
    {
        _e0 = a;
        _e1 = b;
        _e2 = c;
    }

    /// <summary>Builds the array from its values, as C++'s brace initialisation <c>{a, b, c}</c>.</summary>
    public static Array3<T> Of(T a, T b, T c) => new(a, b, c);

    public readonly int Length => 3;

    /// <summary>The element at <paramref name="index"/>; set only on a variable that can be written.</summary>
    public T this[int index]
    {
        readonly get => index switch { 0 => _e0, 1 => _e1, 2 => _e2, _ => OutOfRange() };
        set
        {
            switch (index)
            {
                case 0: _e0 = value; break;
                case 1: _e1 = value; break;
                case 2: _e2 = value; break;
                default: OutOfRange(); break;
            }
        }
    }

    /// <summary>A writable reference to the element at <paramref name="index"/>.</summary>
    [UnscopedRef]
    public ref T At(int index) => ref MemoryMarshal.CreateSpan(ref _e0, 3)[index];

    /// <summary>The elements, for writing.</summary>
    [UnscopedRef]
    public Span<T> AsSpan() => MemoryMarshal.CreateSpan(ref _e0, 3);

    /// <summary>The elements, for reading.</summary>
    [UnscopedRef]
    public readonly ReadOnlySpan<T> AsReadOnlySpan() => MemoryMarshal.CreateReadOnlySpan(in _e0, 3);

    [DoesNotReturn]
    private static T OutOfRange() => throw new IndexOutOfRangeException();
}

/// <summary>C++'s <c>std::array&lt;T, 4&gt;</c>: four values held inline, indexed from 0.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Array4<T>
{
    private T _e0, _e1, _e2, _e3;

    /// <summary>The array of the given values, as C++'s brace initialisation <c>{a, b, c, d}</c>.</summary>
    public Array4(T a, T b, T c, T d)
    {
        _e0 = a;
        _e1 = b;
        _e2 = c;
        _e3 = d;
    }

    /// <summary>Builds the array from its values, as C++'s brace initialisation <c>{a, b, c, d}</c>.</summary>
    public static Array4<T> Of(T a, T b, T c, T d) => new(a, b, c, d);

    public readonly int Length => 4;

    /// <summary>The element at <paramref name="index"/>; set only on a variable that can be written.</summary>
    public T this[int index]
    {
        readonly get => index switch { 0 => _e0, 1 => _e1, 2 => _e2, 3 => _e3, _ => OutOfRange() };
        set
        {
            switch (index)
            {
                case 0: _e0 = value; break;
                case 1: _e1 = value; break;
                case 2: _e2 = value; break;
                case 3: _e3 = value; break;
                default: OutOfRange(); break;
            }
        }
    }

    /// <summary>A writable reference to the element at <paramref name="index"/>.</summary>
    [UnscopedRef]
    public ref T At(int index) => ref MemoryMarshal.CreateSpan(ref _e0, 4)[index];

    /// <summary>The elements, for writing.</summary>
    [UnscopedRef]
    public Span<T> AsSpan() => MemoryMarshal.CreateSpan(ref _e0, 4);

    /// <summary>The elements, for reading.</summary>
    [UnscopedRef]
    public readonly ReadOnlySpan<T> AsReadOnlySpan() => MemoryMarshal.CreateReadOnlySpan(in _e0, 4);

    [DoesNotReturn]
    private static T OutOfRange() => throw new IndexOutOfRangeException();
}

/// <summary>C++'s <c>std::array&lt;T, 5&gt;</c>: five values held inline, indexed from 0.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Array5<T>
{
    private T _e0, _e1, _e2, _e3, _e4;

    public readonly int Length => 5;

    /// <summary>The element at <paramref name="index"/>; set only on a variable that can be written.</summary>
    public T this[int index]
    {
        readonly get => MemoryMarshal.CreateReadOnlySpan(in _e0, 5)[index];
        set => MemoryMarshal.CreateSpan(ref _e0, 5)[index] = value;
    }

    /// <summary>A writable reference to the element at <paramref name="index"/>.</summary>
    [UnscopedRef]
    public ref T At(int index) => ref MemoryMarshal.CreateSpan(ref _e0, 5)[index];

    /// <summary>The elements, for writing.</summary>
    [UnscopedRef]
    public Span<T> AsSpan() => MemoryMarshal.CreateSpan(ref _e0, 5);

    /// <summary>The elements, for reading.</summary>
    [UnscopedRef]
    public readonly ReadOnlySpan<T> AsReadOnlySpan() => MemoryMarshal.CreateReadOnlySpan(in _e0, 5);
}

/// <summary>C++'s <c>std::array&lt;T, 8&gt;</c>: eight values held inline, indexed from 0.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Array8<T>
{
    private T _e0, _e1, _e2, _e3, _e4, _e5, _e6, _e7;

    public readonly int Length => 8;

    /// <summary>The element at <paramref name="index"/>; set only on a variable that can be written.</summary>
    public T this[int index]
    {
        readonly get => MemoryMarshal.CreateReadOnlySpan(in _e0, 8)[index];
        set => MemoryMarshal.CreateSpan(ref _e0, 8)[index] = value;
    }

    /// <summary>A writable reference to the element at <paramref name="index"/>.</summary>
    [UnscopedRef]
    public ref T At(int index) => ref MemoryMarshal.CreateSpan(ref _e0, 8)[index];

    /// <summary>The elements, for writing.</summary>
    [UnscopedRef]
    public Span<T> AsSpan() => MemoryMarshal.CreateSpan(ref _e0, 8);

    /// <summary>The elements, for reading.</summary>
    [UnscopedRef]
    public readonly ReadOnlySpan<T> AsReadOnlySpan() => MemoryMarshal.CreateReadOnlySpan(in _e0, 8);
}

/// <summary>C++'s <c>std::array&lt;T, 9&gt;</c>: nine values held inline, indexed from 0.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Array9<T>
{
    private T _e0, _e1, _e2, _e3, _e4, _e5, _e6, _e7, _e8;

    public readonly int Length => 9;

    /// <summary>The element at <paramref name="index"/>; set only on a variable that can be written.</summary>
    public T this[int index]
    {
        readonly get => MemoryMarshal.CreateReadOnlySpan(in _e0, 9)[index];
        set => MemoryMarshal.CreateSpan(ref _e0, 9)[index] = value;
    }

    /// <summary>A writable reference to the element at <paramref name="index"/>.</summary>
    [UnscopedRef]
    public ref T At(int index) => ref MemoryMarshal.CreateSpan(ref _e0, 9)[index];

    /// <summary>The elements, for writing.</summary>
    [UnscopedRef]
    public Span<T> AsSpan() => MemoryMarshal.CreateSpan(ref _e0, 9);

    /// <summary>The elements, for reading.</summary>
    [UnscopedRef]
    public readonly ReadOnlySpan<T> AsReadOnlySpan() => MemoryMarshal.CreateReadOnlySpan(in _e0, 9);
}

/// <summary>C++'s <c>std::array&lt;T, 16&gt;</c>: sixteen values held inline, indexed from 0.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Array16<T>
{
    private T _e0, _e1, _e2, _e3, _e4, _e5, _e6, _e7, _e8, _e9,
        _e10, _e11, _e12, _e13, _e14, _e15;

    public readonly int Length => 16;

    /// <summary>The element at <paramref name="index"/>; set only on a variable that can be written.</summary>
    public T this[int index]
    {
        readonly get => MemoryMarshal.CreateReadOnlySpan(in _e0, 16)[index];
        set => MemoryMarshal.CreateSpan(ref _e0, 16)[index] = value;
    }

    /// <summary>A writable reference to the element at <paramref name="index"/>.</summary>
    [UnscopedRef]
    public ref T At(int index) => ref MemoryMarshal.CreateSpan(ref _e0, 16)[index];

    /// <summary>The elements, for writing.</summary>
    [UnscopedRef]
    public Span<T> AsSpan() => MemoryMarshal.CreateSpan(ref _e0, 16);

    /// <summary>The elements, for reading.</summary>
    [UnscopedRef]
    public readonly ReadOnlySpan<T> AsReadOnlySpan() => MemoryMarshal.CreateReadOnlySpan(in _e0, 16);
}

/// <summary>C++'s <c>std::array&lt;T, 20&gt;</c>: twenty values held inline, indexed from 0.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Array20<T>
{
    private T _e0, _e1, _e2, _e3, _e4, _e5, _e6, _e7, _e8, _e9,
        _e10, _e11, _e12, _e13, _e14, _e15, _e16, _e17, _e18, _e19;

    public readonly int Length => 20;

    /// <summary>The element at <paramref name="index"/>; set only on a variable that can be written.</summary>
    public T this[int index]
    {
        readonly get => MemoryMarshal.CreateReadOnlySpan(in _e0, 20)[index];
        set => MemoryMarshal.CreateSpan(ref _e0, 20)[index] = value;
    }

    /// <summary>A writable reference to the element at <paramref name="index"/>.</summary>
    [UnscopedRef]
    public ref T At(int index) => ref MemoryMarshal.CreateSpan(ref _e0, 20)[index];

    /// <summary>The elements, for writing.</summary>
    [UnscopedRef]
    public Span<T> AsSpan() => MemoryMarshal.CreateSpan(ref _e0, 20);

    /// <summary>The elements, for reading.</summary>
    [UnscopedRef]
    public readonly ReadOnlySpan<T> AsReadOnlySpan() => MemoryMarshal.CreateReadOnlySpan(in _e0, 20);
}

#pragma warning restore CS0169, CS0414, IDE0044, IDE0051, IDE0052
