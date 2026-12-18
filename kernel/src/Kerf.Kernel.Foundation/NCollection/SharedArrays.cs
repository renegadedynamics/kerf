// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.InteropServices;

namespace Kerf.Engine.Foundation;

/// <summary>
/// Small arrays that frozen objects can share, as most B-splines have the same knots and multiplicities: a STEP import
/// of 2,086 B-spline surfaces held 24,873 arrays of knots with 459 different contents, 38% of all it kept
/// (performance.md, "The sixth slice").
/// </summary>
/// <remarks>
/// A frozen object's array never changes, so one array can serve any number of them, on any thread, and it reads the same
/// as the array it replaces: it's compared bit for bit, with its bounds. Only an object being frozen gives or takes one.
/// The table is one for the process, a set of two slots for each hash holding the last two arrays seen there, so what it
/// can keep alive is fixed: 1,024 arrays of up to 32 values a type, about 300 kB of doubles at most. A slot is one
/// reference, read and written whole, so threads racing on it can only lose an entry; the array was complete before it
/// was written there.
/// <para>
/// Two slots a set, not one: an object freezes several arrays in turn (a curve its weights, knots and flat knots), and with
/// one slot a hash, two of them landing in the same slot evicted each other on every freeze, so no two such objects ever
/// shared them. The hash is fixed, not seeded per process as <see cref="HashCode"/> is, so which arrays meet in a set is
/// the same on every run.
/// </para>
/// </remarks>
internal static class SharedArrays<T> where T : unmanaged
{
    private const int LongestShared = 32;
    private const int Slots = 1024;
    private const int Sets = Slots / 2;

    private static readonly NCollection_Array1<T>?[] s_slots = new NCollection_Array1<T>?[Slots];

    /// <summary>The array to hold in place of <paramref name="array"/>, which belongs to an object being frozen: itself, or an equal one already shared.</summary>
    /// <param name="array">The array.</param>
    /// <param name="isFixed">
    /// That its storage can't change even if it's a view of another array's, as with the shared unit weights. Any other
    /// view isn't this array's to give away: it can take a shared one, but not offer itself.
    /// </param>
    public static NCollection_Array1<T> Shared(NCollection_Array1<T> array, bool isFixed = false)
    {
        int length = array.Length();
        if (length == 0 || length > LongestShared)
        {
            return array;
        }

        ReadOnlySpan<T> values = array.AsSpan();
        int set = 2 * SetOf(values, array.Lower());
        ref NCollection_Array1<T>? first = ref s_slots[set];
        ref NCollection_Array1<T>? second = ref s_slots[set + 1];
        NCollection_Array1<T>? newer = Volatile.Read(ref first), older = Volatile.Read(ref second);
        if (IsEqual(newer, array, values))
        {
            return newer!;
        }

        if (IsEqual(older, array, values))
        {
            return older!;
        }

        if (isFixed || array.IsDeletable())
        {
            // The newer moves to the second slot, so the set keeps the last two arrays offered to it
            if (newer is not null && !ReferenceEquals(newer, array))
            {
                Volatile.Write(ref second, newer);
            }

            Volatile.Write(ref first, array);
        }

        return array;
    }

    private static bool IsEqual(NCollection_Array1<T>? known, NCollection_Array1<T> array, ReadOnlySpan<T> values)
        => known is not null && !ReferenceEquals(known, array) && known.Lower() == array.Lower()
           && MemoryMarshal.AsBytes(known.AsSpan()).SequenceEqual(MemoryMarshal.AsBytes(values));

    /// <summary>The set of two slots that an array of these values and this lower bound goes to, the same on every run.</summary>
    internal static int SetOf(ReadOnlySpan<T> values, int lower)
    {
        ReadOnlySpan<byte> bytes = MemoryMarshal.AsBytes(values);
        ulong hash = ((ulong)(uint)lower * 0x9E3779B97F4A7C15UL) ^ (ulong)bytes.Length;
        int i = 0;
        for (; i + 8 <= bytes.Length; i += 8)
        {
            hash = Mix(hash ^ MemoryMarshal.Read<ulong>(bytes[i..]));
        }

        for (; i < bytes.Length; i++)
        {
            hash = Mix(hash ^ bytes[i]);
        }

        return (int)(Mix(hash) >> 32) & (Sets - 1);
    }

    private static ulong Mix(ulong value)
    {
        value *= 0xBF58476D1CE4E5B9UL;
        return value ^ (value >> 31);
    }
}
