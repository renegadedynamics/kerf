// Kerf: one face's surface evaluations during an integration, given back to the next integration of the face that asks for
// the same points in the same order (not a port of an OCCT file; decision 7702).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement;

/// <summary>
/// The points and normals <see cref="FaceIntegrand.Normal"/> gave one face while it was integrated about one point, in the order
/// asked, for an integration of the same face about another point (decision 7702). The integrand differs only in the reference
/// point, so the second asks for the same parameters in the same order wherever its adaptive steps fall where the first's
/// did; each point asked is compared with the one recorded there, by its two parameters to the bit, and only an equal one is
/// given back. A point that isn't is evaluated as without the tape. So the second gets exactly what evaluating would give it,
/// and the figures are the same to the bit.
/// </summary>
/// <remarks>
/// <para>
/// The record is in passes, each begun by <see cref="Pass"/> with a key saying which integration it is (its precision, and
/// whether it's a volume's or an area's): an integration about the second point reads back the pass of the same key, so a
/// confirmation one integration needed and the other didn't leaves the rest in step.
/// </para>
/// <para>
/// The tapes of every thread together hold at most <see cref="Most"/> points (64 MiB) while their checks run; past that, the
/// rest are evaluated, so checks on several threads at once share the 64 MiB rather than taking it each. When a check is
/// done, its tape gives back all but <see cref="Kept"/> points' room (1 MiB), and is held weakly for the thread's next
/// check, so the collector can take that back too. Not for two threads at once.
/// </para>
/// </remarks>
internal sealed class NormalTape
{
    /// <summary>The most points the tapes of every thread hold together while their checks run, 64 bytes each.</summary>
    internal const int Most = 1 << 20;

    /// <summary>The most points' room a tape keeps between checks.</summary>
    internal const int Kept = 1 << 14;

    // Points in chunks, eight doubles a point (u, v, the point, the normal): 1,024 points a chunk, 64 kB, below the large
    // object heap
    private const int ChunkPoints = 1024;
    private const int Doubles = 8;

    // The chunks held by the tapes rented now, of the process (Interlocked)
    private static int s_chunksHeld;

    private readonly List<double[]> _chunks = [];
    private readonly List<(double Key, int Start)> _passes = [];
    private int _count, _read, _end;
    private bool _replaying, _full;
    // The face recorded, and whether the face replaying is it
    private Face? _face;
    private bool _same;

    [ThreadStatic]
    private static WeakReference<NormalTape>? t_spare;

    // Only rented (Rent), so that what it holds is counted and given back (Return)
    private NormalTape()
    {
    }

    // For the tests: on this thread, the points given back
    [ThreadStatic]
    internal static long s_given;

    /// <summary>This thread's tape, empty and recording.</summary>
    internal static NormalTape Rent()
    {
        NormalTape tape = t_spare is { } spare && spare.TryGetTarget(out NormalTape? kept) ? kept : new NormalTape();
        t_spare = null;
        tape.Clear();
        // Its room, at most Kept points, counts again while it's rented
        Interlocked.Add(ref s_chunksHeld, tape._chunks.Count);
        return tape;
    }

    /// <summary>Gives <paramref name="tape"/> back for this thread's next check.</summary>
    internal static void Return(NormalTape tape)
    {
        tape.Clear();
        Interlocked.Add(ref s_chunksHeld, -tape._chunks.Count);
        if (tape._chunks.Count > Kept / ChunkPoints)
        {
            tape._chunks.RemoveRange(Kept / ChunkPoints, tape._chunks.Count - Kept / ChunkPoints);
        }
        t_spare = new WeakReference<NormalTape>(tape);
    }

    /// <summary>For the tests: the chunks of room the tapes rented now hold together.</summary>
    internal static int ChunksHeld => Volatile.Read(ref s_chunksHeld);

    /// <summary>Forgets what was recorded, keeping the room, and records again.</summary>
    internal void Clear()
    {
        _passes.Clear();
        _count = _read = _end = 0;
        _replaying = _same = _full = false;
        _face = null;
    }

    /// <summary>
    /// Begins integrating <paramref name="face"/>: recording, it's the face recorded, and a face other than the one recorded so
    /// far starts the record again; replaying, nothing is given back unless it's the face recorded (the same <c>TShape</c>,
    /// placement and orientation).
    /// </summary>
    internal void Begin(in Face face)
    {
        if (!_replaying)
        {
            if (_face is { } recorded && !recorded.IsSameAndOriented(face))
            {
                Clear();
            }
            _face = face;
            return;
        }
        _same = _face is { } was && was.IsSameAndOriented(face);
        _read = _end = 0;
    }

    /// <summary>From now on gives back what was recorded, pass by pass.</summary>
    internal void Replay()
    {
        _replaying = true;
        _same = false;
        _read = _end = 0;
    }

    /// <summary>
    /// Begins the pass <paramref name="key"/> of the face begun: recording, it starts here; replaying, what that pass recorded
    /// is read next, or nothing where no pass of that key was recorded or it isn't the face recorded.
    /// </summary>
    internal void Pass(double key)
    {
        if (!_replaying)
        {
            _passes.Add((key, _count));
            return;
        }
        _read = _end = 0;
        for (int i = 0; _same && i < _passes.Count; i++)
        {
            if (_passes[i].Key.Equals(key))
            {
                _read = _passes[i].Start;
                _end = i + 1 < _passes.Count ? _passes[i + 1].Start : _count;
                return;
            }
        }
    }

    /// <summary>The point and normal recorded next, if they were recorded at (<paramref name="u"/>, <paramref name="v"/>).</summary>
    internal bool TryRead(double u, double v, out Point3D p, out Vector3D normal)
    {
        if (_read < _end)
        {
            double[] chunk = _chunks[_read / ChunkPoints];
            int i = Doubles * (_read % ChunkPoints);
            // To the bit: -0 isn't +0 here
            if (BitConverter.DoubleToInt64Bits(chunk[i]) == BitConverter.DoubleToInt64Bits(u)
                && BitConverter.DoubleToInt64Bits(chunk[i + 1]) == BitConverter.DoubleToInt64Bits(v))
            {
                p = new Point3D(chunk[i + 2], chunk[i + 3], chunk[i + 4]);
                normal = new Vector3D(chunk[i + 5], chunk[i + 6], chunk[i + 7]);
                _read++;
                s_given++;
                return true;
            }
        }
        p = default;
        normal = default;
        return false;
    }

    /// <summary>Records the point and normal at (<paramref name="u"/>, <paramref name="v"/>), while recording and while there's
    /// room: this tape's, or a new chunk within what every rented tape holds together.</summary>
    internal void Write(double u, double v, in Point3D p, in Vector3D normal)
    {
        if (_replaying || _full || _count >= Most)
        {
            return;
        }
        int at = _count / ChunkPoints;
        if (at == _chunks.Count)
        {
            if (Interlocked.Increment(ref s_chunksHeld) > Most / ChunkPoints)
            {
                Interlocked.Decrement(ref s_chunksHeld);
                _full = true;
                return;
            }
            _chunks.Add(new double[Doubles * ChunkPoints]);
        }
        double[] chunk = _chunks[at];
        int i = Doubles * (_count % ChunkPoints);
        chunk[i] = u;
        chunk[i + 1] = v;
        chunk[i + 2] = p.X;
        chunk[i + 3] = p.Y;
        chunk[i + 4] = p.Z;
        chunk[i + 5] = normal.X;
        chunk[i + 6] = normal.Y;
        chunk[i + 7] = normal.Z;
        _count++;
    }
}
