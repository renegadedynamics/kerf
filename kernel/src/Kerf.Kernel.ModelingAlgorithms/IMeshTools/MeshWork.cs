// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Meshing.Tools;

/// <summary>
/// Counts the work of an attempt at a shape's mesh, all its faces' together, and ends it when that comes to more than it may
/// (decision 84406). A count, not a clock, so that the same shape gets the same mesh whatever the machine and however many
/// threads mesh its faces: the faces' counts are added up, and whether the sum passes the limit doesn't depend on their order.
/// </summary>
/// <remarks>
/// The unit is a step of the shortest loop there is, one link of a polygon tried against another: about 10 ns. The constants are
/// how many of those one turn of each other loop takes, by a fit to 1,357 attempts. Every loop whose work can grow with the
/// outline counts itself, so no caller has a limit to set. What a loop does may not be counted where it depends on what the
/// thread meshed before, as how often the cells of circles are swept does.
/// <para>
/// The work that only crossings cause (finding them, dividing the chords, walks that don't close, polygons of many links to cut
/// up) is a part of it with a limit of its own, far lower. Most attempts that come to nothing spend nearly all they take there, and
/// one that mends the mesh little, so the first are ended soon and the second has room for all the triangles it needs. The rest
/// that come to nothing are of rings that need more triangles than the whole count allows; those take all of it.
/// </para>
/// </remarks>
internal sealed class MeshWork
{
    /// <summary>A box of a tree of the outline's links, tried against another link's, and a link in one.</summary>
    public const int Box = 2, Pair = 28;

    /// <summary>A point put on an edge or on one of its pcurves.</summary>
    public const int Point = 160;

    /// <summary>A triangle made, and each cell its circle is entered in, with its share of the sweeps that take it out.</summary>
    public const int Triangle = 78, Cell = 4;

    /// <summary>A link of a polygon passed over while the polygon is cut up, and while a node is tried against all of it.</summary>
    public const int Cut = 2, Corner = 11;

    /// <summary>A link of the mesh passed over.</summary>
    public const int Link = 2;

    /// <summary>A point of the outline that a node inside is tried against.</summary>
    public const int Outline = 6;

    /// <summary>A triangle put through the deflection control, and through the measures and checks of a finished mesh.</summary>
    public const int Control = 122, Measure = 178;

    /// <summary>
    /// The least an attempt is allowed, however little the first mesh took, and the least of the work that only crossings cause:
    /// on one machine about 2.5 s and 0.3 s. Of 4,103 attempts measured without the first limit, 4 took more than it and came
    /// right, all round a circle of 3 with a step of 0.00001 or 0.00002; the next took 229 million, for a step of 0.000012.
    /// </summary>
    public const long Floor = 240_000_000, VainFloor = 30_000_000;

    private readonly long _vainFirst;
    private long _limit, _vainLimit, _done, _vain;

    /// <summary>A count with these limits, or with none, as a first mesh has.</summary>
    public MeshWork(long limit = long.MaxValue, long vainLimit = long.MaxValue)
    {
        (_limit, _vainLimit) = (limit, vainLimit);
        _vainFirst = vainLimit;
    }

    /// <summary>Whether it has limits: whether what it counts is a second attempt.</summary>
    public bool IsLimited => _limit != long.MaxValue;

    /// <summary>What it has come to.</summary>
    public long Done => Volatile.Read(ref _done);

    /// <summary>What part of that crossings caused.</summary>
    public long Vain => Volatile.Read(ref _vain);

    /// <summary>Whether it came to more than it may.</summary>
    public bool IsOver => Done > _limit || Vain > _vainLimit;

    /// <summary>
    /// Has only the whole count limit what follows: the faces that cross have been put right, and those beside them are left,
    /// with what crossings they had. (Not while faces mesh.)
    /// </summary>
    public void FreeVain() => _vainLimit = long.MaxValue;

    /// <summary>
    /// Raises the limit to this, once passed, for the attempt to be made again: whether that can come to anything. What was spent
    /// is counted as the old limit, since by how much it was passed depends on the threads, and at least as much is needed again.
    /// </summary>
    public bool Raise(long limit)
    {
        if (limit / 2 <= _limit)
        {
            return false;
        }

        (_done, _vain, _limit, _vainLimit) = (_limit, 0, limit, _vainFirst);
        return true;
    }

    /// <summary>Counts steps taken, and those of them that crossings caused.</summary>
    /// <exception cref="MeshAttemptOverException">They come to more than they may, whichever faces' they are.</exception>
    public void Count(long steps, long vain)
    {
        long done = Interlocked.Add(ref _done, steps), inVain = Interlocked.Add(ref _vain, vain);
        if (done > _limit || inVain > _vainLimit)
        {
            throw new MeshAttemptOverException();
        }
    }
}

/// <summary>
/// A second attempt at a mesh has taken all the work it may, and the first mesh stands (decision 84406). Not a failure of the
/// engine's kind: a face's algorithm treats those as that face failing and carries on, and this ends the whole attempt.
/// </summary>
internal sealed class MeshAttemptOverException() : Exception("The second attempt at the mesh took more work than it may.");
