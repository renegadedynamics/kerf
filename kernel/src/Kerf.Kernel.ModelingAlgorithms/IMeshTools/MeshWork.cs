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
/// one that mends the mesh little, so the first are ended soon and the second has room for all the triangles it needs.
/// </para>
/// <para>
/// Once the faces that crossed are mended, those beside them are meshed again, as they have the new points on their edges too. How
/// much that takes depends on those faces and not on the ring, so it has an allowance of its own. All of 1,142 attempts measured that got so far
/// came right, given room.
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
    /// The least the mending is allowed, however little the first mesh took, and the least of the work that only crossings cause.
    /// In 1,142 attempts that came right the mending took 129 million at most. Another, with a step of 0.000012, took 229 in all.
    /// </summary>
    public const long Floor = 240_000_000, VainFloor = 30_000_000;

    /// <summary>
    /// The least the faces beside the mended ones are allowed, and how many times what the first mesh took for all it hadn't
    /// meshed by then: that is known, and tried, only once this least is passed. They took 1.0 to 5 times as much as in the
    /// first mesh as a rule, and up to 30 where that was little.
    /// </summary>
    public const long BesideFloor = 500_000_000, BesideTimes = 2;

    private readonly long _first, _vainFirst;
    private readonly MeshWork? _whole;
    private long _limit, _vainLimit, _done, _vain;

    /// <summary>A count with these limits, or with none, as a first mesh has.</summary>
    public MeshWork(long limit = long.MaxValue, long vainLimit = long.MaxValue)
    {
        (_limit, _vainLimit) = (limit, vainLimit);
        (_first, _vainFirst) = (limit, vainLimit);
    }

    private MeshWork(MeshWork whole, long limit, long vainLimit)
        : this(limit, vainLimit) => _whole = whole;

    /// <summary>
    /// After the mending has passed its limits: they are given once more, to be shared by so many faces, each of which then counts
    /// its own as well as the whole. What was spent stays counted, as the limit. A face's own steps come in one order whatever the
    /// threads do, so which face passes its share doesn't depend on them.
    /// </summary>
    public MeshWork[] Share(int faces)
    {
        (_done, _vain, _limit, _vainLimit) = (_limit, 0, _limit + _first, _vainFirst);
        return [.. Enumerable.Range(0, faces).Select(_ => new MeshWork(this, _first / faces, _vainFirst / faces))];
    }

    /// <summary>Whether what it counts is the mending of the faces that cross, in a second attempt.</summary>
    public bool IsMending => _vainLimit != long.MaxValue;

    /// <summary>What it had come to when those were mended.</summary>
    public long Mended { get; private set; }

    /// <summary>What it has come to.</summary>
    public long Done => Volatile.Read(ref _done);

    /// <summary>What part of that crossings caused.</summary>
    public long Vain => Volatile.Read(ref _vain);

    /// <summary>Whether it came to more than it may.</summary>
    public bool IsOver => Done > _limit || Vain > _vainLimit;

    /// <summary>Whether it is a face's share, and only that has come to more than it may, not the whole.</summary>
    public bool IsOnlyShareOver => _whole is { IsOver: false } && IsOver;

    /// <summary>
    /// The faces that cross are mended, and those beside them follow, with this allowance, or what is left of the first if that is
    /// more. The crossings they may have are no worse than the first mesh had, and have no limit. (Not while faces mesh.)
    /// </summary>
    public void GoBeside(long allowed)
    {
        Mended = _done;
        (_limit, _vainLimit) = (Math.Max(_limit, _done + allowed), long.MaxValue);
    }

    /// <summary>
    /// After the faces beside have passed their allowance: whether a larger one is more than they had, so that the attempt may be
    /// made again. Its mending is allowed what it was. What was spent stays counted, as the limit it passed, since by how much it
    /// was passed depends on the threads.
    /// </summary>
    public bool Again(long allowed)
    {
        if (allowed <= _limit - Mended)
        {
            return false;
        }

        (_done, _vain, _limit, _vainLimit) = (_limit, 0, _limit + _first, _vainFirst);
        return true;
    }

    /// <summary>Counts steps taken, and those of them that crossings caused.</summary>
    /// <exception cref="MeshAttemptOverException">They come to more than they may, whichever faces' they are.</exception>
    public void Count(long steps, long vain)
    {
        long done = Interlocked.Add(ref _done, steps), inVain = Interlocked.Add(ref _vain, vain);
        _whole?.Count(steps, vain);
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
