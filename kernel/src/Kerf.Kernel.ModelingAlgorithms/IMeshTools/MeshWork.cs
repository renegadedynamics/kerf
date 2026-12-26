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
/// up) is a part of it with a limit of its own, far lower. An attempt that comes to nothing spends nearly all it takes there, and
/// one that mends the mesh next to nothing, so the first is ended soon and the second has room for all the triangles it needs.
/// </para>
/// </remarks>
internal sealed class MeshWork(long limit, long vainLimit)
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
    /// about 5 s and 0.3 s. The most that one that came right took, of over 5,000, was 392 million (a step of 0.00001) and 9
    /// million; those that gained nothing took nearly all of theirs in vain, so it is the second that ends them.
    /// </summary>
    public const long Floor = 500_000_000, VainFloor = 30_000_000;

    private long _done, _vain;

    /// <summary>What it has come to.</summary>
    public long Done => Volatile.Read(ref _done);

    /// <summary>What part of that crossings caused.</summary>
    public long Vain => Volatile.Read(ref _vain);

    /// <summary>Whether it came to more than it may.</summary>
    public bool IsOver => Done > limit || Vain > vainLimit;

    /// <summary>Counts steps taken, and those of them that crossings caused.</summary>
    /// <exception cref="MeshAttemptOverException">They come to more than they may, whichever faces' they are.</exception>
    public void Count(long steps, long vain)
    {
        long done = Interlocked.Add(ref _done, steps), inVain = Interlocked.Add(ref _vain, vain);
        if (done > limit || inVain > vainLimit)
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
