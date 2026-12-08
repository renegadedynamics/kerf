// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;

namespace Kerf.Meshing;

/// <summary>
/// What a mesh's triangles are as a closed surface (decisions 2804 and 2805): its points made one where their numbers
/// are equal, its edges and how many triangles each has, whether each point's triangles make one fan, each piece wound
/// one way and facing out (a cavity facing in), whether any triangles cross, and the volume they enclose. Worked out once
/// for a mesh and kept, as the mesh never changes. A mesh that can be made sound by turning triangles round is turned,
/// and said with a warning; one that can't, with an error.
/// </summary>
internal sealed class MeshAnalysis
{
    /// <summary>The most pairs of crossing triangles counted: one is enough to refuse the mesh, a few say how bad.</summary>
    internal const int CrossingCap = 1000;

    /// <summary>The points, each place once (x, y, z each).</summary>
    public double[] Points { get; }

    /// <summary>Three point indices into <see cref="Points"/> a triangle, in the mesh's order, wound to face out where sound.</summary>
    public int[] Triangles { get; }

    /// <summary>The errors that keep the triangles from bounding a solid (empty where they do).</summary>
    public IReadOnlyList<Diagnostic> Errors { get; }

    /// <summary>The warnings: triangles turned round to make it sound.</summary>
    public IReadOnlyList<Diagnostic> Warnings { get; }

    /// <summary>Each triangle's piece (triangles joined by edges), from 0; empty where not sound.</summary>
    public int[] Piece { get; } = [];

    /// <summary>Each piece's container: the piece it is a cavity of, or −1 for an outer piece.</summary>
    public int[] Parent { get; } = [];

    /// <summary>Each half-edge's twin (the half-edge 3t + k runs from corner k to corner k + 1 of triangle t); empty where not sound.</summary>
    public int[] Twin { get; } = [];

    public bool IsSound => Errors.Count == 0;

    private MeshAnalysis(double[] points, int[] triangles, List<Diagnostic> errors, List<Diagnostic> warnings, int[] piece, int[] parent, int[] twin)
    {
        Points = points;
        Triangles = triangles;
        Errors = errors;
        Warnings = warnings;
        Piece = piece;
        Parent = parent;
        Twin = twin;
    }

    public static MeshAnalysis Of(ReadOnlySpan<double> positions, ReadOnlySpan<int> corners, CancellationToken cancellationToken = default) =>
        Of(positions, corners, [0], cancellationToken);

    /// <summary>
    /// The analysis of triangles that come in units (decision 2811): each a face of its own, or the faces open alone
    /// gathered, starting at the triangles <paramref name="unitStarts"/>. Points are one where their numbers are equal within
    /// a unit, never across units, so separate faces share nothing however they lie.
    /// </summary>
    public static MeshAnalysis Of(ReadOnlySpan<double> positions, ReadOnlySpan<int> corners, ReadOnlySpan<int> unitStarts, CancellationToken cancellationToken = default)
    {
        var errors = new List<Diagnostic>();
        var warnings = new List<Diagnostic>();
        (double[] points, int[] tri, int[] origin) = Weld(positions, corners, unitStarts);
        int n = tri.Length / 3;

        // A point that isn't finite, or is past what any file holds (a face placed at a huge scale), is refused before
        // anything is worked out from it: the exact signs need finite numbers
        for (int i = 0; i < points.Length; i++)
        {
            if (!double.IsFinite(points[i]) || Math.Abs(points[i]) > TriangleMesh.MaxCoordinate)
            {
                bool finite = double.IsFinite(points[i]);
                return new MeshAnalysis(points, tri, [Diagnostic.Error(finite ? OutOfRange : NotFinite, Invariant(
                        $"Point {origin[i / 3]} {(finite ? $"is further than {TriangleMesh.MaxCoordinate:G} from the origin" : "has a coordinate that isn't a finite number")}, so the mesh can't be measured or made a solid.")).WithValue("point", origin[i / 3])],
                    warnings, [], [], []);
            }
        }

        // Triangles of no area: two corners at one place, or three in a line, decided exactly
        var degenerate = new List<int>();
        for (int t = 0; t < n; t++)
        {
            if (IsDegenerate(points, tri, t))
            {
                degenerate.Add(t);
            }
        }

        if (degenerate.Count > 0)
        {
            errors.Add(Counted(MeshDiagnostics.Degenerate, degenerate.Count, degenerate[0],
                $"{TrianglesHave(degenerate.Count)} no area (two corners at one place, or all three in a line), so no plane: the first is triangle {degenerate[0] + 1}."));
        }

        // The edges: each half-edge's twin, the triangles beyond the second on an edge, and edges with one triangle
        int[] twin = Twins(tri, out int open, out int firstOpen, out int crowded, out int firstCrowded);
        if (open > 0)
        {
            errors.Add(Counted(MeshDiagnostics.Open, open, firstOpen / 3,
                $"The mesh isn't closed: {Edges(open)} one triangle (a hole's edges), the first on triangle {firstOpen / 3 + 1}, from point {origin[tri[firstOpen]]} to point {origin[tri[Next(firstOpen)]]}."));
        }

        if (crowded > 0)
        {
            errors.Add(Counted(MeshDiagnostics.NonManifold, crowded, firstCrowded / 3,
                $"{Edges(crowded)} more than two triangles (a duplicated triangle, or surfaces meeting along an edge), the first on triangle {firstCrowded / 3 + 1}: the triangles don't bound one solid there."));
        }

        // Each point's triangles must make one fan: corners joined across the edges they share, one group a point
        var pinched = new List<int>();
        if (crowded == 0)
        {
            pinched = PinchedPoints(tri, twin, points.Length / 3);
            if (pinched.Count > 0)
            {
                errors.Add(Diagnostic.Error(MeshDiagnostics.NonManifold, Invariant(
                        $"{(pinched.Count == 1 ? "A point's" : $"{pinched.Count} points'")} triangles make more than one fan (surfaces touching only at a point), the first at point {origin[pinched[0]]}: the triangles don't bound one solid there."))
                    .WithValue("count", pinched.Count).WithValue("point", origin[pinched[0]]));
            }
        }

        // Each piece wound one way, where it can be: a twin running the same way as its half-edge says one of the
        // two triangles is turned against the other
        int[] flip = new int[n];
        int[] piece = new int[n];
        int pieces = 0;
        int nonOrientable = -1;
        if (crowded == 0)
        {
            pieces = Orient(tri, twin, flip, piece, out nonOrientable);
            if (nonOrientable >= 0)
            {
                errors.Add(Diagnostic.Error(MeshDiagnostics.NonOrientable, Invariant(
                        $"The triangles can't all face one way (a surface with one side, as a Möbius strip has), met at triangle {nonOrientable + 1}: they don't bound a solid."))
                    .WithValue("triangle", nonOrientable + 1));
            }
        }

        if (errors.Count > 0)
        {
            return new MeshAnalysis(points, tri, errors, warnings, [], [], []);
        }

        cancellationToken.ThrowIfCancellationRequested();
        // The shells (decision 2811): each piece, its volume as wound consistently, about a point of its own so a piece
        // far from the origin isn't measured as a difference of large numbers
        int[] wound = Apply(tri, flip);
        double[] volume = new double[pieces];
        int[] about = new int[pieces];
        Array.Fill(about, -1);
        for (int t = 0; t < n; t++)
        {
            if (about[piece[t]] < 0)
            {
                about[piece[t]] = wound[3 * t];
            }

            volume[piece[t]] += SignedVolume(points, wound, t, about[piece[t]]);
        }

        // Which way each shell faces as written: its volume's sign wound as most of its triangles are; half each way can't
        // be read
        var majorityTurned = new int[pieces];
        var pieceSize = new int[pieces];
        for (int t = 0; t < n; t++)
        {
            pieceSize[piece[t]]++;
            majorityTurned[piece[t]] += flip[t];
        }

        var facesOut = new bool[pieces];
        var tied = new bool[pieces];
        for (int k = 0; k < pieces; k++)
        {
            tied[k] = 2 * majorityTurned[k] == pieceSize[k];
            facesOut[k] = (volume[k] > 0) != (2 * majorityTurned[k] > pieceSize[k]);
        }

        (List<int>[] members, double[] box) = Shells(points, wound, piece, pieces);
        for (int k = 0; k < pieces; k++)
        {
            // A shell whose facing can't be read can't be told a cavity from a solid where it meets another
            if (!tied[k])
            {
                continue;
            }

            for (int q = 0; q < pieces; q++)
            {
                if (q != k && Meet(box, k, q))
                {
                    return new MeshAnalysis(points, tri, [Diagnostic.Error(MeshDiagnostics.Nested, Invariant(
                                $"Which way the shell holding triangle {members[k][0] + 1} faces can't be decided (half its triangles face each way), and it meets the shell holding triangle {members[q][0] + 1}: whether it is a cavity of it or a solid beside it can't be either. Wind a cavity's triangles to face into it."))
                            .WithValue("triangle", members[k][0] + 1).WithValue("other", members[q][0] + 1)], warnings, [], [], []);
                }
            }

            facesOut[k] = true;
        }

        // Each shell's unit: one unit is one object (a face, or the faces open alone gathered)
        int[] unitOf = new int[pieces];
        {
            int unit = 0;
            var seen = new bool[pieces];
            for (int t = 0; t < n; t++)
            {
                while (unit + 1 < unitStarts.Length && t >= unitStarts[unit + 1])
                {
                    unit++;
                }

                if (!seen[piece[t]])
                {
                    seen[piece[t]] = true;
                    unitOf[piece[t]] = unit;
                }
            }
        }

        // Which shells are judged together: those of one object always; of different objects where one faces in (a cavity
        // must lie clear of everything it might be a cavity of). Two outward shells of different objects are separate
        // solids, which a Boolean, not this, decides between, so they aren't checked against each other or nested (the
        // coordinator's rulings, 4 December 2026)
        bool Together(int x, int y) => x == y || unitOf[x] == unitOf[y] || !facesOut[x] || !facesOut[y];
        int crossings = MeshCrossings.Count(points, tri, CrossingCap, out var firstPair, cancellationToken,
                                            (a, b) => Together(piece[a], piece[b]));
        if (crossings > 0)
        {
            string count = crossings >= CrossingCap ? $"At least {CrossingCap} pairs" : crossings == 1 ? "A pair" : $"{crossings} pairs";
            int pa = piece[firstPair.A], pb = piece[firstPair.B];
            string where = pa == pb
                ? $"a shell crosses or touches itself, among them triangles {firstPair.A + 1} and {firstPair.B + 1}"
                : $"the shell holding triangle {members[pa][0] + 1} and the shell holding triangle {members[pb][0] + 1} cross or touch, among them triangles {firstPair.A + 1} and {firstPair.B + 1}";
            return new MeshAnalysis(points, tri, [Diagnostic.Error(MeshDiagnostics.SelfIntersecting, Invariant(
                        $"{count} of triangles meet where they share no edge: {where}, so they don't bound one solid."))
                    .WithValue("count", crossings).WithValue("triangle", firstPair.A + 1).WithValue("other", firstPair.B + 1)], warnings, [], [], []);
        }

        // Nesting, a full containment tree: each shell's parent is the smallest shell judged with it that holds it. Shells
        // judged together cross nothing, so one holds another wholly or not at all, and one vertex's winding number says
        // which (in floating point: crossing and touching were excluded exactly, so only a vertex within rounding of the
        // other's surface could be misjudged, and such a vertex touches it). The facing a shell should have alternates
        // with its depth: out at even depths, in at odd. A shell facing the other way is turned round, and said
        // (mesh.inside-out), except a child facing as its parent does within one object, which is malformed: a region
        // inside twice (mesh.nested). A whole written inside out (its outside in, its cavities out) is turned as a whole
        int[] parent = new int[pieces];
        Array.Fill(parent, -1);
        var otherHolders = new List<int>[pieces];
        for (int k = 0; k < pieces; k++)
        {
            otherHolders[k] = [];
            int v = wound[3 * members[k][0]];
            double x = points[3 * v], y = points[3 * v + 1], z = points[3 * v + 2];
            for (int q = 0; q < pieces; q++)
            {
                if (q == k || !Together(q, k) || x < box[6 * q] || y < box[6 * q + 1] || z < box[6 * q + 2] || x > box[6 * q + 3] || y > box[6 * q + 4] || z > box[6 * q + 5])
                {
                    continue;
                }

                if (Winding(points, wound, members[q], x, y, z) == 0)
                {
                    continue;
                }

                // An inward shell held by outward shells of other objects, which may overlap there
                if (!facesOut[k] && facesOut[q] && unitOf[q] != unitOf[k])
                {
                    otherHolders[k].Add(q);
                }

                if (parent[k] < 0 || Math.Abs(volume[q]) < Math.Abs(volume[parent[k]]))
                {
                    parent[k] = q;
                }
            }
        }

        for (int k = 0; k < pieces; k++)
        {
            if (parent[k] >= 0 && facesOut[k] == facesOut[parent[k]] && unitOf[k] == unitOf[parent[k]])
            {
                int inner = members[k][0], outer = members[parent[k]][0];
                return new MeshAnalysis(points, tri, [Diagnostic.Error(MeshDiagnostics.Nested, Invariant(
                            $"The shell holding triangle {inner + 1} lies inside the shell holding triangle {outer + 1}, in one object, and faces the same way ({(facesOut[k] ? "out" : "in")}): the object would hold that region twice, so it is malformed. Wind a cavity's triangles to face into it, or give a second solid an object of its own."))
                        .WithValue("triangle", inner + 1).WithValue("other", outer + 1)], warnings, [], [], []);
            }
        }

        // A cavity inside several outward objects at once (they overlap there) is the cavity of the smallest alone, which
        // leaves the others solid where it is: what the file meant can't be told, so it is said
        for (int k = 0; k < pieces; k++)
        {
            if (otherHolders[k].Count > 1)
            {
                string holders = string.Join(", ", otherHolders[k].Select(q => (members[q][0] + 1).ToString(CultureInfo.InvariantCulture)));
                warnings.Add(Diagnostic.Warning(MeshDiagnostics.CavityAmbiguous, Invariant(
                        $"The cavity holding triangle {members[k][0] + 1} lies inside {otherHolders[k].Count} solids of other objects at once (the shells holding triangles {holders}), which overlap there: it is a cavity of the smallest, the one holding triangle {members[parent[k]][0] + 1}, and the others stay solid round it."))
                    .WithValue("triangle", members[k][0] + 1).WithValue("other", members[parent[k]][0] + 1).WithValue("count", otherHolders[k].Count));
            }
        }

        var cavity = new bool[pieces];
        for (int k = 0; k < pieces; k++)
        {
            int depth = 0;
            for (int up = parent[k]; up >= 0; up = parent[up])
            {
                depth++;
            }

            cavity[k] = depth % 2 == 1;
        }

        var turnedPiece = new bool[pieces];
        for (int k = 0; k < pieces; k++)
        {
            turnedPiece[k] = (volume[k] < 0) != cavity[k];
        }

        // Each triangle turned from the input's winding where its place in its piece and its piece's way say so
        var size = new int[pieces];
        var turnedCount = new int[pieces];
        var turn = new bool[n];
        for (int t = 0; t < n; t++)
        {
            size[piece[t]]++;
            turn[t] = (flip[t] == 1) != turnedPiece[piece[t]];
            if (turn[t])
            {
                turnedCount[piece[t]]++;
            }
        }

        int insideOut = 0, flipped = 0, firstFlipped = -1, firstInsideOut = -1;
        int[] final = (int[])tri.Clone();
        for (int t = 0; t < n; t++)
        {
            if (!turn[t])
            {
                continue;
            }

            (final[3 * t + 1], final[3 * t + 2]) = (final[3 * t + 2], final[3 * t + 1]);
            if (turnedCount[piece[t]] == size[piece[t]])
            {
                firstInsideOut = firstInsideOut < 0 ? t : firstInsideOut;
            }
            else
            {
                flipped++;
                firstFlipped = firstFlipped < 0 ? t : firstFlipped;
            }
        }

        for (int k = 0; k < pieces; k++)
        {
            insideOut += turnedCount[k] == size[k] ? 1 : 0;
        }

        if (flipped > 0)
        {
            warnings.Add(Counted(MeshDiagnostics.Flipped, flipped, firstFlipped,
                $"{(flipped == 1 ? "A triangle was" : $"{flipped} triangles were")} wound against {(flipped == 1 ? "its" : "their")} neighbours, the first triangle {firstFlipped + 1}: turned round to face out as the rest do.", warning: true));
        }

        if (insideOut > 0)
        {
            warnings.Add(Diagnostic.Warning(MeshDiagnostics.InsideOut, Invariant(
                    $"{(insideOut == 1 ? (pieces == 1 ? "The mesh is" : "A piece of the mesh is") : $"{insideOut} pieces of the mesh are")} inside out as a whole (a solid's triangles all facing in, or a cavity's all facing out), the first piece holding triangle {firstInsideOut + 1}: turned round."))
                .WithValue("count", insideOut).WithValue("triangle", firstInsideOut + 1));
        }

        return new MeshAnalysis(points, final, errors, warnings, piece, parent, Twins(final, out _, out _, out _, out _));
    }

    private static int Next(int h) => h - h % 3 + (h % 3 + 1) % 3;

    private static string Invariant(FormattableString text) => text.ToString(CultureInfo.InvariantCulture);

    private static Diagnostic Counted(DiagnosticCode code, int count, int triangle, FormattableString text, bool warning = false)
    {
        string message = Invariant(text);
        return (warning ? Diagnostic.Warning(code, message) : Diagnostic.Error(code, message)).WithValue("count", count).WithValue("triangle", triangle + 1);
    }

    private static string TrianglesHave(int count) => count == 1 ? "A triangle has" : Invariant($"{count} triangles have");

    private static string Edges(int count) => count == 1 ? "an edge has" : Invariant($"{count} edges have");

    /// <summary>
    /// The points used, each place once (equal numbers, 0 and −0 alike, are one place; nothing nearer is), in the order
    /// the triangles first use them; the triangles on them; and each welded point's first index in the input.
    /// </summary>
    /// <summary>Whether triangles close on their own: every edge, its points one where their numbers are equal, of exactly two.</summary>
    internal static bool Closes(ReadOnlySpan<double> positions, ReadOnlySpan<int> corners)
    {
        (_, int[] tri, _) = Weld(positions, corners);
        Twins(tri, out int open, out _, out int crowded, out _);
        return open == 0 && crowded == 0;
    }

    private static (double[] Points, int[] Triangles, int[] Origin) Weld(ReadOnlySpan<double> positions, ReadOnlySpan<int> corners) =>
        Weld(positions, corners, [0]);

    // Welded within each unit (its triangles from its start to the next's), never across: the map is stamped with the unit
    private static (double[] Points, int[] Triangles, int[] Origin) Weld(ReadOnlySpan<double> positions, ReadOnlySpan<int> corners, ReadOnlySpan<int> unitStarts)
    {
        var map = new int[positions.Length / 3];
        var stamp = new int[positions.Length / 3];
        Array.Fill(stamp, -1);
        var places = new Dictionary<(double, double, double), int>();
        var points = new List<double>();
        var origin = new List<int>();
        var tri = new int[corners.Length];
        int unit = -1;
        for (int i = 0; i < corners.Length; i++)
        {
            if (unit + 1 < unitStarts.Length && i == 3 * unitStarts[unit + 1])
            {
                unit++;
                places.Clear();
            }

            int c = corners[i];
            if (stamp[c] != unit)
            {
                stamp[c] = unit;
                // Adding 0.0 makes −0 into 0, so the two are one place
                var key = (positions[3 * c] + 0.0, positions[3 * c + 1] + 0.0, positions[3 * c + 2] + 0.0);
                if (!places.TryGetValue(key, out int id))
                {
                    id = points.Count / 3;
                    places[key] = id;
                    points.Add(key.Item1);
                    points.Add(key.Item2);
                    points.Add(key.Item3);
                    origin.Add(c);
                }

                map[c] = id;
            }

            tri[i] = map[c];
        }

        return ([.. points], tri, [.. origin]);
    }

    private static bool IsDegenerate(double[] p, int[] tri, int t)
    {
        int a = tri[3 * t], b = tri[3 * t + 1], c = tri[3 * t + 2];
        if (a == b || b == c || a == c)
        {
            return true;
        }

        // No area only if it has none seen along each axis
        return ExactPredicates.Orient2D(p[3 * a], p[3 * a + 1], p[3 * b], p[3 * b + 1], p[3 * c], p[3 * c + 1]) == 0
               && ExactPredicates.Orient2D(p[3 * a + 1], p[3 * a + 2], p[3 * b + 1], p[3 * b + 2], p[3 * c + 1], p[3 * c + 2]) == 0
               && ExactPredicates.Orient2D(p[3 * a + 2], p[3 * a], p[3 * b + 2], p[3 * b], p[3 * c + 2], p[3 * c]) == 0;
    }

    /// <summary>
    /// Each half-edge's twin, the other triangle's half-edge on the same two points (−1 where there is none or more than
    /// one), with the edges of one triangle and of more than two counted, and the least half-edge of each.
    /// </summary>
    internal static int[] Twins(int[] tri, out int open, out int firstOpen, out int crowded, out int firstCrowded)
    {
        int h = tri.Length;
        var keys = new long[h];
        var index = new int[h];
        for (int i = 0; i < h; i++)
        {
            int u = tri[i], w = tri[Next(i)];
            keys[i] = ((long)Math.Min(u, w) << 32) | (uint)Math.Max(u, w);
            index[i] = i;
        }

        // Sorted by edge, then by half-edge, so the groups and their order are the same each run
        Array.Sort(keys, index);
        var twin = new int[h];
        Array.Fill(twin, -1);
        open = crowded = 0;
        firstOpen = firstCrowded = int.MaxValue;
        for (int from = 0; from < h;)
        {
            int to = from + 1;
            while (to < h && keys[to] == keys[from])
            {
                to++;
            }

            int least = int.MaxValue;
            for (int i = from; i < to; i++)
            {
                least = Math.Min(least, index[i]);
            }

            switch (to - from)
            {
                case 1:
                    open++;
                    firstOpen = Math.Min(firstOpen, least);
                    break;
                case 2:
                    twin[index[from]] = index[from + 1];
                    twin[index[from + 1]] = index[from];
                    break;
                default:
                    crowded++;
                    firstCrowded = Math.Min(firstCrowded, least);
                    break;
            }

            from = to;
        }

        return twin;
    }

    /// <summary>The points whose triangles make more than one fan: their corners joined across shared edges, in order.</summary>
    private static List<int> PinchedPoints(int[] tri, int[] twin, int points)
    {
        var parent = new int[tri.Length];
        for (int i = 0; i < parent.Length; i++)
        {
            parent[i] = i;
        }

        for (int h = 0; h < tri.Length; h++)
        {
            int g = twin[h];
            if (g < h)
            {
                continue;
            }

            int u = tri[h], w = tri[Next(h)];
            int uInG = tri[g] == u ? g : Next(g), wInG = tri[g] == w ? g : Next(g);
            Union(h, uInG);
            Union(Next(h), wInG);
        }

        var root = new int[points];
        Array.Fill(root, -1);
        var pinched = new SortedSet<int>();
        for (int c = 0; c < tri.Length; c++)
        {
            int r = Find(c), v = tri[c];
            if (root[v] < 0)
            {
                root[v] = r;
            }
            else if (root[v] != r)
            {
                pinched.Add(v);
            }
        }

        return [.. pinched];

        int Find(int x)
        {
            while (parent[x] != x)
            {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }

            return x;
        }

        void Union(int a, int b)
        {
            int ra = Find(a), rb = Find(b);
            if (ra != rb)
            {
                parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
            }
        }
    }

    /// <summary>
    /// Each triangle's piece and whether it must turn to be wound as the first triangle of its piece is (1) or not (0),
    /// by a walk across the edges; the number of pieces. <paramref name="nonOrientable"/> is the first triangle met that
    /// must both turn and not, or −1.
    /// </summary>
    private static int Orient(int[] tri, int[] twin, int[] flip, int[] piece, out int nonOrientable)
    {
        int n = tri.Length / 3;
        Array.Fill(piece, -1);
        nonOrientable = -1;
        int pieces = 0;
        var queue = new Queue<int>();
        for (int seed = 0; seed < n; seed++)
        {
            if (piece[seed] >= 0)
            {
                continue;
            }

            piece[seed] = pieces;
            flip[seed] = 0;
            queue.Enqueue(seed);
            while (queue.Count > 0)
            {
                int t = queue.Dequeue();
                for (int k = 0; k < 3; k++)
                {
                    int h = 3 * t + k, g = twin[h];
                    if (g < 0)
                    {
                        continue;
                    }

                    int u = g / 3;
                    // Twins running the same way are wound against each other
                    int wanted = flip[t] ^ (tri[h] == tri[g] ? 1 : 0);
                    if (piece[u] < 0)
                    {
                        piece[u] = pieces;
                        flip[u] = wanted;
                        queue.Enqueue(u);
                    }
                    else if (flip[u] != wanted && (nonOrientable < 0 || u < nonOrientable))
                    {
                        nonOrientable = u;
                    }
                }
            }

            pieces++;
        }

        return pieces;
    }

    private static int[] Apply(int[] tri, int[] flip)
    {
        var wound = (int[])tri.Clone();
        for (int t = 0; t < flip.Length; t++)
        {
            if (flip[t] == 1)
            {
                (wound[3 * t + 1], wound[3 * t + 2]) = (wound[3 * t + 2], wound[3 * t + 1]);
            }
        }

        return wound;
    }

    // Six times the volume of the tetrahedron from point o to triangle t; summed over a piece, only its sign is used here
    private static double SignedVolume(double[] p, int[] tri, int t, int o)
    {
        int a = 3 * tri[3 * t], b = 3 * tri[3 * t + 1], c = 3 * tri[3 * t + 2];
        double ox = p[3 * o], oy = p[3 * o + 1], oz = p[3 * o + 2];
        double ax = p[a] - ox, ay = p[a + 1] - oy, az = p[a + 2] - oz;
        double bx = p[b] - ox, by = p[b + 1] - oy, bz = p[b + 2] - oz;
        double cx = p[c] - ox, cy = p[c + 1] - oy, cz = p[c + 2] - oz;
        return ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
    }

    /// <summary>Each shell's triangles, in order, and its box (least x, y, z, then greatest).</summary>
    private static (List<int>[] Members, double[] Box) Shells(double[] p, int[] tri, int[] piece, int pieces)
    {
        var members = new List<int>[pieces];
        var box = new double[6 * pieces];
        for (int k = 0; k < pieces; k++)
        {
            members[k] = [];
            box[6 * k] = box[6 * k + 1] = box[6 * k + 2] = double.PositiveInfinity;
            box[6 * k + 3] = box[6 * k + 4] = box[6 * k + 5] = double.NegativeInfinity;
        }

        for (int t = 0; t < piece.Length; t++)
        {
            int k = piece[t];
            members[k].Add(t);
            for (int c = 0; c < 3; c++)
            {
                for (int axis = 0; axis < 3; axis++)
                {
                    double x = p[3 * tri[3 * t + c] + axis];
                    box[6 * k + axis] = Math.Min(box[6 * k + axis], x);
                    box[6 * k + 3 + axis] = Math.Max(box[6 * k + 3 + axis], x);
                }
            }
        }

        return (members, box);
    }

    // Whether two shells' boxes meet, touching included
    private static bool Meet(double[] box, int a, int b) =>
        box[6 * a] <= box[6 * b + 3] && box[6 * b] <= box[6 * a + 3] && box[6 * a + 1] <= box[6 * b + 4] && box[6 * b + 1] <= box[6 * a + 4]
        && box[6 * a + 2] <= box[6 * b + 5] && box[6 * b + 2] <= box[6 * a + 5];

    /// <summary>
    /// How many times the closed piece <paramref name="triangles"/> winds round the point, by the solid angles its
    /// triangles subtend there (Van Oosterom and Strackee), summed and rounded to whole turns: 0 outside, ±1 inside.
    /// </summary>
    private static int Winding(double[] p, int[] tri, List<int> triangles, double x, double y, double z)
    {
        double sum = 0;
        foreach (int t in triangles)
        {
            int a = 3 * tri[3 * t], b = 3 * tri[3 * t + 1], c = 3 * tri[3 * t + 2];
            double ax = p[a] - x, ay = p[a + 1] - y, az = p[a + 2] - z;
            double bx = p[b] - x, by = p[b + 1] - y, bz = p[b + 2] - z;
            double cx = p[c] - x, cy = p[c + 1] - y, cz = p[c + 2] - z;
            double la = Math.Sqrt(ax * ax + ay * ay + az * az), lb = Math.Sqrt(bx * bx + by * by + bz * bz), lc = Math.Sqrt(cx * cx + cy * cy + cz * cz);
            double det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
            double div = la * lb * lc + (ax * bx + ay * by + az * bz) * lc + (bx * cx + by * cy + bz * cz) * la + (cx * ax + cy * ay + cz * az) * lb;
            sum += 2 * Math.Atan2(det, div);
        }

        return (int)Math.Round(sum / (4 * Math.PI));
    }

    private static readonly DiagnosticCode NotFinite = new("exchange.not-finite");
    private static readonly DiagnosticCode OutOfRange = new("exchange.out-of-range");

}
