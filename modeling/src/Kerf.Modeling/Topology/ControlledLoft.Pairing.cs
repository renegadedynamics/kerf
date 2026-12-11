using System.Globalization;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    /// <summary>
    /// How the sections' points are joined: each pair of consecutive sections' anchors (fractions round each from its
    /// seam, which must increase together), the piecewise-linear maps between them, composed from section 0's fractions
    /// (the master's), and the breakpoints, where the faces meet.
    /// </summary>
    private sealed class Correspondence
    {
        public required List<(double A, double B)>[] Anchors { get; init; }
        public required List<LoftReport.Connector> Connectors { get; init; }
        public required bool Closed { get; init; }
        public required int Count { get; init; }

        public double Map(int pair, double f)
        {
            var list = Anchors[pair];
            for (int i = 1; i < list.Count; i++)
                if (f <= list[i].A)
                    return list[i - 1].B + (f - list[i - 1].A) / (list[i].A - list[i - 1].A) * (list[i].B - list[i - 1].B);
            return 1;
        }

        public double Unmap(int pair, double f)
        {
            var list = Anchors[pair];
            for (int i = 1; i < list.Count; i++)
                if (f <= list[i].B)
                    return list[i - 1].A + (f - list[i - 1].B) / (list[i].B - list[i - 1].B) * (list[i].A - list[i - 1].A);
            return 1;
        }

        /// <summary>Section 0's fraction carried to section s's.</summary>
        public double ToSection(int s, double f)
        {
            for (int p = 0; p < s; p++)
                f = Map(p, f);
            return f;
        }

        /// <summary>Section s's fraction carried back to section 0's.</summary>
        public double ToMaster(int s, double f)
        {
            for (int p = s - 1; p >= 0; p--)
                f = Unmap(p, f);
            return f;
        }

        /// <summary>The partner on the next section of section s's fraction f (round to section 0 for a ring's last).</summary>
        public double Next(int s, double f) => Map(s, f);
    }

    // A point named on a section, as a coordinate round it from its first piece's start
    private static double Resolve(Section section, SectionPoint point, LoftPairing pairing)
    {
        Point3D target;
        switch (point)
        {
            case SectionPoint.Vertex v when v.Index >= 0 && v.Index < section.Vertices.Count:
                target = section.Vertices[v.Index].Point;
                break;
            case SectionPoint.Vertex v:
                throw Refusal(ModelingDiagnostics.LoftNoSuchVertex, string.Create(CultureInfo.InvariantCulture,
                    $"Section {section.Index + 1} has no vertex {v.Index}: it has {section.Vertices.Count}, counted from 0."),
                    [("section", section.Index), ("vertex", v.Index), ("vertices", section.Vertices.Count)], section.Given);
            case SectionPoint.Near n:
                target = n.Point;
                break;
            default:
                throw new ArgumentException("A section point must be a vertex or a point near the section.", nameof(point));
        }
        var (coordinate, distance) = section.Project(target, pairing);
        if (distance > 1e-6 * Math.Max(1, section.Size))
            throw Refusal(ModelingDiagnostics.LoftPointOffSection, string.Create(CultureInfo.InvariantCulture,
                $"A point given on section {section.Index + 1} is {distance:G3} mm off it, so it can't be joined to the next."),
                [("section", section.Index), ("distance", distance)], section.Given);
        // A point at a vertex is the vertex, exactly
        var total = section.Length(pairing);
        foreach (var at in section.VertexCoordinates(pairing).Append(total))
            if (Math.Abs(at - coordinate) < 1e-9 * total)
                return section.Open ? at : at % total;
        return coordinate;
    }

    /// <summary>
    /// The sections' seams and anchors: as given; or, where no seams are given, carried along each pair's connectors, and
    /// chosen where a pair has none (decision 2713).
    /// </summary>
    private static Correspondence Correspond(List<Section> sections, ModelLoftOptions options)
    {
        var k = sections.Count;
        var pairing = Between(options.Pairing);
        var closed = options.Closed;
        var pairs = closed ? k : k - 1;
        // The connectors given, by pair, each end a coordinate round its section
        var given = new List<(double From, double To)>[pairs];
        for (int p = 0; p < pairs; p++)
            given[p] = [];
        foreach (var connector in options.Connectors)
        {
            if (connector.Section < 0 || connector.Section >= pairs)
                throw Refusal(ModelingDiagnostics.LoftNoSuchSection, string.Create(CultureInfo.InvariantCulture,
                    $"A connector starts on section {connector.Section}, counted from 0, which has no next section to join: the loft has {k} sections{(closed ? "" : ", and the last joins none")}."),
                    [("section", connector.Section), ("sections", k)]);
            var (a, b) = (sections[connector.Section], sections[(connector.Section + 1) % k]);
            given[connector.Section].Add((Resolve(a, connector.From, pairing), Resolve(b, connector.To, pairing)));
        }

        var seams = new double[k];
        var known = new bool[k];
        var seamsGiven = !options.Seams.IsDefaultOrEmpty;
        // An open section's seam is its start, its direction chosen or given before (decision 88003)
        if (sections[0].Open)
            Array.Fill(known, true);
        else if (seamsGiven)
        {
            for (int i = 0; i < k; i++)
                (seams[i], known[i]) = (Resolve(sections[i], options.Seams[i], pairing), true);
        }
        else
        {
            // The anchor: the first connector's start where one is given, else the section with the most corners, at its
            // first corner
            var first = Enumerable.Range(0, pairs).FirstOrDefault(p => given[p].Count > 0, -1);
            int anchor;
            if (first >= 0)
            {
                anchor = first;
                seams[anchor] = given[first][0].From;
            }
            else
            {
                var corners = sections.Select(s => s.Corners().Count(c => c)).ToList();
                anchor = corners.IndexOf(corners.Max());
                var flags = sections[anchor].Corners();
                var at = Array.IndexOf(flags, true);
                seams[anchor] = at < 0 ? 0 : sections[anchor].VertexCoordinates(pairing)[at];
            }
            known[anchor] = true;
            // Outwards from the anchor: forwards round a ring, else forwards and then backwards
            var order = new List<(int Target, int From, int Pair, bool Forward)>();
            if (closed)
                for (int i = 1; i < k; i++)
                    order.Add(((anchor + i) % k, (anchor + i - 1) % k, (anchor + i - 1) % k, true));
            else
            {
                for (int i = anchor + 1; i < k; i++)
                    order.Add((i, i - 1, i - 1, true));
                for (int i = anchor - 1; i >= 0; i--)
                    order.Add((i, i + 1, i, false));
            }
            foreach (var (target, from, pair, forward) in order)
            {
                seams[target] = given[pair].Count > 0
                    ? Carried(sections[from], sections[target], given[pair], seams[from], forward, pairing)
                    : ChosenSeam(sections[target], sections[from], seams[from], pairing);
                known[target] = true;
            }
        }
        for (int i = 0; i < k; i++)
            sections[i].Seam = seams[i];

        // Each pair's anchors: the seams, then the connectors given, or chosen where none are and no seams were given
        var anchors = new List<(double A, double B)>[pairs];
        var reported = new List<LoftReport.Connector>();
        for (int p = 0; p < pairs; p++)
        {
            var (a, b) = (sections[p], sections[(p + 1) % k]);
            var list = new List<(double A, double B)> { (0, 0) };
            var chosen = given[p].Count == 0 && !seamsGiven;
            reported.Add(new LoftReport.Connector(p, a.AtFraction(0, pairing), b.AtFraction(0, pairing), IsSeam: true, IsChosen: !seamsGiven));
            var joins = given[p].Count > 0 ? given[p] : chosen ? ChosenConnectors(a, b, pairing) : [];
            foreach (var (from, to) in joins)
            {
                var (fa, fb) = (a.FractionOf(from, pairing), b.FractionOf(to, pairing));
                // The seams' own pair, given again
                if (Near(fa, 0) && Near(fb, 0))
                    continue;
                list.Add((fa, fb));
                reported.Add(new LoftReport.Connector(p, a.AtFraction(fa, pairing), b.AtFraction(fb, pairing), IsSeam: false, IsChosen: chosen));
            }
            list.Sort((x, y) => x.A.CompareTo(y.A));
            for (int i = 1; i < list.Count; i++)
                if (list[i].A - list[i - 1].A < 1e-9 || list[i].B - list[i - 1].B < 1e-9 || Near(list[i].B, 0))
                    throw Refusal(ModelingDiagnostics.LoftConnectorsCross, string.Create(CultureInfo.InvariantCulture,
                        $"The connectors between sections {p + 1} and {(p + 1) % k + 1} cross or meet (or one crosses the seams), at {list[i].A:F4} of the way round the first from its seam, so the loft would fold through itself between them."),
                        [("section", p), ("at", list[i].A)], a.Given, b.Given);
            list.Add((1, 1));
            anchors[p] = list;
        }
        var correspondence = new Correspondence { Anchors = anchors, Connectors = reported, Closed = closed, Count = k };

        // Round a ring, the joins must bring every point of section 0 back to itself, or the faces can't close
        if (closed)
        {
            double miss = 0;
            for (int i = 0; i <= 64; i++)
            {
                var f = i / 64.0;
                var back = correspondence.Map(k - 1, correspondence.ToSection(k - 1, f));
                var d = Math.Abs(back - f);
                miss = Math.Max(miss, Math.Min(d, 1 - d));
            }
            if (miss > 1e-12)
                throw Refusal(ModelingDiagnostics.LoftRingTwisted, string.Create(CultureInfo.InvariantCulture,
                    $"Followed round the ring, the connectors bring a point of the first section back {miss:G3} of the way round from where it started, so the loft can't close: join the sections alike round the ring."),
                    [("miss", miss)], sections[0].Given);
        }
        return correspondence;
    }

    private static bool Near(double fraction, double to) => Math.Abs(fraction - to) < 1e-12 || Math.Abs(fraction - to - 1) < 1e-12 || Math.Abs(fraction - to + 1) < 1e-12;

    /// <summary>
    /// The seam on <paramref name="target"/> joined to <paramref name="from"/>'s seam by the pair's connectors: round the
    /// connectors (by coordinate), the seam lies the same fraction of the way between the two it falls between on both.
    /// </summary>
    private static double Carried(Section from, Section target, List<(double From, double To)> joins, double seam, bool forward, LoftPairing pairing)
    {
        // As (here, there) pairs: here on the section whose seam is known
        var pairs = joins.Select(j => forward ? (Here: j.From, There: j.To) : (Here: j.To, There: j.From)).ToList();
        var (hereLength, thereLength) = (from.Length(pairing), target.Length(pairing));
        // Fractions round each from the first connector
        var origin = pairs[0];
        var list = pairs.Select(j => (A: Wrap((j.Here - origin.Here) / hereLength), B: Wrap((j.There - origin.There) / thereLength)))
                        .OrderBy(x => x.A).ToList();
        list.Add((1, 1));
        var f = Wrap((seam - origin.Here) / hereLength);
        double mapped = 1;
        for (int i = 1; i < list.Count; i++)
            if (f <= list[i].A)
            {
                var span = list[i].A - list[i - 1].A;
                var end = list[i].B < list[i - 1].B ? 1 : list[i].B;
                mapped = span <= 0 ? list[i - 1].B : list[i - 1].B + (f - list[i - 1].A) / span * (end - list[i - 1].B);
                break;
            }
        var at = origin.There + mapped * thereLength;
        return ((at % thereLength) + thereLength) % thereLength;
    }

    private static double Wrap(double f) => f - Math.Floor(f);

    /// <summary>
    /// The seam chosen on <paramref name="target"/> next to <paramref name="from"/> (whose seam is known): the candidate
    /// whose arc-length pairing with it lies closest in least squares, the two compared about their centers, scaled to
    /// size and turned plane to plane, at 64 points. The candidates are its corners where both have as many corners;
    /// otherwise 256 points round it, the best refined by golden section. Scored on dense polylines of both, as the
    /// choice need only be near: the seam is then a point of the section exactly.
    /// </summary>
    private static double ChosenSeam(Section target, Section from, double fromSeam, LoftPairing pairing)
    {
        from.Seam = fromSeam;
        var total = target.Length(pairing);
        var references = new Vector3D[64];
        for (int i = 0; i < 64; i++)
            references[i] = Turn((from.AtFraction(i / 64.0, LoftPairing.ArcLength) - from.Centroid) / from.Size, from.Normal, target.Normal);
        var (along, points, tangents, pieces, ts) = target.Samples();
        var round = along[^1];
        // The point an arc length round from the first edge's start, by cubic Hermite interpolation between the samples
        // either side within its edge, and its piece and parameter there
        (Point3D Point, int Piece, double T) At(double s)
        {
            s -= Math.Floor(s / round) * round;
            var k = Array.BinarySearch(along, s);
            if (k < 0)
                k = ~k - 1;
            k = Math.Clamp(k, 0, along.Length - 2);
            // Past an edge's last sample to the next edge's first (the same point): the next edge's first stretch
            while (k + 1 < along.Length - 1 && (pieces[k] != pieces[k + 1] || along[k + 1] <= along[k]))
                k++;
            var h = along[k + 1] - along[k];
            var f = Math.Clamp((s - along[k]) / h, 0, 1);
            var (h00, h10, h01, h11) = (2 * f * f * f - 3 * f * f + 1, f * f * f - 2 * f * f + f, -2 * f * f * f + 3 * f * f, f * f * f - f * f);
            var p = new Point3D(0, 0, 0) + (points[k] - new Point3D(0, 0, 0)) * h00 + tangents[k] * (h10 * h)
                    + (points[k + 1] - new Point3D(0, 0, 0)) * h01 + tangents[k + 1] * (h11 * h);
            return (p, pieces[k], ts[k] + (ts[k + 1] - ts[k]) * f);
        }
        double Score(double s)
        {
            double sum = 0;
            for (int i = 0; i < 64; i++)
            {
                var d = references[i] - (At(s + round * i / 64.0).Point - target.Centroid) / target.Size;
                sum += d.Dot(d);
            }
            return sum;
        }
        // A seam in the pairing's coordinate, from a chord length round
        double Coordinate(double s)
        {
            var (_, piece, t) = At(s);
            return target.VertexCoordinates(pairing)[piece] + target.Pieces[piece].CoordinateOf(t, pairing);
        }
        var targetCorners = target.Corners();
        var vertexAlong = new List<double>();
        for (int k = 0; k < pieces.Length; k++)
            if (k == 0 || pieces[k] != pieces[k - 1])
                vertexAlong.Add(along[k]);
        var cornerAlong = vertexAlong.Where((_, i) => targetCorners[i]).ToList();
        var smooth = cornerAlong.Count < 2 || cornerAlong.Count != from.Corners().Count(c => c);
        if (!smooth)
        {
            // A corner: its own coordinate exactly
            var best = cornerAlong.MinBy(Score);
            return target.VertexCoordinates(pairing)[vertexAlong.IndexOf(best)];
        }
        var start = Enumerable.Range(0, 256).Select(i => round * i / 256).MinBy(Score);
        // Golden-section search either side of the best of the 256
        double lo = start - round / 256, hi = start + round / 256;
        for (int iteration = 0; iteration < 48; iteration++)
        {
            var (a, b) = (hi - 0.618 * (hi - lo), lo + 0.618 * (hi - lo));
            if (Score(a) < Score(b))
                hi = b;
            else
                lo = a;
        }
        var seam = Coordinate((lo + hi) / 2);
        seam = ((seam % total) + total) % total;
        // A chosen seam within a candidate's step of a vertex is at the vertex, so it doesn't split an edge for nothing,
        // nor leave a sliver of a face between them
        foreach (var at in target.VertexCoordinates(pairing).Append(total))
            if (Math.Abs(at - seam) < total / 256)
                return at % total;
        return seam;
    }

    /// <summary>A vector turned by the rotation that takes one unit normal to another (about their common perpendicular).</summary>
    private static Vector3D Turn(Vector3D x, Vector3D from, Vector3D to)
    {
        var axis = from.Cross(to);
        var s = axis.Magnitude;
        var c = from.Dot(to);
        if (s < 1e-12)
            return x;
        var a = axis / s;
        var angle = Math.Atan2(s, c);
        return x * Math.Cos(angle) + a.Cross(x) * Math.Sin(angle) + a * a.Dot(x) * (1 - Math.Cos(angle));
    }

    /// <summary>
    /// The connectors chosen for a pair with none given: its corners joined in order from the seams, where both sections
    /// have as many and both seams are corners; otherwise none (the seams alone).
    /// </summary>
    private static List<(double From, double To)> ChosenConnectors(Section a, Section b, LoftPairing pairing)
    {
        var ca = CornerCoordinates(a, pairing);
        var cb = CornerCoordinates(b, pairing);
        if (ca.Count != cb.Count || ca.Count < 2 || !Near(a.FractionOf(ca[0], pairing), 0) || !Near(b.FractionOf(cb[0], pairing), 0))
            return [];
        return [.. ca.Skip(1).Zip(cb.Skip(1))];
    }

    /// <summary>A section's corners, in order round it from its seam.</summary>
    private static List<double> CornerCoordinates(Section s, LoftPairing pairing)
    {
        var flags = s.Corners();
        var coordinates = s.VertexCoordinates(pairing);
        return [.. coordinates.Where((_, i) => flags[i]).OrderBy(c => s.FractionOf(c, pairing))];
    }

    /// <summary>
    /// The breakpoints, as section 0's fractions: every section's vertices and every anchor, so each face between two holds
    /// one edge (or part of one) of every section and is smooth across. Merged where closer than a millionth of the way
    /// round, keeping an anchor's place over a corner's and a corner's over a smooth vertex's.
    /// </summary>
    private static List<double> Breakpoints(List<Section> sections, Correspondence c, LoftPairing pairing)
    {
        var k = sections.Count;
        var candidates = new List<(double At, int Rank)> { (0, 2) };
        for (int s = 0; s < k; s++)
        {
            var flags = sections[s].Corners();
            var coordinates = sections[s].VertexCoordinates(pairing);
            for (int i = 0; i < coordinates.Length; i++)
                candidates.Add((c.ToMaster(s, sections[s].FractionOf(coordinates[i], pairing)), flags[i] ? 1 : 0));
        }
        for (int p = 0; p < c.Anchors.Length; p++)
            foreach (var (a, _) in c.Anchors[p])
                if (a < 1)
                    candidates.Add((c.ToMaster(p, a), 2));
        candidates = [.. candidates.Select(x => x.At >= 1 - 1e-6 ? (At: 1.0, x.Rank) : x).OrderBy(x => x.At)];
        var kept = new List<(double At, int Rank)>();
        foreach (var candidate in candidates)
        {
            if (kept.Count > 0 && candidate.At - kept[^1].At <= 1e-6)
            {
                if (candidate.Rank > kept[^1].Rank)
                    kept[^1] = candidate;
                continue;
            }
            kept.Add(candidate);
        }
        // The end (1) is the start (0) again
        if (kept.Count > 1 && kept[^1].At >= 1 - 1e-6)
            kept.RemoveAt(kept.Count - 1);
        var breaks = kept.Select(x => x.At).ToList();
        breaks[0] = 0;

        // Each face is cut where a section's arc of a conic would span more than half a turn (so its exact curve stays
        // close to its angle) or where there is only one face (which would wrap round onto itself)
        for (int round = 0; round < 64; round++)
        {
            var added = false;
            for (int j = 0; j < breaks.Count && !added; j++)
            {
                var (b0, b1) = (breaks[j], j + 1 < breaks.Count ? breaks[j + 1] : 1.0);
                var wide = breaks.Count < 2 && !sections[0].Open;
                for (int s = 0; s < k && !wide; s++)
                {
                    var (piece, ta, tb) = ColumnPiece(sections[s], c, s, b0, b1, pairing);
                    var p = sections[s].Pieces[piece];
                    if (p.Kind == PieceKind.Conic && Math.Abs(tb - ta) > Math.PI + 1e-9)
                        wide = true;
                }
                if (wide)
                {
                    breaks.Insert(j + 1, (b0 + b1) / 2);
                    added = true;
                }
            }
            if (!added)
                break;
        }
        return breaks;
    }

    /// <summary>
    /// Which piece of section s the face between section 0's fractions b0 and b1 lies on, and the parameters there at
    /// each end: a vertex's own end where the end is a vertex.
    /// </summary>
    private static (int Piece, double TA, double TB) ColumnPiece(Section section, Correspondence c, int s, double b0, double b1, LoftPairing pairing)
    {
        var (f0, f1) = (c.ToSection(s, b0), b1 >= 1 ? 1.0 : c.ToSection(s, b1));
        return ColumnPiece(section, section.CoordinateOf(f0, pairing), section.CoordinateOf(f1 <= f0 ? f1 + 1 : f1, pairing), pairing);
    }

    /// <summary>
    /// Each breakpoint's coordinate round section s, each of the section's vertices put exactly at the breakpoint nearest
    /// it: breakpoints within a millionth of the way round are merged, so a vertex's breakpoint may be another section's
    /// vertex's, a hair from its own, and the face either side must still end exactly at the vertex.
    /// </summary>
    private static double[] BreakCoordinates(Section section, Correspondence c, int s, List<double> breaks, LoftPairing pairing)
    {
        var total = section.Length(pairing);
        var coordinates = breaks.Select(b => Wrap(section.CoordinateOf(c.ToSection(s, b), pairing) / total) * total).ToArray();
        foreach (var vertex in section.VertexCoordinates(pairing))
        {
            int nearest = 0;
            double gap = double.PositiveInfinity;
            for (int j = 0; j < coordinates.Length; j++)
            {
                var d = Math.Abs(coordinates[j] - vertex);
                d = Math.Min(d, total - d);
                if (d < gap)
                    (gap, nearest) = (d, j);
            }
            if (gap <= 1e-5 * total)
                coordinates[nearest] = vertex;
        }
        return coordinates;
    }

    /// <summary>The piece the face between two coordinates round the section lies on, and its parameters there.</summary>
    private static (int Piece, double TA, double TB) ColumnPiece(Section section, double c0, double c1, LoftPairing pairing)
    {
        var total = section.Length(pairing);
        while (c1 <= c0)
            c1 += total;
        // The face's middle names its piece; its ends are taken round the section as the middle is (a closed edge's
        // face across its own vertex), clamped to the piece, and snapped to its ends within roundoff
        var middle = (c0 + c1) / 2;
        var (piece, _) = section.Locate(middle, pairing);
        var starts = section.VertexCoordinates(pairing);
        var p = section.Pieces[piece];
        var length = pairing == LoftPairing.ArcLength ? p.ArcLength : p.ParameterLength;
        var shift = starts[piece] + Math.Floor((middle - starts[piece]) / total) * total;
        double Local(double coordinate)
        {
            var local = coordinate - shift;
            if (Math.Abs(local) <= 1e-9 * total)
                return 0;
            if (Math.Abs(local - length) <= 1e-9 * total)
                return length;
            return Math.Clamp(local, 0, length);
        }
        var (l0, l1) = (Local(c0), Local(c1));
        var ta = l0 <= 0 ? p.T0 : l0 >= length ? p.T1 : p.TAt(l0, pairing);
        var tb = l1 <= 0 ? p.T0 : l1 >= length ? p.T1 : p.TAt(l1, pairing);
        return (piece, ta, tb);
    }
}
