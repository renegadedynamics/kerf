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
            return list[^1].B;
        }

        public double Unmap(int pair, double f)
        {
            var list = Anchors[pair];
            for (int i = 1; i < list.Count; i++)
                if (f <= list[i].B)
                    return list[i - 1].A + (f - list[i - 1].B) / (list[i].B - list[i - 1].B) * (list[i].A - list[i - 1].A);
            return list[^1].A;
        }

        /// <summary>
        /// The section whose fractions are the master's: section 0's, or the last's where the first closes two points to
        /// one (decision 3286).
        /// </summary>
        public int Master { get; init; }

        /// <summary>
        /// Each middle section's points closed to (decision 3286): where in its fractions, and how many dummy intervals
        /// open there; its anchors' fractions run on through them.
        /// </summary>
        public List<(double At, int Gaps)>[] Opened { get; init; } = [];

        // A section's fraction as its anchors hold it (opened at its closing points), and back
        private double Extended(int s, double f)
        {
            if (s >= Opened.Length || Opened[s] is not { Count: > 0 } groups)
                return f;
            var shift = 0.0;
            foreach (var (at, gaps) in groups)
                if (f > at + 1e-12)
                    shift += gaps * OpenedWidth;
            return f + shift;
        }

        private double Real(int s, double f)
        {
            if (s >= Opened.Length || Opened[s] is not { Count: > 0 } groups)
                return f;
            var shift = 0.0;
            foreach (var (at, gaps) in groups)
            {
                var start = at + shift;
                if (f <= start)
                    break;
                if (f <= start + gaps * OpenedWidth)
                    return at;
                shift += gaps * OpenedWidth;
            }
            return f - shift;
        }

        /// <summary>The master section's fraction carried to section s's.</summary>
        public double ToSection(int s, double f) => Real(s, ToSectionExtended(s, f));

        /// <summary>As <see cref="ToSection"/>, in section s's fractions as its anchors hold them.</summary>
        public double ToSectionExtended(int s, double f)
        {
            if (s >= Master)
                for (int p = Master; p < s; p++)
                    f = Map(p, f);
            else
                for (int p = Master - 1; p >= s; p--)
                    f = Unmap(p, f);
            return f;
        }

        /// <summary>Section s's fraction carried back to the master section's.</summary>
        public double ToMaster(int s, double f) => ToMasterExtended(s, Extended(s, f));

        /// <summary>As <see cref="ToMaster"/>, from section s's fractions as its anchors hold them.</summary>
        public double ToMasterExtended(int s, double f)
        {
            if (s >= Master)
                for (int p = s - 1; p >= Master; p--)
                    f = Unmap(p, f);
            else
                for (int p = s; p < Master; p++)
                    f = Map(p, f);
            return f;
        }

        /// <summary>
        /// Places round the master section where the faces are cut besides the anchors (decision 83301): a rail's crossing,
        /// a tag's point or a lone rail's halfway stop on the one section of a loft to a point, which has no pair of
        /// sections for a connector to say it.
        /// </summary>
        public List<double> Marks { get; init; } = [];

        /// <summary>
        /// A ring's gap that the seams chosen round it left no choice (decision 83303): the pair back to the section they
        /// started from; null where the loft is open, or that pair, or the seams, were given or are as drawn.
        /// </summary>
        public int? LeftOver { get; init; }

        /// <summary>The sections where two points close to one (decision 3286).</summary>
        public HashSet<int> Collapses { get; init; } = [];

        /// <summary>
        /// The coordinates round each section of the points the caller paired (its connectors, tags, rails and seams),
        /// which breakpoints pass through exactly; the points the loft chose may move a hair (<see cref="OntoKnot"/>).
        /// </summary>
        public required List<double>[] Given { get; init; }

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
                throw new LayerArgumentException("A section point must be a vertex or a point near the section.", nameof(point));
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
    private static Correspondence Correspond(List<Section> sections, ModelLoftOptions options, IReadOnlyDictionary<LoftConnector, (string? Tag, int? Rail)>? sources = null, int tipsBefore = 0,
        IReadOnlyList<Point3D>? marks = null)
    {
        var k = sections.Count;
        var pairing = Between(options.Pairing);
        var closed = options.Closed;
        var pairs = closed ? k : k - 1;
        // The connectors given, by pair, each end a coordinate round its section
        var given = new List<(double From, double To)>[pairs];
        // What made each given connector (a tag, a rail), for the report
        var made = new List<(string? Tag, int? Rail)>[pairs];
        for (int p = 0; p < pairs; p++)
            (given[p], made[p]) = ([], []);
        foreach (var connector in options.Connectors)
        {
            if (connector.Section < 0 || connector.Section >= pairs)
                throw Refusal(ModelingDiagnostics.LoftNoSuchSection, string.Create(CultureInfo.InvariantCulture,
                    $"A connector starts on section {connector.Section}, counted from 0, which has no next section to join: the loft has {k} sections{(closed ? "" : ", and the last joins none")}."),
                    [("section", connector.Section), ("sections", k)]);
            var (a, b) = (sections[connector.Section], sections[(connector.Section + 1) % k]);
            given[connector.Section].Add((Resolve(a, connector.From, pairing), Resolve(b, connector.To, pairing)));
            made[connector.Section].Add(sources is not null && sources.TryGetValue(connector, out var source) ? source : (null, null));
        }

        var seams = new double[k];
        var known = new bool[k];
        var seamsGiven = !options.Seams.IsDefaultOrEmpty;
        var drawn = options.CornerPairing == CornerPairing.DrawingOrder;
        int? leftOver = null;
        // An open section's seam is its start, its direction chosen or given before (decision 3251)
        if (sections[0].Open)
            Array.Fill(known, true);
        else if (seamsGiven)
        {
            for (int i = 0; i < k; i++)
                (seams[i], known[i]) = (Resolve(sections[i], options.Seams[i], pairing), true);
        }
        else if (drawn && given.All(g => g.Count == 0))
        {
            // As drawn (decision 3310): each seam at the vertex its outline is drawn from
            for (int i = 0; i < k; i++)
                (seams[i], known[i]) = (sections[i].Vertices.Count > 0 ? sections[i].Project(sections[i].Vertices[0].Point, pairing).Coordinate : 0, true);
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
            if (closed && !drawn && given[(anchor + k - 1) % k].Count == 0)
                leftOver = (anchor + k - 1) % k;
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
                    : CornerSeam(sections[target], sections[from], seams[from], ChosenSeam(sections[target], sections[from], seams[from], pairing), pairing, drawn);
                known[target] = true;
            }
        }
        for (int i = 0; i < k; i++)
            sections[i].Seam = seams[i];

        // Each pair's anchors: the seams, then the connectors given, or chosen where none are and no seams were given
        var anchors = new List<(double A, double B)>[pairs];
        var reported = new List<LoftReport.Connector>();
        // The end sections where two points close to one (decision 3286)
        var collapses = new HashSet<int>();
        for (int p = 0; p < pairs; p++)
        {
            var (a, b) = (sections[p], sections[(p + 1) % k]);
            var list = new List<(double A, double B)> { (0, 0) };
            var chosen = given[p].Count == 0 && !seamsGiven;
            var seamAt = reported.Count;
            reported.Add(new LoftReport.Connector(p, a.AtFraction(0, pairing), b.AtFraction(0, pairing), IsSeam: true, IsChosen: !seamsGiven));
            var joins = given[p].Count > 0 ? given[p] : chosen ? (drawn ? DrawnConnectors(a, b, pairing) : ChosenConnectors(a, b, pairing)) : [];
            for (int j = 0; j < joins.Count; j++)
            {
                var (from, to) = joins[j];
                var (fa, fb) = (a.FractionOf(from, pairing), b.FractionOf(to, pairing));
                var (tag, rail) = given[p].Count > 0 ? made[p][j] : (null, null);
                // The seams' own pair, given again (by a tag or rail at the seams, said on the seams' line)
                if (Near(fa, 0) && Near(fb, 0))
                {
                    if (tag is not null || rail is not null)
                        reported[seamAt] = reported[seamAt] with { Tag = tag, Rail = rail };
                    continue;
                }
                list.Add((fa, fb));
                reported.Add(new LoftReport.Connector(p, a.AtFraction(fa, pairing), b.AtFraction(fb, pairing), IsSeam: false, IsChosen: chosen) { Tag = tag, Rail = rail });
            }
            // A point joined at the seam on one section only (two tags on the seam's vertex: decision 3286) lies at the seam's
            // fraction 0 or, round the section, 1: whichever keeps the other section's fractions in order
            if (!closed)
                for (int i = 1; i < list.Count; i++)
                {
                    var (fa, fb) = list[i];
                    static bool AtSeam(double f) => f < 1e-9 || f > 1 - 1e-9;
                    if (AtSeam(fa) != AtSeam(fb))
                    {
                        var others = list.Where((_, n) => n != i && n > 0).ToList();
                        bool InOrder((double A, double B) x) => others.Append(x).OrderBy(y => y.A).ThenBy(y => y.B).Zip(others.Append(x).OrderBy(y => y.A).ThenBy(y => y.B).Skip(1)).All(z => z.Second.B >= z.First.B - 1e-9);
                        var atEnd = AtSeam(fa) ? (1.0, fb) : (fa, 1.0);
                        var atStart = AtSeam(fa) ? (0.0, fb) : (fa, 0.0);
                        // Where either would do (nothing else joined to say which side closes), it crosses the seams; a rail
                        // there runs through a point two others close to (review 2), said as that
                        // (the rail is any of the joins to that point: this one, or another the order check meets first)
                        int? RailAt((double A, double B) x) => reported.LastOrDefault(c => c.Section == p && !c.IsSeam && c.Rail is not null
                            && c.From.DistanceTo(a.AtFraction(x.A, pairing)) < 1e-9 * Math.Max(1, a.Length(pairing))
                            && c.To.DistanceTo(b.AtFraction(x.B, pairing)) < 1e-9 * Math.Max(1, b.Length(pairing)))?.Rail;
                        bool ToThePoint((double A, double B) x) => AtSeam(x.A) == AtSeam(fa) && AtSeam(x.B) == AtSeam(fb);
                        if (InOrder(atStart) == InOrder(atEnd)
                            && others.Any(ToThePoint)
                            && others.Prepend((fa, fb)).Where(ToThePoint).Select(RailAt).FirstOrDefault(x => x is not null) is { } railIndex)
                        {
                            var at = (AtSeam(fa) ? p : (p + 1) % k) + tipsBefore;
                            throw Refusal(ModelingDiagnostics.LoftConnectorsCross, string.Create(CultureInfo.InvariantCulture,
                                $"Rail {railIndex + 1} runs through the point of section {at + 1} that two points of the section beside it close to: the faces either side of that point meet only there, so no rail can pass through it. Move the rail off the point, or join the points apart."),
                                [("section", at), ("rail", railIndex), ("at", fa)], a.Given, b.Given);
                        }
                        if (InOrder(atStart) == InOrder(atEnd))
                            throw Refusal(ModelingDiagnostics.LoftConnectorsCross, string.Create(CultureInfo.InvariantCulture,
                                $"A connector between sections {p + tipsBefore + 1} and {(p + 1) % k + tipsBefore + 1} joins one's seam to a point away from the other's, so it crosses the seams, at {fa:F4} of the way round the first from its seam, and the loft would fold through itself."),
                                [("section", p + tipsBefore), ("at", fa)], a.Given, b.Given);
                        list[i] = InOrder(atEnd) ? atEnd : atStart;
                    }
                }
            list.Sort((x, y) => x.A != y.A ? x.A.CompareTo(y.A) : x.B.CompareTo(y.B));
            list.Add((1, 1));
            for (int i = 1; i < list.Count; i++)
            {
                var (dA, dB) = (list[i].A - list[i - 1].A, list[i].B - list[i - 1].B);
                var (tieA, tieB) = (Math.Abs(dA) < 1e-9, Math.Abs(dB) < 1e-9);
                // The same pair of points joined twice (a tag and a rail through them): once is enough
                if (tieA && tieB)
                {
                    if (i == list.Count - 1)
                        list.RemoveAt(i - 1);
                    else
                        list.RemoveAt(i);
                    i--;
                    continue;
                }
                // Two points of one section joined to one point of the other, the faces between them closing to it
                // (decision 3286): at the loft's first or last section, the points still in order on the other
                if (!closed && ((tieA && dB > 0) || (tieB && dA > 0)))
                {
                    collapses.Add(tieA ? p : p + 1);
                    continue;
                }
                if (!(dA > 0 && dB > 0) || (i < list.Count - 1 && Near(list[i].B, 0) && list[i].B < 0.5))
                    throw Refusal(ModelingDiagnostics.LoftConnectorsCross, string.Create(CultureInfo.InvariantCulture,
                        $"The connectors between sections {p + tipsBefore + 1} and {(p + 1) % k + tipsBefore + 1} cross or meet (or one crosses the seams), at {list[i].A:F4} of the way round the first from its seam, so the loft would fold through itself between them."),
                        [("section", p + tipsBefore), ("at", list[i].A)], a.Given, b.Given);
            }
            anchors[p] = list;
        }
        // Collapsed at the first section, whose fractions can't then tell the faces apart: the last section's are the master's
        if (collapses.Contains(0) && collapses.Contains(k - 1))
            throw Refusal(ModelingDiagnostics.LoftTagsCollapse, "Points close to one at both the loft's first and last sections, so no section keeps the faces between them apart: join them on one end only.",
                          [("section", tipsBefore)], sections[0].Given, sections[k - 1].Given);
        // At a middle section (decision 3286, review 1's ruling), the point the faces close to is given room in that
        // section's fractions: each gap between the points joined to it opens a dummy interval there, on both pairs beside
        // it alike, so the maps between sections carry a place across the point (its real fraction the point's)
        var opened = collapses.Any(s => s > 0 && s < k - 1) ? new List<(double At, int Gaps)>[k] : [];
        for (int s = 1; s + 1 < k && opened.Length > 0; s++)
        {
            if (!collapses.Contains(s))
                continue;
            var before = anchors[s - 1].Select(x => x.B).ToList();
            var after = anchors[s].Select(x => x.A).ToList();
            var groups = before.GroupBy(x => Math.Round(x / 1e-9)).Where(g => g.Count() > 1).Select(g => (At: g.First(), Gaps: g.Count() - 1)).ToList();
            var matching = after.GroupBy(x => Math.Round(x / 1e-9)).Where(g => g.Count() > 1).Select(g => (At: g.First(), Gaps: g.Count() - 1)).ToList();
            if (groups.Count != matching.Count || groups.Zip(matching).Any(z => Math.Abs(z.First.At - z.Second.At) > 1e-9 || z.First.Gaps != z.Second.Gaps))
                throw Refusal(ModelingDiagnostics.LoftTagsCollapse, string.Create(CultureInfo.InvariantCulture,
                    $"Points close to one at section {s + tipsBefore + 1} from one side only: joined to one point of a middle section, the faces either side must close to it alike, two points of the section before and two of the section after."),
                    [("section", s + tipsBefore)], sections[s].Given);
            opened[s] = groups;
            anchors[s - 1] = [.. Opened(anchors[s - 1], groups, onA: false)];
            anchors[s] = [.. Opened(anchors[s], groups, onA: true)];
        }
        List<double> marked = marks is null ? [] : [.. marks.Select(p => sections[0].FractionOf(Resolve(sections[0], new SectionPoint.Near(p), pairing), pairing))];
        List<double> Placed(int s) =>
        [
            .. s == 0 && marks is not null ? marks.Select(p => Resolve(sections[0], new SectionPoint.Near(p), pairing)) : [],
            .. seamsGiven ? [seams[s]] : Array.Empty<double>(),
            .. s < pairs ? given[s].Select(j => j.From) : [],
            .. s > 0 || closed ? given[(s + pairs - 1) % pairs].Select(j => j.To) : [],
        ];
        var correspondence = new Correspondence { Anchors = anchors, Connectors = reported, Closed = closed, Count = k, Master = collapses.Contains(0) ? k - 1 : 0, Collapses = collapses, Opened = opened, Given = [.. Enumerable.Range(0, k).Select(Placed)], LeftOver = leftOver,
            Marks = marked };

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

    // The dummy intervals' width in a section's fractions (any width does: a place within one is all it carries)
    private const double OpenedWidth = 0.5;

    /// <summary>A pair's anchors with a middle section's points opened (see <see cref="Correspond"/>): on that section's side.</summary>
    private static IEnumerable<(double A, double B)> Opened(List<(double A, double B)> list, List<(double At, int Gaps)> groups, bool onA)
    {
        var seen = new Dictionary<double, int>();
        foreach (var (a, b) in list)
        {
            var f = onA ? a : b;
            var shift = 0.0;
            foreach (var (at, gaps) in groups)
            {
                if (Math.Abs(f - at) <= 1e-9)
                {
                    var key = Math.Round(at / 1e-9);
                    seen.TryGetValue(key, out var n);
                    seen[key] = n + 1;
                    shift += n * OpenedWidth;
                }
                else if (f > at)
                    shift += gaps * OpenedWidth;
            }
            yield return onA ? (a + shift, b) : (a, b + shift);
        }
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
            references[i] = Carried((from.AtFraction(i / 64.0, LoftPairing.ArcLength) - from.Centroid) / from.Size, from, target);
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

    /// <summary>
    /// A vector of one section taken to another's: from the one centerline frame to the other where both have one (decision
    /// 3233), else turned plane to plane (<see cref="Turn"/>).
    /// </summary>
    private static Vector3D Carried(Vector3D x, Section from, Section target)
    {
        if (from.CenterlineFrame is not { } a || target.CenterlineFrame is not { } b)
            return Turn(x, from.Normal, target.Normal);
        var (x1, x2, x3) = (x.Dot(a.E1), x.Dot(a.E2), x.Dot(a.E3));
        return b.E1 * x1 + b.E2 * x2 + b.E3 * x3;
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
    /// The connectors chosen for a pair with none given: open sections' corners joined in order from their starts, where
    /// both have as many and both starts are corners; closed sections' (decisions 3284, 3310: as many or not), the fewer
    /// matched each to a distinct one of the more, in order round from the seams, by dynamic programming over the
    /// difference of their places round the sections and of how sharply they turn (Cohen, Elber and Bar-Yehuda); the
    /// corners left over pair by arc length between, so they land within the other section's edges. Otherwise none (the
    /// seams alone).
    /// </summary>
    private static List<(double From, double To)> ChosenConnectors(Section a, Section b, LoftPairing pairing)
    {
        var ca = CornerCoordinates(a, pairing);
        var cb = CornerCoordinates(b, pairing);
        // Two sections without corners join their smooth joins as they would their corners (decision 3376); a pair with
        // corners does no more than before
        var smooth = ca.Count == 0 && cb.Count == 0 && SmoothPair(a, b);
        if (smooth)
            (ca, cb) = (CornerCoordinates(a, pairing, true), CornerCoordinates(b, pairing, true));
        // Open sections with as many corners: in order from their starts (an open section has no turn to match round)
        if (ca.Count == cb.Count && (a.Open || b.Open))
        {
            if (ca.Count < 2 || !Near(a.FractionOf(ca[0], pairing), 0) || !Near(b.FractionOf(cb[0], pairing), 0))
                return [];
            return [.. ca.Skip(1).Zip(cb.Skip(1))];
        }
        // The corners within each section, the seams' own (fraction 0) left out: the seams are joined already
        var ta = CornerTurns(a, pairing, smooth).Where(x => !Near(x.Fraction, 0)).ToList();
        var tb = CornerTurns(b, pairing, smooth).Where(x => !Near(x.Fraction, 0)).ToList();
        if (ta.Count == 0 || tb.Count == 0)
            return [];
        var swap = ta.Count > tb.Count;
        var (few, many) = swap ? (tb, ta) : (ta, tb);
        int[] matched;
        if (a.Open || b.Open)
            matched = MatchCorners([.. few.Select(x => (x.Fraction, x.Turn))], [.. many.Select(x => (x.Fraction, x.Turn))]);
        else
        {
            // Closed, by their places in one reference for both (review 2, S5; review 3): each its fraction round from its
            // seam plus its section's turn against the common frame, the more's carried by whole turns to start where the
            // fewer's do
            // The match that placed the seams, where it did (review 4: matched again here, its ties could go another way)
            if ((CarriedJoins(a, b, b.CornerJoins, true, ca, cb, pairing, smooth) ?? CarriedJoins(a, b, a.CornerJoins, false, ca, cb, pairing, smooth)) is { } carried)
                return carried;
            var (fewSection, manySection) = swap ? (b, a) : (a, b);
            var (turnA, turnB) = SectionTurns(a, b, pairing);
            var (fewTurn, manyTurn) = swap ? (turnB, turnA) : (turnA, turnB);
            var shift = Math.Round(fewTurn - manyTurn);
            var fewPlaces = few.Select(x => (Fraction: fewTurn + x.Fraction, x.Turn)).ToList();
            var manyPlaces = many.Select(x => (Fraction: manyTurn + x.Fraction + shift, x.Turn)).ToList();
            matched = [];
            var bestKey = (Cost: double.PositiveInfinity, Twist: double.PositiveInfinity, Spread: double.PositiveInfinity);
            // Smooth joins correspond one to one only where the sections have as many in all, the seams' own counted, and
            // as many past the seams, so the seams lie both on joins or both on none (review 4 of SW1, S8: seven joins, one
            // on a seam, against six on none compared six to six and were judged by the mean; and a seam on a join of one
            // and on none of the other leaves that join no partner, where a mean let a match shifted by one join through, a
            // rounded hexagon turned 5.1°). Else they are judged by the farthest. Corners as before
            var equal = smooth ? ca.Count == cb.Count && few.Count == many.Count : few.Count == many.Count;
            foreach (var match in TiedMatches(fewPlaces, manyPlaces))
                if (MatchKey(fewPlaces, manyPlaces, match, smooth, equal) is var key && Better(key, bestKey))
                    (matched, bestKey) = (match, key);
            // Smooth joins that would turn one section against the other aren't joined at all (decision 3376)
            if (smooth && !(bestKey.Twist <= SmoothJoinTwist))
                return [];
            // A join not kept left out (its corner then lands within the other's edge)
            for (int i = 0; i < few.Count; i++)
                if (!Kept(fewPlaces[i], manyPlaces[matched[i]], equal, smooth))
                    matched[i] = -1;
        }
        if (smooth && matched.Any(x => x >= 0))
            SmoothJoinsMatched.Value = true;
        var joins = new List<(double From, double To)>();
        for (int i = 0; i < few.Count; i++)
        {
            if (matched[i] < 0)
                continue;
            var (f, m) = (few[i].Coordinate, many[matched[i]].Coordinate);
            joins.Add(swap ? (m, f) : (f, m));
        }
        return joins;
    }

    /// <summary>
    /// A pair's joins as drawn (decision 3310): where the two sections have as many vertices, each to the one as far round
    /// from the seams (each section's drawn start), corners and smooth joins alike; otherwise none, the seams alone, and
    /// the rest by arc length between them.
    /// </summary>
    private static List<(double From, double To)> DrawnConnectors(Section a, Section b, LoftPairing pairing)
    {
        var (va, vb) = (Round(a), Round(b));
        if (va.Count != vb.Count || va.Count < 2)
            return [];
        return [.. va.Skip(1).Zip(vb.Skip(1))];

        // The section's vertices' coordinates in order round from its seam, the seam's first
        List<double> Round(Section s) => [.. s.VertexCoordinates(pairing).OrderBy(c => Near(s.FractionOf(c, pairing), 1) ? 0 : s.FractionOf(c, pairing))];
    }

    /// <summary>A pair's corner joins as chosen with its seams: the partner, and each join's point on it and on the section holding this (one object, published by one write).</summary>
    private sealed record CornerMatch(Section Partner, List<(Point3D OnPartner, Point3D OnThis)> Joins);

    /// <summary>
    /// The corner joins that placed a pair's seams (review 4: matched again for the connectors, the match's ties could go
    /// another way), as coordinates on <paramref name="a"/> and <paramref name="b"/>, the seams' own left out; null where
    /// the joins were made with another partner, or none were.
    /// </summary>
    private static List<(double From, double To)>? CarriedJoins(Section a, Section b, CornerMatch? joins,
        bool partnerFirst, List<double> ca, List<double> cb, LoftPairing pairing, bool smooth = false)
    {
        var partner = partnerFirst ? a : b;
        if (joins is not { } j || !ReferenceEquals(j.Partner, partner))
            return null;
        // Each join's ends are corners: their own coordinates, not the projections' rounding
        static double Corner(double at, List<double> corners, double total) =>
            corners.Count > 0 && corners.MinBy(c => Math.Abs(c - at)) is var c && Math.Abs(c - at) <= 1e-9 * total ? c : at;
        // Found first among the corners' own points, a projection (which walks every piece) only where none is there:
        // equal counts make a join per corner (decision 3310), and a 256-gon's 256 projections cost more than its loft
        static List<(Point3D Start, Point3D End, double Coordinate)> CornerPoints(Section s, LoftPairing pairing, bool smooth)
        {
            var (flags, coordinates, n) = (JoinFlags(s, smooth), s.VertexCoordinates(pairing), s.Pieces.Count);
            var list = new List<(Point3D, Point3D, double)>();
            for (int i = 0; i < n; i++)
                if (flags[i])
                {
                    var before = s.Pieces[(i + n - 1) % n];
                    list.Add((s.Pieces[i].At(s.Pieces[i].T0), before.At(before.T1), coordinates[i]));
                }
            return list;
        }
        static double At(Section s, Point3D p, List<(Point3D Start, Point3D End, double Coordinate)> points, List<double> corners, LoftPairing pairing)
        {
            var within = 1e-9 * Math.Max(1, s.Size);
            foreach (var (start, end, coordinate) in points)
                if (start.DistanceTo(p) <= within || end.DistanceTo(p) <= within)
                    return Corner(coordinate, corners, s.Length(pairing));
            return Corner(s.Project(p, pairing).Coordinate, corners, s.Length(pairing));
        }
        var (pointsA, pointsB) = (CornerPoints(a, pairing, smooth), CornerPoints(b, pairing, smooth));
        var kept = new List<(double From, double To)>();
        foreach (var (onPartner, onThis) in j.Joins)
        {
            var (pa, pb) = partnerFirst ? (onPartner, onThis) : (onThis, onPartner);
            var (ka, kb) = (At(a, pa, pointsA, ca, pairing), At(b, pb, pointsB, cb, pairing));
            if (Near(a.FractionOf(ka, pairing), 0) || Near(b.FractionOf(kb, pairing), 0) || Near(a.FractionOf(ka, pairing), 1) || Near(b.FractionOf(kb, pairing), 1))
                continue;
            kept.Add((ka, kb));
        }
        return [.. kept.OrderBy(x => a.FractionOf(x.From, pairing))];
    }

    /// <summary>
    /// The seam chosen on <paramref name="target"/> where both it and <paramref name="from"/> have corners (decision 3284;
    /// review 1, S5; decision 3310: as many or not): the corners matched round the closed sections, over every rotation of the more's (so
    /// the seam chosen by shape alone doesn't anchor the match), and the seam placed where the from section's seam falls
    /// between the matched pairs, so the corners match without crossing the seams. Elsewhere the shape's seam as chosen.
    /// </summary>
    private static double CornerSeam(Section target, Section from, double fromSeam, double chosen, LoftPairing pairing, bool drawn = false)
    {
        if (target.Open || from.Open)
            return chosen;
        var (na, nb) = (from.CornerCount(), target.CornerCount());
        // Two sections without corners are matched by their smooth joins instead, where both have some (decision 3376)
        var smooth = !drawn && na == 0 && nb == 0 && SmoothPair(from, target);
        // As drawn, the seams are chosen by shape only where connectors are given (decision 3310)
        if (drawn || (!smooth && (na == 0 || nb == 0)))
            return chosen;
        from.Seam = fromSeam;
        target.Seam = chosen;
        // Each corner's place in one reference for both sections (review 2, S5), not its fraction from its own seam, so a
        // section turned against the other is matched by where its corners are: its fraction plus its section's turn
        // against the common frame (review 3: not each corner's own angle about the centroid, which a corner at or near the
        // centroid, as a concave one can be, hasn't)
        var (fromTurn, targetTurn) = SectionTurns(from, target, pairing);
        var ta = CornerTurns(from, pairing, smooth);
        var tb = CornerTurns(target, pairing, smooth);
        var fromFew = ta.Count < tb.Count;
        var (few, many) = fromFew ? (ta, tb) : (tb, ta);
        var (fewSection, manySection) = fromFew ? (from, target) : (target, from);
        var (fewTurn, manyTurn) = fromFew ? (fromTurn, targetTurn) : (targetTurn, fromTurn);
        var fewAngles = few.Select(x => fewTurn + x.Fraction).ToArray();
        var manyAngles = many.Select(x => manyTurn + x.Fraction).ToArray();
        var n = many.Count;
        var fewPlaces = few.Select((x, i) => (Fraction: fewAngles[i], x.Turn)).ToList();
        var bestKey = (Cost: double.PositiveInfinity, Twist: double.PositiveInfinity, Spread: double.PositiveInfinity);
        (double Cost, List<(double From, double To)> Pairs) best = (double.PositiveInfinity, []);
        for (int r = 0; r < n; r++)
        {
            // The more's corners from its r-th, round once: their angles, and their fractions, each carried on past a whole turn
            var turned = Enumerable.Range(0, n).Select(k => manyAngles[(r + k) % n] + (r + k >= n ? 1 : 0)).ToArray();
            var fractions = Enumerable.Range(0, n).Select(k => many[(r + k) % n].Fraction + (r + k >= n ? 1 : 0)).ToArray();
            var near = Math.Round(fewAngles[0] - turned[0]);
            foreach (var shift in new[] { near - 1, near, near + 1 })
            {
                var rotated = Enumerable.Range(0, n).Select(k => (Fraction: turned[k] + shift, many[(r + k) % n].Turn)).ToList();
                // Every match within a tie of this rotation's least cost, each judged by its key (review 4, SHOULD 2): ties
                // go to the least twist, then to the least spread of all the connectors, the corners left over included,
                // so not to the drawing's start vertex nor to how the loft is turned; only equal ways (a mirror's) are
                // left to the order round from the seams
                foreach (var match in TiedMatches(fewPlaces, rotated, bestKey.Cost + CornerTie))
                {
                    var key = MatchKey(fewPlaces, rotated, match, smooth);
                    if (!Better(key, bestKey))
                        continue;
                    var pairs = new List<(double, double)>();
                    for (int i = 0; i < few.Count; i++)
                        // (a join not kept is left out, so it places nothing)
                        if (Kept(fewPlaces[i], rotated[match[i]], few.Count == n, smooth))
                            pairs.Add(fromFew ? (few[i].Fraction, fractions[match[i]]) : (fractions[match[i]], few[i].Fraction));
                    (bestKey, best) = (key, (key.Cost, pairs));
                }
            }
        }
        if (best.Pairs.Count == 0 || (smooth && !(bestKey.Twist <= SmoothJoinTwist)))
            return chosen;
        if (smooth)
            SmoothJoinsMatched.Value = true;
        // The joins kept, as points (the target's seam moves below), for the pair's connectors
        target.CornerJoins = new CornerMatch(from, [.. best.Pairs.Select(x => (from.AtFraction(Wrap(x.From), pairing), target.AtFraction(Wrap(x.To), pairing)))]);
        // Where the from section's seam (its fraction 0) falls between the matched pairs, round the section
        var list = best.Pairs.Select(x => { var k = Math.Floor(x.From); return (From: x.From - k, To: x.To - k); }).OrderBy(x => x.From).ToList();
        var round = new List<(double From, double To)> { (list[^1].From - 1, list[^1].To - 1) };
        round.AddRange(list);
        round.Add((list[0].From + 1, list[0].To + 1));
        double at = 0;
        for (int i = 1; i < round.Count; i++)
            if (round[i].From >= 0)
            {
                var (a, b) = (round[i - 1], round[i]);
                at = b.From - a.From <= 1e-12 ? b.To : a.To + (0 - a.From) / (b.From - a.From) * (b.To - a.To);
                break;
            }
        var total = target.Length(pairing);
        var seam = chosen + Wrap(at) * total;
        seam = ((seam % total) + total) % total;
        // At a vertex within a millionth of the way round, the vertex
        foreach (var vertex in target.VertexCoordinates(pairing).Append(total))
            if (Math.Abs(vertex - seam) < 1e-6 * total)
                return vertex % total;
        return seam;
    }

    /// <summary>
    /// Each of two sections' turn, in turns from 0 to 1, against one frame for both (review 3): the mean, over the section,
    /// of each point's angle about the section's centroid less its fraction round from the seam, weighted by its distance
    /// from the centroid (so points at or near the centroid, which have no angle to speak of, count for little). A
    /// point's place round its section in that frame is then its fraction plus the turn: the same whichever way the
    /// whole loft is turned and wherever the seams are. The frame's axis is the line through the centroids (or the first's
    /// normal where they nearly coincide), its turning the way the first section runs round.
    /// </summary>
    private static (double A, double B) SectionTurns(Section a, Section b, LoftPairing pairing)
    {
        // Along a centerline, each in its own frame there (decision 3233), which the frames carry from one to the other
        var framed = a.CenterlineFrame is not null && b.CenterlineFrame is not null;
        var axis = b.Centroid - a.Centroid;
        if (framed)
            axis = a.CenterlineFrame!.Value.E3;
        else if (!(axis.Magnitude > 1e-9 * Math.Max(1, a.Centroid.DistanceTo(a.AtFraction(0, LoftPairing.ArcLength)))))
            axis = a.Normal;
        axis = axis.Normalized();
        var any = Math.Abs(axis.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        var e1 = (any - axis * any.Dot(axis)).Normalized();
        var e2 = axis.Cross(e1);
        var turning = Running(a, axis);
        var sign = turning < 0 ? -1.0 : 1.0;
        if (turning < 0)
            e2 = -e2;
        double TurnOf(Section section)
        {
            if (framed)
            {
                var f = section.CenterlineFrame!.Value;
                (e1, e2) = (f.E1, sign * f.E2);
            }
            const int samples = 256;
            double x = 0, y = 0;
            for (int k = 0; k < samples; k++)
            {
                var f = (k + 0.5) / samples;
                var d = section.AtFraction(f, pairing) - section.Centroid;
                var (u, w) = (d.Dot(e1), d.Dot(e2));
                var weight = Math.Sqrt(u * u + w * w);
                var off = Math.Atan2(w, u) - 2 * Math.PI * f;
                (x, y) = (x + weight * Math.Cos(off), y + weight * Math.Sin(off));
            }
            return Wrap(Math.Atan2(y, x) / (2 * Math.PI));
        }
        return (TurnOf(a), TurnOf(b));
    }

    // How much a corner's turning counts against the difference of the corners' places round the sections (both as
    // fractions of a whole: the place's of the section, the turn's of a half turn); set on the variant sweep
    internal const double CornerTurnWeight = 0.25;

    /// <summary>
    /// The cost of joining two corners: their difference of place, and of how sharply they turn (signed: negative is a
    /// reflex corner, which turns against the way its section runs round). A convex corner joined to a reflex one costs a
    /// whole turn more, a full mismatch, so reflex corners join reflex ones, or none (review 4, SHOULD 1: a T's reflex
    /// corner joined to a square's corner turned 65°). Between sections with as many corners (<paramref name="asMany"/>,
    /// decision 3310) there is no spare corner to turn to, so the mismatch costs nothing more and the join is left out
    /// instead (<see cref="Kept"/>): the cost would otherwise twist the whole loft to bring reflex corners together (an L
    /// to a rectangle notched in its top edge, 73°).
    /// </summary>
    internal static double PairCost((double Fraction, double Turn) a, (double Fraction, double Turn) b, bool asMany = false) =>
        Math.Abs(a.Fraction - b.Fraction) + CornerTurnWeight * Math.Abs(Math.Abs(a.Turn) - Math.Abs(b.Turn)) / Math.PI
        + (!asMany && a.Turn < 0 != b.Turn < 0 ? 1 : 0);

    // Past this, 0.15 of a turn in place (each corner's place its fraction round its section from its seam plus its
    // section's turn; a regular polygon's corners are never more than 0.125 from the nearest of another's), a corner join
    // twists the faces more than it helps: it is left out, the corner landing within the other's edge by arc
    // length between the joins kept (review 4, SHOULD 1: a long L to a triangle joined across 68°, a Z across 154°). Left
    // out, not the whole match given up for pairing from the seams, so the choice still doesn't hang on how the sections
    // are drawn or turned
    private const double FarthestCornerJoin = 0.15;

    /// <summary>
    /// Whether a corner join of a match is kept: between sections with as many corners (decision 3310), every join but a
    /// reflex corner's to a convex one, however far, so a section joined to itself turned (a 2:1 rectangle turned 60°)
    /// keeps all its corners joined, as the loft joined them before, rather than leaving two to slide along edges; between
    /// sections whose counts differ, a join within <see cref="FarthestCornerJoin"/> in place.
    /// </summary>
    private static bool Kept((double Fraction, double Turn) few, (double Fraction, double Turn) many, bool asMany, bool smooth = false) =>
        asMany && !smooth ? few.Turn < 0 == many.Turn < 0 : Math.Abs(few.Fraction - many.Fraction) <= FarthestCornerJoin;

    // Costs, twists and spreads within this (in turns: 0.036°) are a tie, decided by the next key and then by order round
    // from the seams, not by rounding or by the sections' turns, which are sampled means good to about 1e-5 (review 4,
    // SHOULD 2)
    private const double CornerTie = 1e-4;

    // The most matches within a tie kept from one rotation's dynamic programming: a regular polygon's ties are a few
    // dozen at most; past this (large regular polygons on both sides) the rest go uncompared, in order from the seams
    private const int MostTiedMatches = 256;

    /// <summary>
    /// The fewer corners matched each to a distinct one of the more, keeping their order (each list in order round from the
    /// seam): the least total cost |fraction difference| + weight·|turn difference|/π, by dynamic programming. Returns, for
    /// each of the fewer, the index of its match among the more.
    /// </summary>
    internal static int[] MatchCorners(IReadOnlyList<(double Fraction, double Turn)> few, IReadOnlyList<(double Fraction, double Turn)> many)
    {
        int m = few.Count, n = many.Count;
        double Cost(int i, int j) => PairCost(few[i], many[j]);
        var tie = CornerTie;
        // best[i, j]: the least cost of matching the first i of the fewer among the first j of the more
        var best = new double[m + 1, n + 1];
        var took = new bool[m + 1, n + 1];
        for (int i = 1; i <= m; i++)
            best[i, 0] = double.PositiveInfinity;
        for (int i = 1; i <= m; i++)
            for (int j = 1; j <= n; j++)
            {
                var skip = best[i, j - 1];
                var take = best[i - 1, j - 1] + Cost(i - 1, j - 1);
                (best[i, j], took[i, j]) = take <= skip + tie ? (take, true) : (skip, false);
            }
        var match = new int[m];
        for (int i = m, j = n; i > 0; j--)
            if (took[i, j])
                match[--i] = j - 1;
        return match;
    }

    /// <summary>
    /// Every match of the fewer corners to distinct ones of the more, in order (as <see cref="MatchCorners"/>), whose cost
    /// is within a tie of the least (review 4, SHOULD 2: a 2:1 rectangle's corners each halfway between two of a hexagon's
    /// tie three ways, twist +15°, −15° and 0°, and a dynamic programming's one answer is the first by order), found by
    /// walking back through the least costs; at most <see cref="MostTiedMatches"/>, the first in order with the more's
    /// corners taken latest first; none where the least is past <paramref name="above"/>.
    /// </summary>
    internal static List<int[]> TiedMatches(IReadOnlyList<(double Fraction, double Turn)> few, IReadOnlyList<(double Fraction, double Turn)> many, double above = double.PositiveInfinity)
    {
        int m = few.Count, n = many.Count;
        var found = new List<int[]>();
        if (m > n)
            return found;
        // As many each side: the one match, each to each in order, its cost summed as the table below would (decision
        // 3310: equal counts are matched too, so a 256-gon's rotations each cost n, not n²)
        if (m == n)
        {
            var sum = 0.0;
            for (int i = 0; i < m; i++)
                sum += PairCost(few[i], many[i], asMany: true);
            if (sum <= above)
                found.Add([.. Enumerable.Range(0, m)]);
            return found;
        }
        // best[i, j]: the least cost of matching the first i of the fewer among the first j of the more
        var best = new double[m + 1, n + 1];
        for (int i = 1; i <= m; i++)
            best[i, 0] = double.PositiveInfinity;
        for (int i = 1; i <= m; i++)
            for (int j = 1; j <= n; j++)
                best[i, j] = Math.Min(best[i, j - 1], best[i - 1, j - 1] + PairCost(few[i - 1], many[j - 1]));
        // (none where the least is past what's had already)
        if (best[m, n] > above)
            return found;
        var limit = best[m, n] + CornerTie;
        var match = new int[m];
        // Back from the first i among the first j, with the cost of the joins after them
        void Walk(int i, int j, double after)
        {
            if (found.Count >= MostTiedMatches)
                return;
            if (i == 0)
            {
                found.Add((int[])match.Clone());
                return;
            }
            var cost = PairCost(few[i - 1], many[j - 1]);
            if (best[i - 1, j - 1] + cost + after <= limit)
            {
                match[i - 1] = j - 1;
                Walk(i - 1, j - 1, after + cost);
            }
            if (j > i && best[i, j - 1] + after <= limit)
                Walk(i, j - 1, after);
        }
        Walk(m, n, 0);
        return found;
    }

    /// <summary>
    /// How a closed match is judged (review 4, SHOULD 2), by places in one reference for both sections: its cost; its
    /// twist, the mean difference of place over the joins, unsigned (for smooth joins of unequal counts the farthest, decision 3376); and its spread, the sum of squares of the difference
    /// of place over every connector it makes: the joins kept (<see cref="Kept"/>) and each corner
    /// left over, landing on the other section by its place between the joins either side (as arc length places it).
    /// All three are the same whichever way the loft is turned or mirrored and wherever its sections start.
    /// </summary>
    internal static (double Cost, double Twist, double Spread) MatchKey(IReadOnlyList<(double Fraction, double Turn)> few, IReadOnlyList<(double Fraction, double Turn)> many, int[] match, bool smooth = false, bool? asMany = null)
    {
        // Whether the sections have as many joins: as the lists given have, unless the caller counted them in full (the
        // seams' own left out of the lists, review 4 of SW1, S8)
        var equal = asMany ?? few.Count == many.Count;
        var (cost, twist, farthest) = (0.0, 0.0, 0.0);
        var kept = new List<(double Few, double Many)>(few.Count);
        var joined = new bool[many.Count];
        for (int i = 0; i < few.Count; i++)
        {
            var (f, g) = (few[i].Fraction, many[match[i]].Fraction);
            cost += PairCost(few[i], many[match[i]], equal);
            twist += (g - f) / few.Count;
            farthest = Math.Max(farthest, Math.Abs(g - f));
            if (Kept(few[i], many[match[i]], equal, smooth))
            {
                kept.Add((f, g));
                joined[match[i]] = true;
            }
        }
        // Smooth joins of unequal counts are judged by the farthest any of the fewer's joins lies from its partner, not the
        // mean (the owner's ruling after review 3 of SW1, decision 3376): with unequal counts there is no one-to-one
        // correspondence of features, so only an unambiguous near-alignment is matched, and offsets either way can't
        // cancel (+10°, −10° and 0 make a mean of 0, and a pair so matched was twisted). Equal counts are feature to
        // feature, and a shape stretched moves its joins either way alike without turning (80 × 20 to 40 × 40, about 30°),
        // so the mean, the turn, judges them
        if (smooth && !equal)
            twist = farthest;
        if (kept.Count == 0)
            return (cost, Math.Abs(twist), double.PositiveInfinity);
        var spread = kept.Sum(x => (x.Many - x.Few) * (x.Many - x.Few));
        // Where a place on one side lands on the other, between the kept joins either side of it round the sections
        double Land(double place, bool onMany)
        {
            var (start, other) = onMany ? (kept[0].Many, kept[0].Few) : (kept[0].Few, kept[0].Many);
            place = start + Wrap(place - start);
            for (int k = 0; k < kept.Count; k++)
            {
                var (a, b) = (kept[k], k + 1 < kept.Count ? kept[k + 1] : (Few: kept[0].Few + 1, Many: kept[0].Many + 1));
                var (from0, from1, to0, to1) = onMany ? (a.Many, b.Many, a.Few, b.Few) : (a.Few, b.Few, a.Many, b.Many);
                if (place >= from0 && place <= from1)
                    return from1 - from0 <= 1e-12 ? to0 : to0 + (place - from0) / (from1 - from0) * (to1 - to0);
            }
            return other + (place - start);
        }
        for (int j = 0; j < many.Count; j++)
            if (!joined[j])
                spread += Math.Pow(many[j].Fraction - Land(many[j].Fraction, true), 2);
        for (int i = 0; i < few.Count; i++)
            if (!Kept(few[i], many[match[i]], equal, smooth))
                spread += Math.Pow(few[i].Fraction - Land(few[i].Fraction, false), 2);
        return (cost, Math.Abs(twist), spread);
    }

    // The first key better past a tie: by cost, then twist, then spread
    private static bool Better((double Cost, double Twist, double Spread) a, (double Cost, double Twist, double Spread) b) =>
        a.Cost < b.Cost - CornerTie
        || (a.Cost <= b.Cost + CornerTie && (a.Twist < b.Twist - CornerTie || (a.Twist <= b.Twist + CornerTie && a.Spread < b.Spread - CornerTie)));

    /// <summary>
    /// The way a section runs round its centroid about <paramref name="axis"/>: twice the area its outline sweeps, signed,
    /// from points along each piece (review of 3310, M1: from the pieces' ends alone, a D's two ends or a one-piece loop's
    /// one are in line with the centroid, the sum is rounding, and its sign, which says which corners are reflex, went with
    /// the scale).
    /// </summary>
    private static double Running(Section s, Vector3D axis)
    {
        const int steps = 16;
        var running = 0.0;
        foreach (var piece in s.Pieces)
        {
            var before = piece.At(piece.T0) - s.Centroid;
            for (int k = 1; k <= steps; k++)
            {
                var next = piece.At(piece.T0 + (piece.T1 - piece.T0) * k / steps) - s.Centroid;
                running += axis.Dot(before.Cross(next));
                before = next;
            }
        }
        return running;
    }

    /// <summary>
    /// Whether a pair of sections is matched by its smooth joins (decision 3376): both closed, neither with a corner, and
    /// each with a smooth join. A pair with corners is matched by them alone, as before.
    /// </summary>
    private static bool SmoothPair(Section a, Section b) =>
        !SmoothJoinsOff.Value && !a.Open && !b.Open && a.CornerCount() == 0 && b.CornerCount() == 0 && a.SmoothJoins().Any(x => x) && b.SmoothJoins().Any(x => x);

    /// <summary>The points a pair is matched by: a section's corners, or, for a <see cref="SmoothPair"/>, its smooth joins.</summary>
    private static bool[] JoinFlags(Section s, bool smooth) => smooth ? s.SmoothJoins() : s.Corners();

    // The most a match of smooth joins may turn one section against the other (its twist: the mean difference of place
    // over its joins, or for unequal counts the farthest, in turns: 5°) and still be joined (decision 3376). Smooth joins mark where a shape's pieces change,
    // not how it is turned: two circles each drawn as two half circles, the halves a quarter turn apart, are joined by
    // arc length from the seams the shapes choose, as before, not twisted a quarter turn to bring the joins together
    private const double SmoothJoinTwist = 1.0 / 72;

    /// <summary>
    /// A section's corners in order round it from its seam: each one's coordinate, its fraction round, and how far it turns
    /// (radians), negative where it is reflex, turning against the way the section runs round (review 4).
    /// </summary>
    private static List<(double Coordinate, double Fraction, double Turn)> CornerTurns(Section s, LoftPairing pairing, bool smooth = false)
    {
        var flags = JoinFlags(s, smooth);
        var coordinates = s.VertexCoordinates(pairing);
        var list = new List<(double, double, double)>();
        // The way the section runs round its centroid, about its normal
        var running = Running(s, s.Normal);
        for (int i = 0; i < flags.Length; i++)
        {
            if (!flags[i])
                continue;
            var before = s.Pieces[(i + s.Pieces.Count - 1) % s.Pieces.Count];
            var here = s.Pieces[i];
            var (into, outOf) = (before.Tangent(before.T1), here.Tangent(here.T0));
            // (a smooth join turns not at all, decision 3376)
            var turn = smooth ? 0 : s.Open && i == 0 ? Math.PI : Angle(into, outOf);
            if (!s.Open && running != 0 && s.Normal.Dot(into.Cross(outOf)) * running < 0)
                turn = -turn;
            list.Add((coordinates[i], s.FractionOf(coordinates[i], pairing), turn));
        }
        return [.. list.OrderBy(x => x.Item2)];
    }

    /// <summary>A section's corners (or its smooth joins, decision 3376), in order round it from its seam.</summary>
    private static List<double> CornerCoordinates(Section s, LoftPairing pairing, bool smooth = false)
    {
        var flags = JoinFlags(s, smooth);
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
            foreach (var (a, b) in c.Anchors[p])
            {
                if (a < c.Anchors[p][^1].A)
                    candidates.Add((c.ToMasterExtended(p, a), 2));
                // Where the first section closes two points to one, the faces between them are told apart on the next
                if (p == 0 && c.Collapses.Contains(0) && b < 1)
                    candidates.Add((c.ToMasterExtended(1, b), 2));
            }
        foreach (var mark in c.Marks)
            candidates.Add((mark, 2));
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
    /// vertex's, a hair from its own, and the face either side must still end exactly at the vertex. A breakpoint that lands
    /// as near a knot of the section's own B-spline edge is put at the knot (<see cref="OntoKnot"/>).
    /// </summary>
    private static double[] BreakCoordinates(Section section, Correspondence c, int s, List<double> breaks, LoftPairing pairing, out Point3D[] paired)
    {
        var total = section.Length(pairing);
        var coordinates = breaks.Select(b => Wrap(section.CoordinateOf(c.ToSection(s, b), pairing) / total) * total).ToArray();
        // Where the pairing put them, for the report (Loop.Placed)
        paired = [.. coordinates.Select(x => section.Locate(x, pairing) is var (i, t) ? section.Pieces[i].At(t) : default)];
        var placed = new bool[coordinates.Length];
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
                (coordinates[nearest], placed[nearest]) = (vertex, true);
        }
        double Apart(double x, double y) => Math.Abs(Math.IEEERemainder(x - y, total));
        for (int j = 0; j < coordinates.Length; j++)
        {
            // Not a point the caller paired, nor one with another breakpoint so near that both might take one knot
            if (placed[j] || c.Given[s].Any(x => Apart(x, coordinates[j]) <= 1e-9 * total)
                || coordinates.Where((_, i) => i != j).Any(x => Apart(x, coordinates[j]) <= 4e-6 * total))
                continue;
            coordinates[j] = OntoKnot(section, coordinates[j], pairing);
        }
        return coordinates;
    }

    /// <summary>
    /// A coordinate round the section, or that of the nearest knot of the B-spline edge it lies on where the knot is within
    /// a millionth of the way round, as near as breakpoints are merged. A face that starts a hair from a knot has a first
    /// span as thin as the hair, and its side is pinned to the breakpoint's own point and derivatives, which differ from the
    /// surface's at the knot by a rounding or a fit's error: across so thin a span that turned the surface over, or didn't,
    /// by the last bits of the sines, so the same loft was refused as folding on one machine and built on another. Where
    /// another section's vertex lands on this one is only the pairing's choice, so it moves by up to a millionth of
    /// the section's length along it (0.6 mm on a circle 1e5 mm in radius), and the report states where it went (<see cref="Loop.Placed(int, Point3D)"/>).
    /// </summary>
    private static double OntoKnot(Section section, double coordinate, LoftPairing pairing)
    {
        var total = section.Length(pairing);
        var (index, t) = section.Locate(coordinate, pairing);
        var piece = section.Pieces[index];
        if ((piece.Basis is TrimmedCurve3D trimmed ? trimmed.BasisCurve : piece.Basis) is not BSplineCurve3D spline)
            return coordinate;
        var (lo, hi) = (Math.Min(piece.T0, piece.T1), Math.Max(piece.T0, piece.T1));
        var (here, nearest, moved) = (piece.CoordinateOf(t, pairing), 1e-6 * total, coordinate);
        for (int k = 0; k < spline.KnotCount; k++)
        {
            var knot = spline.Knots[k];
            if (!(knot > lo && knot < hi))
                continue;
            var off = piece.CoordinateOf(knot, pairing) - here;
            if (Math.Abs(off) < nearest)
                (nearest, moved) = (Math.Abs(off), coordinate + off);
        }
        return moved;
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
